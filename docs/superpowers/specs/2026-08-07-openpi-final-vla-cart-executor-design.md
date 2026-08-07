# OpenPI Final VLA Cartesian 执行器设计

## 目标

把当前 `execute_openpi_rokae_v5.py` 收敛为唯一推荐入口
`execute_openpi_rokae_final.py`。Final 保留已经验证的 RTC 推理、笛卡尔安全
滤波、SE(3) 插值、Home 和共享内存合同，但不再导入或调用 V2、V3、V4。

Final 只启动 Arm 的 `vla_cart` profile：

```text
execute_openpi_rokae_final.py
        -> /arm/switch_servo_vla_cart
        -> arm.vla_cart.sdk
        -> Cartesian ServoL
```

模型动作、RTC guidance、坐标系、四元数约定、夹爪约定、工作空间和速度安全
限制均不改变。

## 文件边界

- 新建 `src/vla/openpi-client/execute_openpi_rokae_final.py`，将 V4 中 Final
  仍需要的 ROS、相机、共享内存、Home、安全滤波和 RTC 客户端代码与 V5 的
  SE(3) 插值合并到一个入口文件。
- 删除 `execute_openpi_rokae_v5.py`；不提供 V5 wrapper，避免出现两个“最新”
  入口。
- `execute_openpi_rokae_v2.py`、`execute_openpi_rokae_v3.py`、
  `execute_openpi_rokae_v4.py` 保留为历史实现，不修改、不导入、不运行。
- 保留并直接依赖 `rtc_runtime.py` 和 `serve_openpi_rtc.py`。
- `serve_openpi_rtc.py` 只更新过期的 V4 客户端提示为 Final，不改变服务端
  推理。
- 更新直接指向 V5 的测试和当前 VLA 启动说明；历史台账不批量重写。

## Servo 与运动授权

Final 的 CLI 只接受：

- `--servo auto`：解析为 `vla_cart`；
- `--servo vla_cart`：显式启用 `/arm/switch_servo_vla_cart`；
- `--servo none`：dry-run，不写 Arm/夹爪共享内存，不调用 Home 或 Servo。

真实运动继续要求 `ROKAE_VLA_ALLOW_MOTION=1`。Home 顺序保持为：关闭
`vla_cart`、`/arm/set_joint` 回 Home、打开夹爪、用反馈 prime `shmArmIn`、
启用 `vla_cart`、等待稳定、再次 prime。异常退出继续关闭 `vla_cart` 并释放
共享内存。

Final 不启动 `vla_joint`、`rl_cart` 或 legacy `cartesian` service。

## 周期合同

所有周期在进程启动时从
`src/config/period_config/period_config.json` 读取一次：

- `vla.inference.action_period_s`：RTC action clock、动作选择和新 observation
  通知周期；
- `vla.inference.interpolation_period_s`：SE(3) 插值状态更新周期；
- `vla.inference.cart_writer_period_s`：最新插值目标写入 `shmArmIn` 的周期；
- `arm.vla_cart.sdk.servo_period_s/lookahead_s/gain`：由 Arm driver 在
  `/arm/switch_servo_vla_cart` 中加载和执行。

Final 使用独立的插值与 writer deadline。插值比 writer 快时，writer 只写
最新样本；writer 比插值快时，允许重复写最近样本。RTC action cadence 不因
writer 或 Arm cadence 改变。Final 启动日志打印四个 owner-specific 周期和
配置 revision/fingerprint，但不要求它们数值相等，也不越权替 Arm 设置 SDK
周期。

进程运行中修改 JSON 不热加载；需要重启 Final 和 Arm。

## 数据流

```text
三路压缩相机 + Arm Cartesian state
        -> Final observation
        -> serve_openpi_rtc.py / Pi0.5 checkpoint
        -> rtc_runtime action queue
        -> action_period_s 选择 endpoint
        -> interpolation_period_s 更新 SE(3) 插值目标
        -> Cartesian safety filter
        -> cart_writer_period_s 写 shmArmIn.left_arm_cart
        -> Arm vla_cart ServoL
```

策略状态和动作继续使用绝对
`[x, y, z, qw, qx, qy, qz, gripper]`，Arm 共享内存继续使用
`[x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]`。不修改 checkpoint 或数据转换。

## 错误处理

- 缺少 ROS/OpenPI 依赖、period config、相机帧或 RTC metadata 时在启用
  Servo 前失败。
- RTC warmup 必须在 Servo 启用前完成。
- 非有限 action、陈旧相机、陈旧 inference、连续 RTC 错误或 service 失败
  都 fail closed，并在退出路径关闭 `vla_cart`。
- dry-run 可以连接真实 RTC server 并验证相机、checkpoint、metadata 和周期，
  但不能产生机器人运动。

## 测试与验证

测试先行覆盖：

1. Final 源码不存在 V2/V3/V4 import 或动态加载；
2. V5 文件被移除，V2/V3/V4 保留；
3. `auto -> vla_cart`，真实运动只使用 `/arm/switch_servo_vla_cart`；
4. action/interpolation/cart-writer 三个周期分别参与对应 deadline；
5. Arm `vla_cart` SDK 周期只用于启动摘要，不被客户端覆盖；
6. 现有 RTC、SE(3)、动作合同和安全滤波单元测试继续通过；
7. Final `--help`、Python 编译和无运动 dry-run/preflight 可执行。

自动验证不启动 Arm driver、不调用运动 service、不写真实共享内存。
