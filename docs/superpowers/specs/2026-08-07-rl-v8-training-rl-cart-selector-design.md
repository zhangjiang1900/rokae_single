# RL v8 训练与 `rl_cart` 人工介入入口设计

## 目标

把当前 RL 训练/人工介入链统一到两个最新外部合同：

- Learner 只接受 `rokae_rl_derived_dataset` manifest schema v8；
- System 的 RL Cartesian 人工介入只用
  `remote_plan_type:=rl_cart`，不再接受 `hil` 或 `remote_hil`。

这里的 manifest schema v8 与 action contract v7 是两个独立版本。前者描述
Demo 文件布局和“保留全部相邻 transition”的时间语义；后者描述不变的 7D
EEF/body action 数学与归一化。此次不升级 action contract。

## Learner 合同

`run_learner.sh` 必须：

1. 要求 `manifest.schema_version == 8`；旧 manifest 直接 fail closed；
2. 继续要求 `config.action_contract_version == 7`、
   `eef_body`、`signed_rational_v1` 和当前 action/state 顺序；
3. 要求 v8 timing semantics 为
   `all_adjacent_source_transitions_retimed`，source timestamp 角色为
   `provenance_only`；
4. 不要求 `config.demo_hz` 等于在线 Actor 的 10 Hz。训练只消费有序
   transition，10/30 Hz manifest 均可训练；
5. 要求全局和逐 episode 都满足
   `retained_adjacent_transitions == raw_source_adjacent_transitions ==
   demo_transitions`；
6. 继续检查零 dropped/clipped transition、reward action/stage、相机/状态/
   action shape、episode 数和最大 episode 长度。

## System 与 Arm 周期链

外部启动：

```text
remote_plan_type:=rl_cart
        -> RemoteHil FSM mode 6
        -> RemotePlanRokaeHilInterventionClass
```

没有显式 `period_profile` 时，System 必须自动选择 `rl_cart`，而不是旧
`cartesian`。因此：

- `RemotePlanRokaeHilInterventionClass` 的滤波周期来自
  `period_config.json -> system.rl_cart.control_period_s`；
- Actor/RokaeEnv 切换 `/arm/switch_servo_rl_cart`，Arm SDK 周期来自
  `period_config.json -> arm.rl_cart.sdk`；
- System 和 Arm 的具体数值允许不同，但 profile 名必须一致为 `rl_cart`。

`hil`、`remote_hil` 和其它未知 `remote_plan_type` 必须启动失败，不能静默
回落到 joint mode。内部 `RemoteHil = 6`、类名和源文件名保持不变。

## 用户可见提示

更新 Actor、介入源、RemoteHil 日志和仓库 RL 启动脚本中的启动提示，使其
只展示 `remote_plan_type:=rl_cart` 和 `/arm/switch_servo_rl_cart`。历史任务
账本不重写。

## 验证与安全边界

- 先写失败测试，覆盖 v8-only Learner 文本合同、`rl_cart -> mode 6`、默认
  `RlCart` profile、旧 alias 被拒绝及 Arm service 映射；
- 运行 System focused build/test；
- 用真实 v8_10hz Demo 执行 `PREFLIGHT_ONLY=1` Learner；
- Actor 只执行 `PREFLIGHT_ONLY=1`；
- 不启动 Learner server、Actor 实机环境或任何机器人运动。

