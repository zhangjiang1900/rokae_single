# ROKAE Single

基于 ROS 2 Humble 的 ROKAE AR5 单臂控制平台，支持 VR 遥操作和 数据采集，VLA于RL数据处理，VLA的RTC部署，和HIL-SERL训练。

<p align="center">
  <img src="机械臂平台图.jpg" alt="ROKAE 机械臂实验平台实拍" width="600">
  <br>
  <sub>机械臂实验平台</sub>
</p>

## 核心架构

| 模块 | 职责 | 源码 |
| --- | --- | --- |
| 机械臂驱动 | 基于 ROKAE xCore SDK 接入 AR5，调用实时伺服接口执行关节或笛卡尔目标。 | [`src/arm`](src/arm/) |
| 系统集成 | 通过 ROS 2 节点组织控制流程，集成遥操作规划与运动学模块。 | [`src/system`](src/system/) |
| VR 遥操作 | 将 VR 控制器输入转换为机械臂运动目标。 | [`src/system/src/plan`](src/system/src/plan/) |
| 正逆运动学 | 在关节角度和末端位姿之间进行正向计算与逆向求解。 | [`src/system/src/motion`](src/system/src/motion/) |
| OpenPI RTC 执行 | 使用 Real-Time Chunking 实时衔接策略输出的动作序列，将笛卡尔目标送给机械臂伺服。 | [`execute_openpi_rokae_final.py`](src/vla/openpi-client/execute_openpi_rokae_final.py) |
| 强化学习 | 包含 HIL-SERL 训练代码，以及奖励标注与轨迹回放工具。 | [`src/reinforcement_learning`](src/reinforcement_learning/) |

<details>
<summary>录制与回放笔记</summary>

在不同终端启动录制服务和状态发布节点。

```bash
ros2 run sampler_bag_server tcp_bag_server
ros2 run sampler_py sampler
ros2 run sampler_py sampler_driver_state
```

在仓库根目录的 `rokae` 环境运行 `python record.py`。录制界面连接 `localhost:18780`，用于查看服务、机械臂与夹爪状态并启动录制。`sampler_driver_state` 将机械臂和夹爪状态发布到 `/sampler/driver_pvt`，供数据录制与界面显示关节状态使用。[录制界面](record.py)

回放 H5 中的动作可查看[回放脚本](src/vla/openpi-client/replay_h5_rokae.py)。

</details>
