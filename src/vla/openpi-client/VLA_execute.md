有，而且你的问题基本正好对应 OpenPI 官方 runtime 里 `action chunk -> 一步步执行` 的设计。

## 结论先说

OpenPI 模型每次输出的 `actions` 一般是形如：

```python
(action_horizon, action_dim)
# 例如你的情况: (30, action_dim)
```

它不是让机械臂一次性“规划执行 30 个独立目标点”，而是一个**按训练控制频率排列的低层动作序列**。正确用法通常是：把这 30 行动作放进 buffer，然后在伺服控制循环里按固定频率逐行取出执行。OpenPI 的 remote inference 文档也明确说，server 返回的是 `(action_horizon, action_dim)` 的 action chunk，并且通常只需要每 N 步调用一次 policy，中间 open-loop 执行 chunk 里的动作。([GitHub][1])

你现在“机械臂一段段走过去、不顺滑”的常见原因是：你把每一行 action 当成一个阻塞式 `moveJ/moveL/MoveTo` 目标，让机器人到点后再走下一个点。伺服模式下应该是**固定周期连续下发 setpoint**，不要等待每个 action 完全到达。

---

## 我搜到的实际部署项目/参考

### 1. OpenPI 官方 ALOHA real robot 示例

官方 `examples/aloha_real/main.py` 里用的是：

```python
ActionChunkBroker(policy=ws_client_policy, action_horizon=args.action_horizon)
Runtime(..., max_hz=50)
```

默认 `action_horizon` 是 25，runtime 主循环是 50 Hz。也就是说，它并不是一次把 chunk 全部交给机器人轨迹规划器，而是通过 `ActionChunkBroker` 把一个 chunk 缓存起来，每个 runtime step 取其中一条 action 执行。([GitHub][2])

ALOHA 的 environment 里 `apply_action()` 最终就是：

```python
self._ts = self._env.step(action["actions"])
```

也就是每次 runtime loop 只执行当前那一条低层 action。([GitHub][3])

### 2. OpenPI 官方 DROID real robot 示例

DROID 例子是典型的“机器人控制电脑 + 远程 GPU policy server”架构。官方文档让你在 GPU 机器上启动 policy server，然后在 DROID 控制电脑上运行 robot-side `main.py` 去查询 server 并执行动作。文档还提到每个 chunk 0.5–1 秒延迟是正常现象，所以它明显就是 chunk-based real robot deployment。([GitHub][4])

### 3. OpenPI 官方 UR5 适配示例

OpenPI 仓库里有 UR5 示例，里面重点不是控制 loop，而是告诉你如何把 UR5 的状态、图像、动作维度映射到 OpenPI 的模型输入/输出。UR5 示例里 `UR5Outputs` 取前 7 维动作，也就是 6 DoF + gripper；并且示例展示了 `DeltaActions` / `AbsoluteActions` 的转换，这对你判断“模型输出到底是 absolute target 还是 delta action”非常关键。([GitHub][5])

### 4. Trossen AI arms + OpenPI 集成

Trossen Robotics 已经有完整 OpenPI 教程，覆盖采集数据、训练、LoRA 微调、评估、运行 inference。它特别提醒：Trossen AI arms 不在原始 π0 训练数据里，zero-shot 可能弱，通常需要少量高质量数据微调。([Trossen Robotics 文档][6])

Trossen 还有 Hugging Face 上的实际 OpenPI checkpoint，例如 `pi05-block-transfer-trossen-ai-openpi`，模型卡写明这是用 OpenPI JAX trainer 微调的 π0.5 policy，用于 Trossen AI Stationary 双臂平台，action/state space 是 14 维，并建议用 OpenPI runtime、50 Hz inference/execution。([Hugging Face][7])

### 5. D-Robotics/openpi_runtime：S600 机械臂端到端部署

这个项目和你的问题最接近：它是 S600 机械臂的 OpenPI runtime，包含 ROS2 摄像头同步、状态采集、Pi0 server 推理、动作后处理、动作插值和机械臂控制。README 明确写了输出 action 格式是 `[50, 14]`，也就是 50 个 timestep，每步包含双臂关节和夹爪；并且它做了 action smoothing：第一个动作从当前状态插值过去，中间动作低通滤波，最后动作再插值收敛。([GitHub][8])

它的动作执行算法写得很直接：当前状态到 `action[0]` 做 10 步线性插值，中间 `action[1]` 到 `action[48]` 用一阶低通滤波，最后 `action[48]` 到 `action[49]` 再插值，20 ms 一步，总计约 1.36 秒。这个项目可以作为你“伺服模式下怎么让 action chunk 顺滑”的直接参考。([GitHub][8])

---

## 你的 30 个 action 应该怎么用

假设你的模型输出：

```python
action_chunk.shape == (30, action_dim)
```

推荐你这样理解：

```text
action_chunk[0]  = 下一控制周期的目标
action_chunk[1]  = 再下一个控制周期的目标
...
action_chunk[29] = 未来第 30 个控制周期的目标
```

如果你的训练数据是 30 Hz，那么 30 个 action 大约覆盖 1 秒；如果训练数据是 50 Hz，那么 30 个 action 大约覆盖 0.6 秒。**执行频率必须尽量匹配训练数据频率**。OpenPI 官方 action space 文档里也强调不同机器人控制频率不同，例如 UR5e/Franka 是 20 Hz，ARX/Trossen ALOHA 是 50 Hz，DROID 是 15 Hz。([GitHub][9])

---

## 伺服模式下推荐的执行结构

你应该有两个频率：

```text
policy_hz:  模型动作频率，例如 20 / 30 / 50 Hz
servo_hz:   机械臂伺服下发频率，例如 100 / 250 / 500 Hz
```

如果 `servo_hz > policy_hz`，不要直接每隔 `1/policy_hz` 秒丢一个目标给机械臂然后等它到达；应该在两个 action setpoint 之间做插值，伺服循环连续下发。

伪代码：

```python
exec_horizon = 10        # 先不要一次执行满 30，建议从 10~15 试
policy_hz = 50           # 必须按你的训练数据频率改
servo_hz = 250           # 按你的机械臂伺服接口改
substeps = servo_hz // policy_hz

last_cmd = get_current_joint_position()

while True:
    obs = get_openpi_observation()
    chunk = policy.infer(obs)["actions"]      # shape: (30, action_dim)

    # 只执行 chunk 前 exec_horizon 步，然后重新观测、重新推理
    for i in range(exec_horizon):
        action = chunk[i]

        # 例：如果你的 action 是 absolute joint position
        q_target = action[:num_joints]

        # 安全限幅：非常重要
        q_target = limit_joint_position(q_target)
        q_target = limit_delta(last_cmd, q_target, max_delta_per_policy_step)

        # 如果伺服频率高于 policy 频率，在 last_cmd -> q_target 之间插值
        for k in range(substeps):
            ratio = (k + 1) / substeps
            q_cmd = (1 - ratio) * last_cmd + ratio * q_target

            # 非阻塞伺服下发：不要 wait 到达
            robot.servo_joint(q_cmd, dt=1.0 / servo_hz)

        last_cmd = q_target
```

关键点是：`robot.servo_joint()` 应该是**非阻塞、周期性更新目标**。如果你调用的是“到这个点并停止”的接口，动作一定会一段一段。

---

## `exec_horizon` 不一定等于 30

你现在纠结“每次预测 30 个动作，我到底取几个”。推荐这样调：

```text
保守起步：exec_horizon = 10
如果推理慢：exec_horizon = 15~30
如果需要更强闭环响应：exec_horizon = 5~10
如果动作边界抖动明显：增大 exec_horizon 或做 chunk 交界连续性处理
```

OpenPI 官方 ALOHA real robot 示例里，模型 chunk 不是每次全部强制执行完，而是用 `ActionChunkBroker` 和 `action_horizon` 控制实际消费步数；其默认参数是 25，并在 50 Hz runtime 下逐步执行。([GitHub][2])

---

## 你“不顺滑”的几个高概率原因

### 原因 1：把 action 当轨迹点阻塞执行

错误方式：

```python
for action in chunk:
    robot.movej(action)      # 等机器人到达
```

正确方式：

```python
for action in chunk:
    robot.servo(action)      # 固定周期下发，不等待到达
    sleep(dt)
```

### 原因 2：控制频率和训练频率不一致

如果训练数据是 50 Hz，但你 10 Hz 执行，动作会变慢、分段、甚至策略失效。反过来，如果训练是 20 Hz，你 100 Hz 逐行吃 action，会把 1 秒动作压缩成 0.2 秒，机械臂就会“很急”“很冲”。OpenPI 的文档里不同平台的控制频率差异很大，所以这个必须核对。([GitHub][9])

### 原因 3：absolute / delta 搞反

如果训练时 action 是 delta joint / delta EEF，但部署时你把它当 absolute target，机械臂会乱跳。反过来，如果训练是 absolute target，但部署时你每步累加，也会漂。UR5 示例里专门用了 `DeltaActions` 和 `AbsoluteActions` 来处理这个转换，说明这个问题在 OpenPI 适配新机械臂时非常核心。([GitHub][5])

### 原因 4：直接切换新 chunk，导致 chunk boundary discontinuity

Physical Intelligence 的 RTC 文章明确说，action chunking 本身不够；如果在运动中直接切换到新 chunk，新旧 chunk 可能“不一致”，导致 discontinuity 和 unsafe acceleration。他们还指出，简单 temporal ensembling / 平均多个 chunk 并不一定安全，因为平均两个有效动作可能得到无效动作。([物理智能][10])

所以初版部署建议先做**同步/半同步**：

```text
推理 chunk -> 执行前 K 步 -> 再观测 -> 再推理
```

等稳定后，再考虑异步推理和 RTC 类方法。

---

## 对你当前系统的具体建议

你现在是伺服模式，我建议先按下面参数跑一版：

```text
chunk_size = 30
exec_horizon = 10 或 15
policy_hz = 你的训练数据 fps / 控制频率
servo_hz = 你的机械臂伺服频率
substeps = servo_hz / policy_hz
```

动作处理顺序：

```text
OpenPI output action chunk
→ 检查是否已反归一化 / 是否已 delta restore
→ 取前 exec_horizon 个 action
→ 每个 action 做关节限幅、速度限幅、加速度限幅
→ policy step 之间按 servo_hz 插值
→ 非阻塞连续 servo 下发
→ 执行 K 步后重新取图像和 state，再推理
```

如果你的 action 是关节位置：

```text
action[i][:6 or :7] = q_target
```

就走 joint servo。

如果你的 action 是末端位姿 delta：

```text
action[i] = Δx, Δy, Δz, Δrx, Δry, Δrz, gripper
```

就要先从当前 TCP pose 积分成目标 pose，再用 cartesian servo 或 IK 转 joint target。不要把 EEF delta 直接当 joint target。

---

## 一个更贴近 OpenPI 的 action broker 写法

你可以自己实现一个简化版：

```python
class ChunkExecutor:
    def __init__(self, policy, exec_horizon, policy_hz, servo_hz):
        self.policy = policy
        self.exec_horizon = exec_horizon
        self.policy_hz = policy_hz
        self.servo_hz = servo_hz
        self.substeps = max(1, int(round(servo_hz / policy_hz)))
        self.last_cmd = None

    def rollout_once(self, obs, robot):
        chunk = self.policy.infer(obs)["actions"]  # (30, action_dim)

        if self.last_cmd is None:
            self.last_cmd = robot.get_joint_position()

        for i in range(self.exec_horizon):
            action = chunk[i]

            q_target = action[:robot.num_joints]
            q_target = self.safety_filter(q_target, self.last_cmd)

            for k in range(self.substeps):
                ratio = (k + 1) / self.substeps
                q_cmd = (1.0 - ratio) * self.last_cmd + ratio * q_target
                robot.servo_joint(q_cmd, dt=1.0 / self.servo_hz)

            self.last_cmd = q_target

    def safety_filter(self, q_target, q_prev):
        q_target = clip_to_joint_limits(q_target)
        q_target = clip_delta(q_prev, q_target, max_step=0.03)  # 示例：每 policy step 最大 0.03 rad
        return q_target
```

这里 `max_step=0.03 rad` 只是示例，真实值要按你的机械臂速度、减速比、payload、控制周期调。

---

## 参考项目优先级

你可以按这个顺序看：

1. **OpenPI `docs/remote_inference.md`**：理解 policy server 返回 action chunk，以及“每 N 步查询一次，剩余步骤 open-loop 执行”的官方方式。([GitHub][1])
2. **OpenPI `examples/aloha_real/main.py` + `ActionChunkBroker`**：理解官方如何把 chunk 拆成单步 action。([GitHub][2])
3. **D-Robotics/openpi_runtime**：看 S600 怎么做 ROS2、postprocess、插值、低通滤波、伺服执行，和你的问题最贴近。([GitHub][8])
4. **OpenPI UR5 example**：确认 action_dim、delta/absolute、camera/state/action mapping。([GitHub][5])
5. **Physical Intelligence RTC 文章/论文**：当你要做异步推理、边执行边生成下一个 chunk 时，再看 RTC，避免 chunk 交界处抖动。([物理智能][10])

我的判断是：你现在最该先修的是**执行器侧 action chunk 消费逻辑**，不是模型本身。先做到“每行 action 按训练频率非阻塞连续 servo 下发”，再去调 `exec_horizon`、插值、低通和 RTC。

[1]: https://github.com/Physical-Intelligence/openpi/blob/main/docs/remote_inference.md "openpi/docs/remote_inference.md at main · Physical-Intelligence/openpi · GitHub"
[2]: https://github.com/Physical-Intelligence/openpi/blob/main/examples/aloha_real/main.py "openpi/examples/aloha_real/main.py at main · Physical-Intelligence/openpi · GitHub"
[3]: https://github.com/Physical-Intelligence/openpi/blob/main/examples/aloha_real/env.py "openpi/examples/aloha_real/env.py at main · Physical-Intelligence/openpi · GitHub"
[4]: https://github.com/Physical-Intelligence/openpi/blob/main/examples/droid/README.md "openpi/examples/droid/README.md at main · Physical-Intelligence/openpi · GitHub"
[5]: https://github.com/Physical-Intelligence/openpi/blob/main/examples/ur5 "openpi/examples/ur5 at main · Physical-Intelligence/openpi · GitHub"
[6]: https://docs.trossenrobotics.com/trossen_arm/v1.9/tutorials/openpi.html "openpi — Trossen Robotics Trossen Arm Documentation"
[7]: https://huggingface.co/TrossenRoboticsCommunity/pi05-block-transfer-trossen-ai-openpi "TrossenRoboticsCommunity/pi05-block-transfer-trossen-ai-openpi · Hugging Face"
[8]: https://github.com/D-Robotics/openpi_runtime "GitHub - D-Robotics/openpi_runtime · GitHub"
[9]: https://github.com/Physical-Intelligence/openpi/blob/main/docs/norm_stats.md "openpi/docs/norm_stats.md at main · Physical-Intelligence/openpi · GitHub"
[10]: https://www.pi.website/research/real_time_chunking "Real-Time Action Chunking with Large Models"

