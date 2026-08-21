# Task Ledger: Franka HIL-SERL Walkthrough

## 0. Current Objective
按照上游 `docs/franka_walkthrough.md` 的顺序，解释本地 `src/reinforcement_learning/hil-serl` 如何驱动 Franka 完成强化学习训练与抓取。

## 1. Success Criteria
- [ ] User-visible behavior: 给出从硬件准备、示教/奖励数据、训练启动到抓取执行的逐步命令和调用链。
- [ ] Tests: 只做静态检查和安全的 `--help`/导入级验证；不连接或运动真实机器人。
- [ ] Typecheck / lint: 不修改训练代码，无需全量检查。
- [ ] Build: 不修改原生控制器，无需构建。
- [ ] Must not change: 不改变硬件限制、安全行为、控制器、共享内存、消息契约或 RL 动作/奖励语义。

## 2. Scope
### In scope
- 上游 walkthrough 与本地版本的差异。
- Franka 环境、HTTP 控制接口、actor/learner、replay buffer、人工干预、奖励分类器与抓取复位流程。
- 标注关键文件、参数、端口、进程和数据流。

### Out of scope
- 启动或运动真实 Franka。
- 修改代码、标定、网络/安全参数或训练超参数。
- 将流程迁移到 ROKAE（除非用户后续明确要求）。

## 3. Plan
### Phase 1: Discovery
- [x] 读取本地 walkthrough、README、环境配置与仓库版本信息。
- [x] 识别 walkthrough 中每条命令对应的入口和配置。

### Phase 2: Call-chain analysis
- [x] 追踪启动脚本到 Franka 环境、控制服务与设备接口。
- [x] 追踪 demo/奖励数据、actor/learner、抓取奖励与复位状态机。

### Phase 3: Verification
- [x] 对照上游当前文档并检查本地改动。
- [x] 执行安全的静态/帮助信息验证（若依赖允许）。

### Phase 4: Cleanup / Handoff
- [x] 给出分阶段中文导读、关键风险与建议阅读顺序。

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-19 | 只进行只读分析和非硬件验证 | 机器人控制路径安全敏感，用户当前要求是“看如何运行” | 实机启动与试运行 |
| 2026-07-19 | 分开讲 RAM 的预抓取插入与 USB 的学习式抓取 | RAM 为 `single-arm-fixed-gripper`，USB 为 `single-arm-learned-gripper`，二者动作/agent 不同 | 将 walkthrough 中所有任务笼统称为“抓取” |
| 2026-07-19 | 同时记录上游预期和本地 dirty tree 行为 | 本地 `record_success_fail.py` 已改为 ROKAE 采集接口，不能原样运行 Franka 第 6 步 | 只复述上游文档而忽略本地代码 |
| 2026-07-19 | 不执行任何 `env.reset()`、HTTP POST 或 server launch | 这些操作会改变机械臂/夹爪状态；静态检查足以完成代码导读 | 以实机 smoke test 验证 |

## 5. Important Context
- Relevant files: `src/reinforcement_learning/hil-serl/docs/franka_walkthrough.md`, `examples/`, `serl_robot_infra/`, `serl_launcher/`。
- Related docs: https://github.com/rail-berkeley/hil-serl/blob/main/docs/franka_walkthrough.md
- Known risks: 本地目录是嵌套 Git 仓库且已有改动；不得覆盖。walkthrough 命令会连接真实 Franka，不能在分析阶段执行。
- Upstream parity: 2026-07-19 通过 GitHub raw SHA-256 与 `git ls-remote` 确认本地 walkthrough 和上游 `main@c32939b` 完全一致。
- Local divergence: `examples/record_success_fail.py` 当前给 `get_environment()` 传入 `intervention_source`；所有 Franka config 均不接收该参数，故 walkthrough 第 6 步在本地 dirty tree 会在创建环境前报 `TypeError`。
- Local runtime: `source env_hilserl.sh` 后，`franka_env` 和 `rospy` 仍缺失；Franka config 被 mapping guard 跳过，实测 `CONFIG_MAPPING keys: ['rokae_grasp']`。该脚本是 ROKAE/ROS2 环境，不是 Franka/ROS1 server 环境。
- Data-path divergence: 修改后的 classifier recorder 默认写 `hil-serl/data/reward/MM_DD/HH_MM/{success,failure}`，而 trainer 默认读当前目录的 `classifier_data`；若以后兼容 Franka，需要显式对齐 `--output_dir`/`--data_dir`。
- Franka control chain: `FrankaEnv.step` → HTTP `/pose`, `/getstate`, gripper routes → `franka_server.py` → ROS1 `serl_franka_controllers` 的平衡位姿 topic/Franka state topic。
- Action representation: policy 输出归一化 Cartesian delta；`RelativeFrame` 先将其从末端/body frame 转到 base/spatial frame，`FrankaEnv.step` 再用当前实测位姿积分成绝对 `[xyz, quaternion]`，最终 `/pose` 与阻抗控制器只接收绝对平衡位姿。
- Task distinction: RAM 通过 `GripperCloseEnv` 将策略限制为 6D，F1 触发脚本 `RAMEnv.regrasp()`；USB 使用 7D 动作和 `SACAgentHybridSingleArm`，末维 {-1,0,1} 由 DQN grasp critic 学习。
- Training flow: actor 将所有 transition 放入 online queue，将 SpaceMouse 覆盖的 transition 额外放入 intervention/demo queue；learner 以 50/50 online/demo 组成 batch，经 Agentlace 5588/5589 同步数据和参数。
- Less-obvious behavior: `fake_env=True` 的 learner 仍在 `FrankaEnv.__init__` 提前调用 `/getstate`；评估路径明确使用 `argmax=False`，因此当前评估动作仍为随机采样。

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | 建立分析台账；确认根仓库 dirty tree 和安全约束 | `docs/agent-plans/franka-hil-serl-walkthrough.md` | `git status --short`; `rg --files -g AGENTS.md` |
| 2 | 对照上游文档、版本和本地 diff；索引 server/config/env/wrapper | 台账（未改训练代码） | SHA-256 相同；远端 `main` 与本地 HEAD 均为 `c32939b` |
| 3 | 追踪 Franka 动作、观测、夹爪和 reset；区分 RAM 与 USB | 台账（未改训练代码） | 逐行静态检查 `franka_env.py`, `franka_server.py`, RAM/USB config/wrapper |
| 4 | 追踪 classifier/demo/RLPD/Agentlace/hybrid grasp critic | 台账（未改训练代码） | 逐行静态检查采集脚本、buffer、SAC agent 与端口配置 |
| 5 | 完成无硬件验证和本地运行就绪度检查 | 台账（未改训练代码） | 10 个 Python 文件 compile-ok；5 个 shell 脚本 `bash -n` 通过；CLI help 可加载但只注册 ROKAE config |
| 6 | 恢复任务并向用户逐层讲解 Franka server 与单步动作调用链 | 台账（未改训练代码） | 复读 `AGENTS.md`、台账、根仓库 status 和嵌套仓库 diff stat |
| 7 | 澄清 policy delta 与 controller absolute equilibrium pose，并讲解 RAM wrapper 动作/观测双向调用顺序 | 台账（未改训练代码） | 对照 `FrankaEnv.step`, `RelativeFrame`, RAM `get_environment` 的静态调用关系 |

## 7. Validation Commands
```bash
git -C src/reinforcement_learning/hil-serl status --short
git -C src/reinforcement_learning/hil-serl diff --stat
rg -n "Franka|actor|learner|reward|gripper|reset|HTTP|http" src/reinforcement_learning/hil-serl
curl -fsSL https://raw.githubusercontent.com/rail-berkeley/hil-serl/main/docs/franka_walkthrough.md | sha256sum
sha256sum src/reinforcement_learning/hil-serl/docs/franka_walkthrough.md
PYTHONDONTWRITEBYTECODE=1 python -c 'compile(open("examples/train_rlpd.py").read(), "examples/train_rlpd.py", "exec")'
bash -n examples/experiments/ram_insertion/run_actor.sh examples/experiments/ram_insertion/run_learner.sh
```

## 8. Open Questions / Blockers
- [x] 本地 fork 相对上游 walkthrough 是否有 ROKAE/自定义 Franka 改动：walkthrough/Franka task 文件保持上游版本，但共享采集入口和 mapping 已为 ROKAE 修改。
- [x] 当前环境是否安装了足够依赖以安全运行 CLI `--help`：source ROKAE 环境后 help 可显示，但 Franka package/ROS1 依赖未安装，当前不能运行 Franka config。

## 9. Next Step
Codex next does exactly one thing: 继续讲奖励分类器数据采集、训练和运行时如何把图像分类结果变成 reward/done。
