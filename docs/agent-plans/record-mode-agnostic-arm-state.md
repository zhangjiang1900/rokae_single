# Task Ledger: record-mode-agnostic-arm-state

## 0. Current Objective
梳理并最小化修改 ROKAE 录制数据链路，使 joint 与 Cartesian 实测状态的录制不依赖当前启用的是关节伺服还是笛卡尔伺服。

## 1. Success Criteria
- [x] User-visible behavior: `record.py` 启动的录制链路在 joint ServoJ 与 Cartesian ServoL 下都记录共享内存中的真实 joint 和 Cartesian 状态。
- [x] Tests: 为实测 end pose 优先与 FK 回退补充聚焦测试。
- [x] Typecheck / lint: 修改过的 Python 文件通过 `py_compile`，修改文件通过 `git diff --check`。
- [x] Build: `rokae_arm` 完成聚焦构建和 `colcon test`。
- [x] Must not change: 未改变伺服控制、硬件限位、共享内存布局、ROS 消息契约和 VLA action 语义；保留现有未提交改动。

## 2. Scope
### In scope
- `record.py`、`src/sampler_py`、`src/sampler_bag_server` 的录制链路。
- AR5 驱动与 `dc.armOut` 相关的只读数据流分析。
- 为模式无关的 joint/Cartesian 状态录制所需的最小代码改动与验证。

### Out of scope
- 修改 ServoJ/ServoL 控制算法、频率、安全阈值或模式切换策略。
- 修改共享内存结构、ROS 消息字段或历史数据格式，除非用户进一步明确确认。
- 清理工作区中与本任务无关的现有改动。

## 3. Plan
### Phase 1: Discovery
- [x] 确认 `record.py` 实际只负责控制/预览还是直接生成 joint/Cartesian 数据。
- [x] 追踪 sampler topic 到 `dc.armOut` 的字段映射。
- [x] 比较 `_controlThreadFunc_joint()`、`_controlThreadFunc_Cas()` 与 `switchServoMode_vr()` 的反馈写入语义。

### Phase 2: Implementation
- [x] 根据已确认语义设计最小的模式无关读取方案。
- [x] 实施局部改动并保留现有用户修改。

### Phase 3: Verification
- [x] 运行 Python 语法/聚焦测试。
- [x] 若涉及 C++，运行对应 ROS 包聚焦构建或至少编译相关测试目标。
- [x] 审查 diff，确认无控制/布局/消息契约变化。

### Phase 4: Cleanup / Handoff
- [x] 更新结论、改动文件和验证结果。
- [x] 向用户解释当前数据来源、原判断中正确/不正确的部分及最终行为。

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-19 | 先证明数据来源，再决定修改点 | joint/Cartesian 可能分别是反馈、命令或 FK/IK 产物，安全语义不能靠命名推断 | 直接在 `record.py` 添加模式分支 |
| 2026-07-19 | 不改共享内存布局和消息契约 | 用户要的是读取泛化，现有仓库规则要求显式确认后才能改变这些契约 | 新增共享内存字段或 ROS 消息字段 |
| 2026-07-19 | 伺服运行时 `getMotorActual()` 优先读取 `dc.armOut`，数据无效或非伺服时保留 SDK 回退 | 两条 RT 线程已同时写入实测 joint 与 TCP；这样 sampler 遥测与控制回读一致，同时不破坏非伺服状态查询 | 永久只读共享内存；继续在 publisher 中同步查询 SDK |
| 2026-07-19 | HDF5 `state/end` 优先采用 `/sampler/end_pos` 实测值，缺失时才由 joint FK 回退 | 满足模式无关地同时保留真实 joint/TCP，并兼容旧 bag/缺 topic 的录制 | 始终 FK；完全取消 FK 回退 |
| 2026-07-19 | 暂不把 `/sampler/end_pos` 的 expected 字段作为 `action/end` | 当前 `arm_pose_quat_left_exp` 未由两种 plan 一致填充，直接采用会在 joint/Cas 之间改变 action 语义 | 直接用 expected Cartesian；修改消息契约增加模式字段 |

## 5. Important Context
- Relevant files: `record.py`, `src/sampler_py/app/core/sampler_driver_state.py`, `src/sampler_py/app/core/sampler_bag_node.py`, `src/arm/src/rokae_ar5_07.cpp`, `src/arm/src/rokae_arm_driver_node_ar5.cpp`, `src/system/include/system/qwheel_data.h`。
- Related issue / PR: 无。
- Related docs: 根目录 `AGENTS.md`。
- Known risks: 相关文件已有未提交改动；`dc.armOut` 与 ServoJ/ServoL 属于安全敏感链路；录包字段可能由后处理阶段派生而非 `record.py` 直接产生。
- Confirmed data flow: `record.py` 只发录制命令；`sampler_driver_state` 将 `/system_vr/get_info` 转成 `/sampler/driver_pvt` 与 `/sampler/end_pos`；bag server 录这两个 topic；`record.py` 停止后调用 `bag_to_h5.convert_both()`。
- Confirmed feedback semantics: `_controlThreadFunc_joint()` 与 `_controlThreadFunc_Cas()` 均从 RT `jointPos_m`/`tcpPose_m` 写 `dc.armOut`；joint 单位 rad，Cartesian 单位 mm + deg RPY。
- Current mismatch: `publish_arm_info_callback()` 的 `getMotorActual()` 仍同步查询 SDK（joint + `flangeInBase`），且 `bag_to_h5.py` 把真实 end topic 降级为 backup，主 end pose 始终由 joint FK 生成。

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | 建立任务账本，记录边界、计划与初始风险 | `docs/agent-plans/record-mode-agnostic-arm-state.md` | 已读取根目录 `AGENTS.md` 与当前 `git status` |
| 2 | 完成 record/sampler/system/AR5/HDF5 数据链路审计并确定最小闭环方案 | 仅账本 | 已逐段核对赋值点、topic 映射和当前 diff |
| 3 | 伺服态 `getMotorActual()` 优先读取 `dc.armOut` joint+TCP，并保留无效/非伺服 SDK 回退 | `src/arm/src/rokae_ar5_07.cpp` | `colcon build --packages-select rokae_arm ...` 成功 |
| 4 | HDF5 state/end 优先使用实测 end topic、按目标时间轴最近邻对齐，缺失时 joint FK 回退；action/end 保持 action joint FK | `bag_to_h5.py`, `tests/test_bag_to_h5_fk.py` | 聚焦 Python 测试通过（与 replay 测试合计 6 passed） |
| 5 | 录制 GUI 增加 `/sampler/end_pos` 在线状态和 TCP xyz 实时预览 | `record.py` | `python -m py_compile` 成功 |
| 6 | 完成最终差异与包测试审查 | 本账本 | `git diff --check` 成功；`colcon test --packages-select rokae_arm` 成功 |

## 7. Validation Commands
```bash
python -m py_compile record.py bag_to_h5.py tests/test_bag_to_h5_fk.py
python -m pytest -q tests/test_bag_to_h5_fk.py tests/test_replay_h5_rokae_modes.py
source /opt/ros/humble/setup.bash
colcon build --packages-select rokae_arm --allow-overriding arm_common bridge_common camera_common chassis_common gripper_common io_common remote_common system_common task_common vision_common wheel_utils
colcon test --packages-select rokae_arm --event-handlers console_direct+
git diff --check -- record.py bag_to_h5.py tests/test_bag_to_h5_fk.py src/arm/src/rokae_ar5_07.cpp docs/agent-plans/record-mode-agnostic-arm-state.md
```

Results:
- Python compile: passed.
- Python tests: 6 passed.
- `rokae_arm` build: passed; only 3 pre-existing unused parameter/variable warnings.
- `rokae_arm` tests: passed.
- Diff whitespace/error check: passed.

## 8. Open Questions / Blockers
- [x] `dc.armOut` 中 Cartesian 由 SDK RT `tcpPose_m` 实测反馈直接写入，不是 joint FK；xyz=mm、RPY=deg。
- [x] bag joint 来自 `/sampler/driver_pvt`，Cartesian 来自 `/sampler/end_pos`；当前 HDF5 主 Cartesian 被后处理替换为 joint FK。
- [ ] 无硬件在线环境，joint ServoJ 与 Cartesian ServoL 各录一条短 bag 的端到端数值烟测需由现场运行确认；代码、单测和构建均已通过。

## 9. Next Step
Codex next does exactly one thing: 交付结论，并提供现场分别运行 ServoJ/ServoL 后核对 HDF5 数据源的命令。
