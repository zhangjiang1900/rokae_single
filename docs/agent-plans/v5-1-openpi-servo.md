# Task Ledger: v5-1-openpi-servo

## 0. Current Objective
Implement a V5.1 execution path where OpenPI action chunks are consumed sequentially at policy cadence while the AR5 VLA ServoJ path tracks the latest target at the existing 8 ms RT cadence.

## 1. Success Criteria
- [ ] User-visible behavior: V5.1 consumes OpenPI chunk actions sequentially without truncating the default 30-step chunk, while the VLA driver path uses 8 ms ServoJ target tracking instead of 30 Hz direct setpoint stepping.
- [ ] Tests: Focused Python unit tests for V5/V5.1 chunk behavior pass.
- [ ] Typecheck / lint: Python touched files compile cleanly.
- [ ] Build: Focused `rokae_arm` build completes or any blocker is recorded.
- [ ] Must not change: Shared-memory layouts, action semantics (`7 joint + gripper` absolute targets), unrelated VR/RL servo behavior, or safety limits beyond reusing existing tracking/filter patterns.

## 2. Scope
### In scope
- `src/vla/openpi-client/execute_openpi_rokae_v5.py`
- `src/arm/src/rokae_ar5_07.cpp`
- `src/arm/src/rokae_ar5_07.h`
- Focused tests or small support updates directly tied to V5.1 behavior

### Out of scope
- Switching the VLA path to Cartesian actions / ServoL
- Changing OpenPI model I/O contracts
- Broad refactors of the current AR5 RT control rework already present in the dirty tree

## 3. Plan
### Phase 1: Discovery
- [x] Read `AGENTS.md`, `VLA_execute.md`, current V5 Python executor, and current AR5 VLA ServoJ implementation.
- [x] Inspect current dirty diff for touched files and preserve unrelated local changes.

### Phase 2: Implementation
- [x] Adjust V5 defaults/logic to behave like the intended broker-style 30-step chunk consumption path.
- [x] Update AR5 VLA ServoJ RT loop to use 8 ms target tracking against the latest VLA joint target, without altering action semantics.

### Phase 3: Verification
- [x] Run focused V5 Python tests.
- [x] Run Python compile checks for touched Python files.
- [x] Run a focused `rokae_arm` build or record the precise blocker.

### Phase 4: Cleanup / Handoff
- [x] Summarize behavior changes, risks, and any remaining hardware validation needed.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-09 | Keep V5.1 action semantics as absolute `7 joint + gripper` targets and improve only chunk consumption plus RT tracking cadence. | User requested V5.1 execution improvements, not an action-space change. This avoids changing training/runtime contracts. | Switching V5.1 to Cartesian ServoL or changing to delta actions. |
| 2026-07-09 | Create `execute_openpi_rokae_v51.py` as a new variant instead of overwriting the current `v5` script. | The repo already keeps multiple versioned executors side-by-side; a new file makes the V5.1 behavior explicit and avoids silently changing an existing user workflow. | In-place rewrite of `execute_openpi_rokae_v5.py`. |
| 2026-07-09 | Keep the C++ VLA RT loop as “repeat latest shared-memory target every 8 ms” rather than introducing a new driver-local action-space transform. | The user explicitly wanted VLA ServoJ cadence to match the existing VR servo cadence. This is the smallest safe driver-side change on top of the current dirty AR5 RT refactor. | Switching VLA execution to Cartesian ServoL; adding a new driver-side action-space conversion. |
| 2026-07-09 | Make `execute_openpi_rokae_v51.py` lazily load ROS/V4 dependencies so unit tests can import chunk-plan utilities without a fully provisioned ROS runtime. | Focused Python tests should validate chunk-playback logic without depending on `rclpy`, `arm_common`, or a built workspace. | Keeping top-level ROS imports and leaving unit tests blocked on local ROS package availability. |

## 5. Important Context
- Relevant files: `src/vla/openpi-client/VLA_execute.md`, `src/vla/openpi-client/execute_openpi_rokae_v5.py`, `src/vla/openpi-client/test_execute_openpi_rokae_v5.py`, `src/arm/src/rokae_ar5_07.cpp`, `src/arm/src/rokae_ar5_07.h`, `src/system/src/motion/arm_vel_planner.hpp`
- Relevant files: `src/vla/openpi-client/VLA_execute.md`, `src/vla/openpi-client/execute_openpi_rokae_v51.py`, `src/vla/openpi-client/test_execute_openpi_rokae_v51.py`, `src/arm/src/rokae_ar5_07.cpp`, `src/arm/src/rokae_ar5_07.h`
- Related issue / PR: none
- Related docs: `src/vla/openpi-client/VLA_execute.md`
- Known risks:
  - `src/arm/src/rokae_ar5_07.*` is already dirty with substantial local modifications; only minimal incremental edits are safe.
  - Robot-motion behavior cannot be fully validated without live hardware.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Discovery: read AGENTS, VLA execution notes, V5 executor, runtime broker semantics, and current AR5 VLA servo loop. Identified current mismatch as 30 Hz direct setpoint stepping instead of 30 Hz action consumption plus 8 ms RT tracking. | `AGENTS.md`, `src/vla/openpi-client/VLA_execute.md`, `src/vla/openpi-client/execute_openpi_rokae_v5.py`, `src/vla/openpi-client/runtime/runtime.py`, `src/vla/openpi-client/action_chunk_broker.py`, `src/arm/src/rokae_ar5_07.cpp`, `src/arm/src/rokae_ar5_07.h` | File inspection only |
| 2 | Added `execute_openpi_rokae_v51.py` as a new V5.1 executor. It defaults to full 30-step chunk playback, removes the pre-inference `hold_current_in_shm()` freeze, logs the 30 Hz action cadence vs 8 ms driver servo cadence, and lazily loads ROS/V4 dependencies for testability. | `src/vla/openpi-client/execute_openpi_rokae_v51.py`, `src/vla/openpi-client/test_execute_openpi_rokae_v51.py` | `python3 -m unittest src/vla/openpi-client/test_execute_openpi_rokae_v51.py`; `python3 -m py_compile src/vla/openpi-client/execute_openpi_rokae_v51.py src/vla/openpi-client/test_execute_openpi_rokae_v51.py` |
| 3 | Updated the shared AR5 VLA ServoJ configuration/comments so `/arm/switch_servo_vla` runs at 8 ms RT cadence while still following lower-rate Python/OpenPI targets from shared memory. | `src/arm/src/rokae_ar5_07.h`, `src/arm/src/rokae_ar5_07.cpp`, `src/arm/src/rokae_arm_driver_node_ar5.cpp` | `source /opt/ros/humble/setup.bash && colcon build --packages-select rokae_arm --allow-overriding arm_common bridge_common camera_common chassis_common gripper_common io_common remote_common system_common task_common vision_common wheel_utils`; `git diff --check -- docs/agent-plans/v5-1-openpi-servo.md src/vla/openpi-client/execute_openpi_rokae_v51.py src/vla/openpi-client/test_execute_openpi_rokae_v51.py src/arm/src/rokae_ar5_07.h src/arm/src/rokae_ar5_07.cpp src/arm/src/rokae_arm_driver_node_ar5.cpp` |

## 7. Validation Commands
```bash
python3 -m unittest src/vla/openpi-client/test_execute_openpi_rokae_v51.py
python3 -m py_compile src/vla/openpi-client/execute_openpi_rokae_v51.py src/vla/openpi-client/test_execute_openpi_rokae_v51.py
source /opt/ros/humble/setup.bash && colcon build --packages-select rokae_arm --allow-overriding arm_common bridge_common camera_common chassis_common gripper_common io_common remote_common system_common task_common vision_common wheel_utils
git diff --check -- docs/agent-plans/v5-1-openpi-servo.md src/vla/openpi-client/execute_openpi_rokae_v51.py src/vla/openpi-client/test_execute_openpi_rokae_v51.py src/arm/src/rokae_ar5_07.h src/arm/src/rokae_ar5_07.cpp src/arm/src/rokae_arm_driver_node_ar5.cpp
```

## 8. Open Questions / Blockers
- [x] The current local `rokae_ar5_07.*` dirty changes already contain the shared VLA ServoJ path; this task only adjusted its RT cadence/comment semantics and did not add a competing VLA loop.
- [ ] Live hardware still needs validation for chunk-boundary smoothness and whether the 8 ms repeated-target ServoJ path is sufficient without additional interpolation/filtering.

## 9. Next Step
Codex next does exactly one thing: hand off the implemented V5.1 script/driver changes and call out the remaining live-robot checks.
