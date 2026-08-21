# Task Ledger: Cartesian Home Retarget

## 0. Current Objective
Replace only Cartesian X-Home with an isolated service coordinator that stops RL ServoL, executes the exact seven-joint Home through `/arm/set_joint`, restarts RL ServoL, and holds the Cas plan offline until actual feedback is re-anchored and X/LB are released. Preserve ordinary Cartesian teleoperation and every non-Cartesian path.

## 1. Success Criteria
- [x] User-visible behavior: current equal reference/active joint homes produce an identity retarget and preserve the existing Cartesian VR target.
- [x] User-visible behavior: a future active home requires editing only seven joint angles; FK provides XYZ and orientation.
- [x] Tests: identity and non-identity SE(3) retarget semantics are covered by a focused offline test.
- [x] Typecheck / lint: changed files pass whitespace checks, focused compilation, and UBSan.
- [x] Build: the `system` package builds successfully; only unrelated existing warnings remain.
- [x] Build follow-up: the complete user-requested `--packages-up-to rokae_arm bridge system driver` command succeeds with a compatible Python build environment.
- [x] Home behavior: X-Home starts the elbow reference from measured J3 and changes it continuously toward the configured Home J3.
- [x] Isolation: non-Home Cartesian commands keep using the arm-side measured `q_now[2]`; VR mapping, SE3 filtering, Jacobian guard, JSON tuning, joint mode, and VLA behavior are unchanged.
- [x] Shared-memory ABI: both copies of `armStruct` and all direct Python consumers have identical explicit left/right elbow values and enable flags.
- [x] Validation: focused compilation and the complete requested package graph pass with `PYTHONNOUSERSITE=1`.
- [x] Exact Cartesian reset: one X rising edge in `remote_plan_type:=cartesian` performs `ServoL off -> blocking MoveAbsJ Home -> ServoL on` in that order.
- [x] Isolation: joint remote mode, VLA, replay, gripper, recording schemas, SE3/guard JSON, and normal Cartesian LB motion are unchanged.
- [x] Safe handoff: while Home runs, the Cas plan does not step; after ServoL restarts it receives an offline cycle and remains gated until X and LB are released, so filters and anchors reset from live feedback.
- [x] Failure behavior: a failed stop never starts Home; a returned Home failure attempts a controlled ServoL restore; an unknown/timed-out Home never restarts ServoL and holds the planner faulted.

## 2. Scope
### In scope
- `src/system/src/motion/home_retarget.hpp`
- `src/system/src/plan/remote_plan_rokae_cas_test.cpp`
- `src/system/src/plan/remote_plan_rokae_cas_test.h`
- `tests/home_retarget_transform_test.cpp`
- This ledger.
- `src/arm/include/share_memory/data_center.h`
- `src/wheel_utils/include/share_memory/data_center.h`
- `src/arm/src/rokae_ar5_07.cpp`
- Direct Python `ArmStruct` declarations and the two wheel-utils visualizers, ABI declarations only.
- `src/system/src/plan/cartesian_home_definition.hpp`
- `src/system/src/plan/cartesian_servo_home_coordinator.hpp/.cpp`
- `src/system/src/system_node_vr.h/.cpp`

### Out of scope
- `QWheelMotion::getDeltaVR()` calibration behavior.
- Any arm driver behavior outside the Home-only elbow selection in the RL Cartesian ServoL thread.
- Any robot hardware run.
- Unrelated dirty-worktree changes.
- Arm SDK/vendor files and existing arm-side motion implementations.

## 3. Plan
### Phase 1: Discovery
- [x] Confirm the existing target convention: rotation is post-multiplied and translation is added to the gesture anchor.
- [x] Confirm joint FK is available through `QWheelMotion::getFwdKineT_rokae()`.

### Phase 2: Implementation
- [x] Add a dedicated `HomeRetarget` helper that owns the old-home/new-home transforms and delta application.
- [x] Add dedicated plan methods for initialization and runtime target construction.
- [x] Keep the reference and active home joints equal for an initial identity configuration.

### Phase 3: Verification
- [x] Run the focused transform test.
- [x] Compile the affected Cartesian plan and build `system`.
- [x] Run whitespace checks.

### Phase 4: Cleanup / Handoff
- [x] Review final scope and provide the exact future edit point.

### Phase 5: New-Home Build Follow-up
- [x] Identify the first failure in the supplied build log.
- [x] Confirm default Python mixes user-site `setuptools 83.0.0` with system `packaging 21.3`.
- [x] Rebuild `wheel_utils_py` with user-site packages disabled.
- [x] Rebuild the complete requested package graph and confirm the new home compiles.

### Phase 6: Home-only Elbow
- [x] Extend both identical shared-memory structs with left/right elbow values and explicit enable flags.
- [x] Initialize and update a bounded Home elbow command from measured J3 to the configured Home J3.
- [x] Use the requested elbow only while the Home flag is enabled; otherwise preserve measured-J3 ServoL behavior.
- [x] Build and review the complete scoped diff.

### Phase 7: Exact Cartesian Home Orchestration
- [x] Centralize the operational Home joint values for the Cas FK target and service request.
- [x] Add a non-real-time worker that calls the existing arm services sequentially using the dedicated client executor.
- [x] Intercept X only in Cartesian mode, mask X from the legacy Cas Home, and hold the plan offline during the operation and until X/LB release.
- [x] Validate focused tests, Python ABI checks, and the complete requested package graph.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-19 | Define `T_active_from_reference = T_active_home * inverse(T_reference_home)`. | This maps the canonical old Cartesian workspace rigidly onto the new home frame. | Replacing scattered XYZ/orientation constants manually for every home. |
| 2026-07-19 | Keep retarget composition in a new `HomeRetarget` helper and expose one plan-level target-builder method. | It keeps FK/configuration and runtime target composition out of the control-loop body. | Embedding repeated matrix operations directly in `run()`. |
| 2026-07-19 | Configure only the new home with seven joint values and derive its 6D TCP pose by FK. | This is fast to tune and consistent with the local robot kinematics. | Requiring users to provide both joints and a manually calculated Cartesian pose. |
| 2026-07-19 | Do not add arm-angle/elbow control. | ServoL still carries only a 6D TCP pose; FK selects the home pose but cannot force a unique redundant joint configuration. | Claiming the Cartesian home command reproduces all seven home joints. |
| 2026-07-19 | Preserve the existing `getDeltaVR()` and anchor/delta convention. | Home retargeting should not recalibrate or double-apply the VR-to-tool rotation mapping. | Modifying `R_align` together with the home transform. |
| 2026-07-19 | Use `PYTHONNOUSERSITE=1` for this ROS build before changing or upgrading Python packages. | ROS Humble's system `setuptools 59.6.0` and `packaging 21.3` are compatible; this avoids mutating the user's global Python environment. | Editing `wheel_utils_py`, downgrading user `setuptools`, or upgrading packages before testing the isolated system environment. |
| 2026-07-20 | Add explicit elbow fields plus enable flags to the shared-memory contract, as authorized by the user. | A value alone cannot distinguish Home from normal teleoperation; explicit flags prevent stale or delayed system elbow values from blocking ordinary VR motion. | Reusing joint/right-arm fields as hidden sentinels, or applying a system elbow on every Cartesian cycle. |
| 2026-07-20 | Mechanically extend every direct Python `ArmStruct` declaration. | Triple-buffer offsets depend on `sizeof(armStruct)`; leaving Python at 208 bytes after C++ moves to 232 bytes would corrupt slots 1 and 2. | Updating only C++ and silently breaking replay, VLA, monitoring, RL, and simulation consumers. |
| 2026-07-20 | Replace Cartesian X-Home at the system-node boundary instead of mixing MoveAbsJ into the arm real-time loop. | The existing `/arm/set_joint` safely stops RT and uses MoveAbsJ, while the system node already has a dedicated ROS client executor and can keep the Cas planner offline during the transition. | Blocking MoveAbsJ inside the SCHED_FIFO Cartesian control thread or sending ServoJ/MoveAbsJ concurrently with ServoL. |
| 2026-07-20 | Do not restart ServoL after a `/arm/set_joint` response timeout. | A ROS service timeout does not cancel the remote MoveAbsJ; the NRT motion state is unknown, so restarting Cartesian RT motion could overlap it. | Treating timeout as an ordinary Home failure and immediately enabling ServoL. |

## 5. Important Context
- Relevant files: the four scoped implementation/test files above.
- Current reference home is `[0.000, 11.729, 0.000, 47.249, 0.000, 31.022, 0.000]` degrees.
- The user-selected active home is `[0.000, 22.000, 0.000, 97.000, 0.000, 0.000, 0.000]` degrees; preserve it exactly.
- Supplied build failure: `canonicalize_version() got an unexpected keyword argument 'strip_trailing_zero'` while building `wheel_utils_py`; downstream C++ packages were aborted before compiling the new home.
- The working tree was already dirty; the Cartesian test plan files and `tests/` are untracked, so unrelated content must not be reverted.
- Known risk: a new joint home must be reachable and should be validated on hardware conservatively; Cartesian ServoL does not constrain the seven-axis redundancy branch.
- The user explicitly authorized adding `elbow_left` and `elbow_right` to `armStruct`. Because the segment size changes, all arm/system processes must be stopped and restarted after rebuilding.
- The existing `setJoint_left()` already stops any RT session and switches to `NrtCommand`, but does not restart ServoL. The new coordinator must explicitly call RL ServoL off, blocking `set_joint`, and RL ServoL on.
- `QWheelSystem::step()` takes its input by value, so `system_node_vr` can mask X and remote-online only in the planner copy without changing published raw VR data or recording messages.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Added isolated home transform configuration and canonical-to-active mapping. | `home_retarget.hpp` | Focused C++ test passed. |
| 2 | Added old/new home joint FK initialization and a dedicated runtime target-builder method. | `remote_plan_rokae_cas_test.cpp/.h` | Static review and package compilation passed. |
| 3 | Added identity and non-identity transform cases. | `home_retarget_transform_test.cpp` | Prints `home retarget transform tests passed`. |
| 4 | Completed focused and sanitizer validation plus the actual ROS package build. | Build artifacts and ledger only | Standalone test, bundled-Eigen UBSan test, whitespace checks, and `colcon build --packages-select system` passed. Existing repository warnings were left untouched. |
| 5 | Diagnosed the supplied full-build failure as a Python user-site version mismatch. | Ledger only | Default Python resolves `setuptools 83.0.0` from `~/.local` and `packaging 21.3` from `/usr`; isolated system Python resolves compatible `setuptools 59.6.0` and `packaging 21.3`. |
| 6 | Rebuilt the failing Python package and the complete requested ROS package graph with user-site Python packages disabled. | Build/install artifacts and ledger only | `wheel_utils_py` passed alone; full build finished all 23 packages, including `rokae_arm`, `bridge`, `driver`, and `system`. The selected active-home values were preserved. |
| 7 | Added explicit left/right elbow fields and flags, a feedback-relative 10 deg/s Home elbow command, and arm-side Home-only selection with measured-J3 fallback. | `data_center.h` (arm/wheel_utils), `remote_plan_rokae_cas_test.cpp/.h`, `rokae_ar5_07.cpp` | Complete 23-package build passed. |
| 8 | Updated only the ABI declarations in all direct Python consumers and the two legacy visualizers. | 16 `ArmStruct` declarations, 2 visualizer formats | C++ and ctypes both report size 232 and offsets 208/216/224/225; `py_compile` passed. |
| 9 | Re-ran focused Home retarget validation and scoped whitespace checks. | Tests/build artifacts only | Home retarget test passed; scoped `git diff --check` passed. Repository-wide check still reports pre-existing whitespace in `qwheel_data.h`, which was not modified. |
| 10 | Added an isolated Cartesian X-Home coordinator and node-level gating: ServoL off, MoveAbsJ exact seven-joint Home, ServoL on, then an offline re-anchor cycle and X/LB release gate. | `cartesian_home_definition.hpp`, `cartesian_servo_home_coordinator.cpp/.hpp`, `remote_plan_rokae_cas_test.h`, `system_node_vr.cpp/.h` | Implementation complete; focused compile and runtime-path review pending. |
| 11 | Linked the coordinator only into `system_node_vr`, tightened shutdown ordering, and distinguished an unknown Home timeout from a returned service failure. | `CMakeLists.txt`, `system_node_vr.cpp`, coordinator `.cpp/.hpp` | `system` package build passed; `nm -C` confirms coordinator symbols are absent from `system_node` and present in `system_node_vr`. |
| 12 | Re-ran focused Home mapping, whitespace, and Python consumer checks. | Validation artifacts only | Home retarget test passed; scoped diff/whitespace checks and all direct `ArmStruct` consumer `py_compile` checks passed. |
| 13 | Rebuilt the complete core package graph. | Build/install artifacts only | All 23 packages in the requested `--packages-up-to rokae_arm bridge system driver` build passed with `PYTHONNOUSERSITE=1`. |

## 7. Validation Commands
```bash
g++ -std=c++17 -O2 -Wall -Wextra -Wpedantic \
  -I/usr/include/eigen3 -Isrc/system/src \
  tests/home_retarget_transform_test.cpp \
  -o /tmp/home_retarget_transform_test
/tmp/home_retarget_transform_test

source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --packages-select system \
  --allow-overriding arm_common bridge_common camera_common chassis_common \
  gripper_common io_common remote_common system_common task_common \
  vision_common waist_common wheel_utils

PYTHONNOUSERSITE=1 colcon build \
  --packages-up-to rokae_arm bridge system driver \
  --allow-overriding arm_common bridge_common camera_common chassis_common \
  gripper_common io_common remote_common system_common task_common \
  vision_common wheel_utils
```

## 8. Open Questions / Blockers
- [x] No design blocker: the user approved old-home to new-home rigid retargeting and an FK-derived active home.
- [x] Focused package build passed; no blocker remains.
- [x] Full package-graph rebuild with isolated system Python passed.

## 9. Next Step
Run the conservative hardware test: start RL Cartesian ServoL, start `system_node_vr` with `remote_plan_type:=cartesian`, release LB, tap X once, verify the logged off/MoveAbsJ/on order and all seven measured Home joints, then release X/LB before resuming teleoperation.
