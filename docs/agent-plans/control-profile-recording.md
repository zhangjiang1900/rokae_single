# Control Profile Recording

## Status

- Phase: Cartesian Home profile propagation implemented; hardware runtime verification remains user-operated.
- Approved design: isolated `control_profile_common`; no changes to ArmInfo or SystemInfo.
- Hardware motion: prohibited during automated validation.

## Objective

Publish authoritative Arm/System control profiles, block mismatched recording,
and preserve the exact profile in recording and H5 metadata.

## Success Criteria

- New neutral common package and two reliable transient-local topics.
- Existing Arm/System common message definitions unchanged.
- Recorder requires a fresh, active, matching profile/config pair.
- Every new successful take has `control_profile.json`.
- All three H5 outputs embed the snapshot and exact action-space geometry.
- Older takes remain convertible.
- Focused tests and no-motion builds pass.

## Scope

In scope: interface package, Arm/System publishers, recorder validation and
metadata, H5 conversion, focused tests and build wiring.

Out of scope: changing period values, filters, motion limits, servo
implementations, public service/message definitions, shared memory, sampler
payloads, or running the robot. The user explicitly added one narrow routing
change: Cartesian Home must restart the Arm service matching System's selected
Cartesian period profile.

## Plan

1. Add failing isolated-interface tests and the interface package.
2. Add failing publication tests and Arm/System publishers.
3. Add pure profile validation with unit tests.
4. Gate and monitor `record.py`.
5. Embed metadata in `bag_to_h5.py`.
6. Run no-motion integration verification.
7. Route Cartesian Home restart through the exact Arm Cartesian profile service.

## Risks

- The worktree contains extensive user changes; edit only targeted regions and
  never revert unrelated content.
- A profile topic must be transient-local so late recorder startup is safe.
- Arm/System periods are independent; equality is recorded but not required.
- Old recordings must not fail because their snapshot is absent.

## Validation Commands

```bash
python3 -m unittest tests.test_control_profile_common_static
python3 -m unittest tests.test_record_control_profile
python3 -m unittest tests.test_record_servo_mode_static
python3 -m unittest tests.test_bag_to_h5_fk
python3 -m py_compile record.py record_control_profile.py bag_to_h5.py
source /opt/ros/humble/setup.bash
colcon build --packages-up-to rokae_arm system \
  --allow-overriding control_profile_common arm_common system_common wheel_utils
```

## Decisions

- Use `control_profile_common`, not a record-specific dependency name.
- Publish additive status topics instead of changing existing common messages.
- Require matching profile name and configuration identity, not equal Arm/System periods.
- Mark mid-record changes inconsistent without automatically deleting the take.
- Map `vr_cart`, `vla_cart`, and `rl_cart` to their exact Arm services during
  Cartesian Home; retain `/arm/switch_servo_rl` only for legacy `cartesian`.
- Keep RL HIL unchanged because its `remote_ctrl_mode` does not instantiate the
  Cartesian Home coordinator.

## Progress Log

| Date | Milestone | Result |
|---|---|---|
| 2026-08-06 | Design | User approved isolated common package and implementation start |
| 2026-08-06 | Interface and publishers | Added `control_profile_common` and transient-local Arm/System profile topics |
| 2026-08-06 | Recorder gating | Added fresh/active/profile/config validation, per-take snapshot, and mid-take consistency monitoring |
| 2026-08-06 | H5 metadata | Embedded exact profile snapshots while preserving legacy recording fallback behavior |
| 2026-08-06 | Arm concurrency review | Added a mutex-protected one-call profile snapshot and atomic mode access; static regression test passed RED→GREEN |
| 2026-08-07 | Runtime diagnosis | Confirmed X/Home hard-coded `/arm/switch_servo_rl`, causing System `vr_cart` to restart Arm as legacy `cartesian` at 8 ms |
| 2026-08-07 | Exact Home restart routing | Added tested profile-to-service mapping and passed the selected profile/service into the Home coordinator; retained legacy and HIL behavior |

## Files Changed

- `src/common/src/control_profile_common/{CMakeLists.txt,package.xml,msg/ControlProfile.msg}`
- `src/arm/{CMakeLists.txt,package.xml}`
- `src/arm/src/{rokae_ar5_07.h,rokae_ar5_07.cpp,rokae_arm_driver_node_ar5.h,rokae_arm_driver_node_ar5.cpp}`
- `src/system/{CMakeLists.txt,package.xml}`
- `src/system/src/{system_node_vr.h,system_node_vr.cpp}`
- `src/system/src/timing/{period_config_provider.hpp,period_config_provider.cpp}`
- `src/system/src/plan/{cartesian_servo_home_coordinator.hpp,cartesian_servo_home_coordinator.cpp}`
- `src/system/test/test_period_config_provider.cpp`
- `record_control_profile.py`, `record.py`, `bag_to_h5.py`, `build.sh`
- `tests/test_control_profile_common_static.py`, `tests/test_record_control_profile.py`, `tests/test_record_servo_mode_static.py`, `tests/test_bag_to_h5_fk.py`
- Design/plan/ledger documents under `docs/superpowers/` and `docs/agent-plans/`

## Validation Results

- `python3 -m unittest tests.test_control_profile_common_static tests.test_record_control_profile tests.test_record_servo_mode_static tests.test_bag_to_h5_fk`: 21 passed.
- `python3 -m unittest tests.test_replay_h5_rokae_modes`: 24 passed.
- `python3 -m unittest tests.test_h5_quality`: 1 passed.
- `python3 -m py_compile record.py record_control_profile.py bag_to_h5.py`: passed.
- `ctest --test-dir build/control_profile_common --output-on-failure`: 2/2 passed.
- `ctest --test-dir build/wheel_utils --output-on-failure -R period_config`: passed.
- `ctest --test-dir build/system --output-on-failure -R test_system_period_config`: passed.
- Generated Python import `from control_profile_common.msg import ControlProfile`: passed.
- Restricted-source `colcon build --base-paths src/arm src/system src/common/src src/wheel_utils --packages-up-to rokae_arm system`: 17 packages built successfully.
- Targeted whitespace audit, unchanged ArmInfo/SystemInfo comparison, and schema-v2 legacy-duplicate check: passed.
- No ROS nodes, services, SDK sessions, or robot motion were started.
- 2026-08-07 TDD RED: mapping test failed to compile because
  `armServoServiceForProfile` did not exist; integration static test failed
  because System did not pass a selected service.
- 2026-08-07 GREEN: System period CTest passed with exact mappings for
  `vr_cart`, `vla_cart`, `rl_cart`, and legacy `cartesian`; joint profiles are
  rejected by the Cartesian mapper.
- 2026-08-07 regression: 22 control-profile/recording/H5 tests and 15 Arm
  Cartesian compatibility tests passed.
- 2026-08-07 build: restricted-source `colcon --packages-select system`
  completed and installed the System package; existing warning-only diagnostics
  remain in legacy filter/kinematics code.

## Next Step

User-operated runtime test: launch `vr_cart`, press X for Home, and confirm the
Arm log reports `profile=vr_cart period_s=0.03333333333333333` and both control
profile topics agree.
