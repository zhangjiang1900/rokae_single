# Period Schema V2 and Cartesian Filter Split

## Status

- Phase: implementation and no-motion validation complete; hardware experiments pending.
- Design approved: 2026-08-06.
- Next step: run one hardware path at a time, beginning with explicit VR joint.

## Objective

Remove duplicated period aliases, require owner-only schema version 2, and
give VR Cartesian and RL HIL independent lowercase filter files while
preserving all current numeric values and servo routing.

## Success Criteria

- `period_config.json` contains only `arm`, `system`, `vla`, and `rl` timing
  owners and reports schema version 2.
- Python and C++ loaders reject schema 1 and require all authoritative owner
  fields.
- Existing loader convenience accessors and old ROS service mappings remain.
- CasTest loads `cart_filter_vr.json` and `cart_filter_home_vr.json`.
- HIL loads `cart_filter_rl.json` and `cart_filter_home_rl.json`.
- All four new files are lowercase and start with the current live values.
- Obsolete `Cart_filter.json` and `cart_filter_home.json` live paths are gone.
- Focused tests and the three-package no-motion build pass.
- Hardware motion is not run automatically.

## Scope

In scope:

- period JSON, C++/Python loaders, loader tests and docs;
- active CasTest/HIL filter filenames and four runtime JSON files;
- static routing tests, focused package builds and validator output.

Out of scope:

- changing any filter numeric value or hardware limit;
- changing VLA's Python Cartesian filter;
- changing servo routing, shared memory, ROS messages, or action contracts;
- hot reload or hardware motion.

## Phased Plan

1. Write and run failing schema-v2 tests.
2. Implement owner-only schema v2 and pass loader tests.
3. Write and run the failing filter ownership test.
4. Split/route filter files without retuning and pass static tests.
5. Build `wheel_utils`, `rokae_arm`, and `system`; run no-motion regression
   validation.
6. Record the final fingerprint and hardware experiment handoff.

Detailed executable steps are in
`docs/superpowers/plans/2026-08-06-period-schema-v2-cart-filter-split.md`.

## Risks

- Deleting aliases before rebuilt binaries are installed makes old loaders
  fail startup. Source, JSON, and binaries must move together.
- A wrong filter filename silently reaches existing built-in defaults after a
  load error. Static filename/file-existence tests prevent accepting that as a
  successful migration.
- These files control Cartesian speed shaping and Home behavior. Copy values
  exactly and do not normalize or retune them.
- The repository is already heavily dirty. Inspect only targeted diffs and do
  not revert unrelated work.

## Validation Commands

```bash
python3 -m unittest src/config/period_config/test_period_config.py
ctest --test-dir build/wheel_utils -R '^test_period_config$' --output-on-failure
ctest --test-dir build/system -R '^test_system_period_config$' --output-on-failure
python3 -m unittest tests.test_rokae_rl_cartesian_servo_static
ros2 run wheel_utils period_config_check
```

Focused build:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --base-paths src/wheel_utils src/arm src/system \
  --packages-select wheel_utils rokae_arm system \
  --allow-overriding wheel_utils rokae_arm \
  --cmake-args -DBUILD_TESTING=ON
```

## Decisions

- Use schema version 2 rather than assigning two incompatible layouts to
  schema version 1.
- Keep current public loader accessors even though legacy JSON aliases are
  removed.
- Use suffix naming requested by the user:
  `cart_filter_{vr,rl}.json` and `cart_filter_home_{vr,rl}.json`.
- Keep VLA's active Python Cartesian filter unchanged; do not create unused
  VLA System filter files.
- Do not commit or clean the shared dirty worktree.

## Progress Log

| Date | Milestone | Result |
|---|---|---|
| 2026-08-06 | Source audit | Current filter pair is shared by CasTest and HIL; active VLA uses a separate Python filter |
| 2026-08-06 | Design approval | User approved owner-only schema v2, `_vr` CasTest files, and `_rl` HIL files |
| 2026-08-06 | Implementation plan | Test-first plan and no-motion validation commands recorded |
| 2026-08-06 | Schema v2 RED | Python failed 3 expected assertions; C++ failed because schema 2 was unsupported while 4 unrelated cases passed |
| 2026-08-06 | Schema v2 GREEN | Removed four alias blocks and alias validation; Python 6/6 and C++ focused test passed; checker fingerprint `a9eb1e1d451de48a` |
| 2026-08-06 | Filter ownership RED/GREEN | New ownership test failed on shared names, then passed after CasTest `_vr` and HIL `_rl` split; full static suite 15/15 |
| 2026-08-06 | Combined verification | Three packages built; all focused tests/checker/script syntax checks passed; no motion process started |

## Files Changed

- `docs/superpowers/specs/2026-08-06-period-schema-v2-cart-filter-split-design.md`
- `docs/superpowers/plans/2026-08-06-period-schema-v2-cart-filter-split.md`
- `docs/agent-plans/period-schema-v2-cart-filter-split.md`
- `docs/agent-plans/centralized-period-config.md`
- `src/config/period_config/period_config.json`
- `src/config/period_config/period_config.py`
- `src/config/period_config/test_period_config.py`
- `src/config/period_config/README.md`
- `src/wheel_utils/include/wheel_config/period_config.hpp`
- `src/wheel_utils/src/wheel_config/period_config.cpp`
- `src/wheel_utils/test/wheel_config/test_period_config.cpp`
- `src/system/src/plan/remote_plan_rokae_cas_test.cpp`
- `src/system/src/plan/remote_plan_rokae_hil_intervention.cpp`
- `tests/test_rokae_rl_cartesian_servo_static.py`
- Created: `src/config/arm_config/cart_filter_{vr,rl}.json`
- Created: `src/config/arm_config/cart_filter_home_{vr,rl}.json`
- Removed active paths: `src/config/arm_config/Cart_filter.json` and
  `src/config/arm_config/cart_filter_home.json`

## Validation Results

- Design/plan placeholder and whitespace checks: pending.
- Python schema RED: expected failure, 3 failed / 3 passed.
- C++ schema RED: expected failure, 1 failed / 4 passed.
- Python schema GREEN: 6/6 passed.
- C++ schema GREEN: 1/1 CTest passed.
- `period_config_check`: schema 2, fingerprint `a9eb1e1d451de48a`.
- Filter ownership RED: expected 1/1 failure on old Cas filename.
- Filter ownership GREEN/static suite: 15/15 passed.
- Four JSON syntax checks and VR/RL `cmp` checks passed.
- Combined `wheel_utils`, `rokae_arm`, and `system` build passed with existing warnings.
- System period CTest: 1/1 passed.
- RL transformer cadence test: 1/1 passed in `hilserl`.
- Script syntax: `VLA_execute.sh`, `RL_execute.sh`, and `VR_record.sh` passed.
- Stale active references and targeted whitespace checks passed.
- No robot hardware or motion test ran.

## Next Step

Restart all affected processes and test explicit profiles one at a time, starting
with `/arm/switch_servo_vr_joint`.

## Hardware Experiment Checklist

Before every path:

1. Stop all arm/System/VLA/RL processes from the previous path.
2. Source `scripts/ros_setup.sh` in every terminal.
3. Run `ros2 run wheel_utils period_config_check` and require schema 2 with
   fingerprint `a9eb1e1d451de48a`.
4. Start `ros2 run rokae_arm rokae_arm_driver_node_ar5` and confirm its startup
   summary has the same schema/revision/fingerprint.
5. Keep an emergency stop available and begin with a stationary hold before
   sending any target change.
6. Disable the exact service used by the path before stopping processes.

Path order and expected evidence:

| Order | Path | System/VLA process | Arm service | Required log evidence |
|---|---|---|---|---|
| 1 | VR joint | `system_node_vr` with `remote_plan_type:=joint`, `period_profile:=vr_joint` | `/arm/switch_servo_vr_joint` | arm `profile=vr_joint`; System `period_profile=vr_joint` |
| 2 | VR Cartesian | `system_node_vr` with `remote_plan_type:=cartesian`, `period_profile:=vr_cart` | `/arm/switch_servo_vr_cart` | arm `profile=vr_cart`; System loads `cart_filter_vr.json` and `cart_filter_home_vr.json` |
| 3 | VLA joint | existing VLA executor in joint mode; do not run a competing System writer | `/arm/switch_servo_vla_joint` | arm `profile=vla_joint`; VLA reports owner action/writer periods |
| 4 | VLA Cartesian | existing VLA executor in Cartesian mode; do not run a competing System writer | `/arm/switch_servo_vla_cart` | arm `profile=vla_cart`; VLA reports Python Cartesian filter limits |
| 5 | RL joint | no current policy writer; first test only stationary enable/disable unless a reviewed joint writer is supplied | `/arm/switch_servo_rl_joint` | arm `profile=rl_joint`; no unexpected target change |
| 6 | RL Cartesian/HIL | `system_node_vr` with `remote_plan_type:=hil`, `period_profile:=rl_cart` plus existing RL runtime | `/arm/switch_servo_rl_cart` | arm `profile=rl_cart`; System loads `cart_filter_rl.json` and `cart_filter_home_rl.json` |

Service template:

```bash
ros2 service call /arm/switch_servo_<profile> \
  arm_common/srv/SwitchServo "{servo_mode: true}"
```

Disable by calling the same endpoint with `servo_mode: false`. Do not test the
legacy `/arm/switch_servo`, `/arm/switch_servo_vla`, or
`/arm/switch_servo_rl` aliases until the corresponding explicit path passes.
