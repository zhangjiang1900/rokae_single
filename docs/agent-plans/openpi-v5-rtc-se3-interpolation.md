# Task Ledger: openpi-v5-rtc-se3-interpolation

## 0. Current Objective
Keep the necessary V5 behavior restored: immediate binary RTC gripper switching plus an explicit `0=open` reassertion after V4 Home, while treating the physical gripper problem independently and leaving the effector driver untouched.

## 1. Success Criteria
- [x] V5 is a new entry point; V3, V4, RTC server/runtime, driver, shared-memory contracts, hardware limits, prompt, and action semantics remain unchanged.
- [x] RTC actions remain consumed at `vla_action_period_s`; V5 interpolation samples/writes use `v5.interpolation_period_s`; driver timing remains `cartesian.sdk.servo_period_s`.
- [x] Translation uses linear interpolation, rotation uses shortest-path quaternion SLERP, and the gripper remains discrete (`0=open`, `1=closed`).
- [x] V5 accepts a positive independent interpolation period and uses it for interpolation sampling/writes even when the configured action and ServoL periods are both 33 ms.
- [x] Deterministic mock-only tests cover endpoints, midpoint, quaternion normalization, gripper behavior, retarget continuity, and cadence validation.
- [x] AST, PyCompile, Ruff, and focused tests pass without ROS, network, shared-memory writes, or robot motion.
- [x] Shared period configuration parses as 30 Hz VLA actions, 30 Hz Cartesian ServoL, and 125 Hz V5 interpolation (4.1667 interpolation samples per action).
- [x] Provide exact server, dry-run client, and motion client startup commands with driver restart requirements.
- [x] V5 reasserts `0=open` after V4 Home and policy gripper transitions switch immediately as binary `0/1` commands rather than being geometrically interpolated.

## 2. Scope
### In scope
- New V5 executor built as an experimental extension of the unchanged V4 RTC executor.
- Time-based SE(3) segment interpolation at the V5-only configured sampling rate.
- V5-specific logs and focused non-hardware tests.
- The user-authorized V5 timing change in the shared period JSON.

### Out of scope
- Editing V3/V4, `rtc_runtime.py`, `serve_openpi_rtc.py`, `third/lerobot`, drivers, or shared-memory layouts.
- Changing workspace/speed/rotation/feedback-gap safety defaults.
- Adding client-side async weighted aggregation, acceleration/jerk planning, or running real robot motion.
- Fixing the independent 42-control-tick Cartesian feedback problem.

## 3. Plan
1. [completed] Inspect existing V5 test artifacts and freeze compatibility/safety boundaries.
2. [completed] Add V5 RTC + SE(3) interpolator without editing V4.
3. [completed] Add focused interpolation and source-isolation tests.
4. [completed] Run non-hardware validation and verify V3/V4 remain unchanged.
5. [completed] Document the split-rate precondition and exact dry-run command for handoff.
6. [completed] Apply and validate the explicitly authorized 30 Hz / 125 Hz shared timing profile.
7. [completed] Verify exact server/client CLI commands and complete the startup handoff.
8. [completed] Align V5 gripper behavior exactly with V4 and reassert open after the Home handoff.
9. [completed] Decouple V5's interpolation sampling period from the configured Cartesian ServoL period without changing V3/V4 or the driver.
10. [completed] Revert the V5-only duplicate Home gripper write and restore the prior endpoint-timed binary transition.
11. [completed] Restore the V5 immediate binary gripper transition and post-Home open reassertion at the user's request.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-08-04 | Build V5 as a thin experimental extension of V4 and leave V4 byte-for-byte unchanged. | This isolates the experiment while reusing the already-tested RTC and robot I/O contract. | Copying and independently maintaining the entire ~900-line V4 executor; modifying V4 in place. |
| 2026-08-04 | Use configured action and Cartesian ServoL periods and fail if fewer than two write samples fit in one action period. | Intermediate shared-memory writes only help if the driver consumes them faster than policy actions arrive. Silent rate overrides could disagree with the driver's configured ServoL period. | Letting V5 silently invent a writer rate; claiming interpolation at equal 20 Hz rates. |
| 2026-08-04 | Use linear translation and shortest-path SLERP rotation; keep the gripper binary and switch it immediately on each new RTC action, matching V4. Reassert `0=open` after Home. | The gripper is not a geometric interpolation dimension. Delaying its transition to the segment endpoint unnecessarily differed from V4, while the user requires Home to be open. | Linear gripper interpolation; endpoint-delayed binary transitions. |
| 2026-08-04 | Change only the shared Cartesian/VLA timing fields to 125 Hz ServoL and 30 Hz actions after explicit user authorization. | The V5 interpolator needs a real driver-consumed split rate, and 30 Hz matches the policy/data cadence while 125 Hz matches the existing state/SDK cadence. | Silent V5-only rate overrides that would disagree with the driver; keeping ineffective 20 Hz/20 Hz timing. |
| 2026-08-04 | Add `v5.interpolation_period_s=0.008` to the period JSON and use it only in V5 for sampling/writes, without changing the configured 33.33 ms ServoL period. | The user explicitly wants this V5 experiment parameter in period JSON and requested no other behavior changes. | A V5 CLI flag; changing V4 or the driver. |
| 2026-08-04 | Remove V5's extra post-Home `0` write and restore endpoint-timed binary gripper changes; call V4's Home handoff directly. | The user requested restoration after abnormal open/close behavior. This removes all V5-only gripper behavior added in the prior milestone. | Editing the driver; the only driver diff predates this work and changes logging only. |
| 2026-08-04 | Restore the immediate binary transition and post-Home `0=open` reassertion. | The user clarified these V5 changes are necessary and the physical gripper problem is independent. | Keeping the temporary rollback; modifying the effector driver. |

## 5. Important Context
- V4 RTC is implemented in `src/vla/openpi-client/execute_openpi_rokae_v4.py` and `rtc_runtime.py`.
- The current action and Cartesian ServoL periods are both 33.33 ms (30 Hz); V5's client interpolation/write sampling period is independently 8 ms (125 Hz).
- Faster V5 writes do not change the physical ServoL driver cadence. With a 33.33 ms driver period, intermediate shared-memory values can be overwritten before the driver consumes them.
- Robot feedback remains stale/bursty at an almost exact 42-control-tick cadence; interpolation cannot repair that upstream issue.
- Pre-existing `test_execute_openpi_rokae_v5.py` references an absent historical sequential-plan V5. Preserve the file and its small compatibility surface without using that plan in the new runtime.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Reviewed repository instructions, prior RTC ledger, dirty tree, V4 control path, official LeRobot interpolator, and pre-existing V5/V51 tests. Froze V5 as a split-rate SE(3) experiment only. | Ledger only | Read-only inspection. |
| 2 | Added an isolated V5 entry point that reuses the unchanged V4 RTC/I/O contract and inserts causal time-based SE(3) segments between each RTC target and ServoL writes. Added V5-specific logs and fail-fast split-rate validation before servo changes. | `src/vla/openpi-client/execute_openpi_rokae_v5.py` | AST, PyCompile, Ruff check, and Ruff format check passed. |
| 3 | Added focused tests for XYZ midpoint/endpoints, shortest-path normalized SLERP, discrete gripper timing, continuous retargeting, split-rate rejection, and V3 isolation. Retained the pre-existing historical V5 test surface as unused compatibility helpers. | `src/vla/openpi-client/test_execute_openpi_rokae_v5_rtc_interp.py` | 23 focused V4/V5/RTC tests passed in 0.14 s. |
| 4 | Verified V3 and V4 were not edited by the V5 experiment. | Ledger only | SHA-256 V3 `c4767666b17f71fa6053ee80ce1b03b2c8c506ecb204b359be8f3b44bb99aa59`; V4 `918dd8d19ae17e42cdb03dfb0a5164d2cbfec6a46b6ceabcc7dc9d8bf77db999`. |
| 5 | Changed the explicitly authorized shared timing profile from 20 Hz/20 Hz to 30 Hz VLA actions and 125 Hz Cartesian ServoL/lookahead; updated the focused current-config assertion. No RL, joint, VR, telemetry, workspace, speed, or feedback-gap values changed. | `src/config/period_config/period_config.json`, `src/config/period_config/test_period_config.py` | Python loader reports 30/125 Hz and 4.1667 samples/action; 26 focused tests passed; PyCompile and Ruff passed; installed ROS `period_config_check` returned OK with fingerprint `83213fb68d031d2b`. |
| 6 | Verified the ROS/Conda client imports, split-rate V5 preflight, RTC server CLI, OpenPI training config, and checkpoint path. | Ledger only | Client environment reports 30/125 Hz; `serve_openpi_rtc.py --help` and V5 `--help` passed; `pi05_rokae_cartesian_image_lora_v1` and checkpoint `/15000` exist. |
| 7 | Aligned V5 gripper behavior with V4: RTC gripper targets switch immediately as binary 0/1 commands instead of waiting for the SE(3) segment endpoint. V5 now also reasserts `0=open` after the unchanged V4 Home handoff. | `src/vla/openpi-client/execute_openpi_rokae_v5.py`, `src/vla/openpi-client/test_execute_openpi_rokae_v5_rtc_interp.py` | 27 focused period/V4/V5/RTC tests passed; PyCompile, Ruff check, and Ruff format check passed. V4 SHA-256 remains `918dd8d19ae17e42cdb03dfb0a5164d2cbfec6a46b6ceabcc7dc9d8bf77db999`. |
| 8 | Added required `v5.interpolation_period_s=0.008`, loaded it through the Python period config, and changed only V5's interpolation loop/filter cadence to use it. Cartesian ServoL and action cadence remain 33.33 ms. | `src/config/period_config/period_config.json`, `period_config.py`, `test_period_config.py`, `README.md`, V5 executor/test, ledger | Python loader reports action=30 Hz, Cartesian ServoL=30 Hz, V5 interpolation=125 Hz; 28 focused tests, PyCompile, Ruff, formatting, and installed ROS `period_config_check` passed. V4 hash remains unchanged. |
| 9 | Reverted the V5-only Home gripper reassertion and immediate retarget switching. V5 now calls `v4.home_servo_handoff` directly and changes the binary gripper at the completed segment endpoint. The July 1 effector-node diagnostic logging diff was inspected and preserved because it predates V5 and does not affect commands. | V5 executor/test, ledger | 27 focused tests, PyCompile, Ruff, and formatting passed. V4 SHA-256 remains `918dd8d19ae17e42cdb03dfb0a5164d2cbfec6a46b6ceabcc7dc9d8bf77db999`. |
| 10 | Restored the V5-only gripper behavior after the user clarified it remains necessary: immediate binary switching on RTC retarget and a post-V4-Home `0=open` reassertion. No effector driver file was edited. | V5 executor/test, ledger | 28 focused tests, PyCompile, Ruff, and formatting passed. V4 hash remains unchanged. |

## 7. Validation Commands
```bash
python3 -m py_compile src/vla/openpi-client/execute_openpi_rokae_v5.py

ruff check --no-cache \
  src/vla/openpi-client/execute_openpi_rokae_v5.py \
  src/vla/openpi-client/test_execute_openpi_rokae_v5_rtc_interp.py

PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q \
  src/vla/openpi-client/test_execute_openpi_rokae_v5.py \
  src/vla/openpi-client/test_execute_openpi_rokae_v5_rtc_interp.py \
  src/vla/openpi-client/test_execute_openpi_rokae_v4.py \
  src/vla/openpi-client/test_rtc_runtime.py
```

## 8. Open Questions / Blockers
- Real motion smoothness cannot be evaluated safely until the Cartesian feedback cadence problem is instrumented/fixed.
- V5 loads the new field once at startup, so restart V5 after editing it. The driver period was not changed and does not need restart for this V5-only value.

## 9. Next Step
Restart V5 so the restored necessary behavior is loaded; diagnose the physical gripper independently if it still cannot open/close.
