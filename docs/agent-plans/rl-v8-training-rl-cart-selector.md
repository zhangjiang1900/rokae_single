# Task Ledger: RL v8 training and `rl_cart` selector

## 0. Current Objective

Make the current bottle RL Learner consume only manifest schema v8 and rename
the external System HIL selector to `rl_cart`, preserving the existing internal
RemoteHil intervention implementation. Reproduce and resolve the operator's
core-stack build failure, then document the measured/code-defined Actor to Arm
timing pipeline without executing robot motion.

## 1. Success Criteria

- [x] Learner accepts real schema v8/action-contract v7 Demo manifests.
- [x] Learner rejects old manifest schema and no longer checks Demo Hz against Actor Hz.
- [x] Learner validates all-adjacent v8 global and per-episode counts.
- [x] `remote_plan_type:=rl_cart` selects mode 6 and System profile `rl_cart`.
- [x] `hil` and `remote_hil` are not accepted external selectors.
- [x] RemoteHil filters use the System `rl_cart` period and Actor switches Arm through `/arm/switch_servo_rl_cart`.
- [x] Focused tests, System build/test, and hardware-free preflights pass.
- [x] No robot motion is executed during automated validation.
- [x] The requested core-stack build completes from the operator environment.
- [x] Actor inference, command publication, System filtering, and Arm ServoL
  cadences are traced to exact code/config sources.

## 2. Scope

### In scope

- Bottle Learner/Actor launch validation and hints.
- System external plan selection and period-profile resolution.
- RemoteHil/VR intervention user-facing service/selector messages.
- Focused static/C++ tests and hardware-free preflights.

### Out of scope

- Renaming internal `RemoteHil` FSM/class/files.
- Changing action contract v7 math, online Actor rate, robot limits, shared memory, or period values.
- Removing legacy manifest support from offline `replay_rl.py`.
- Running real Actor motion or starting the Learner server.

## 3. Plan

- [x] Record approved design and implementation plan.
- [x] TDD external `rl_cart` selector and period-profile mapping.
- [x] TDD v8-only Learner manifest validation.
- [x] Run focused builds/tests and real-data hardware-free preflights.
- [x] Hand off complete operator commands and intervention controls.
- [x] Reproduce and resolve the reported core-stack build failure.
- [x] Explain the current 10 Hz Actor / 10 Hz System / 10 Hz Arm timing behavior.

## 4. Decisions

| Date | Decision | Reason |
|---|---|---|
| 2026-08-07 | Learner supports only manifest schema v8. | User requested one latest Demo format without v7 compatibility branches. |
| 2026-08-07 | Keep action contract version 7. | EEF/body 7D action math did not change when manifest timing semantics changed. |
| 2026-08-07 | Rename only the external selector to `rl_cart`. | Existing RemoteHil FSM and intervention behavior are already validated. |
| 2026-08-07 | `rl_cart` defaults directly to the RlCart System profile. | Prevents HIL filters from silently using the legacy Cartesian period. |
| 2026-08-07 | Actor remains the Arm ServoL owner. | Existing safe reset path already calls `/arm/switch_servo_rl_cart`; System should not introduce a second service owner. |
| 2026-08-07 | Build with `PYTHONNOUSERSITE=1`. | User-site `setuptools 83.0.0` is incompatible with system `packaging 21.3` and broke `wheel_utils_py`; isolating user-site Python restores the ROS build without changing project dependencies. |
| 2026-08-07 | Treat inference duration and the configured transition period as separate measurements. | The Actor times `sample_actions` separately but only reports it to Learner/W&B; recorded trajectories currently contain complete-loop timing, not inference-only timing. |

## 5. Important Context

- Approved design: `docs/superpowers/specs/2026-08-07-rl-v8-training-rl-cart-selector-design.md`.
- Implementation plan: `docs/superpowers/plans/2026-08-07-rl-v8-training-rl-cart-selector.md`.
- Real Demo: `record_data/2026-08-07/rl_derived/v8_10hz/demo`.
- Current manifest schema is 8; `config.action_contract_version` is 7.
- Current period config sets RL inference, System `rl_cart`, and Arm `rl_cart` to
  0.1 s (10 Hz). Owner-specific values remain independent, and already-running
  processes must be restarted to load file changes.
- Policy output is a normalized 7D EEF/body Cartesian delta plus gripper, not
  seven joint angles. `RokaeEnv.step()` composes and safety-limits an absolute
  TCP command in `shmArmIn`; the Arm loop converts mm/deg to m/rad, uses IK as
  a joint-safety guard, and sends `CartesianPosition` through ServoL.
- Latest accepted episode 7 contains 134 transitions with complete Actor-loop
  median 99.9577 ms, p90 100.5876 ms, and max 102.0019 ms. This verifies the
  10 Hz interaction cadence but does not reveal inference-only latency.

## 6. Progress Log

| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Recorded the approved v8-only Learner and `rl_cart` selector design. | Design, plan, ledger | Self-review pending. |
| 2 | Replaced external `hil` selectors with `rl_cart`, made unknown/old selectors fail closed, defaulted mode 6 to System `RlCart`, and updated Actor/RemoteHil/VR intervention hints to the exact Arm service. | System node/provider/tests, RemoteHil, Actor/intervention, `RL_execute.sh` | RED: 4 C++ and 2 Python failures. GREEN: 6/6 C++ and 7/7 Python tests passed; shell/Python syntax passed. |
| 3 | Made Learner require manifest schema v8 independently from action contract v7, removed runtime-Hz equality and endpoint-selection fields, and validated all-adjacent counts/timing globally and per episode. | `run_learner.sh`, `test_bottle_rl_launch_static.py` | RED: 2/2 tests failed on old contract. GREEN: 2/2 tests and shell syntax passed. |
| 4 | Fixed review findings: updated `RL_execute.sh` to the v8 2026-08-07 paths and made invalid System selectors return failure. | `RL_execute.sh`, `system_node_vr.cpp`, static test | Focused regression tests passed. |
| 5 | Revalidated the completed implementation without starting robot motion or a Learner server. | Build/test outputs and real v8 data | System focused build passed; 6/6 C++ tests and 26/26 focused Python tests passed; v8 10 Hz Learner, v8 30 Hz Learner, and Actor preflights passed. Old `hil` selector exited with status 1. Full package lint remains noisy because of pre-existing `third/lerobot` discovery and unrelated legacy lint failures. |
| 6 | Reproduced the operator build failure as a user-site Python packaging incompatibility and rebuilt with user-site packages disabled. | Build environment only; no production source changes | `PYTHONNOUSERSITE=1 colcon build --packages-up-to ...` completed 24 packages with exit code 0. The unrelated `third/lerobot` discovery diagnostic remains non-fatal for this scoped build. |
| 7 | Traced and measured the current Actor-to-Arm timing pipeline without robot motion. | Period config, Actor/RokaeEnv, RemoteHil, Arm ServoL, latest accepted trajectory | Fresh 6/6 C++ and 26/26 Python focused tests passed. Episode 7 complete-loop timing: n=134, median 99.9577 ms, p90 100.5876 ms, max 102.0019 ms. |

## 7. Validation Commands

```bash
python3 -m unittest -v \
  tests.test_rokae_rl_cartesian_servo_static \
  tests.test_bottle_rl_launch_static \
  tests.test_rokae_hil_intervention_static

source /opt/ros/humble/setup.bash
PYTHONNOUSERSITE=1 colcon build --packages-up-to \
  rokae_arm bridge system driver --allow-overriding \
  arm_common bridge_common camera_common chassis_common gripper_common \
  control_profile_common io_common remote_common system_common task_common \
  vision_common wheel_utils
ctest --test-dir build/system -R '^test_system_period_config$' \
  --output-on-failure

PREFLIGHT_ONLY=1 bash \
  src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_learner.sh \
  --debug
PREFLIGHT_ONLY=1 bash \
  src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_actor.sh
```

The unfiltered `colcon test --packages-select system` also runs pre-existing
whole-package lint checks. It currently reports unrelated legacy lint failures
and a `third/lerobot` package-discovery error, so the task gate uses the focused
System gtest above.

## 8. Open Questions / Blockers

- Exact policy-only `sample_actions` latency is not persisted in the current
  Actor log or trajectory. Measuring it requires a small logging change or live
  Learner/W&B stats inspection. Real robot verification remains operator-only.
- `EnvConfig` still contains a descriptive "10 Hz RL / 30 Hz ServoL" docstring,
  while the current JSON has Arm `rl_cart` at 10 Hz; runtime behavior follows
  JSON, but the comment is stale.

## 9. Next Step

Explain the verified build command and Actor-to-Arm timing to the operator. If
requested, add inference-only latency to console and per-transition telemetry
without changing robot behavior.
