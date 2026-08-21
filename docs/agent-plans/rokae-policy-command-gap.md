# Task Ledger: ROKAE policy command-feedback gap

## 0. Current Objective
Preserve the validated bottle action contract and translation command-feedback
guard while keeping rotation control to the existing simple per-step setting
in the bottle config. Do not add an accumulated SO(3) `armIn-armOut` guard.

## 1. Success Criteria
- [x] User-visible behavior: converter and bottle actor share the same 30 Hz, 20 mm/component translation, and rotation constants.
- [x] User-visible behavior: a policy command cannot keep accumulating farther than the configured translation lead from live `dc.armOut`.
- [x] Tests: focused unit tests cover below-limit, boundary-limited, and already-over-limit behavior and `executed_action`.
- [x] Typecheck / lint: changed Python files compile and the changed shell script passes `bash -n`.
- [x] Build: no ROS/C++ build is required because this phase changes Python/shell only.
- [x] Must not change: demo normalization semantics, stochastic actor sampling, LB/VR ownership, rotation limiter, shared-memory layout, or controller code.
- [x] User-visible behavior: right A/B preserve the currently accepted Cartesian
  command until ServoL-off instead of issuing a one-cycle feedback rewind.
- [x] Tests: focused wrapper coverage proves A/B use the read-only boundary path
  while X/manual reset retains its existing live-pose hold path.
- [x] User-requested rollback: no accumulated SO(3) command-feedback guard,
  telemetry, or trajectory fields remain.
- [x] User-visible behavior: the existing config-driven per-step spatial
  rotation-vector limit remains active.
- [x] User-visible behavior: demo/checkpoint rotation normalization remains
  25 deg/s while the bottle online execution norm is capped at 20 deg/s.

## 2. Scope
### In scope
- One lightweight bottle action-contract source consumed by task config and offline converter.
- Restore/retain `EE_DELTA_SCALE_M = 0.02` in that shared contract.
- Translation `armIn` versus live `armOut` lead guard and the existing
  config-driven per-step rotation-vector limit.
- Focused environment and converter tests.

### Out of scope
- Retraining or regenerating demos in this turn.
- Changing `argmax`, SAC entropy/exploration, per-step translation norm, the
  existing 0.833 deg/step rotation cap, LB intervention, ServoL, or hardware
  control period.
- Inferring a guard threshold from the July 20 H5 `armIn-armOut` same-row gap.

## 3. Plan
### Phase 1: Discovery
- [x] Inspect dirty worktree, action constants, actor logs, H5 semantics, and existing tests.
- [x] Confirm current online logs show command accumulation far ahead of feedback.

### Phase 2: Implementation
- [x] Add a lightweight bottle action-contract module and consume it from `config.py` and `rl_data_reward_classifer.py`.
- [x] Add one translation command-feedback lead guard to the ROKAE environment.
- [x] Add focused tests.

### Phase 3: Verification
- [x] Run focused unit tests.
- [x] Compile changed Python files.
- [x] Validate converter/task values and an existing dataset without writing output.

### Phase 4: Cleanup / Handoff
- [x] Review changes, record results, and provide a single safe real-robot test procedure.

### Phase 5: Episode-boundary stop discovered by hardware test
- [x] Inspect the 18:27 actor log and distinguish data commit, policy stop, ServoL motion, and Home failure.
- [x] Disable RL ServoL immediately after any accepted episode end.
- [x] Synchronize the stopped Cartesian command from direct `dc.armOut` and update the X prompt.
- [x] Add focused tests and explicitly verify X still executes ServoL-off -> SetJoint -> ServoL-on.

### Phase 6: A/B command-continuity boundary
- [x] Compare A/B, LB-release, and the latest hardware log.
- [x] Add an A/B-only read-only boundary observation that writes neither
  `shmArmIn` nor the gripper.
- [x] Keep LB, X/manual reset, policy execution, and Home sequencing unchanged.
- [x] Run focused wrapper/environment tests and record results.

### Phase 7: Rotation command-feedback gap
- [x] Confirm the existing per-step rotation-vector limiter does not bound
  accumulated `armIn` versus `armOut` orientation lead.
- [x] Measure SO(3) command-feedback gaps from existing Actor logs.
- [x] Obtain explicit approval for the active maximum orientation gap.
- [x] Add an online-only SO(3) gap guard and truthful `executed_action` telemetry.
- [x] Add focused tests and Actor preflight output.

### Phase 8: User-requested rotation rollback
- [x] Remove the accumulated 5 degree SO(3) command-feedback guard.
- [x] Remove its environment telemetry, Actor trajectory field, tests, and
  preflight assertion.
- [x] Retain only `EE_MAX_ROT_STEP_RAD` in the bottle config execution path.
- [x] Re-run focused environment, Actor, data, syntax, and preflight checks.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-22 | Keep normalized translation semantics at 20 mm/component and 30 Hz. | Existing v4 demos, manifest, and checkpoint use this contract; changing it would invalidate consistency. | Re-scaling demos to 10 mm/component. |
| 2026-07-22 | First test only a translation command-feedback lead guard. | Actor logs show `dc.armIn` accumulating while `dc.armOut` remains nearly fixed; limiting unexecuted backlog directly targets delayed excessive motion. | Simultaneously changing deterministic sampling, LB logic, or step norm. |
| 2026-07-22 | Do not estimate the online threshold from July 20 same-row H5 `armIn-armOut`. | Those paired positions differ by 200–400 mm for much of otherwise replayable recordings, so their same-row frame/pose semantics are unsuitable for this threshold. | Using H5 quantiles as the limit. |
| 2026-07-22 | When already outside the allowed lead, hold the current command until feedback catches up. | This prevents a discontinuous snap from `armIn` back to `armOut`; the guard never creates a reverse command. | Replacing the command immediately with live feedback. |
| 2026-07-22 | Disable RL ServoL at the episode boundary, before waiting for X. | The 18:27 log proves A committed 556 rows and stopped policy inference, but the still-enabled ServoL continued moving for about three seconds before X; Home then failed. | Leaving ServoL enabled and relying on a one-cycle pose hold. |
| 2026-07-22 | A/automatic episode end performs an immediate safety ServoL-off, while X still repeats the complete ServoL-off -> SetJoint Home -> ServoL-on sequence. | Waiting until X for the first stop is unsafe, but X must remain an explicit, self-contained Home ownership sequence. | Skipping X's off request merely because A already stopped ServoL. |
| 2026-07-22 | A/B must not call `step_hold_current()` before ServoL-off; they observe read-only and preserve the current command until the stop service returns. | `RemoteHil` LB release deliberately preserves `armIn` because `armOut` may lag. The current A/B path instead copies `armOut` to `armIn` and waits one 30 Hz cycle, which can request a short reverse move. | Modifying LB ownership, treating A/B as fake LB presses, or adding an arbitrary SetJoint delay. |
| 2026-07-23 | Treat the latest X reset failure as an NRT-to-RT/RCI handoff race, not operator button timing or a failed Home move. | SDK log shows MoveAbsJ `finish:true`, followed about 0.34 s later by `getRtMotionController, reconnect RCI server failed` and `setServoJoint ... (256)`. The episode ServoL-off preceded X by about four seconds. | Asking the operator to wait longer before pressing X, or trusting stale `dc.armOut` immediately after NRT Home as proof the robot did not move. |
| 2026-07-23 | Keep the existing fail-closed three-stage reset order, but do not equate a service boolean with controller readiness. | Python already aborts unless ServoL-off, SetJoint, and ServoL-on succeed in order. The latest failure had `executeCommand (0)` but no `finish:true`, proving that accepted NRT command and actual motion start are separate states. | Adding only `if success` checks (already present), infinite waiting, or blaming the final policy pose without controller evidence. |
| 2026-07-23 | Implement any accumulated rotation guard in SO(3), not by component-wise Euler clipping. | ROKAE commands use Euler degrees but the Policy action is a spatial rotation vector; Euler wraparound at +/-180 degrees makes component differences physically wrong. | Independent rx/ry/rz clipping. |
| 2026-07-23 | Do not activate an arbitrary angular gap without user approval. | This changes a real-robot safety limit. Existing logs justify the guard but do not determine the intended allowable tracking lag. | Guessing 1, 5, or 10 degrees from translation units. |
| 2026-07-23 | Activate a 5 degree SO(3) command-feedback orientation-gap limit for the bottle Policy. | The user explicitly approved the recommended first-trial threshold after reviewing the observed 56-124 degree accumulated gaps. | 1 degree (likely too restrictive) and 10 degrees (less conservative). |
| 2026-07-23 | Roll back the accumulated 5 degree SO(3) guard and retain only the simple config-driven per-step rotation limit. | The user explicitly rejected the broader implementation and requested a config-only rotation setting. | Keeping the accumulated guard, telemetry, trajectory metadata, and additional runtime code. |
| 2026-07-23 | Keep the shared demo action scale at 25 deg/s and set only bottle `EE_MAX_ROT_STEP_RAD` to 20 deg/s. | Existing v4 demos/checkpoint encode 25 deg/s normalization; using the existing norm clip gives the requested smaller online rotation while preserving truthful `executed_action`. | Changing the shared converter scale to 20 deg/s or disabling the Learner compatibility check. |

## 5. Important Context
- Relevant files: `rl_data_reward_classifer.py`, bottle `config.py`, ROKAE `rokae_env.py`, `test_rokae_env_reset.py`.
- Existing dataset manifest: `record_data/2026-07-20/rl_derived/2026-07-22_11-52-02/manifest.json` uses 20 mm/component.
- Online actor log `logs/hilserl_bottle_actor_2026-07-22_14-46-51_pid62324.log` shows command-feedback translation lead growing from ~0 to ~79 mm.
- Existing Actor logs prove the rotation issue: despite the 0.833 deg/step
  rotation-vector cap, per-run SO(3) command-feedback maxima include 56-79 deg;
  `hilserl_bottle_actor_2026-07-23_11-53-09_pid11040.log` reaches about 124 deg.
- July 20 H5 same-row state/action position gap is often hundreds of millimeters even though action-command replay works; do not treat it as controller tracking error without a separate provenance investigation.
- Known risk: this is safety-sensitive motion behavior. Unit tests cannot replace the first low-speed, hand-on-LB hardware trial.
- Bottle SAC Policy observations use `head`, `left`, and `right`; both offline
  demos and online intervention transitions contain all three 128x128 views.
  The reward classifier is intentionally separate and currently uses only the
  `left` view selected by `rl_crop.json`.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Recorded scope, evidence, and single-change decision. | `docs/agent-plans/rokae-policy-command-gap.md` | Source/log/H5 inspection complete. |
| 2 | Centralized 30 Hz, 20 mm/component, and rotation constants in the bottle task without importing ROS/JAX from offline tools. | bottle `action_contract.py`, bottle `config.py`, `rl_data_reward_classifer.py` | Pending focused tests after guard implementation. |
| 3 | Added a 40 mm translation-only outstanding-command guard; partial steps preserve direction, over-limit commands hold, and `executed_action` reflects the applied delta. | `rokae_env.py`, `test_rokae_env_reset.py` | 76 ROKAE infra tests passed. |
| 4 | Added converter/contract agreement coverage. | `tests/test_rl_data_tools.py` | 13 root RL-data tests passed. |
| 5 | Added actor preflight assertion/output for the 40 mm outstanding-command guard. | bottle `run_actor.sh` | `PREFLIGHT_ONLY=1` passed without creating the real environment. |
| 6 | Validated the complete annotated source directory read-only and checked its existing manifest against the shared contract. | No data changed. | 50/50 annotations valid; manifest and contract both 30 Hz and `[0.02, 0.02, 0.02]`. |
| 7 | Diagnosed the first hardware trial. The translation guard activated at 40 mm; later VR intervention left a large 6D command gap. Right A committed all 556 rows, but ServoL remained enabled until X and the arm continued moving; `/arm/set_joint` then failed. | Latest actor log; no code changed in this milestone. | Evidence at log lines 567-597. |
| 8 | Added an episode-boundary hardware stop, direct armOut command sync, and retained X's complete off -> SetJoint -> on sequence. | `train_rlpd.py`, `rokae_env.py`, `rokae_intervention.py`, focused tests, actor preflight assertion. | 19 train safety tests + 77 ROKAE environment tests passed; dedicated Home-order assertion passed. |
| 9 | Replaced the A/B-only pre-stop feedback rewind with a read-only boundary observation. A/B now preserve `armIn` until the existing immediate ServoL-off; X/manual reset still uses `step_hold_current()`, and LB/C++ was untouched. | `rokae_intervention.py`, `rokae_env.py`, `test_rokae_env_reset.py`. | 78 ROKAE environment tests and 19 train safety tests passed; Python compilation passed. |
| 10 | Diagnosed the 2026-07-23 X reset failure without changing runtime code. Home MoveAbsJ completed, but the immediate ServoL restart failed while reconnecting the SDK RT/RCI channel; Python's post-Home `dc.armOut` snapshot was stale during NRT mode. | Actor log, SDK `global_logger_2026-07-23.log`, reset and driver sources. | `finish:true` at 10:59:56.006; RT enable began at 10:59:56.349; RCI reconnect and `setServoJoint` code 256 failure at 10:59:56.991/56.992. Current Domain 37 later contained no arm driver, System, or Actor processes. |
| 11 | Diagnosed a second reset failure and audited the image contract without changing runtime code. This time ServoL-off succeeded and SetJoint's SDK command was accepted, but MoveAbsJ never published `finish:true`; the driver correctly returned false and Python never attempted ServoL-on. | Latest Actor/SDK logs, bottle/ROKAE config, trusted demo sample and manifest. | Demo observations and next observations each contain state plus head/left/right uint8 `(1,128,128,3)`; Policy `image_keys` are all three; classifier key is left only. |
| 12 | Audited accumulated orientation lead. The existing 0.833 deg/step limiter is active, but it does not stop `armIn` from moving tens of degrees ahead of `armOut`; latest observed maximum is about 124 deg. | Actor logs and `rokae_rotation.py`; no runtime code changed. | SO(3) shortest-arc calculation across logged command/feedback pairs complete. |
| 13 | Activated the user-approved 5 degree SO(3) command-feedback gap guard. It partially applies a safe forward rotation at the boundary, holds when already over the limit, updates `executed_action`, logs before/proposed/applied gaps, and records the limiter in online trajectories. | bottle action contract/config/preflight, `rokae_env.py`, `train_rlpd.py`, focused tests. | 82 ROKAE environment tests, 21 Actor safety tests, and 13 RL-data tests passed; Python compilation, shell syntax, diff check, and Actor preflight passed. |
| 14 | Reverted Phase 13 at the user's request. Removed the accumulated SO(3) guard and all related runtime/recording/test surface; retained the simple `EE_MAX_ROT_STEP_RAD` config path at the demo-compatible 25 deg/s / 30 Hz value. | bottle action contract/config/preflight, `rokae_env.py`, `train_rlpd.py`, focused tests. | 78 ROKAE environment tests, 21 Actor safety tests, Python compilation, shell syntax, and Actor preflight passed. All 13 RL-data assertions passed; the test process later hit an existing native cleanup abort after reporting `OK`. |
| 15 | Corrected a manual 20 deg/s shared-contract edit that blocked Learner startup. Restored the 25 deg/s demo normalization and configured a separate 20 deg/s bottle execution norm cap using the existing `EE_MAX_ROT_STEP_RAD` path. | bottle action contract/config, Actor/Learner preflights, focused data test. | Learner preflight loaded 50 demos; Actor preflight reported 25 deg/s scale and 20 deg/s cap; focused contract test passed. |

## 7. Validation Commands
```bash
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
source /home/zj/anaconda3/etc/profile.d/conda.sh
conda activate hilserl
PYNPUT_BACKEND=dummy python -m unittest \
  serl_robot_infra.tests.test_rokae_env_reset
PYNPUT_BACKEND=dummy python -m unittest \
  serl_robot_infra.tests.test_train_rlpd_safety
python -m py_compile /home/zj/rokae_single/rl_data_reward_classifer.py \
  examples/experiments/bottle_insertion/config.py \
  examples/experiments/bottle_insertion/action_contract.py \
  serl_robot_infra/rokae_env/rokae_env.py
python /home/zj/rokae_single/rl_data_reward_classifer.py \
  /home/zj/rokae_single/record_data/2026-07-20 --validate-only
```

## 8. Open Questions / Blockers
- [ ] Hardware result after Phase 5: verify that right A prints `EPISODE_STOP`, immediately stops motion, and X logs the complete off -> SetJoint -> on sequence.
- [ ] `/arm/set_joint` still fails intermittently after the off service has returned
  success; the actor log lacks the driver-side branch-specific stderr needed to
  identify whether `clearError`, `jointPos`, `executeCommand`, or motion waiting
  failed.
- [ ] The successful SetJoint path can still fail at the subsequent ServoL-on
  because the SDK RT/RCI server is not ready. A future fix should use a bounded,
  condition-aware handoff/retry and clean up partial RT state, rather than rely
  only on an operator delay before X.

## 9. Next Step
Run one low-speed, hand-on-LB hardware episode. Actor preflight should report
`rotation_action_scale=25deg/s (0.833deg/step)` and
`rotation_execution_cap=20deg/s (0.667deg/step)`; no accumulated
`command_feedback_rotation_gap_deg` log should appear. Keep the existing
reset-handoff issue as a separate task.
