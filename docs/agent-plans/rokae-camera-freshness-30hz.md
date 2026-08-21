# Task Ledger: ROKAE camera freshness and 30 Hz Actor loop

## 0. Current Objective
Make each online bottle HIL-SERL transition use a fresh left-camera anchor,
record per-camera timing provenance, reject stale observations, and pace the
complete Actor interaction loop near 30 Hz without changing the 20 ms C++
ServoL/System loops.

## 1. Success Criteria
- [x] User-visible behavior: a normal Actor transition advances the left camera
  frame counter and records head/left/right ROS stamps, receive times, ages,
  and skew in `train_record_data`.
- [x] User-visible behavior: a stale/timeout camera result is never inserted
  into replay and causes the episode to be discarded through the existing
  episode-stop barrier.
- [x] User-visible behavior: Actor reports complete-loop average/p90 timing and
  overruns rather than pacing only inside `RokaeEnv.step()`.
- [x] Tests: focused fake-node tests cover fresh frames, stale frames, metadata,
  and no replay commit after stale termination.
- [x] Typecheck / lint: changed Python files compile.
- [x] Build: no ROS/C++ build is required.
- [x] Must not change: C++ 20 ms periods, RGB/BGR, crop selection, SAC discount,
  workspace limits, action/EEF semantics, LB/A/B/X/Home behavior, shared-memory
  layouts, or existing valid replay schema.

## 2. Scope

### In scope
- `serl_robot_infra/rokae_env/rokae_env.py`
- `examples/train_rlpd.py`
- `examples/experiments/bottle_insertion/config.py`
- Focused ROKAE environment and Actor safety tests.
- Read-only analysis of `eef.txt` and the accidental-X reset failure.

### Out of scope
- Implementing an X-reset settling state.
- Changing Home/SetJoint/ServoL handoff behavior.
- RGB migration or regeneration of demos/classifier/checkpoints.
- Changing crop, discount, timeout mask semantics, workspace, or C++ periods.

## 3. Plan

### Phase 1: Discovery
- [x] Inspect current Actor/environment/intervention timing and dirty diffs.
- [x] Audit representative `train_record_data` camera repetition and loop time.
- [x] Compare the current EEF/action contract with `eef.txt`.

### Phase 2: Implementation
- [x] Store per-camera ROS stamp, receive monotonic time, and local frame count.
- [x] Wait for a new left anchor and return one atomic three-camera snapshot.
- [x] Remove the fixed inner 33.3 ms sleep from transition-producing steps.
- [x] Mark stale observations as skip-replay/discard-episode terminal events.
- [x] Record camera timing and complete Actor cycle telemetry.

### Phase 3: Verification
- [x] Run focused environment and Actor safety tests.
- [x] Compile changed Python files and run Actor preflight.
- [x] Review the scoped diff for accidental motion/reset changes.

### Phase 4: Cleanup / Handoff
- [x] Record exact validation results and hardware test procedure.
- [x] Report the separate recommended X-reset state-machine design.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-24 | Use `left` as the online observation anchor and preserve all C++ 20 ms loops. | The classifier uses left and the Policy/data contract is 30 Hz; the lower-level loop resends absolute targets. | Changing ServoL/System to 33.3 ms. |
| 2026-07-24 | Record cross-camera skew first; only a missing/new-frame timeout is fail-closed in this phase. | Existing PKLs show almost no repeated frames but contain no per-camera capture stamps, so a tight skew threshold is not yet evidence-based. | Guessing a 50 ms hard skew limit. |
| 2026-07-24 | Keep accidental-X reset changes out of this patch. | The user requested a proposal first, and reset handoff is safety-sensitive. | Adding an arbitrary two-second motion continuation. |
| 2026-07-24 | Treat a 100 ms missing-left timeout or stale camera set as invalid data, terminate fail-closed, and discard the whole staged episode. | Earlier episode rows are staged rather than committed, so this prevents an unobserved action from contaminating either online or intervention replay. | Labeling stale frames reward zero or committing the pre-timeout prefix. |
| 2026-07-24 | Keep raw timing only in Gym `info` and `train_record_data`, not the Learner replay schema or Policy observation. | Timestamp provenance is needed for audit, but adding it to observations would change network/checkpoint compatibility. | Expanding replay/Policy inputs. |

## 5. Important Context
- Sixteen sampled Actor runs / 7,957 transitions averaged 38.152 ms per row
  (26.21 Hz); exact repeated `obs -> next_obs` images were about 0.08-0.10% per
  camera and all transition chains were continuous.
- Current online rows contain a transition-recording `monotonic_time_ns`, not
  camera capture/receive timestamps.
- `eef.txt` describes tool/body-frame deltas. Current ROKAE demos, Actor, and
  replay use base-frame translation plus a spatial/base-frame rotation vector.
- Accidental X currently enters the manual-reset boundary immediately and can
  copy moving `armOut` into `armIn` before the existing ServoL-off -> SetJoint
  reset path.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Established the approved narrow scope and recorded read-only evidence. | This ledger only. | Source, PKL, LeRobot, Franka, and EEF inspection completed. |
| 2 | Added atomic camera snapshots with ROS stamp, receive-monotonic time, local counters, age/skew, and strict fresh-left waiting. | `rokae_env.py`, bottle `config.py` | Five focused environment/config tests passed; Python compile passed. |
| 3 | Added stale fail-closed handling, classifier bypass, episode discard, per-row `obs/next_obs` timing, terminal stale metadata, and complete Actor cycle average/p90/overrun telemetry. | `rokae_env.py`, `rokae_wrappers.py`, `train_rlpd.py`, `run_actor.sh` | Five focused Actor/record tests passed; Actor preflight passed without creating the robot env. |
| 4 | Ran the complete existing test modules for regression evidence. | Tests only | `test_train_rlpd_safety`: 24/24 passed. `test_rokae_env_reset`: 69/82 passed; 12 errors + 1 failure are pre-existing fake-gripper fixture mismatches (`Fake*StepEnv` lacks `grip_out` / old expected ternary-gripper action), unrelated to the camera paths. All five newly added camera tests passed. |
| 5 | Re-ran the existing reset/intervention safety subset after the final review. | No code changes | 9/9 passed: SetJoint success/failure sequencing, X under Policy/LB, right A/B, read-only boundary, and ServoL-off stop barrier. |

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
python -m py_compile \
  examples/train_rlpd.py \
  examples/experiments/bottle_insertion/config.py \
  serl_robot_infra/rokae_env/rokae_env.py
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/run_actor.sh
```

## 8. Open Questions / Blockers
- [ ] Hardware timestamps from the three ROS camera drivers may use different
  source clocks; receive-monotonic skew will be logged alongside ROS stamps
  before enforcing a cross-camera threshold.
- [ ] A real-camera dry run is still needed to observe the first 300-step
  average/p90 FPS and measured head/left/right skew distribution. No hard
  cross-camera skew threshold is enabled in this phase.

## 9. Next Step
Run Actor with live cameras and inspect the first `[ACTOR][LOOP_TIMING]` report
plus one saved episode's schema-v2 camera timing. Use the measured skew/age
distribution before deciding whether a hard cross-camera skew threshold is
necessary.
