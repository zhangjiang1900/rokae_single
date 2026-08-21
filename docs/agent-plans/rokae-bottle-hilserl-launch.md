# Task Ledger: rokae-bottle-hilserl-launch

## 0. Current Objective
Prepare the `bottle_insertion` learner/actor launchers for the current 49-episode grasp-only v6 EEF dataset: validate Demo counts dynamically from its manifest, declare the expected annotation action/stage in `config.py`, and require a closed gripper at reward time.

## 1. Success Criteria
- [x] Confirm the reward run loaded the shared crop and trained `encoder_left`.
- [x] Confirm a complete `checkpoint_150` exists and can be restored.
- [x] Report training-data classifier scores without claiming held-out generalization.
- [x] `bottle_insertion` is independently available in `CONFIG_MAPPING` without importing Franka-only dependencies.
- [x] `bottle_insertion` reuses the validated ROKAE observation/action/reset implementation and does not retain Franka/RAM interfaces.
- [x] `run_learner.sh` discovers all converted demo PKLs, exports the shared crop/classifier paths, and launches `train_rlpd.py --learner` with an explicit RL checkpoint directory.
- [x] `run_actor.sh` exports the same crop/classifier paths and launches `train_rlpd.py --actor` with an explicit learner IP and motion acknowledgement.
- [x] Both scripts support a hardware-free preflight that verifies config mapping, fake-env spaces, classifier restoration, and (for learner) demo compatibility.
- [x] No robot motion limits, shared-memory layouts, or action semantics are changed.
- [x] Learner preflight accepts any internally consistent positive Demo count instead of hard-coding one historical dataset size.
- [x] Learner preflight requires the manifest reward action/stage to match task values declared in `bottle_insertion/config.py`.
- [x] The grasp task requires gripper closed and does not require gripper open; actor/learner preflight reports this configured gate dynamically.
- [x] The 2026-07-27 v6 dataset and right-camera classifier pass hardware-free learner/actor preflight.

## 2. Scope

### In scope
- `examples/experiments/bottle_insertion/config.py`
- `examples/experiments/bottle_insertion/run_actor.sh`
- `examples/experiments/bottle_insertion/run_learner.sh`
- Minimal mapping/config indirection needed to reuse `rokae_grasp` safely.

### Out of scope
- Executing a real actor or commanding robot motion.
- Changing ROKAE home pose, Cartesian scales, servo behavior, or reset semantics.
- Declaring classifier generalization without an episode-held-out set and hard negatives.
- Reusing the current Franka `bottle_insertion/wrapper.py`; it remains historical and unreferenced.
- Starting/resuming an RL checkpoint or commanding robot motion during validation.

## 3. Plan
- [x] Audit checkpoint/log, classifier metrics, environment spaces, mapping, walkthrough, demos, and current launch scripts.
- [x] Port bottle experiment configuration through ROKAE inheritance and mapping.
- [x] Implement robust actor/learner scripts and preflight mode.
- [x] Validate shell syntax, fake environment, classifier restore, demo shapes, and CLI construction.
- [x] Record handoff commands and remaining real-robot risks.
- [x] Replace historical fixed-count checks with manifest-internal consistency checks.
- [x] Centralize expected annotation action/stage and grasp gripper gate in `config.py`.
- [x] Update both launch preflights and run hardware-free validation with the new paths.

## 4. Decisions
| Date | Decision | Reason |
|---|---|---|
| 2026-07-21 | Reuse the verified `rokae_grasp` EnvConfig/TrainConfig contract for the initial bottle experiment. | Current converted demos are 4D Cartesian xyz delta + learned gripper with `[gripper, 7 joints]` state; the copied Franka RAM config expects incompatible hardware, state, and action semantics. |
| 2026-07-21 | Do not port Franka TARGET_POSE/GRASP_POSE or compliance settings. | Those values are robot-specific and changing ROKAE motion/reset behavior without calibration would be unsafe. |
| 2026-07-21 | Require explicit actor motion acknowledgement; preflight remains hardware-free. | Prevents accidentally starting real shared-memory Cartesian control while validating paths/configuration. |
| 2026-07-27 | Derive Demo size from the selected manifest and validate its internal totals instead of comparing against a historical constant. | Valid Demo episode/transition counts change as annotations and terminal stages change. |
| 2026-07-27 | Declare `action1/grasp` and a three-state gripper gate in the bottle task config: `-1=visual-only`, `0=open`, `1=closed`; use `1` now. | The new classifier positives are grasp-complete states with the recorded gripper closed, while future visual-only tasks need one explicit no-gate value. |

## 5. Important Context
- Training log loaded `classifier_camera=left` and initialized `encoder_left`.
- `examples/classifier_ckpt/checkpoint_150` was written at 10:11:40 and is ~31 MB; metadata contains `encoder_left`.
- Training-data evaluation at threshold 0.95: TP=958, TN=2907, FP=3, FN=12, accuracy=0.9961. This is not held-out validation.
- The current classifier negatives are mostly pre-place states from successful episodes, not diverse misplaced-object hard negatives.
- Converted data: 50 demo PKLs, 14,857 transitions; all observations/actions match fake ROKAE env spaces.
- Current converted data: `record_data/2026-07-27/rl_derived/2026-07-27_15-11-58`, 49 Demo PKLs, 6,830 v6 EEF transitions, `action1/grasp`, classifier camera `right`.
- Current copied bottle config imports `franka_env`/`RAMEnv` and is unavailable on the ROKAE-only mapping path.

## 6. Validation Commands
```bash
bash -n examples/experiments/bottle_insertion/run_actor.sh
bash -n examples/experiments/bottle_insertion/run_learner.sh
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/run_learner.sh
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/run_actor.sh
python -m py_compile examples/experiments/bottle_insertion/config.py examples/experiments/mappings.py
ruff check examples/experiments/bottle_insertion/config.py examples/experiments/mappings.py
```

## 7. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Audited the corrected classifier run, restored checkpoint, measured training-data scores, and found the bottle config's Franka/ROKAE incompatibility. | Read-only | Checkpoint restore passed; score report completed; fake ROKAE env reports state `(1,8)`, images `(1,128,128,3)`, action `(4,)`. |
| 2 | Replaced the copied Franka bottle config with a thin ROKAE specialization, made the environment class overridable without changing base behavior, added an explicit classifier-checkpoint environment path, and mapped bottle independently from optional Franka tasks. | `bottle_insertion/config.py`, `rokae_grasp/config.py`, `experiments/mappings.py` | PyCompile and Ruff passed; mapping creates a ROKAE fake env with the expected spaces. |
| 3 | Implemented learner/actor launch scripts with pinned crop/classifier/demo/checkpoint paths, environment setup, classifier restore, demo shape checks, CPU-only fake preflight, and an explicit real-motion acknowledgement for actor. | `bottle_insertion/run_actor.sh`, `bottle_insertion/run_learner.sh` | `bash -n` passed; both preflights passed without creating `first_run` or a live robot environment. |
| 4 | Corrected the diagnostic evaluator's ROKAE gripper index and completed final validation. | `eval_reward_classifier.py`, ledger | Training-set metric unchanged at 0.9961; place-positive samples are gripper-open as expected, so runtime must remain visual-only. PyCompile, Ruff, 8 unit tests, shell syntax, whitespace/diff checks, and both fake preflights passed. |
| 5 | Replaced historical Demo-size constants with positive/internal manifest checks, including episode-detail sums, selected file count, source/demo equality, zero dropped/clipped transitions, and per-episode terminal action/stage agreement. | `bottle_insertion/run_learner.sh` | Current 49-file manifest passed dynamically with 6,830 transitions; learner preflight completed without starting the server. |
| 6 | Centralized `action1/grasp` and a `-1/0/1` reward-gripper state in task config; set current grasp task to closed and made actor/learner preflight report the effective gate. | `bottle_insertion/config.py`, `run_actor.sh`, `run_learner.sh`, `tests/test_rl_data_tools.py` | Nine focused conversion/contract tests passed; `-1 -> (False,False)`, `0 -> (True,False)`, `1 -> (False,True)` covered; actor preflight reports `right+gripper_closed`. |
| 7 | Removed the stale `600`-step launcher assertion and made episode reporting dynamic from `MAX_EPISODE_LENGTH`; learner now also rejects a manifest whose longest Demo exceeds that configured limit. Updated the contradictory config comment. | `bottle_insertion/config.py`, `run_actor.sh`, `run_learner.sh` | Current config reports 300 steps/10 seconds; longest Demo is 230 steps. Both hardware-free preflights passed. |

## 8. Open Questions / Blockers
- Held-out classifier generalization remains unmeasured; this does not block preparing scripts but blocks calling the reward production-safe.
- Threshold 0.95 still gives three false positives on the training data. Inspect/augment these episodes and add misplaced-object hard negatives before unsupervised real-robot runs.

## 9. Next Step
Operator can start a fresh v6 grasp learner with the validated 2026-07-27 Demo/crop/classifier paths. Use a new checkpoint directory; do not resume the historical v4 checkpoint.

## 10. Final Validation (2026-07-21)
- Reward checkpoint: `checkpoint_150`, ~31 MB, metadata uses `encoder_left`; restore passed.
- Training-data scores at threshold 0.95: TP=958, TN=2907, FP=3, FN=12, accuracy=0.9961.
- Bottle fake env: state `(1,8)`, three image keys `(1,128,128,3)`, action `(4,)`, classifier `left`.
- Learner preflight: discovered 50 demos; first file has 368 compatible transitions; classifier restore passed.
- Actor preflight: classifier/crop/spaces passed; no live ROKAE env created.
- `python -m py_compile`, Ruff, 8 focused unit tests, `bash -n`, whitespace and diff checks passed. ShellCheck is not installed.
- No `first_run` directory was created and no robot command was issued.

## 11. Final Validation (2026-07-27 Grasp Contract)
- Learner hardware-free preflight: passed with 49 Demo files, 6,830 dynamic transitions, `action1/grasp`, right classifier, closed-gripper gate, and zero dropped/clipped transitions.
- Learner episode check: current 300-step/10-second limit covers the longest selected Demo at 230 transitions.
- Actor hardware-free preflight: passed with `right+gripper_closed`, v6 EEF action contract, 30 Hz camera anchor, dynamic 300-step/10-second episode reporting, and no live robot environment.
- `bash -n` passed for both launch scripts.
- PyCompile and Ruff passed for task config and focused tests.
- Nine focused `RLDataConversionTest` tests passed, including all three gripper-gate states.
- No learner, actor, checkpoint archive, or robot motion was started.
