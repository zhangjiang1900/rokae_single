# Task Ledger: Actor live reward crop

## 0. Current Objective
Add one optional Actor-start workflow that captures the live reward-classifier
camera, lets the operator draw a new ROI, saves a standalone `rl_crop.json`
compatible file, and uses it for that Actor run.

## 1. Success Criteria
- [x] User-visible behavior: real Actor startup asks whether to select a new
  live reward crop; `y` opens a mouse ROI window and `n` uses the existing crop.
- [x] User-visible behavior: a selected crop is saved below
  `bottle_insertion/train_record_data/crop_configs/` and remains after exit.
- [x] User-visible behavior: the selected JSON is exported through
  `ROKAE_RL_CROP_CONFIG` before task config/environment import.
- [x] User-visible behavior: Actor/Learner preflight accepts whichever
  `classifier_camera` is selected by the active crop JSON instead of requiring
  `left`.
- [x] Tests: JSON update preserves head/right and changes only the classifier
  camera ROI while remaining compatible with `rl_mark.py`.
- [x] Typecheck / lint: helper compiles and `run_actor.sh` passes `bash -n`.
- [x] Must not change: Actor loop, demo normalization/files, reward model,
  LB/A/B/X, Home/ServoL, or training. The later user-authorized rotation change
  is isolated to a simple online maximum in bottle `config.py`.

## 2. Scope
### In scope
- One small live-camera ROI helper.
- One startup hook in bottle `run_actor.sh`.
- One focused pure JSON test.

### Out of scope
- Retraining the reward classifier.
- Changing the demo date-level `record_data/2026-07-20/rl_crop.json`.
- Changing demo/checkpoint action normalization, translation execution, robot
  ownership, or learner behavior.
- Cropping more than the configured reward-classifier camera.

## 3. Plan
### Phase 1: Discovery
- [x] Confirm crop configuration is loaded at task-config import time.
- [x] Confirm Actor cameras use ROS compressed topics and BEST_EFFORT QoS.
- [x] Confirm `rl_mark.py` schema can carry additional runtime provenance.

### Phase 2: Implementation
- [x] Add live frame capture, OpenCV ROI selection, validated JSON cloning, and
  atomic save.
- [x] Add the real-Actor-only y/n startup hook after read-only preflight and
  before the real task config/environment process imports.

### Phase 3: Verification
- [x] Run pure config update test.
- [x] Run Python compilation, shell syntax, and non-interactive Actor preflight.

### Phase 4: Cleanup / Handoff
- [x] Review the exact file set and document operator behavior.

### Phase 5: Dynamic classifier camera
- [x] Replace hard-coded `["left"]` preflight assertions with checks against
  the active crop JSON in Actor and Learner.
- [x] Verify selector topic mapping and both shell preflights.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-23 | Select only the existing `classifier_camera` and copy the other camera entries unchanged. | The request targets reward recognition and asks for one minimal change. | Three-camera crop editor or changes inside the Actor loop. |
| 2026-07-23 | Clone the demo crop JSON to a new Actor-run JSON rather than overwrite it. | Demo preprocessing provenance must remain stable and the live crop must survive independently. | Overwriting `/record_data/2026-07-20/rl_crop.json`. |
| 2026-07-23 | Treat the active crop JSON's `classifier_camera` as the single source of truth for selector and startup preflights. | Reward view may be head, left, or right; hard-coding left prevents valid configurations. | Adding a second independent camera setting. |

## 5. Important Context
- Relevant files: bottle `run_actor.sh`, new live crop helper, `rl_mark.py`.
- Current classifier camera is `left`.
- `EnvConfig.IMAGE_CROP` also preprocesses the selected camera for Policy
  observations, so the saved online trajectory naturally contains the selected
  crop.
- Known risk: changing the crop cannot compensate for a reward model whose
  visual distribution has changed too far; this feature does not retrain it.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Scoped a startup-only crop workflow and confirmed the existing schema/load order. | No runtime files changed. | Source inspection complete. |
| 2 | Added live BEST_EFFORT compressed-image capture, mouse ROI selection, schema-preserving JSON clone, runtime provenance, and atomic save. | bottle `select_actor_crop.py`. | Two focused pure tests passed; Python compilation passed. |
| 3 | Added a real-Actor-only y/n prompt. `y` saves and exports a run-specific crop; `n` preserves the existing config; preflight remains non-interactive. | bottle `run_actor.sh`. | `bash -n` and `PREFLIGHT_ONLY=1` passed. |
| 4 | Removed hard-coded left-camera startup assumptions. Selector, Actor, and Learner now use the active JSON's `classifier_camera`; startup reporting is dynamic. | bottle selector, Actor/Learner scripts, focused test. | Three selector tests, both shell syntax checks, and both preflights passed. |
| 5 | Resolved the reported 25-vs-20 rotation assertion by restoring the demo normalization contract to 25 deg/s and expressing 20 deg/s only as the bottle online execution cap. | bottle action contract/config and Actor reporting. | Learner accepted all 50 existing demos; Actor reported 25 deg/s normalization and 20 deg/s execution cap; focused contract test passed. |

## 7. Validation Commands
```bash
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
source /home/zj/anaconda3/etc/profile.d/conda.sh
conda activate hilserl
python -m unittest tests.test_actor_live_crop
python -m py_compile \
  src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/select_actor_crop.py
bash -n \
  src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_actor.sh
PREFLIGHT_ONLY=1 bash \
  src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_actor.sh
```

## 8. Open Questions / Blockers
- [ ] Live ROS camera and mouse interaction require the user's real runtime and
  cannot be exercised by unit tests.

## 9. Next Step
Start the real Actor, choose `y`, and verify the ROI window opens for the
camera named by the active crop JSON.
