# Task Ledger: bottle-policy-camera-selection

## 0. Current Objective
Add one Bottle `config.py` option that selects which of the three ROKAE
cameras feed the Policy, while keeping Demo, Actor, Learner, and reward
classifier camera requirements internally consistent.

## 1. Success Criteria
- [x] `config.py` exposes an ordered Policy camera selection such as
  `("head", "left")`.
- [x] Only the selected cameras become SAC visual encoder inputs.
- [x] Offline Demo loading and online Actor observations satisfy the same
  selected Policy image schema.
- [x] A reward-classifier-only camera remains available when it is not a
  Policy input, or startup fails with an actionable incompatibility message.
- [x] Learner and Actor preflight print the Policy and classifier camera sets.
- [x] Focused tests cover three-camera and configured-subset Policy schemas.
- [x] No camera publisher, ROS topic, robot motion, reward checkpoint, or
  unrelated code is changed.

## 2. Scope
### In scope
- Bottle Policy camera configuration.
- Environment/observation schema selection where required.
- Demo converter camera keys and manifest metadata.
- Learner/Actor preflight validation and tests.

### Out of scope
- Camera calibration, crop coordinates, topics, FPS, or image color order.
- Training a new reward classifier.
- Changing the current `right` reward classifier checkpoint.
- Robot motion or safety-limit changes.

## 3. Plan
### Phase 1: Discovery
- [x] Trace camera keys through Bottle config, environment wrappers, replay
  buffer, agent creation, reward classifier, converter, and preflight.

### Phase 2: Implementation
- [x] Define and validate ordered Policy camera keys in Bottle config.
- [x] Keep the minimum required acquisition union of Policy and classifier
  cameras.
- [x] Make launch preflights camera-selection aware. The converter intentionally
  retains all available views so the same Demo dataset can support another
  configured subset without regeneration.

### Phase 3: Verification
- [x] Add configured-subset, three-camera, and dataset-schema tests.
- [x] Run Python compile, RL data, environment, and launcher preflight tests.

### Phase 4: Handoff
- [x] Explain whether existing v7 Demo/checkpoint can be reused and give exact
  regeneration/start commands if a new schema is required.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-27 | Separate Policy camera keys from reward classifier camera keys during discovery. | The current reward classifier uses `right`; selecting only `head,left` for SAC must not silently disable rewards. | Assuming every acquired camera must be a Policy encoder input. |
| 2026-07-27 | Keep all three physical cameras in the raw ROKAE environment, run the reward wrapper on the full observation, then apply an outer Policy observation filter. | The classifier can continue using `right`, while the SAC/replay schema contains only `state,head,left`; this also avoids storing a classifier-only image twice as a non-pixel replay field. | Removing `right` from `EnvConfig.CAMERAS`, which would break the current reward classifier; changing only `image_keys`, which would leave an inefficient extra replay field. |
| 2026-07-27 | Keep all three views in converted Demo PKLs and select the configured subset while loading into the filtered replay schema. | One converted dataset can support different Policy camera subsets without regeneration; extra Demo dictionary keys are ignored by the replay schema. | Physically deleting unselected views during conversion, which would couple one Demo dataset to one camera experiment. |
| 2026-07-27 | Derive the default checkpoint directory suffix from the literal ordered camera tuple. | Camera count and order change the neural input contract; a different automatic path prevents accidental restoration of a differently configured checkpoint. | A fixed `head_left` suffix, which became stale as soon as the user changed the option to `head,right`. |

## 5. Important Context
- Current Bottle Policy image keys come from its own
  `POLICY_CAMERA_KEYS`; the live user setting is `("head", "right")`.
- Current crop selects `classifier_camera=right`.
- Current v7 Demo PKLs contain all three camera arrays.
- Relevant files:
  - `examples/experiments/bottle_insertion/config.py`
  - `examples/experiments/rokae_grasp/config.py`
  - `serl_robot_infra/rokae_env/rokae_env.py`
  - `serl_launcher` replay buffer and agent construction
  - `rl_data_reward_classifer.py`
  - `run_learner.sh`, `run_actor.sh`

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Created camera-selection task ledger. | `docs/agent-plans/bottle-policy-camera-selection.md` | Discovery pending. |
| 2 | Traced the camera path and selected the outer observation-filter design. | No production files yet. | `EncodingWrapper` reads only `image_keys`; replay insertion follows its filtered observation-space keys; reward wrapper executes before the proposed outer filter. |
| 3 | Added validated `POLICY_CAMERA_KEYS`, retained all three raw acquisition cameras, and filtered the outer Policy observation schema. The user subsequently set the option to `("head","right")`; no user edit was overwritten. | `bottle_insertion/config.py` | Fake environment exposes only `state` plus the selected tuple; raw environment still acquires `head,left,right`; classifier key remains `right` with the current crop. |
| 4 | Made Actor/Learner/BC/DAgger preflights read configured Policy camera keys and made the default SAC checkpoint suffix dynamic. | `run_actor.sh`, `run_learner.sh`, `train_bc.sh`, `train_dagger.sh`, `runtime_logging.sh` | Actor and Learner preflights pass and report Policy, acquisition, Demo-available, and classifier cameras separately; current default ends in `head_right_run_01`. |
| 5 | Added focused selection and validation tests. | `serl_robot_infra/tests/test_rokae_env_reset.py` | Configured-subset, validation, and all-three-camera tests pass. |
| 6 | Made online trajectory provenance list the actual configured Policy camera keys. | `examples/train_rlpd.py`, `test_train_rlpd_safety.py` | Online-record tests pass. |
| 7 | Inserted an existing three-view v7 Demo row into the configured-camera replay buffer. | No file changes. | Source keys were `state,head,left,right`; sampled keys were exactly `state,head,right` for the current option. |

## 7. Validation Commands
```bash
python -m unittest -v tests.test_rl_data_tools

cd src/reinforcement_learning/hil-serl
python -m unittest -v serl_robot_infra.tests.test_rokae_env_reset
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/run_learner.sh --debug
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/run_actor.sh
```

Validation results:
- Python compile and shell syntax checks passed.
- Three camera-selection unit tests passed.
- Online-record focused tests passed.
- `tests.test_online_trajectory_tools` and `tests.test_actor_live_crop`:
  9/9 passed.
- Actor and Learner `PREFLIGHT_ONLY=1` passed with current
  `policy_cameras=head+right`, `classifier=right`, and all three acquisition
  cameras.
- `tests.test_rl_data_tools`: 15/16 passed; the one unrelated failure expects
  the former 10 deg/s rotation cap, while the concurrently edited Bottle
  config currently sets 100 deg/s.

## 8. Open Questions / Blockers
- [x] Confirm replay behavior: Demo rows may contain extra classifier-only
  images, but every key required by the filtered Policy schema must be present.

## 9. Next Step
Implementation and validation are complete. Start Learner and Actor with the
same configured camera tuple and a fresh camera-tagged SAC checkpoint.
