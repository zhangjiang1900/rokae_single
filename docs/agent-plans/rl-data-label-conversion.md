# Task Ledger: rl-data-label-conversion

## 0. Current Objective
Make both annotation and conversion use the current dynamic `rl_mark.STAGES` contract, including a one-stage `action1/grasp` dataset, without changing EEF action conversion, crop handling, source H5 data, or the historical two-stage behavior.

## 1. Success Criteria
- [x] User-visible behavior: `rl_mark.py <date-dir>` discovers episode H5 files, defaults to `align_camera`, supports choosing `align_joint`, plays synchronized three-camera frames, provides mouse/keyboard seeking, and writes one annotation JSON beside each selected H5.
- [x] User-visible behavior: annotations contain schema/version, source alignment mode and exact H5 filename, frame count/timestamps, and `grasp object` / `place object` start/end frame ranges.
- [x] User-visible behavior: `rl_data_reward_classifer.py <date-dir>` validates every annotation against its source H5 and emits HIL-SERL demo PKLs plus success/failure classifier PKLs for the explicitly selected reward action under a dedicated output directory.
- [x] Tests: focused synthetic H5 tests cover discovery, JSON validation, transition conversion, label-range sampling, ignored boundary gaps, and mixed alignment modes.
- [x] Typecheck / lint: both scripts and tests pass `py_compile` and Ruff; changed files pass whitespace and `git diff --check` checks.
- [x] Build: no ROS or workspace build required because both scripts are offline Python utilities.
- [x] Must not change: robot motion/control, shared memory, existing bags/H5 recordings, existing `record.py`, or action semantics configured by the ROKAE HIL-SERL experiment.
- [x] User-visible behavior: converter accepts `--reward-action {action1,action2}`, defaults to `action2`, and generates classifier PKLs only for the selected action while still generating complete demo trajectories.
- [x] Manifest/tests: derived manifest records the selected action/stage, no unselected classifier directory is emitted, and focused tests cover both selectable actions.
- [x] User-visible behavior: `rl_mark.py` shows existing annotation checkmarks, lets the operator drag camera ROIs on the current frame, choose exactly one classifier camera, and atomically saves `/date-dir/rl_crop.json` independently of episode annotations.
- [x] Data contract: crop JSON declares schema/version, source episode/alignment/frame, raw dimensions, per-camera top/left/height/width, 128×128 output, classifier camera, and full-frame versus ROI mode.
- [x] Conversion safety: `rl_data_reward_classifer.py` requires and validates the date-level crop JSON, applies it to demo and classifier observations, records it in the manifest, and has no silent hard-coded fallback.
- [x] Online consistency: the ROKAE experiment can consume the same crop JSON through an explicit environment variable so policy/classifier training images match actor-time images without altering robot motion semantics.
- [x] Tests: focused tests cover crop schema, bounds rejection, persisted loading, actual ROI application, selected classifier camera, and conversion output/manifest behavior.
- [x] User-visible behavior: `rl_data_reward_classifer.py` accepts any configured annotation action ID and no longer assumes `grasp/place` exist.
- [x] Compatibility: a one-stage `action1/grasp` conversion terminates the demo at the grasp-success start frame; a historical two-stage dataset still defaults to its final `action2/place` stage.
- [x] Tests/real validation: focused unit tests pass and the 49 annotations under `record_data/2026-07-27` validate with `--reward-action action1`.

## 2. Scope
### In scope
- Root-level `rl_mark.py` using existing Tkinter/OpenCV/Pillow/h5py dependencies.
- Root-level `rl_data_reward_classifer.py` (filename follows user request) using current `rokae_grasp` observation/action conventions.
- A versioned JSON annotation schema stored in each episode directory.
- Derived outputs only; source H5 files remain immutable.
- Focused tests with synthetic JPEG H5 fixtures.

### Out of scope
- Live robot control or ROS subscriptions.
- Training classifiers or changing learner/actor code.
- Wiring a multi-stage runtime reward wrapper into `rokae_grasp`.
- Automatic vision-based keyframe detection.

## 3. Plan
### Phase 1: Discovery
- [x] Audit current H5 naming/schema, existing demo converter helpers, available GUI dependencies, and test conventions.

### Phase 2: Implementation
- [x] Implement episode discovery, alignment selection, annotation schema, and interactive three-camera playback in `rl_mark.py`.
- [x] Implement annotation validation, H5 decoding/cropping, demo construction, stage classifier extraction, sharding/output manifest in `rl_data_reward_classifer.py`.

### Phase 3: Verification
- [x] Add synthetic tests and run focused validation.
- [x] Run read-only discovery/annotation audit against `record_data/2026-07-20` without creating labels for the user.

### Phase 4: Cleanup / Handoff
- [x] Review diffs, update documentation in script help/ledger, and provide exact commands.

### Phase 5: Single Reward-Action Selection
- [x] Add explicit `action1/action2` classifier selection with `action2` as the task default.
- [x] Update focused tests, re-run all validation, and provide the exact real-data conversion command.

### Phase 6: Shared Camera ROI Configuration
- [x] Implement date-level crop schema/helpers and interactive GUI ROI selection.
- [x] Require the crop JSON during conversion and propagate its provenance to derived manifests.
- [x] Add opt-in online config loading of the exact same crop JSON and selected classifier camera.
- [x] Extend tests and run synthetic, GUI, environment-config, and real-directory read-only validation without fabricating a real crop.

### Phase 7: Dynamic Stage/Action Conversion
- [x] Make `rl_mark.py` GUI/schema behavior dynamic for one or more configured stages.
- [x] Remove fixed `grasp/place` and `action1/action2` assumptions from the converter.
- [x] Add one-stage converter regression coverage while preserving two-stage coverage.
- [x] Run syntax, focused tests, and real 2026-07-27 validation.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-20 | Store annotations beside each episode as `rl_annotation.json`, referencing the exact source H5 filename and alignment mode. | Prevents mode ambiguity and keeps labels close to immutable source recordings. | Embed labels into H5; infer mode only from directory defaults. |
| 2026-07-20 | Use frame ranges with inclusive start/end indices and explicit stage names (`grasp`, `place`). | Matches the requested workflow and allows stable-state windows rather than one ambiguous boundary frame. | Single keyframe per stage; automatic labeling of every other frame. |
| 2026-07-20 | Superseded: initially derive separate grasp/place classifier datasets with three-way internal labeling: success, failure, ignore. | This established safe stage-specific sampling, but the current single-terminal-reward task should not generate both stages in one run. | One global success/failure label. |
| 2026-07-20 | Keep GUI and converter offline and dependency-light. | Avoids robot safety impact and reuses packages already required by `record.py`/H5 conversion. | ROS-based replay UI; new web framework dependency. |
| 2026-07-20 | Store/display annotation frame numbers as 1-based inclusive indices and declare `frame_index_base: 1`. | Matches the user's 300-frame example ending at frame 300 while preventing silent off-by-one errors in NumPy/H5 conversion. | Implicit or zero-based JSON indices. |
| 2026-07-20 | Define annotated ranges as stable stage-positive windows, not action-execution segments. | Every frame in the range can safely become a positive classifier sample; approach/contact/release boundaries remain negative or ignored. | Treat the entire approach-to-completion action as positive; infer success from an ambiguous endpoint only. |
| 2026-07-20 | Emit one demo PKL per episode and per-episode classifier PKLs under stage/label directories. | Bounds memory, preserves provenance, supports episode-level train/validation splits, and current training loaders accept multiple PKLs. | One multi-gigabyte aggregate PKL. |
| 2026-07-20 | Match the validated current ROKAE convention: BGR 128x128 images, flattened state `[gripper, 7 joints]`, action `[normalized dx,dy,dz,gripper]`, H5 gripper `0=open/1=close`. | Matches online `RokaeEnv` and existing `h5_to_hilserl_demos.py`/focused tests. | Stale `bag_to_h5.py` comment that reverses gripper semantics. |
| 2026-07-20 | Generate exactly one explicitly selected classifier stage per conversion run; default `action2` maps to `place`. | The task has one terminal reward, and mixing grasp/place positives would train the wrong classifier. | Always generate both classifier stages and rely on the operator to choose a subdirectory later. |
| 2026-07-21 | Store one crop config at the recording-date root and require it for all episode conversion. | Fixed cameras share geometry across episodes; a single reviewed ROI prevents per-episode drift and replaces the incorrect hard-coded converter crop. | Per-episode crop JSON; continuing to hard-code Python slices. |
| 2026-07-21 | Keep all three cropped/resized views in transitions but declare exactly one classifier camera in crop JSON. | Policy demos still use three cameras and ReplayBuffer expects their keys, while the reward model only needs one explicitly selected view. | Remove non-classifier cameras from reward transitions and break the environment observation contract. |
| 2026-07-21 | Make online crop loading opt-in via `ROKAE_RL_CROP_CONFIG`; retain current defaults when unset. | The same JSON can align offline and actor-time observations without silently changing existing deployments or robot motion behavior. | Hard-code a historical date path in the experiment config. |
| 2026-07-27 | Resolve reward actions from each validated annotation's configured stage order and default to the final configured action. | Supports arbitrary non-empty stage configurations while preserving the historical two-stage default (`action2/place`). | Keep a fixed `action1/action2` mapping; infer terminal stage independently of the selected reward action. |
| 2026-07-27 | Use the selected reward stage as both classifier positive stage and demo terminal-success stage. | A one-stage task must end its demonstrations at that stage's success boundary, and the classifier and terminal reward must share one task definition. | Continue to hard-code demo termination at `place`, which crashes or produces incorrect demos for one-stage annotations. |

## 5. Important Context
- Relevant files: `record.py`, `bag_to_h5.py`, `src/reinforcement_learning/hil-serl/examples/h5_to_hilserl_demos.py`, `src/reinforcement_learning/hil-serl/examples/make_classifier_data_from_demos.py`, `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/config.py`.
- Related docs: `src/reinforcement_learning/hil-serl/docs/franka_walkthrough.md`.
- Dataset observed read-only: `record_data/2026-07-20` has 50 readable `*_align_camera.h5` files, 17,658 frames, and about 17,608 possible adjacent-frame transitions.
- Known risks: adjacent image samples are highly correlated; labels must be split by episode. `align_joint` repeats camera JPEGs. Existing recordings may be longer than current 300-step online horizon. Current converter default glob still targets legacy `*_align.h5` names.
- Current real-data status: all 49 one-stage annotations under `record_data/2026-07-27` validate successfully, select `align_camera`, and resolve `action1 -> grasp`.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Created durable task ledger and recorded initial schema/safety decisions. | `docs/agent-plans/rl-data-label-conversion.md` | Read `AGENTS.md` and long-task-ledger skill; no production files changed yet. |
| 2 | Audited H5 schemas, current ROKAE config/action conventions, existing offline converters, training loaders, and real date-directory counts. | Read-only inspection | Confirmed 50 camera-aligned episodes; per-file PKLs are accepted; current H5-to-policy convention is 30Hz Cartesian delta with three BGR ROI images. |
| 3 | Implemented offline three-camera annotation GUI, mouse seek/timeline, playback, alignment selector, episode navigation, 1-based range controls, atomic versioned JSON writes, and headless listing mode. | `rl_mark.py` | `py_compile` passed; `--list-only` discovered all 50 real camera-aligned and all 50 joint-aligned episodes with correct ~30/~50Hz summaries; diff check passed. |
| 4 | Implemented mixed-alignment JSON discovery/validation, 30Hz demo resampling, current Cartesian-delta observation/action conversion, per-episode PKLs, stage-specific positive/pre-stage-negative sampling, provenance metadata, and manifest/checksum output. | `rl_data_reward_classifer.py` | `py_compile` and help smoke passed; real directory correctly failed closed with an explicit list of all 50 missing annotations; diff check passed. |
| 5 | Added synthetic camera/joint-aligned H5 fixtures and tests for discovery, 1-based ranges, source/overlap rejection, demo terminal semantics, two-stage sampling, boundary gaps, and missing annotations. | `tests/test_rl_data_tools.py` | Four focused unit tests passed. |
| 6 | Completed cleanup and real-data read-only verification. Removed one unused import and verified the recorded gripper transitions against real frames (`0=open`, `1=close`). | `rl_data_reward_classifer.py`, ledger | Ruff, `py_compile`, whitespace scan, and diff check passed. Both alignments discover 50 episodes; GUI smoke stayed live for the timeout; converter reports 50 missing annotations; source annotation count remains zero. |
| 7 | Added `--reward-action {action1,action2}` selection, defaulted it to `action2/place`, limited each conversion to the selected classifier stage, and recorded the mapping in the manifest. Updated tests to prove action2 emits no grasp directory and action1 emits no place directory. | `rl_data_reward_classifer.py`, `tests/test_rl_data_tools.py`, ledger | Four tests, Ruff, `py_compile`, whitespace scan, and diff check passed. All 50 real annotations validate; default 10 Hz action2 selection yields 970 success and 2,910 failure refs without writing PKLs. |
| 8 | Added a versioned date-level crop schema plus GUI controls for selecting one classifier camera, editing each camera ROI by mouse drag on the current raw frame, restoring full-frame mode, showing ROI overlays/status, and atomically saving `rl_crop.json` independently of episode annotations. | `rl_mark.py`, ledger | `py_compile`, Ruff, and `git diff --check` passed. Existing episode checkmark behavior remains unchanged. |
| 9 | Removed all converter hard-coded crops. Conversion and validate-only now require a validated crop JSON, verify its reference H5 and raw dimensions, apply its ROIs to all observations, and record the full config/path plus selected classifier camera in the manifest. | `rl_data_reward_classifer.py`, ledger | Synthetic conversion tests, `py_compile`, Ruff, and diff checks passed. Real directory fails closed because no `rl_crop.json` has been saved yet. |
| 10 | Added opt-in online loading through `ROKAE_RL_CROP_CONFIG`; the environment creates exact ROI functions and the trainer selects the JSON's single classifier camera, with strict schema and live-frame-size checks. Added tests for online/offline ROI agreement and fail-closed dimensions. | `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/config.py`, `tests/test_rl_data_tools.py`, ledger | Eight unit tests passed. GUI remained live under an 8-second Xvfb smoke test; real listing found all 50 annotations and correctly reported the missing crop JSON. |
| 11 | Made `rl_mark.py` stage controls, validation, colors, and timeline dynamic; began replacing fixed converter mappings with annotation-derived action/stage definitions. | `rl_mark.py`, `rl_data_reward_classifer.py`, `tests/test_rl_data_tools.py`, ledger | Dynamic one-stage/three-stage annotation smoke checks and five `RLMarkSchemaTest` cases passed before converter validation. |
| 12 | Completed annotation-derived reward-action resolution, dynamic validation output/events/manifest fields, and selected-stage demo termination/classifier generation. Added a one-stage conversion regression while retaining the original two-stage case. | `rl_data_reward_classifer.py`, `tests/test_rl_data_tools.py`, ledger | All 15 focused tests passed after sourcing ROS/HIL-SERL paths; `py_compile` passed; real `--validate-only` accepted 49/49 one-stage annotations. |
| 13 | Ran the user's full one-stage conversion and checked the generated manifest. | `record_data/2026-07-27/rl_derived/2026-07-27_14-48-08/` | Conversion completed: 49 episodes, 6,830 demo transitions, 631 grasp-success and 1,893 grasp-failure classifier samples, zero dropped/clipped transitions. Manifest resolves `action1 -> grasp` and classifier camera `right`. |

## 7. Validation Commands
```bash
python3 -m py_compile rl_mark.py rl_data_reward_classifer.py tests/test_rl_data_tools.py
python3 -m unittest -v tests.test_rl_data_tools
ruff check rl_mark.py rl_data_reward_classifer.py tests/test_rl_data_tools.py
python3 rl_mark.py record_data/2026-07-20 --list-only
python3 rl_mark.py record_data/2026-07-20 --alignment align_joint --list-only
python3 rl_data_reward_classifer.py record_data/2026-07-20 --validate-only
python3 rl_data_reward_classifer.py record_data/2026-07-20 --reward-action action2
python3 rl_data_reward_classifer.py record_data/2026-07-27 --reward-action action1 --validate-only
rg -n '[ \t]+$' rl_mark.py rl_data_reward_classifer.py tests/test_rl_data_tools.py docs/agent-plans/rl-data-label-conversion.md
git diff --check -- rl_mark.py rl_data_reward_classifer.py tests/test_rl_data_tools.py docs/agent-plans/rl-data-label-conversion.md
```

## 8. Open Questions / Blockers
- [x] No implementation blocker. Default extraction treats frames strictly before a stage's positive range as failure for that stage, while excluding a configurable boundary gap and semantically irrelevant post-stage frames.
- [x] Each conversion selects one configured terminal action/stage; the current dataset uses `action1/grasp`, while historical two-stage annotations still default to `action2/place`.

## 9. Next Step
Operator can inspect/replay the generated one-stage demos under `record_data/2026-07-27/rl_derived/2026-07-27_14-48-08/demo`, then point the next learner run at that derived dataset.

## 10. Final Validation (2026-07-21)
- `python3 -m py_compile ...`: passed for both tools, tests, and online experiment config.
- `ruff check ...`: passed for all changed Python files.
- `python3 -m unittest -v tests.test_rl_data_tools`: 8/8 passed, including online/offline crop agreement.
- Xvfb GUI smoke: remained live for the expected 8-second timeout without traceback.
- Real read-only listing: 50 `align_camera` episodes, existing annotations still marked, and no real `rl_crop.json` fabricated.
- Real fail-closed check: converter exits 2 until the operator saves the required crop JSON.
- Whitespace scan and `git diff --check`: passed.

## 11. Final Validation (2026-07-27 Dynamic Stages)
- `python -m py_compile rl_mark.py rl_data_reward_classifer.py tests/test_rl_data_tools.py`: passed.
- Focused ROS/HIL-SERL test environment: 15/15 `test_rl_data_tools` tests passed.
- `ruff check rl_mark.py rl_data_reward_classifer.py tests/test_rl_data_tools.py`: passed.
- `python rl_data_reward_classifer.py record_data/2026-07-27 --reward-action action1 --validate-only`: passed with 49/49 annotations.
- Full conversion: completed successfully at `record_data/2026-07-27/rl_derived/2026-07-27_14-48-08`.
- Manifest audit: `action1/grasp`, right classifier camera, 6,830 demos, no dropped or clipped transitions.
