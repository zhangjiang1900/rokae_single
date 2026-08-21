# Task Ledger: record-h5-timeline-alignment

## 0. Current Objective
Add a sparse terminal `reward` dataset to every generated H5 view: all rows are `0` except the final row `1`, aligned to each file's own primary sample timeline.

## 1. Success Criteria
- [x] User-visible behavior: one recording produces `<name>_normalize.h5`, `<name>_align_camera.h5`, and `<name>_align_joint.h5`.
- [x] `normalize` preserves each decoded Bag stream on its own timestamps without resampling.
- [x] `align_camera` uses the actual camera timestamp grid and aligns every other stream onto it.
- [x] `align_joint` uses the actual joint timestamp grid and aligns every other stream onto it; lower-rate camera frames may repeat.
- [x] `joints/action/*` comes from the recorded command (`dc.armIn` path / `q_exp`), and `joints/state/*` comes from feedback (`dc.armOut` path / `q`); no `action[t] = state[t+1]` substitution.
- [x] Quality reporting distinguishes exact adjacent repeats from physical stopping and uses units/tolerances appropriate to each field.
- [x] Existing Bag recording start/stop and ROS topics are unchanged.
- [x] Tests: focused synthetic timeline/field-mapping tests pass and the latest Bag converts successfully.
- [x] Typecheck / lint: Python compilation and focused checks pass.
- [x] Build: the affected `system` C++ target builds successfully.
- [x] Must not change: robot control, shared-memory layout, Bag contents, camera publication, hardware/SDK code.
- [x] `record.py` reports JOINT/CARTESIAN from live `/system_vr/get_info` telemetry instead of remaining `detecting`.
- [x] Cartesian recordings keep `joints/action/arm/position` as the actual (zero/unused) joint command and use `joints/action/end/*` as the primary action.
- [x] None of the three generated H5 variants contains the redundant `joints/end_topic_backup` group.
- [x] `replay_h5_rokae.py` defaults to metadata-driven action-space selection, while an explicit mode remains available as an override.
- [x] Every generated H5 contains a one-dimensional float `reward` dataset whose length equals its primary sample count.
- [x] `reward[-1] == 1` and every preceding value is `0`; empty outputs remain an empty reward array.
- [x] `align_camera` reward follows root camera-master `timestamp`; `align_joint` follows root joint-master `timestamp`; `normalize` follows `joints/timestamp`.

## 2. Scope
### In scope
- `record.py`, `bag_to_h5.py`, H5 quality reporting code, and focused tests/tooling required for these outputs.
- Analysis of `record_data/2026-07-19/17_22_24`.

### Out of scope
- ROS Bag recorder semantics and source topics, robot servo/control behavior, camera drivers, existing recorded Bag mutation.

## 3. Plan
### Phase 1: Discovery
- [x] Measure latest Bag/H5 counts, timestamps, adjacent deltas, and current quality-rule behavior.
- [x] Trace command (`q_exp`) and feedback (`q`) from shared memory through SystemInfo, DriverPVT, Bag, and H5.
- [x] Trace current `record.py` and `bag_to_h5.py` output naming/alignment call graph.

### Phase 2: Implementation
- [x] Remove state-next action substitution and preserve true recorded command/action.
- [x] Implement explicit native camera and native joint master grids.
- [x] Emit the three requested H5 filenames and update quality output labels.
- [x] Correct stop/repeat metrics and add focused regression tests.

### Phase 3: Verification
- [x] Run Python syntax/tests.
- [x] Convert the latest Bag to a temporary output directory and inspect H5 schema/counts/timestamps/mappings.
- [x] Confirm original Bag hashes/counts are unchanged.

### Phase 4: Cleanup / Handoff
- [x] Review diff for unrelated changes and document migration/usage.

### Phase 5: Servo-mode/schema/replay follow-up
- [x] Inspect the fresh Cartesian recording and confirm its action datasets and metadata.
- [x] Replace the unreliable ROS parameter-service mode probe with SystemInfo telemetry.
- [x] Remove `joints/end_topic_backup` from normalize/camera/joint H5 writers and metadata.
- [x] Add metadata-driven automatic replay action-space selection and focused regression tests.
- [x] Regenerate and validate all three H5 variants from the unchanged fresh Bag.

### Phase 6: Terminal reward
- [x] Confirm no existing repository H5 reward-path convention conflicts with the requested singular `reward` name.
- [x] Write terminal reward against each output's returned primary frame count.
- [x] Record reward semantics/timeline in metadata and add focused tests.
- [x] Validate regeneration on an available immutable real Bag; the operator intentionally deleted `09_27_46` and will record new episodes instead.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-19 | Keep Bag recording untouched | The Bag is the immutable source-of-truth interval requested by the user | Throttling or rewriting Bag topics |
| 2026-07-19 | Keep SDK/control receive rates out of scope | H5 resampling must not affect robot control safety | Changing arm/SDK timing |
| 2026-07-19 | Define repeat and stationary separately, and make stationary timestamp-aware | Existing repeat uses near-exact equality while stop uses `<0.1 deg per frame`; at 50 Hz that incorrectly labels every motion below 5 deg/s as stopped | Keep the frame-delta threshold; remove quality reporting entirely |
| 2026-07-19 | Correct `system_node_vr` telemetry sources without changing control | Latest Cartesian Bag has `q_exp` behaving like next feedback and zero expected TCP; H5 cannot reconstruct `dc.armIn` after the fact | Pretend raw `q_exp` is the Cartesian action; keep `action=state[t+1]` |
| 2026-07-19 | Use each complete native master timeline, never a synthetic or overlap-trimmed grid | The requested camera/joint outputs must retain all 206 camera-master or all 343 joint-master frames; nearest-neighbor edge samples remain auditable through `source_timestamp` | Synthetic 30/50 Hz grids; trimming both ends to common overlap |
| 2026-07-20 | Treat Cartesian `action/arm` zeros as semantic data, not missing data | Cartesian control writes `dc.armIn.left_arm_cart`; the joint command field is intentionally unused | Fabricating joint actions from state or IK |
| 2026-07-20 | Remove `joints/end_topic_backup` from generated H5 | Its original `/sampler/end_pos` content is already represented under `joints/{state,action}/end`, while the immutable Bag remains the raw source | Keeping a second ambiguous copy in every H5 |
| 2026-07-20 | Detect servo mode from `/system_vr/get_info.ctrl_mode` (`4=joint`, `5=cartesian`) | This live stream is already published at 50 Hz and the parameter-service future was observed to remain pending in the GUI | Continuing the async parameter poll |
| 2026-07-20 | Replay defaults to metadata-driven `auto`, with dataset fallback only for legacy files | Both joint and Cartesian H5 contain `action/end`; dataset existence alone is ambiguous, while `primary_action_space` records the intended command contract | Hard-coded Cartesian default; choosing solely from end-pose existence |
| 2026-07-20 | Store reward at root path `reward` as float32 shape `(N,)` | The operator requested one simple reward aligned row-for-row with each H5 view; no conflicting local H5 convention exists | Nested reward groups or fabricating per-stream reward copies |
| 2026-07-20 | Normalize reward follows `joints/timestamp`; aligned rewards follow root `timestamp` | Normalize intentionally has no shared root timeline, while its returned frame count is the robot action/state count | Aligning normalize reward to an arbitrary camera stream |

## 5. Important Context
- Relevant files: `record.py`, `bag_to_h5.py`, `record_data/2026-07-19/17_22_24/`.
- Related ledger: `docs/agent-plans/replay-h5-command-space.md` may contain prior action/state decisions and must be read during discovery.
- Known risks: nearest-neighbor alignment can cross episode boundaries or conceal stale samples unless the common time interval and tie behavior are explicit.
- Current working tree is dirty; preserve unrelated user changes.
- Latest Bag: 6.855 s, PVT/end 343 frames (~50 Hz), each RGB camera 206 frames (~30 Hz); normalize has 343 joint rows and current camera align has 205 rows.
- Latest quality rule result `stop=98.5%` is caused by `<0.1 deg/frame`; timestamp-aware `<0.1 deg/s` gives about 53.8% stationary state intervals on the same data.
- Latest normalize proves current derivation exactly: `action[:-1] == state[1:]` with zero error. The backed-up Cartesian expected end pose is all zeros, so the true historical Cartesian `dc.armIn` is not recoverable from this Bag.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Created task ledger and recorded requested semantics before implementation | `docs/agent-plans/record-h5-timeline-alignment.md` | Pending discovery |
| 2 | Audited latest Bag/H5, quantified the stop-threshold error, and traced action/state through SystemInfo/DriverPVT/H5 | Ledger only | Read-only H5 analysis: 20.000 ms mean joint interval; current action equals next state exactly |
| 3 | Made `system_node_vr` telemetry publish shared-memory feedback/action snapshots and made sampler mark Cartesian expected TCP valid only in Cartesian mode | `src/system/src/system_node_vr.cpp`, `src/sampler_py/app/core/sampler_driver_state.py` | Focused `system` build passed; sampler source is reached through the existing build-tree egg-link |
| 4 | Replaced state-next labels with recorded commands, added native normalize/camera/joint timelines and explicit filenames | `bag_to_h5.py`, `record.py` | Seven focused unittest cases passed |
| 5 | Replaced per-frame stop threshold with timestamp-aware joint/TCP speed metrics | `h5_quality.py`, `tests/test_h5_quality.py` | Latest data changes joint state stationary from 98.5% to 53.8% at the documented 0.1 deg/s threshold |
| 6 | Converted latest Bag read-only into `/tmp/record_h5_validation_172224` | Temporary outputs only | normalize=343, align_camera=206, align_joint=343; align_joint RGB repetition=40%; Bag hashes unchanged |
| 7 | Audited the fresh Cartesian take `09_27_46` | Data inspection only | All three files report `primary_action_space=cartesian`; joint action is intentionally all zero and Cartesian action is valid/nonzero |
| 8 | Switched GUI mode status from parameter polling to live SystemInfo telemetry | `record.py`, focused static test | Live read-only topic check returned `ctrl_mode=5`; mode mapping tests pass |
| 9 | Removed redundant end-topic backup and regenerated the three fresh H5 files | `bag_to_h5.py`, `09_27_46_*.h5`, tests | No generated file contains the group or metadata note; Bag hashes remained unchanged |
| 10 | Added automatic replay command-space resolution and native normalize timestamp loading | `replay_h5_rokae.py`, replay tests | Fresh files resolve to Cartesian with 253/423 steps and correct 8.406/8.440 s durations |
| 11 | Added root `reward` and explicit reward timeline metadata | `bag_to_h5.py`, H5 tests | Synthetic empty/non-empty cases and all three output modes pass; terminal reward is float32 shape `(N,)` |
| 12 | Validated terminal rewards on a real immutable Bag in `/tmp/reward_validation_172224` | Temporary H5 outputs only | normalize 343 rewards on `joints/timestamp`, camera 206 on root `timestamp`, joint 343 on root `timestamp`; each sums to 1 and only its final row is nonzero; Bag hashes unchanged |
| 13 | Attempted to regenerate the requested `09_27_46` files | No writes | `record_data/2026-07-20/09_27_46` and its Bag are currently absent from the workspace, so those specific files could not be updated |

## 7. Validation Commands
```bash
python3 -m py_compile record.py bag_to_h5.py
python3 -m unittest -v tests.test_bag_to_h5_fk tests.test_h5_quality
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
python3 -c "from pathlib import Path; import bag_to_h5; bag_to_h5.convert_all(Path('record_data/2026-07-19/17_22_24'), out_dir=Path('/tmp/record_h5_validation_172224'))"
colcon build --packages-select system --allow-overriding system_common
git diff --check -- record.py bag_to_h5.py h5_quality.py src/system/src/system_node_vr.cpp src/sampler_py/app/core/sampler_driver_state.py tests/test_bag_to_h5_fk.py tests/test_h5_quality.py
```

Results:
- Python compilation: passed.
- Focused unittest: 7 passed.
- Latest Bag read-only conversion: passed; 343/206/343 frames for normalize/camera/joint.
- `system` focused build: passed with pre-existing reorder/unused warnings only.
- Combined `sampler_py + system` build: `sampler_py` hit its pre-existing setuptools `develop --uninstall` incompatibility and aborted the combined invocation. The installed egg-link points to `build/sampler_py/app`, which is a symlink to the edited source, so runtime uses the new Python source; standalone `system` build then passed.
- Bag SHA-256 remained `c13d0227...01811f3` and metadata SHA-256 remained `c425991b...cf06ec1` before/after conversion.
- Final Python/replay regression suite: 22 unittest cases passed; `git diff --check` passed.
- Servo/schema/replay follow-up suite: 29 unittest cases passed; Python compilation and scoped `git diff --check` passed.
- Fresh Bag hashes before/after H5 regeneration: database `06b548b...a373f`, metadata `13fbfa72...d691` (unchanged).
- Fresh regenerated H5: normalize 423 rows, align_camera 253 rows, align_joint 423 rows; all resolve automatically to Cartesian and contain no `joints/end_topic_backup`.
- Terminal reward regression suite: 32 related tests passed; Python compilation passed.
- Real-Bag reward validation: 343/206/343 rows, reward sum 1.0, last 1.0, prefix nonzero count 0; source Bag hashes unchanged.

## 8. Open Questions / Blockers
- [x] Camera grid uses the slowest non-empty real RGB stream inside the common overlap, preserving the existing no-camera-upsampling rule.
- [x] Joint grid uses real PVT timestamps inside the common overlap; nearest-neighbor camera repetition is expected and retained.
- [x] Use `0.1 deg/s` as the explicit physical stationary threshold and report it as a speed threshold, not an unexplained per-frame stop threshold.
- [x] Fresh on-robot Cartesian take reports `primary_action_space=cartesian` with a nonzero expected TCP stream.
- [x] Operator confirmed `09_27_46` was intentionally deleted; no restoration or migration is required.

## 9. Next Step
Task complete. Record a new episode through `record.py`; its normalize/camera/joint H5 outputs will automatically contain timeline-aligned terminal rewards.
