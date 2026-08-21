# Task Ledger: H5 Replay Command Space

## 0. Current Objective
Extend H5 replay so a recording directory and `--align camera|joint` resolve the selected aligned H5, while an exact six-way control profile is loaded from `control_profile.json` by default and selects the matching Arm servo service before the existing replay behavior begins.

## 1. Success Criteria
- [x] User-visible behavior: `--mode joint` loads seven joint commands and writes `shmArmIn.left_arm_joints`.
- [x] User-visible behavior: `--mode cartesian` loads end pose and writes six-value `shmArmIn.left_arm_cart` commands.
- [x] Superseded historical compatibility: `--command-space joint|cartesian` was retained in the earlier phase, then explicitly removed in Phase 10 at operator request.
- [x] User-visible behavior: default joint and Cartesian replay both call `/arm/set_joint` with seven operator-configurable Home values in degrees, independent of the H5 first frame.
- [x] User-visible behavior: replay waits exactly the configured 3-second default settle time only after `/arm/set_joint` reports success.
- [x] User-visible behavior: default joint replay activates `/arm/switch_servo`; default Cartesian replay activates `/arm/switch_servo_rl` after prewriting the first matching command.
- [x] Compatibility: `--prepare-mode manual` retains the old no-home/no-auto-switch behavior, and explicit VLA/RL service selections remain validated.
- [x] Tests: CLI aliases, incompatible service combinations, and both H5 data paths pass focused offline tests.
- [x] Typecheck / lint: the replay script and focused test compile and pass whitespace checks.
- [x] Must not change: arm driver loops, shared-memory layout, units, interpolation semantics, gripper behavior, or H5 schema.
- [x] Runtime regression: an async service response must be processed by spinning the replay ROS node instead of falsely timing out after the server has returned success.
- [x] Analysis: distinguish the 8 ms SHM write schedule from H5 source timing and the arm thread's independent 8 ms consume/send schedule.
- [x] Analysis: identify concrete trajectory/rotation differences between replay and online VR filtering using the operator's `14_24_33` files and logs.
- [x] Analysis: determine whether the current H5 `action` is the recorded downlink command or a derived next-state label, and identify which raw command fields remain recoverable.
- [x] User-visible behavior: a recording directory selects exactly one `*_align_camera.h5` by default or `*_align_joint.h5` when requested.
- [x] User-visible behavior: omitted `--mode` loads the exact profile from `control_profile.json`; explicit `--mode` accepts only the six exact profiles.
- [x] User-visible behavior: exact profiles select their six exact `/arm/switch_servo_*` services.
- [x] Safety: inconsistent profile metadata or profile/H5 geometry conflicts fail before ROS or SHM use.
- [x] Compatibility: full H5 paths and sidecar-free legacy recordings retain an internal legacy fallback, while ambiguous `joint|cartesian` CLI modes are removed.

## 2. Scope
### In scope
- `src/vla/openpi-client/replay_h5_rokae.py`
- `tests/test_replay_h5_rokae_modes.py`
- This ledger.
- Default replay preparation, including the existing `/arm/set_joint` and explicit servo-service clients.

### Out of scope
- `AR5::_controlThreadFunc_joint()`, `AR5::_controlThreadFunc_Cas()`, and all servo-switch implementations.
- Retargeting old absolute H5 commands around the chosen Home; this phase only prepares the robot at Home before sending the stored absolute trajectory.
- Recording/H5 conversion behavior.
- A real-robot replay run.

## 3. Plan
### Phase 1: Discovery
- [x] Confirm current CLI already exposes the H5 path, `--write-period-ms`, and `--command-space`.
- [x] Confirm joint replay uses H5 `joints/{source}/arm/position` in radians and `left_arm_joints[7]`.
- [x] Confirm Cartesian replay uses H5 `joints/{source}/end/{position,orientation}`, converts to mm+degree RPY, and writes `left_arm_cart[6]`.
- [x] Confirm the AR5 joint and Cartesian receivers consume those respective shared-memory fields.

### Phase 2: Implementation
- [x] Add `--mode joint|cartesian` as the preferred CLI spelling while retaining `--command-space` as an alias.
- [x] Make startup/help output explicitly describe the selected data/SHM path.
- [x] Update the module usage examples.

### Phase 3: Verification
- [x] Add CLI alias/backward-compatibility and field-isolation tests.
- [x] Run the focused replay-mode tests and Python compilation.
- [x] Load the user's H5 in both modes without attaching to robot shared memory.
- [x] Run whitespace checks and review the exact diff.

### Phase 4: Cleanup / Handoff
- [x] Provide exact joint and Cartesian replay commands and explain receiver-mode responsibility.

### Phase 5: Default Replay-Home Preparation
- [x] Confirm `/arm/set_joint` accepts seven degree values and internally exits residual servo modes before blocking MoveAbsJ.
- [x] Confirm `/arm/switch_servo` activates `_controlThreadFunc_joint()` and `/arm/switch_servo_rl` activates `_controlThreadFunc_Cas()`.
- [x] Add an independent seven-value `--home-joints-deg` setting with the current new Home as its editable default.
- [x] Make `home` the default preparation mode, set the settle default to 3 seconds, and resolve the matching servo service by replay mode.
- [x] Validate sequencing, units, failure abort, both actual H5 modes, and backward-compatible manual preparation offline.

### Phase 6: ROS Service Response Progress
- [x] Diagnose the real-arm trace by correlating the driver `zone_met=true` timestamp with the replay client's 60-second timeout.
- [x] Spin the replay ROS node while waiting for async `/arm/set_joint` and servo-switch responses, while retaining timeout and stop handling.
- [x] Add a focused fake-ROS regression test and rerun the offline suite.

### Phase 7: Replay vs Online VR Analysis
- [x] Trace both paths to their shared `_controlThreadFunc_Cas()` consumer.
- [x] Confirm online Cartesian VR runs its producer at 8 ms through a stateful SE(3) speed/acceleration/jerk filter and shortest-path quaternion handling.
- [x] Measure the aligned and native H5 timelines, Cartesian jumps, and Euler wrap discontinuity.
- [x] Confirm `normalize.h5` uses `joints/timestamp`, which the current replay loader does not read and therefore incorrectly falls back to 30 Hz.
- [x] Explain why writing faster than the 8 ms consumer does not reproduce the missing VR filter behavior.

### Phase 8: Recording Semantics Audit
- [x] Confirm main joint `action` is exactly `state[t+1]`, not the recorded command.
- [x] Confirm Cartesian action backup fields in the operator's bag/H5 are all zero.
- [x] Separate valid state recording, joint command backup, synthesized Cartesian FK labels, and actual `dc.armIn` command semantics.
- [x] Define the faithful fixed-period replay contract without changing code.

### Phase 9: Cartesian servo handoff audit
- [x] Inspect the current Home/prewrite/switch/wait/replay order.
- [x] Compare replay producer timing, fresh H5 timing, and arm Cartesian consumer timing.
- [x] Measure the fresh H5 first Cartesian action against its first measured state.
- [x] Confirm whether to use only a 3-second live-feedback hold or also add a bounded transition to the first H5 action.
- [x] Implement and validate the confirmed replay-only sequence; do not modify the arm driver.

### Phase 10: Recording-directory and exact-profile replay
- [x] Inspect the operator's `09_20_28` directory, sidecar, embedded H5 metadata, current CLI, service mapping, and focused tests.
- [x] Confirm directory input, `--align camera|joint` with camera default, sidecar-default profile, and exact six-profile mode design.
- [x] Confirm removal of the old `--mode joint|cartesian` and `--command-space` CLI compatibility surface.
- [x] Write and self-review the implementation design.
- [x] Obtain operator review of the written design.
- [x] Write the implementation plan and add failing focused tests.
- [x] Implement the minimal replay-only change and complete offline validation.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-19 | Superseded: file selection was initially a required positional `h5_path`. | The operator subsequently configured an optional `--h5_path` with a default file so the script can run without arguments. | Historical behavior only; current tests preserve the operator's no-argument interface. |
| 2026-07-19 | Add `--mode` as an alias to the existing `command_space` value. | It gives the operator the requested concise spelling while preserving all existing internals and callers. | Reimplementing the already-correct joint/Cartesian branching. |
| 2026-07-19 | Do not make `--mode` automatically switch a servo service. | Selecting data space and activating a hardware receiver are distinct safety operations; the script already supports explicit `--servo-service` when requested. | Silently invoking `/arm/switch_servo_*` from a data-selection flag. |
| 2026-07-19 | Supersede the earlier manual-default decision after explicit user authorization: default replay now homes and activates the matching receiver. | `/arm/set_joint` disables residual servo state, so a complete automatic preparation must re-enable the intended receiver before shared-memory replay. | Returning Home but leaving the arm in non-real-time mode; requiring several extra flags for the newly requested default workflow. |
| 2026-07-19 | Superseded: an initial implementation defined replay Home as the first H5 joint frame. | This was replaced after the operator clarified that Home must be configured independently in degrees. | Kept only as historical context; it is not the default behavior. |
| 2026-07-19 | Map default joint preparation to `/arm/switch_servo` and Cartesian preparation to `/arm/switch_servo_rl`. | These services dispatch to the exact `_controlThreadFunc_joint()` and `_controlThreadFunc_Cas()` receivers named by the user. | Using `/arm/switch_servo_vla` for the normal joint receiver. |
| 2026-07-19 | Supersede H5-first-frame Home after user correction: Home is an independent seven-degree CLI/default configuration. | The operator explicitly wants to set Home manually in degrees; H5 selection must not redefine it. | Inferring Home from the selected command stream. |
| 2026-07-19 | Drive the client node with bounded `rclpy.spin_once()` calls while waiting for each async service response. | The arm service returned `zone_met=true`, but the client never spun its node, so the future could not complete and falsely timed out after 60 seconds. | Manually calling `/arm/switch_servo_rl`; increasing the timeout; changing the arm service implementation. |
| 2026-07-19 | Treat the observed roughness as an upstream command-generation/data issue, not as evidence that an exact 8 ms ServoL period is inherently unstable. | Both paths share the same 8 ms arm consumer; replay lacks the VR SE(3) filter, linearly interpolates Euler angles across wrap boundaries, and reads a bursty next-state/FK H5 action. | Continuous 1 ms SHM writes as the primary fix; changing the arm control period without first fixing trajectory semantics. |
| 2026-07-19 | For faithful recording/replay, reserve `action` for the exact post-filter command written to `dc.armIn`, reserve `state` for `dc.armOut`, and keep `state[t+1]` only as a separately named training label. | The operator intentionally records command and actual state; overwriting action destroys that distinction and makes exact replay impossible. | Using FK of shifted state as the primary Cartesian action; treating state feedback as a downlink command. |
| 2026-07-20 | Do not treat post-switch sleeping as a complete fix for the fresh episode | During sleep the arm thread still consumes the last SHM value, and afterward the first H5 command is 112.58 mm from the episode's first measured TCP | Assuming elapsed wall time itself creates command continuity |
| 2026-07-20 | Use a 3-second live-feedback hold followed by a 3-second quintic/shortest-rotation transition | Explicit operator confirmation; this separates servo engagement from the 112.58 mm absolute first-command transition | Direct frame-zero jump after holding |
| 2026-07-20 | Replay each H5 row once on its recorded timestamp intervals | The fresh action stream, replay default, and arm consumer are all 20 ms; explicit row scheduling makes that contract unambiguous and prevents interpolation/catch-up behavior on other frame rates | Retaining derived substep interpolation |
| 2026-08-07 | Accept a recording directory plus `--align camera|joint`, defaulting to camera. | The operator selects an episode directory and wants deterministic control over which aligned H5 is replayed. | Requiring a full H5 path; silently picking the first match. |
| 2026-08-07 | Make `--mode` an optional exact six-profile selector and load it from `control_profile.json` when omitted. | Profile now determines both command geometry and the exact Arm servo service. | Keeping `joint|cartesian` as overloaded mode values; requiring a duplicate profile argument for every replay. |
| 2026-08-07 | Remove the public `--mode joint|cartesian` and `--command-space` compatibility interface. | Explicit operator direction; the old names are ambiguous now that mode means the six-way profile. | Preserving old CLI aliases. |
| 2026-08-07 | Retain an internal no-sidecar legacy fallback and metadata-only `cartesian` profile compatibility. | Historical recordings must remain replayable even though ambiguous CLI spellings are removed. | Rejecting every recording that predates `control_profile.json`. |

## 5. Important Context
- The operator's current local defaults select the `14_24_33_align.h5` file and `cartesian` mode when the command has no arguments.
- Joint input contract: seven radians in `shmArmIn.left_arm_joints`.
- Cartesian input contract: XYZ millimetres plus Rx/Ry/Rz degrees in `shmArmIn.left_arm_cart`.
- H5 Cartesian orientation is quaternion wxyz and is converted to the driver's RPY convention before replay.
- `--servo-service manual` remains the parser input default; default `home` preparation resolves it to `vr` for joint or `rl` for Cartesian, while explicit `--prepare-mode manual` keeps no-auto-switch behavior.
- This phase changes the default preparation to `home`; explicit `--prepare-mode manual` remains the escape hatch for the former behavior.
- Default replay Home is initially `[0, 22, 0, 97, 0, 0, 0]` degrees and can be overridden per command.
- The replay script and tests were already untracked/dirty before this task; preserve unrelated contents.
- The supplied `15_35_16_align.h5` loads in both modes with 290 frames and a 9.635508 s timestamp duration.
- Direct `pytest` plugin auto-discovery is broken in the current host environment because user-site `anyio` expects a newer system `_pytest`; the repository's existing `unittest` route works and all related tests pass.
- Real-arm evidence: `/arm/set_joint` logged `zone_met=true` at `15:48:32.874`, while the replay client timed out at `15:49:32.582`; the missing client-node spin, not Home motion, blocked the sequence.
- Successful real replay then reached `/arm/switch_servo_rl`, proving replay and Cartesian VR use the same arm-side `_controlThreadFunc_Cas()` consumer.
- `14_24_33_align.h5`: 459 frames over 15.270431 s at about 30 Hz; 8.1% of adjacent FK action poses jump by more than 5 mm, with a 19.00 mm maximum step and 554.77 mm/s maximum implied speed.
- Its frames 54→55 change RPY yaw from `-179.999°` to `+179.997°` although quaternion shortest-path rotation is only `0.003584°`; component-wise RPY interpolation therefore creates a false long rotation through `90°`.
- `14_24_33_normalize.h5`: 1916 frames over 15.319477 s at 125.004 Hz (`joints/timestamp`, median 7.995 ms). About 1.93% of native action-pose steps exceed 5 mm; the largest 18.83 mm/8 ms burst implies 2432.77 mm/s.
- The 37 native jumps above 5 mm recur at a median interval of 0.343886 s (mostly 42–43 nominal 8 ms samples apart). The aligned file retains the same 37 events at a median 0.333530 s interval, proving alignment does not create the stop/jump pattern; it resamples an upstream feedback pattern already present in the bag.
- Native position increments are extremely bimodal: median 0.037 mm and 95th percentile 0.061 mm, but 99th percentile 11.594 mm. This directly explains visible hold-then-burst replay.
- The current loader checks only root `timestamp`; on this normalize file it falls back to 30 Hz, converts every native sample interval into four 8 ms writes, and stretches roughly 15.32 s of data to about 61.28 s of wall-time commands.
- H5 `joints/action/end` is FK of `action[t] = state[t+1]`, not the original 8 ms Cartesian filtered command. The aligned file metadata confirms `action_end_source=action_arm_joint_fk_tool`.
- Full-array validation shows `joints/action/arm/position[:-1] == joints/state/arm/position[1:]` exactly (maximum absolute error `0.0`). This is not merely approximate alignment; H5 postprocessing explicitly replaced action semantics.
- In `14_24_33_normalize.h5`, both `joints/end_topic_backup/action/position` and `/orientation` are entirely zero. The raw Cartesian expected-command quaternion path therefore did not capture a usable command for this episode.
- `joints/action_cmd_backup/arm/position` exists, but for Cartesian control it is joint telemetry/expected-joint bookkeeping rather than the six-dimensional post-filter `dc.armIn.left_arm_cart` command. Its median maximum difference from state is only 0.00818 deg (95th percentile 0.04201 deg), consistent with it not preserving an independent Cartesian target.
- FK was introduced only to synthesize a common Cartesian label when the expected quaternion field was inconsistent. It is unnecessary and semantically wrong for exact Cartesian replay when the true post-filter Cartesian command can be recorded directly.
- A strict fixed-period replay is mechanically simple: for each H5 row, write exactly once, advance an absolute monotonic deadline by the operator period, then sleep only the remainder. The current nested replay loop does not provide this contract because it derives substeps from source timestamps.
- The bag contains 1916 `/sampler/driver_pvt` and 1915 `/sampler/end_pos` messages over 15.320833 s, so the recorder topic rate is nominally 125 Hz. `sampler_driver_state` merely republishes the latest `/system_vr/get_info` arm values; the numerical burst pattern therefore originates before H5 conversion, even though its precise upstream telemetry cause needs a live topic-timing trace to prove.
- Online Cartesian VR uses `Cart_filter.json`: 8 ms updates, 42 mm/s effective linear limit and 7.5 deg/s angular limit, plus acceleration/jerk state and quaternion shortest-path behavior before writing SHM.
- `record.py` does not sample `dc.armIn`/`dc.armOut` directly.  It records `/sampler/driver_pvt` and `/sampler/end_pos`, which are republished through `ArmInfo -> SystemInfo -> sampler_driver_state`; therefore an expected-command field lost or changed in that chain cannot be recovered later by `bag_to_h5.py`.
- Servo-mode `state` is ultimately backed by `dc.armOut`: both arm RT loops update joint/TCP feedback there, and `getMotorActual()` prefers that coherent SHM snapshot.  Cartesian `state/end` therefore does not require FK when `/sampler/end_pos` is present; FK is only its missing-topic fallback.
- Joint `q_exp` in the raw sampler message is the System plan target, not guaranteed to be the exact post-filter value consumed from `dc.armIn`.  Cartesian sampling is worse: the Cas plan fills six-dimensional `arm_pose_left_exp`, while the sampler reads seven-dimensional `arm_quat_left_exp`; the operator episode consequently contains all-zero Cartesian expected-command backups.
- A fixed-row replay may intentionally ignore source timestamps for scheduling while still retaining timestamps in the file for loss/jitter diagnostics.  Its contract is one selected H5 row per operator period, no timestamp-derived substeps and no inter-row interpolation.  If a write overruns the period, it must report an overrun and avoid an immediate catch-up burst.
- Current replay default is already 20 ms, matching the arm-side Cartesian consumer `servo_period_rl_s_=0.02` and the fresh H5 median interval.
- The operator's `09_20_28/control_profile.json` consistently reports `vr_cart` for top-level, Arm, and System profiles at 0.03333333333333333 s, with empty events and both consistency flags true.
- Both `09_20_28_align_camera.h5` and `09_20_28_align_joint.h5` embed the same control-profile record; the camera-aligned H5 declares `notes.primary_action_space=cartesian`.
- The fresh `09_27_46_align_joint.h5` has a 20.0002 ms median frame interval. The revised scheduler keeps that timing but now writes every H5 row exactly once instead of deriving a variable substep count.
- Fresh first state TCP is approximately `[452.59, 6.91, 298.10]` mm, while first action TCP is `[410.57, -97.42, 302.90]` mm: a 112.58 mm positional discontinuity plus a sizeable orientation difference. A 3-second hold followed by direct frame zero does not remove this jump.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Audited the current replay CLI, H5 loader, shared-memory writer, and AR5 receivers. | Ledger only | Confirmed the existing data and unit split; implementation is an interface clarification rather than a control-path rewrite. |
| 2 | Added preferred `--mode` spelling, retained the old alias, documented both commands, and made the startup log name the selected SHM field. | `replay_h5_rokae.py` | Help output exposes the new option; existing mode/service validation remains unchanged. |
| 3 | Added parser compatibility and fake-SHM field-isolation tests. | `tests/test_replay_h5_rokae_modes.py` | Seven focused tests pass; joint leaves Cartesian fields unchanged and Cartesian leaves joint fields unchanged. |
| 4 | Loaded the user's actual H5 without opening robot SHM. | Build/test process only | Both joint `(290, 7)` and Cartesian `(290, 6)` trajectories load successfully with equal timestamps/duration. |
| 5 | Completed related H5 tests, compilation, help-output, whitespace, and targeted source review. | Test/build artifacts and ledger only | Ten `unittest` cases pass; no robot SHM was attached and no hardware process was started. |
| 6 | Implemented an initial H5-first-frame Home assumption, then stopped when the user corrected the requirement. | `replay_h5_rokae.py` | Superseded: final implementation uses independent operator-provided degree values and does not derive Home from H5. |
| 7 | Added request-unit, preparation-order, 3-second settle, mode mapping, manual compatibility, and failure-abort tests. | `tests/test_replay_h5_rokae_modes.py` | Thirteen focused tests pass; failed Home produces no sleep, SHM write, servo switch, or replay record. |
| 8 | Replaced H5-derived Home with independent `--home-joints-deg`; degree values are sent unchanged and the help text now describes default Home preparation. | `replay_h5_rokae.py`, `tests/test_replay_h5_rokae_modes.py`, ledger | Fourteen focused replay tests pass before final combined verification; no shared memory or robot services were opened. |
| 9 | Completed combined tests, real-H5 argument/load checks for both modes, help review, and whitespace validation. | Test/build process and ledger only | Seventeen related tests pass; real H5 resolves joint to `home`/`vr` and Cartesian to `home`/`rl`, with seven CLI degree values preserved unchanged. |
| 10 | Replaced passive sleeping in `_call()` with bounded `rclpy.spin_once()` and added a fake future that completes only when the node is spun. | `replay_h5_rokae.py`, `tests/test_replay_h5_rokae_modes.py`, ledger | New targeted service-response regression test passes. |
| 11 | Updated CLI tests to preserve the operator's current optional `--h5_path`/no-argument interface and completed final offline validation. | `tests/test_replay_h5_rokae_modes.py`, ledger | All 18 related tests pass; compilation, help output, and scoped whitespace checks pass. No robot service was called by validation. |
| 12 | Quantified the repeated stop/jump pattern in both native and aligned files and traced the recorder republish chain. | Ledger only; read-only H5/bag/source inspection | Both files contain the same 37 >5 mm burst events at roughly 0.34 s spacing; `ros2 bag info` confirms nominal 125 Hz sampler topics, so the burst values predate H5 alignment. |
| 13 | Audited main/backup action arrays and clarified fixed-period replay semantics. | Ledger only; read-only H5/source inspection | Main joint action equals next state exactly; Cartesian command backup is all zero; actual state is present, but the true post-filter Cartesian downlink command is not recoverable from this episode's H5. |
| 14 | Rechecked the full SHM-to-bag-to-H5 and H5-to-SHM paths in response to the operator's action/state questions. | Ledger only; read-only source and H5 inspection | Confirmed `state` ultimately comes from `dc.armOut`, current main action is exactly shifted state, Cartesian action is FK-synthesized, and replay uses timestamp-derived interpolation rather than one row per configured period. |
| 15 | Audited the fresh Cartesian replay startup after extreme JointGuard shadow logs | Ledger only; read-only source/H5 inspection | Existing code writes H5 frame zero before servo switch; replay, arm consumer, and fresh H5 are all about 20 ms, while frame zero is 112.58 mm from first measured TCP |
| 16 | Reordered default Cartesian preparation and added continuous feedback mirroring plus smooth SE(3) handoff | `replay_h5_rokae.py`, replay tests | No H5 command is written before the RL switch; after success, live feedback is mirrored for 3 s and frame zero is approached with quintic XYZ and shortest-path quaternion rotation over 3 s |
| 17 | Replaced timestamp-derived substep interpolation with one-write-per-H5-row scheduling | `replay_h5_rokae.py`, replay tests | Three synthetic rows produce exactly three writes at 0/20/40 ms; overruns rebase instead of emitting catch-up bursts |
| 18 | Validated the confirmed change against the fresh Cartesian episode | Test/analysis only | 33 related tests pass; 150-step handoff peaks at 1.407 mm and 0.336° per 20 ms, ending with zero pose error; no arm process or service was invoked |
| 19 | Inspected the new recording and current replay CLI, confirmed the directory/alignment/exact-profile contract, and wrote the design. | Design spec and ledger only | Sidecar and embedded metadata agree on `vr_cart`; no production code, SHM, ROS node, or robot service was touched. |
| 20 | Added directory/alignment resolution and strict sidecar/profile geometry validation using test-first cycles. | `replay_h5_rokae.py`, replay tests | Four path tests and seven profile tests pass; RED runs first confirmed both helper APIs were absent. No replay node, SHM, or ROS process was created. |
| 21 | Replaced ambiguous public mode values with the six exact profiles, added six exact Arm endpoints, and integrated pure selection before node construction. | `replay_h5_rokae.py`, replay tests | 43 focused tests pass. Offline resolution selects camera→`vr_cart`→`/arm/switch_servo_vr_cart`; joint alignment selects the joint-aligned timeline but correctly retains the recorded Cartesian control profile. |
| 22 | Completed final offline verification and reviewed the six endpoint names against the Arm driver. | Test/analysis and ledger only | Python compilation and all 43 tests pass; camera has 164 rows and joint alignment 165 rows; scoped whitespace checks report no diagnostics. No `H5ReplayNode`, SHM channel, ROS node, or Arm service was used. |

## 7. Validation Commands
```bash
python3 -m py_compile \
  src/vla/openpi-client/replay_h5_rokae.py \
  tests/test_replay_h5_rokae_modes.py
python3 -m unittest \
  tests.test_bag_to_h5_fk \
  tests.test_replay_h5_rokae_modes
python3 src/vla/openpi-client/replay_h5_rokae.py --help
git diff --no-index --check /dev/null src/vla/openpi-client/replay_h5_rokae.py
git diff --no-index --check /dev/null tests/test_replay_h5_rokae_modes.py
git diff --no-index --check /dev/null docs/agent-plans/replay-h5-command-space.md
```

Results:
- Python compilation: passed.
- Related H5/replay unit tests: 18 passed (15 replay-mode tests plus 3 H5/FK tests).
- User H5 offline joint and Cartesian load: passed, 290 frames each.
- User H5 default resolution: joint uses `prepare_mode=home` and `servo_service=vr`; Cartesian uses `prepare_mode=home` and `servo_service=rl`.
- Explicit `--home-joints-deg 1 2 3 4 5 6 7` remained degree values in both offline parses.
- Help output exposes `--mode {joint,cartesian}`, `--home-joints-deg`, and the compatibility alias.
- Whitespace/error checks: passed with zero diagnostic lines for all three scoped files.
- Confirmed handoff/replay implementation: 33 related tests passed; Python compilation and scoped whitespace checks passed.
- Fresh `09_27_46_align_joint.h5`: Cartesian auto mode, 423 rows, 8.440044 s, median interval 20.0002 ms.
- Three-second transition over the observed 112.58 mm startup gap: 150 commands, maximum step 1.4071 mm and 0.3364°, approximate peak 70.35 mm/s and 16.82°/s, zero endpoint pose error.
- Phase 10 focused replay suite: 43 tests passed in 0.056 s; Python compilation passed.
- `09_20_28` default directory resolution: `09_20_28_align_camera.h5`, 164 rows, `vr_cart`, Cartesian, `/arm/switch_servo_vr_cart`.
- `09_20_28 --align joint`: `09_20_28_align_joint.h5`, 165 rows, still `vr_cart`/Cartesian and `/arm/switch_servo_vr_cart` because alignment source is independent of command geometry.
- Arm source inspection confirms all six mapped `/arm/switch_servo_{vr,vla,rl}_{joint,cart}` endpoints are registered.
- Scoped `git diff --no-index --check` emitted no whitespace diagnostics for the replay script, focused tests, or ledger. Exit status 1 is expected because all three files pre-existed this task as untracked working-tree files and therefore compare as additions to `/dev/null`.

## 8. Open Questions / Blockers
- [x] No design blocker: both command data paths already exist and have distinct shared-memory fields.
- [x] The supplied H5 contains both selected action streams and loads successfully.
- [x] Operator explicitly selected continuous feedback hold plus bounded SE(3) transition.

## 9. Next Step
Implementation and offline validation are complete. Next action is an operator-controlled replay test, first observing the printed H5/profile/service resolution before allowing motion.
