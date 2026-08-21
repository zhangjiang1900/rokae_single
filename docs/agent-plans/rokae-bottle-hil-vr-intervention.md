# Task Ledger: rokae-bottle-hil-vr-intervention

## 0. Current Objective
Complete the manifest-v4 bottle training-readiness handoff: confirm the interactive PKL viewer command, retain the user-approved raw `align_camera.h5` transition contract without interpolation, clarify that RL emits Cartesian targets while the current ServoL driver/controller still performs lower-level IK, and change existing-checkpoint interaction to `y=resume` / `n=archive the old run and start fresh`, with Ctrl+C as cancellation. Do not launch learner, actor, or robot motion during implementation or validation.

## 1. Success Criteria
- [x] `remote_plan_type:=cartesian` still selects the existing `RemoteCas=5` implementation without behavior changes.
- [x] `remote_plan_type:=hil` selects a new `RemoteHil=6` implementation.
- [x] In HIL mode, LB released means the HIL plan does not write arm or gripper commands; LB held means it owns both and retains the existing 6D Cartesian filter/guard behavior.
- [x] Every LB rising edge re-anchors the robot-side command from current `armIn`, forces the first VR delta to zero, and does not step the Cartesian command.
- [x] Bottle RL selects conditional VR intervention: policy step while LB is released and passive observation plus `intervene_action` while held.
- [x] Episode reset waits for LB release and keeps the exact `ServoL off -> /arm/set_joint -> ServoL on` mechanism.
- [x] Bottle Home is the user-confirmed `[0, 22, 0, 97, 0, 0, 0]` degrees.
- [x] Existing VR recording source remains always-passive and `VR_record.sh` remains unchanged.
- [x] Focused Python/static tests and the `system` package build pass without launching hardware.
- [x] Must not change bridge behavior, `_controlThreadFunc_Cas()`, shared-memory layouts, the existing RemoteCas implementation, or unknown Cartesian distance/workspace limits.
- [x] Converted demos use normalized `[dx,dy,dz,drot_x,drot_y,drot_z,gripper]`, with quaternion-relative rotation and explicit manifest scales/conventions.
- [x] All 50 annotated episodes reconvert successfully into a new immutable derived-data directory, and every demo transition has finite action shape `(7,)`.
- [x] ROKAE online execution composes normalized rotation-vector deltas following the official Franka action convention while writing the existing `[mm,deg]` Cartesian shared-memory target.
- [x] VR passive intervention recovery produces the same 7D relative-rotation convention, including wraparound-safe rotation tests.
- [x] Bottle actor/learner preflights accept the new data and reject stale 4D demos.
- [x] RemoteHil performs no arm/gripper write on LB falling edge, preserving the last filtered ServoL target instead of stepping backward to lagging feedback.
- [x] In HIL actor mode, a natural success/timeout waits for explicit X confirmation after LB release instead of making LB release appear to trigger Home.
- [x] X during an active episode safely truncates it, holds the live pose, skips the reset-control sample in replay, and authorizes the exact SetJoint reset.
- [x] Initial actor reset remains automatic; subsequent HIL episode resets use X and the existing Python `RokaeEnv.reset()` service sequence.
- [x] Existing RemoteCas recording/X behavior and shared-memory layouts remain unchanged.
- [x] `system_node_vr --ros-args -p remote_plan_type:=hil` can enter HIL before `/arm/switch_servo_rl(true)` and waits without writing arm/gripper commands.
- [x] After ServoL primes valid `armOut`/`armIn` Cartesian state, the already-running HIL plan initializes its local tracker and accepts a later LB takeover without restarting the System node.
- [x] Every learned-gripper online transition contains scalar float32 `grasp_penalty`, defaulting to `0.0` when the environment does not provide one.
- [x] A fresh actor remains read-only with LB released until it receives a post-update learner network; LB-held VR intervention can still collect the first 100 online transitions.
- [x] The learner does not publish its untrained initial network on a fresh run, but checkpoint resume remains immediately usable.
- [x] The historical v3 bottle policy used a 70 mm/s cap; v4 explicitly supersedes it with 20 mm/axis/step and no additional translation vector-norm cap.
- [x] Sparse recorded feedback repair linearly interpolates joints/TCP position and SLERPs TCP orientation between detected refresh anchors without modifying source H5 files.
- [x] A new immutable derived dataset records repair algorithm, thresholds, anchor/jump counts, and raw/repaired action statistics; bottle learner preflight rejects the stale unrepaired manifest.
- [x] Focused transition, bootstrap-gate, Cartesian-limit, interpolation, converter, and preflight tests pass without starting robot motion.
- [x] Real learner/actor entry points fail closed unless JAX selects a GPU and print the visible physical GPU selector plus logical JAX devices.
- [x] Learner defaults to physical GPU 0 and actor to physical GPU 1, with explicit task-specific environment-variable overrides.
- [x] X events during ServoL-off/SetJoint/ServoL-on and the object-placement prompt are ignored and cannot queue an immediate reset for the next episode.
- [x] Runtime messages clearly distinguish reset confirmation, LB-held intervention collection, trained-network readiness, and LB-released policy inference.
- [x] Focused GPU-selection/static and reset-suppression tests pass without starting robot motion or training processes.
- [x] Actor resume starts safely at environment step 0 when a learner checkpoint exists but no saved actor buffer exists, and resumes after the highest transition buffer step when one does exist.
- [x] Bottle episodes cover every recorded demonstration and the user's 10–20 second intervention window without changing the shared `rokae_grasp` 300-step default.
- [x] Bottle reward terminates only when the image classifier exceeds threshold and measured `gripper_pose` is open, without retraining the classifier.
- [x] Actor and Learner key events render as separate labeled blocks without being concatenated onto tqdm progress lines.
- [x] Actor episode logs explicitly distinguish reward success, timeout, manual reset, and other termination.
- [x] Policy logs distinguish normalized action, requested/applied spatial rotation vector, ServoL Cartesian command, actual Cartesian feedback, actual joint feedback, and measured joint delta; Home logs bracket SetJoint and identify the first policy step afterward.
- [x] Existing checkpoints require explicit `y` to load or `c` to exit, and an empty/invalid response never starts a fresh run in an existing checkpoint directory. (Historical behavior, superseded by Phase 23.)
- [x] In bottle VR-HIL, right A replaces the object-placement Enter prompt and right B cancels an operator-mistake episode; canceled transitions are not sent to online replay or intervention/demo replay.
- [x] Focused tests and hardware-free preflights pass without starting robot motion or training.
- [x] Real Actor and Learner launchers tee their complete runtime output to distinct timestamped files while retaining terminal display and interactive checkpoint input.
- [x] `/home/zj/rokae_single/logs/hilserl_bottle_actor_latest.log` and `hilserl_bottle_learner_latest.log` resolve to the newest role-specific run after the next real launcher start.
- [x] Logging changes pass shell syntax, preflight, and isolated tee/symlink validation without restarting the already-running training processes.
- [x] The official Franka action scaling, Cartesian target construction, rotation representation, relative-frame wrapper, and control frequency are traced to exact source locations and compared with ROKAE.
- [x] The provided live telemetry is classified against that comparison, with the most likely causes separated from disproven causes before any motion-code change.
- [x] Every v3 offline demo action/state is recomputed against its selected legacy H5 source and the online rotation decoder; shapes, state order, source-frame provenance, normalized actions, and rotation composition match exactly.
- [x] Legacy H5 `action/end` provenance and saved online policy/intervention buffers are audited before selecting a replacement action reference or normalization.
- [x] The replacement action contract is explicitly approved: Cartesian `armOut` observation, adjacent `armIn` command increments, 20 mm/step translation scale, no additional 2.333 mm vector-norm limiter, and `armIn_before -> armIn_after` VR recovery.
- [x] Offline and online observations have identical `[gripper, xyz_m, rpy_rad]` Cartesian shape/order and do not use joints.
- [x] Offline actions are adjacent absolute-command SE(3) increments from trusted H5 `joints/action/end/*`; online policy decoding accumulates from current `dc.armIn` using the same convention.
- [x] VR intervention recovers the same command increment from `armIn_before -> armIn_after`.
- [x] A manifest-v4 immutable dataset is generated from all 50 annotated episodes, and stale v3 demos/checkpoints are rejected.
- [x] Focused converter/environment/intervention/preflight tests pass without robot motion.
- [x] `replay_rl.py` accepts a manifest-v4 demo PKL or demo directory plus episode and defaults to offline audit with no ROS/shared-memory access.
- [x] Absolute `dc.armIn` commands are reconstructed from the selected source H5 anchor using 20 mm/component translation and spatial left-multiplied rotation-vector deltas.
- [x] Audit output reports original-H5 translation/orientation/gripper errors and translation/rotation clipping before any possible motion.
- [x] Real replay requires explicit execution acknowledgement, fails closed on lossy reconstruction unless separately acknowledged, and reuses `replay_h5_rokae.py` hardware preparation and H5-timestamp scheduler.
- [x] Existing checkpoints prompt for exact `y=resume` or `n=archive-and-start-fresh`; Ctrl+C is the cancellation path, and new training never mixes with old checkpoints/buffers.
- [x] Actor and learner preflights still accept only the immutable manifest-v4 `align_camera` dataset after the checkpoint UX change.

## 2. Scope
### In scope
- New isolated System FSM plan and `remote_plan_type:=hil` selection.
- HIL-only arm/gripper ownership gating and command-continuous `armIn` LB re-anchor.
- HIL-only Python intervention source, reset-release handshake, and Cartesian intervention action recovery.
- Bottle task selection of the HIL source and confirmed SetJoint Home value.
- Focused tests and hardware-free build/preflight validation.

### Out of scope
- Real robot execution.
- Changing bridge, AR5 realtime ServoL code, SDK/vendor code, or shared-memory structs.
- Guessing Cartesian workspace bounds or increasing action step scales.
- Retraining or changing the image-only reward classifier because of the action-space migration.
- Changing the confirmed Home, unknown Cartesian workspace limits, or the already isolated C++ RemoteHil ownership behavior.

## 3. Plan
### Phase 1: Discovery
- [x] Audit current RemoteCas, FSM selection, SystemNode VR LB topic, SetJoint Home coordinator, Python wrapper, and bottle inheritance.

### Phase 2: Implementation
- [x] Copy and isolate a `RemotePlanRokaeHilInterventionClass`, then gate command writes by held LB.
- [x] Register `RemoteHil=6` and select it only for `remote_plan_type:=hil`.
- [x] Add HIL-specific Python source and action recovery without changing always-passive VR recording behavior.
- [x] Set the bottle Home to the confirmed seven-joint value without changing unknown XYZ limits.

### Phase 3: Verification
- [x] Add focused ownership/mapping/reset tests.
- [x] Run Python compile/tests, static tests, and focused `system` build.
- [x] Confirm original RemoteCas and VR recording launcher diffs remain unchanged by this task.

### Phase 4: Cleanup / Handoff
- [x] Review diffs, record validation, and document the remaining 4D-policy versus 6D-VR action issue.

### Phase 5: 7D Action Migration
- [x] Audit the official Franka rotation-delta convention and the ROKAE H5 quaternion provenance.
- [x] Upgrade and test the offline converter, then regenerate and validate all 50 demos.
- [x] Upgrade and test ROKAE online execution and passive VR intervention recovery.
- [x] Update bottle preflights/docs and run the full hardware-free validation set.

### Phase 6: HIL Reset and Release Handoff
- [x] Diagnose the live LB-release/Home observation against the running binary, C++ ownership branch, and Python episode-reset path.
- [x] Add a one-cycle `armOut -> armIn` LB-release handoff in RemoteHil.
- [x] Route VR X to the actor as reset authorization and keep SetJoint reset single-owned by `RokaeEnv`.
- [x] Exclude manual-reset control samples from replay and add focused regression tests.
- [x] Build `system` in an isolated temporary directory and provide a staged hardware retest without launching motion from Codex.

### Phase 7: Hardware-observed Falling-edge Regression
- [x] Confirm no actor/learner was running during the observed LB-release jump and isolate the new falling-edge `armOut -> armIn` write as the regression.
- [x] Remove only the HIL falling-edge/offline live-feedback write while retaining live-feedback LB rising re-anchor and zero first VR delta.
- [x] Update focused tests, rebuild `system` outside the live workspace binary, and hand off a low-motion two-edge retest.

### Phase 8: Hardware-observed Rising-edge Regression
- [x] Confirm the second-LB jump occurs with no actor/learner and measure stable `armOut` versus `armIn` Cartesian divergence.
- [x] Audit zero-delta retargeting and VR transforms; confirm they preserve identity mathematically.
- [x] Anchor HIL takeover from the current `armIn` command, retain zero VR delta, and keep `armOut` only as feedback/guard input.
- [x] Add command-continuity regression coverage, build outside the live binary, and hand off another low-motion retest.

### Phase 9: ServoL-independent HIL Startup
- [x] Audit HIL `hey()`/`run()`, FSM retry behavior, and `switchServoMode_RL()` Cartesian shared-memory priming.
- [x] Let HIL `hey()` enter a read-only waiting state when live Cartesian feedback is not yet valid.
- [x] Add regression coverage for delayed ServoL startup and verify the focused `system` build.

### Phase 10: First-live-training Safety and Replay Schema
- [x] Reproduce and diagnose the `grasp_penalty` Agentlace insert failure and fresh-random-policy motion.
- [x] Repair online transition schema and fresh-policy bootstrap publication/ownership gating.
- [x] Add bottle-only policy translation speed limiting, applied-action replay, and bounded action telemetry.
- [x] Add explicit sparse-feedback interpolation to the offline converter and generate a new immutable dataset.
- [x] Update bottle preflights, run hardware-free regression, and hand off a corrected learner-first startup sequence.

### Phase 11: GPU Verification and Operator State Clarity
- [x] Audit the observed first episode, checkpoint output, current JAX CUDA installation, process state, and GPU visibility.
- [x] Add fail-closed runtime GPU assertions and split learner/actor across the two RTX 4090 devices.
- [x] Suppress/latch X reset requests for the complete reset and placement-prompt interval.
- [x] Improve runtime instructions and add focused hardware-free tests.

### Phase 12: Partial-first-run Resume Safety
- [x] Handle an existing learner checkpoint with an empty/missing actor buffer directory without indexing an empty glob.
- [x] Add focused start-step tests and re-run actor/learner preflight plus physical-GPU probes.
- [x] Hand off the checkpoint-2000 resume sequence and clarify demo/online/intervention control flow.

### Phase 13: Live Reward/Timeout Diagnosis
- [x] Distinguish the observed `last return: 0.0` episode endings from classifier success using return, score, and actor-step spacing.
- [x] Audit the learner's continuous replay/demo sampling and the checkpoint state after Ctrl-C.
- [x] Validate gripper state/action semantics across all 50 annotated H5 place/grasp ranges.
- [x] Observe classifier score after the object is physically placed and the gripper is open, then decide whether to add a bottle-only deterministic open-gripper reward gate.

### Phase 14: Bottle Timeout and Open-Gripper Completion
- [x] Set a bottle-only episode budget supported by the 50 recorded trajectory lengths.
- [x] Add a generic deterministic gripper gate to the shared reward helper, default it off, and enable only the open gate in bottle insertion.
- [x] Add focused tests, run all ROKAE tests and both bottle preflights, then hand off restart semantics.

### Phase 15: Live Termination and Motion-Amplitude Interpretation
- [x] Trace the generic episode-ended message to the shared `done or truncated` reset path.
- [x] Quantify translation, rotation, and gripper action scaling plus the bottle-only speed cap.
- [x] Define how to distinguish small policy output from active clipping using bounded policy telemetry.

### Phase 16: Operator-readable Runtime Logging
- [x] Add a shared tqdm-safe formatter/writer for ROKAE actor policy, reward, VR-HIL, and reset events.
- [x] Add role/event labels to generic Actor/Learner network, checkpoint, buffer, and episode messages.
- [x] Validate formatting, focused tests, launch preflights, and scoped diffs without starting hardware.

### Phase 17: Cartesian/Joint Diagnostics and Right-controller Episode Decisions
- [x] Audit the action-to-ServoL composition, SetJoint handoff, right-controller ROS message, checkpoint prompt, and current replay insertion timing.
- [x] Add detailed bounded policy/Home diagnostics without changing motion limits or command semantics.
- [x] Add explicit checkpoint resume/cancel confirmation.
- [x] Add reset-time A readiness and active-episode B cancellation with episode-level replay staging.
- [x] Add focused tests, run hardware-free validation, and document reward/failure semantics.

### Phase 18: Persistent Actor/Learner Runtime Logs
- [x] Read the operator-provided live Policy telemetry and audit both launch scripts.
- [x] Add role-specific timestamped runtime log capture and stable latest links.
- [x] Validate capture, interactivity-preserving redirection, shell syntax, and both preflights.
- [x] Record the first live-log diagnosis and hand off restart semantics.

### Phase 19: Official Franka Cartesian-delta Comparison
- [x] Trace the official Franka environment and all action-transform wrappers used by RAM/bottle-style experiments.
- [x] Compare action frame, scale, accumulation/reference, Euler/rotvec conversion, frequency, and robot command interface with ROKAE.
- [x] Interpret the supplied saturated Policy/command/feedback telemetry and identify the smallest safe next diagnostic or repair.

### Phase 20: Legacy Demo and Online Intervention Action-contract Audit
- [x] Recompute all 14,857 v3 demo transitions from the selected H5, including sparse-feedback repair, source indices, state order, translation delta, spatial rotation delta, and gripper convention.
- [x] Audit whether legacy H5 `action/end` is a trustworthy same-frame `dc.armIn` target and trace the recording-time SystemInfo publisher.
- [x] Separate policy and intervention rows in the saved step-10000 Actor buffers and compare normalized actions with physical feedback deltas.
- [x] Obtain explicit approval for the Cartesian command-increment contract.

### Phase 21: Cartesian Command-increment Contract
- [x] Verify recorded H5 timestamp cadence and the validated replay script's exact command scheduling.
- [x] Change offline observations to Cartesian `armOut` and actions to adjacent trusted `armIn` command increments.
- [x] Change online observations to Cartesian `armOut`, decode deltas from current `armIn`, and remove the additional translation norm limiter.
- [x] Recover VR intervention from adjacent `armIn` snapshots with identical SE(3) math.
- [x] Upgrade manifest/preflight/tests, regenerate all 50 demos, and run hardware-free validation.

### Phase 22: Manifest-v4 Demo Reconstruction Replay
- [x] Audit the manifest-v4 PKL/H5 provenance, action scales, frame mapping, and existing H5 replay safety path.
- [x] Implement offline reconstruction and per-episode H5 comparison in root `replay_rl.py`.
- [x] Gate execution behind explicit acknowledgements and reuse the existing H5 replay node without duplicating shared-memory/ROS motion logic.
- [x] Compile and audit representative unclipped/translation-clipped episodes without starting hardware.

### Phase 23: Final Training Readiness and Checkpoint Choice
- [x] Confirm GUI invocation, manifest-v4 demo provenance, and current Cartesian ServoL/IK boundary.
- [x] Replace checkpoint `y/c` with `y/n`, safely archive the complete old run for `n`, and start fresh at the same configured path.
- [x] Add focused checkpoint-choice/archive tests and rerun actor/learner hardware-free preflights.
- [x] Hand off the exact fresh/resume training commands without starting any process.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-21 | Add a separate `RemoteHil=6` plan rather than modifying `RemoteCas=5`. | The current Cartesian VR recording, filters, gripper, and SetJoint Home are already hardware-validated and must remain usable unchanged. | Reusing mode 5 with conditional behavior; refactoring the existing plan in place. |
| 2026-07-21 | Keep full 6D VR Cartesian control in the HIL plan. | The user confirmed that current VR control uses xyz and rx/ry/rz through `left_arm_cart`. | Locking HIL intervention orientation. |
| 2026-07-21 | Keep the RL policy/demo action contract at 4D for this milestone. | The 50 converted demos and current networks are 4D; silently changing the action space would invalidate them. | Expanding to 7D without reconverting demos and retraining. |
| 2026-07-21 | Keep SetJoint reset under the bottle actor and use the confirmed new Home. | It preserves the accurate reset mechanism and avoids copying the existing C++ coordinator's task-independent hard-coded Home into the bottle task. | Cartesian servo Home; blindly reusing the previous bottle Home. |
| 2026-07-21 | Do not describe the current 4D pipeline as rotation-capable policy training. | A direct audit found that `rl_data_reward_classifer.py` reads end position but not end orientation; the 50 source episodes have non-negligible orientation motion, while online policy execution and intervention recovery omit rx/ry/rz. | Starting formal 6D HIL training while silently discarding demonstrated/intervened rotation. |
| 2026-07-21 | Migrate to a 7D normalized action after explicit user confirmation. | The source H5 contains measured wxyz TCP orientation and the task/VR interventions contain material rotation; the policy must represent the same physical motion. | Continuing the 4D baseline; representing orientation as raw Euler subtraction. |
| 2026-07-21 | Use spatial/base-frame rotation vectors with `R_next = Exp(drot) @ R_current`, matching the official Franka base environment before its optional `RelativeFrame` wrapper. | ROKAE writes a base-frame Cartesian pose directly and does not currently wrap policy actions into the tool frame. | Euler subtraction; body-frame deltas without adding a matching online/offline frame wrapper. |
| 2026-07-21 | Normalize and norm-limit rotation at `25 deg/s / 30 Hz = 0.014544 rad/step`. | This matches the checked-in Cartesian filter's current effective angular budget and prevents diagonal action components from exceeding it. | Blindly copying Franka USB's 0.1 rad/step at 10 Hz; per-component clipping without a vector norm limit. |
| 2026-07-21 | Re-anchor every LB rising edge exclusively from live `dc.armOut.left_arm_cart`, then force the first VR translation/rotation delta to zero. | `last_command_pose_` may belong to an earlier intervention while the policy has since moved the robot; using it reproduces the observed second-LB jump. | Reusing the previous command target; relying only on the VRHandler cache reset. |
| 2026-07-21 | Keep X reset single-owned by the Python HIL actor and leave C++ RemoteHil Cartesian Home disabled. | The actor can safely stop replay insertion and invoke the already accurate `ServoL off -> /arm/set_joint -> ServoL on` reset; a second C++ reset owner would race shared-memory and service ownership. | Running HIL Home in C++; treating LB release as reset authorization. |
| 2026-07-21 | On LB falling edge preserve the last filtered ServoL target and perform no arm/gripper write; use live `armOut` only for the next rising-edge anchor. | Hardware testing with no actor/learner running showed that falling-edge `armOut -> armIn` caused an immediate high-speed jump. While moving, feedback lags the final command, so copying it back creates a reverse target step. | One-cycle live-feedback handoff on release; modifying the proven rising-edge re-anchor fix. |
| 2026-07-21 | Supersede the live-`armOut` rising-edge command anchor with the current `armIn` Cartesian command while retaining the zeroed VR-controller anchor. | A stable hardware snapshot showed `armIn=[419.41,5.10,355.78,...]` and `armOut=[448.33,76.42,257.43,...]`, about 125 mm apart. Writing feedback as the first takeover command therefore creates the observed Cartesian step and joint jump. HIL differs from RemoteCas because ownership is interrupted, so command continuity and feedback truth must remain separate concepts. | Writing `armOut` at takeover; using an old private `last_command_pose_` that may predate policy ownership. |
| 2026-07-21 | Treat missing live Cartesian feedback in RemoteHil `hey()` as a successful read-only waiting state, while leaving the existing `run()` fail-closed gate and RemoteCas unchanged. | `switchServoMode_RL(true)` starts RT state reception and primes both `armOut.left_arm_cart` and `armIn.left_arm_cart`; requiring those values before entering the HIL FSM incorrectly forces the ServoL service to precede `system_node_vr`. | Modifying the shared-memory contract; making System call the arm service automatically; changing the hardware-validated RemoteCas recording startup path. |
| 2026-07-21 | Keep source H5 and the existing v2 derived directory immutable; repair sparse feedback only in a new explicitly versioned conversion. | The first live run exposed 502 periodic `armOut` refresh jumps across 50 H5 files, and the v2 converter turned them into up to 34.64 mm single-step demo actions. | Overwriting H5 state/action datasets; treating recorded absolute Cartesian commands as policy actions. |
| 2026-07-21 | Bootstrap a fresh actor only from LB-held VR samples until a post-update learner network arrives. | The actor otherwise executes its locally initialized random SAC network while the learner waits for 100 online samples. | Publishing/using the untrained initial network; filling the online buffer with Python-written zero actions. |
| 2026-07-21 | Apply a bottle-only 70 mm/s translation norm limit and store the normalized action actually executed. | At 30 Hz this caps requested translation to 2.333 mm/step while preserving the existing 20 mm normalization contract and keeping replay consistent with hardware execution. | Enlarging/changing C++ RemoteHil limits; storing raw sampled actions after execution clipping. |
| 2026-07-21 | Assign the learner and actor to separate physical GPUs by default and require a GPU backend for real launch. | The host has two RTX 4090s and the hilserl JAX environment sees both; explicit selectors and runtime device logs remove ambiguity and avoid learner/inference contention on GPU 0. | Leaving both commands on `CUDA_VISIBLE_DEVICES=0`; relying on `nvidia-smi` memory changes without a process-side assertion. |
| 2026-07-21 | Treat the whole reset call, including the blocking object-placement prompt, as an X-suppressed interval. | Live logs show repeated X rising edges during SetJoint/reset and the prompt; those edges can remain queued and truncate the next episode immediately. | Debouncing only by wall-clock time; clearing one request without suppressing callback edges during reset. |
| 2026-07-21 | Derive the actor environment step only from valid `buffer/transitions_<step>.pkl` files, independently of learner checkpoints. | The first live run saved `checkpoint_2000` after only 298 actor steps, so no 1,000-step actor buffer exists; a learner checkpoint proves policy state exists but does not prove an actor buffer exists. | Indexing the last element of an empty glob; fabricating actor step 2001 from the learner optimizer step. |
| 2026-07-21 | Use 600 steps/20 seconds only for bottle insertion and require visual success AND measured open gripper. | 21/50 demos exceed 300 steps; the longest successful demo is 474 steps and longest full recording is 540 frames. All 2,769 annotated place-positive frames use state `0=open`, so a deterministic gate is calibrated and avoids retraining. | Keeping the observed 10-second timeout; changing the shared grasp task; fusing gripper state into and retraining the image network. |
| 2026-07-21 | Keep the configured bottle cap at 70 mm/s while presenting 80/90 mm/s as measured candidates only. | Repaired/resampled demo raw steps show only 1.191% above 70 mm/s, 0.512% above 80 mm/s, and one transition above 90 mm/s. Raising the cap therefore cannot explain or fix a policy whose own `delta_mm` is small and unclipped, and would require regenerating demos to keep the manifest/environment contract aligned. | Increasing live hardware speed based only on visual impression; silently making online actions faster than the converted demo contract. |
| 2026-07-22 | Diagnose Cartesian policy motion by logging normalized 7D actions, spatial rotvec requests, `armIn` ServoL targets, `armOut` Cartesian feedback, and actual joint feedback; never call the Cartesian target a policy joint target. | The policy does not output joint angles. It composes `R_next=Exp(drot)@R_current` and the SDK realizes the `[mm,deg]` Cartesian target in joint space. | Inferring joint targets from Euler RPY; changing motion scales before measuring the command/feedback chain. |
| 2026-07-22 | Route right A by context and reserve right B for operator-error discard: reset A replaces Enter, active A is an explicit manual-success override, active B discards the whole staged episode and still requires X before Home. | The old Enter only meant episode readiness. Operator mistakes must not enter either online replay or intervention/demo replay, while X remains the sole explicit Home authorization. | Treating B as negative reward; letting B immediately trigger Home; modifying the validated left-controller/C++ teleop path. |
| 2026-07-22 | Stage online and intervention rows until episode termination, then commit or discard them as a unit. | Immediate insertion makes it impossible to retract bad human intervention rows after a later B press. The maximum delay is one 20-second bottle episode. | Retracting rows from Agentlace after publication; discarding only the B edge transition. |
| 2026-07-22 | Require exact `y` to restore an existing checkpoint and exact `c` to exit before creating the environment. | An empty Enter or ambiguous response must not resume or accidentally start robot-side work. | Treating `c` as “continue fresh” inside the existing run directory. |
| 2026-07-22 | Do not replace the current action normalization or VR recovery during the audit turn. | The evidence shows two separate semantic problems: the legacy H5 command field is invalid and online VR recovery uses accumulated command-state error. A scale-only edit would invalidate checkpoint 26000 while leaving the intervention reference wrong. | Changing only `EE_DELTA_SCALE_M`; training further on the current buffers without classifying their action semantics. |
| 2026-07-22 | Treat the July-20 H5 `action/end` arrays as untrusted legacy data, despite their current metadata label. | Across 17,658 frames, same-frame action-state translation gap has median 247.7 mm and orientation gap median 29.2 deg; only 1.33% are within the current 2.333 mm policy step. At recording time `SystemInfo.arm_quat_left_exp` came from an unwritten planner quaternion field; the direct `dc.armIn` snapshot implementation was added the next day. | Rebuilding demo actions as legacy `action_abs(t) - state_abs(t)` and clipping the resulting corrupted values to `[-1,1]`. |
| 2026-07-22 | Keep base/spatial-frame demo math classified as internally consistent but not identical to official RAM. | All 14,857 actions exactly rebuild from repaired measured state deltas and online composition reconstructs target rotations within `2.52e-10 rad`; RAM instead records the actual SpaceMouse input and wraps policy/demo actions into the tool/body frame with `RelativeFrame`. | Calling the existing converted demos absolute actions; adding `RelativeFrame` online without reconverting offline and intervention actions. |
| 2026-07-22 | Supersede the prior “untrusted action/end” decision with the user's hardware-validated H5 contract: `state/end=dc.armOut`, `action/end=dc.armIn`. | The user replayed the July-20 absolute Cartesian command stream successfully at its recorded timing and explicitly confirmed the field provenance. Same-frame command-feedback error is expected for a target stream and is not an action-validity test. | Continuing to use repaired `armOut(t+1)-armOut(t)` as expert input. |
| 2026-07-22 | Keep RL at 30 Hz and interpret 20 mm as per-axis action scale, not a 20 ms period. | All 50 annotations select camera-aligned H5; median source period is about 33.35 ms. The replay script sends every row on H5 timestamps; its 20 ms option applies only to the ServoL handoff/transition. | Switching policy/camera observation to 50 Hz; resampling absolute commands and duplicating camera frames. |
| 2026-07-22 | Use `[gripper, armOut xyz_m, armOut rpy_rad]` observation and adjacent `armIn` SE(3) command increments, accumulating online from current `armIn`. | This makes offline demo, policy execution, and 30 Hz VR intervention represent the same command-space transition. | Joint proprioception; measured-motion deltas; accumulating every policy delta from lagging feedback. |
| 2026-07-22 | Remove the additional translation vector-norm/speed limiter while retaining component-wise action clipping at 20 mm/axis/step. | The user explicitly rejected the 2.333 mm/step cap. The action Box still provides a finite per-axis command increment. | Retaining 70 mm/s; using the legacy 30 mm vector cap. |
| 2026-07-22 | Limit this phase to RL-side Python/data changes; do not change `src/arm`, ServoL, shared memory, or C++ control periods. | The user will adjust the arm-side period independently. | Editing the arm driver or RemoteHil scheduling as part of the RL contract migration. |
| 2026-07-22 | Make manifest-v4 demo replay audit-only by default and require `--execute --confirm-motion`, plus `--allow-lossy` whenever H5 comparison exposes clipping or material reconstruction error. | Delta demos need an H5 absolute anchor and most episodes contain clipped rotations, so writing reconstructed commands without first quantifying irreversible loss is unsafe. | Treating PKL actions as absolute poses; silently replaying clipped deltas; duplicating the existing H5 replayer's ROS/shared-memory safety path. |
| 2026-07-22 | Existing runs now use exact `y=resume` / `n=archive-and-start-fresh`; Ctrl+C cancels. `n` atomically renames the complete checkpoint root, including online/demo buffers, before reusing the configured path. | Starting fresh in a non-empty checkpoint directory would mix incompatible agent, checkpoint, and buffer state. The user prefers Ctrl+C for cancellation rather than a third prompt command. | Keeping `c=cancel`; overwriting checkpoint files in place; deleting old checkpoints; choosing independent automatic paths that actor and learner might resolve differently. |
| 2026-07-22 | Describe the policy/data path as Cartesian and IK-free at the RL interface, but retain the current lower-level SDK public-IK joint guard and ServoL/controller conversion. | The policy outputs 7D Cartesian command deltas and demos contain no joint target; nevertheless `_controlThreadFunc_Cas()` currently calls `ik_model_.getJointPos()` for reachability/finite checks before sending `CartesianPosition`, and the controller must realize Cartesian motion in joints. | Claiming Cartesian control mathematically eliminates all IK; removing the safety guard during training-readiness work. |

## 5. Important Context
- Existing VR recording launch: `VR_record.sh` uses `remote_plan_type:=cartesian`, which maps to `RemoteCas=5`.
- `/vr/teleop_active` already publishes `remote online && LB held`.
- Both Python policy execution and RemoteCas currently write `shmArmIn`; the isolated HIL plan must not write while LB is released.
- Existing RemoteCas also writes the gripper every cycle; HIL ownership must gate arm and gripper together.
- `RokaeEnv.step_passive()` now snapshots `dc.armIn.left_arm_cart` before and after one 30 Hz passive interval and reconstructs the same command increment as offline demos.
- User-confirmed bottle Home: `[0, 22, 0, 97, 0, 0, 0]` degrees.
- `EE_DELTA_SCALE_M=[0.02, 0.02, 0.02]` is the approved 20 mm/axis/step normalization; v4 has no 2.333 mm speed cap or 30 mm vector cap.
- Cartesian policy composition now accumulates from `dc.armIn.left_arm_cart`; observation reads `dc.armOut.left_arm_cart` directly and converts mm/deg to m/rad.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Completed read-only architecture audit and fixed the implementation boundary. | Read-only | Confirmed separate FSM mode is available; SetJoint Home and LB topic paths identified. |
| 2 | Copied the validated Cartesian controller into an isolated HIL class, registered `RemoteHil=6`, added `remote_plan_type:=hil`, made policy mode read-only, gated arm+gripper writes by LB, and re-anchored from live TCP on every LB rising edge. | `remote_plan_rokae_hil_intervention.{h,cpp}`, `manager.{h,cpp}`, `system_node_vr.cpp` | `system` package built and linked; installed binary contains RemoteHil symbols/messages. |
| 3 | Added a separate conditional VR-HIL source, ctrl-mode fail-closed check, LB-release-before-reset handshake, correct Cartesian shared-memory action recovery, bottle HIL selection, confirmed Home, and actor launch guidance. | `rokae_intervention.py`, `rokae_env.py`, `rokae_env/__init__.py`, `rokae_grasp/config.py`, `bottle_insertion/config.py`, `run_actor.sh` | Python compile passed; bottle runtime config audit and actor/learner fake preflights passed. |
| 4 | Added conditional ownership, reset, action-recovery, mapping, and isolation tests. | `test_rokae_env_reset.py`, `test_rokae_hil_intervention_static.py` | 50 Python tests and 3 HIL static tests passed. Existing RemoteCas/VR_record SHA-256 values match the pre-change audit. |
| 5 | Audited the user's training entry points and the H5/demo rotation contract. The maintained scripts are under `src/reinforcement_learning/hil-serl`; the `third/hil-serl` scripts remain incomplete RAM templates. | Read-only plus ledger | Both maintained preflights passed: 50 demos, classifier `left`, action `(4,)`. Across 50 annotated source episodes, pre-place actual TCP orientation net change is median 8.513 deg and max 21.691 deg; converted PKLs remain `(4,)`. |
| 6 | Upgraded the standalone annotated-H5 converter to manifest v2 and 7D spatial rotation-vector actions, including quaternion validation, shortest-arc/sign invariance, direction-preserving clipping metadata, and 7D zero actions for classifier samples. | `rl_data_reward_classifer.py`, `tests/test_rl_data_tools.py` | 10 data-tool tests passed; `--validate-only` passed all 50 real annotated episodes and the shared crop. |
| 7 | Regenerated the complete immutable 7D derived dataset. | `record_data/2026-07-20/rl_derived/2026-07-21_12-07-21/` | 50 demo PKLs / 14,857 transitions and 100 reward PKLs / 3,880 samples passed shape, dtype, bounds, EOF, provenance, exact H5 action-rebuild, and manifest checksum checks. Rotation clipping: 369 transitions (2.48%); max rebuild error 0.0. |
| 8 | Upgraded ROKAE online execution and VR passive recovery to the same 7D spatial/base-frame rotation-vector contract, including RPY unwrap at the existing shared-memory boundary. | `rokae_rotation.py`, `rokae_env.py`, ROKAE env tests, bottle/ROKAE configs | 54 focused ROKAE environment tests passed; 10,000 random SciPy comparisons had max matrix error `1.55e-15` and recovered-rotvec error `1.47e-15 rad`. |
| 9 | Synchronized remaining demo/BC entry points and bottle actor/learner preflight checks with manifest v2 and action shape `(7,)`. | `h5_to_hilserl_demos.py`, `train_bc.py`, bottle `run_actor.sh`, bottle `run_learner.sh` | Actor and learner hardware-free preflights passed; SAC hybrid initialization passed with six continuous dimensions plus gripper. |
| 10 | Replaced ambiguous stale-manifest assertions with actionable schema/version/action-order errors and completed final hardware-free regression. | bottle `run_learner.sh`, this ledger | 13 converter/static tests and 54 ROKAE environment tests passed; actor and learner v2 preflights passed; the old 4D manifest v1 failed with an explicit incompatibility message; syntax and scoped whitespace checks passed. |
| 11 | Audited and handed off the complete real-training run sequence without launching hardware: core ROS nodes, isolated `RemoteHil=6` verification, a fresh 7D checkpoint path, learner-first startup, actor motion gate, first-100-step LB takeover, controlled shutdown, resume, and evaluation. | Read-only runtime audit plus this ledger | Confirmed trainer ports 5588/5589, learner waits for 100 online transitions, publishes every 50 updates, saves policy every 2,000 learner steps, and actor saves online/intervention buffers every 1,000 environment steps. Confirmed the proposed `bottle_7d_run_01` checkpoint leaf does not yet exist. |
| 12 | Diagnosed the operator-observed X and LB behavior against source and the actually running process. | Read-only | The running PID uses `build/system/system_node_vr` with `remote_plan_type:=hil`; no actor process is active. RemoteHil clears X, the exact SetJoint coordinator is mode-5-only, and LB release only stops C++ writes. During actor training, episode completion calls reset and waits for LB release, which made release appear to trigger Home. |
| 13 | Implemented live-feedback LB release handoff, zero-delta live-feedback LB re-anchor, actor-owned X reset authorization, active-episode safe truncation, and reset-sample replay exclusion. | `remote_plan_rokae_hil_intervention.{h,cpp}`, `rokae_intervention.py`, `rokae_env.py`, `train_rlpd.py`, focused tests | Python compile passed; 59 ROKAE env tests and 5 HIL static tests passed; actor and learner preflights passed; isolated `/tmp/rokae-system-hil-build.NzrppO` build completed. The falling-edge handoff portion was subsequently rejected by hardware evidence and superseded by step 14. |
| 14 | Removed the hardware-regressing LB falling-edge and remote-offline `armOut -> armIn` writes while retaining live-feedback rising-edge re-anchor and forced zero first VR delta. | `remote_plan_rokae_hil_intervention.{h,cpp}`, `test_rokae_hil_intervention_static.py`, this ledger | Verified no actor/learner was running during the reported jump; 5 HIL static tests passed; scoped whitespace check passed; isolated `/tmp/rokae-system-hil-release-build.jMrD9H` build completed. No live process or workspace binary was replaced. |
| 15 | Replaced the HIL rising-edge feedback anchor with a validated snapshot of the current `armIn.left_arm_cart`, preserved its exact `[mm,deg]` Euler branch, retained zero first VR delta, and added fail-closed handling that requires LB release when `armIn` is invalid. `armOut` remains the filter feedback and Jacobian-guard state. | `remote_plan_rokae_hil_intervention.{h,cpp}`, `test_rokae_hil_intervention_static.py`, this ledger | 5 HIL static tests and scoped whitespace check passed. Isolated `/tmp/rokae-system-hil-armin-build.6IZCAD` `system` build completed; the live PID 63686 and workspace binary were not replaced or restarted. |
| 16 | Re-audited X/Home ownership after the successful LB hardware retest. Confirmed mode 5 creates `CartesianServoHomeCoordinator`, whereas mode 6 publishes raw X for `VRHILInterventionSource`; the wrapper truncates/skips the reset sample and `RokaeEnv.reset()` performs `switch_servo_rl(false) -> /arm/set_joint -> switch_servo_rl(true)`. | Read-only source/process audit plus this ledger | The live process list contains HIL `system_node_vr` PID 25901 but no actor/learner. Therefore X cannot execute Home in the current system-only test; this is expected under actor-owned reset, not evidence that HIL has no Home. |
| 17 | Re-audited and restated the end-to-end bottle training workflow using the maintained `src/reinforcement_learning/hil-serl` scripts, fresh 7D run directory, learner-first startup, actor motion gate, VR bootstrap/intervention, X reset, shutdown, and resume semantics. | Read-only runtime/script audit plus this ledger | Both actor and learner preflights passed against 50 manifest-v2 demos, action `(7,)`, three `(1,128,128,3)` camera observations, shared crop, and `left` classifier. Confirmed classifier checkpoint `checkpoint_150`, ports 5588/5589, 100 online-transition training gate, 2,000-step policy checkpoints, and 1,000-step actor buffer saves. |
| 18 | Made RemoteHil startup independent of the ServoL call order: `hey()` now enters the FSM in a read-only waiting state when TCP feedback is invalid, clears stale local command telemetry, and lets the existing fail-closed `run()` initialize the tracker only after `switchServoMode_RL(true)` primes current Cartesian feedback. RemoteCas and the arm driver were not changed. | `remote_plan_rokae_hil_intervention.cpp`, `test_rokae_hil_intervention_static.py`, this ledger | 6 HIL static tests and scoped whitespace checks passed. Both isolated `/tmp/rokae-system-hil-startup-build.fbY3WU` and workspace-install `system` builds completed; `/home/zj/rokae_single/install/system/lib/system/system_node_vr` contains the new waiting-state message. The older RemoteCas static suite still has one unrelated stale class-name assertion (`RemotePlanRokaeCasClass` versus current `RemotePlanRokaeCasTestClass`). |
| 19 | Diagnosed the first live learner/actor failure without launching motion: learned-gripper online samples omit required `grasp_penalty`; the learner receive thread then dies, while the actor starts from a local random network. Audited all v2 demos and found periodic sparse-feedback refreshes were converted into unsafe large one-step actions. | Read-only audit plus this ledger | No `train_rlpd.py` process remains. v2 demo translation norm percentiles are median 0.037 mm, p99 24.425 mm, max 34.641 mm. Across all source H5 files, 502 TCP jumps over 2 mm occur with dominant gaps of 25/26 frames; jump median is 28.902 mm. |
| 20 | Made learned-gripper online rows schema-complete, added fresh-policy publication/ownership gating, stored environment-applied actions, and added bottle-only 70 mm/s translation norm limiting plus bounded 30-step telemetry. | `train_rlpd.py`, `rokae_intervention.py`, `rokae_env.py`, bottle `config.py`, `run_actor.sh`, focused tests | 4 train safety tests and 63 ROKAE tests pass. The tests cover replay insertion with default float32 `grasp_penalty`, LB-released read-only bootstrap, LB-held passive bootstrap, 2.333 mm/step norm limiting, and executed-action reporting. |
| 21 | Added manifest-v3 sparse-feedback repair: quiet-window refresh detection, linear joint/TCP interpolation, quaternion SLERP, 70 mm/s demo action clipping, immutable provenance, and stale-v2 preflight rejection. Generated the new complete v3 dataset and updated the bottle learner default. | `rl_data_reward_classifer.py`, `tests/test_rl_data_tools.py`, bottle `run_learner.sh`, `record_data/2026-07-20/rl_derived/2026-07-21_16-43-03/` | 12 converter tests pass. New data: 50 demos / 14,857 transitions, 400 refresh anchors, 177 translation-clipped transitions, max translation 2.333 mm/step, max rotation 0.270 deg/step, 100 classifier PKLs, manifest checksum valid. Actor and learner preflights pass; old v2 manifest is rejected explicitly. |
| 22 | Audited the operator's first post-fix run. The first episode was entirely LB-held intervention and timed out at step 298 with return 0; the learner did publish a trained network during reset and saved `checkpoint_2000`. Confirmed hilserl JAX selects GPU and sees two RTX 4090s, while no actor/learner process remains active at audit time. | Read-only audit plus this ledger | `jax.default_backend() == 'gpu'`; devices are `CudaDevice(id=0), CudaDevice(id=1)`. The prior commands selected GPU 0 for both processes, and no device identity was printed. `bottle_7d_run_01/checkpoint_2000` exists, proving learner updates and offline-demo sampling ran. |
| 23 | Added strict GPU startup reporting/selection, reset-interval X suppression, clearer bootstrap/policy messages, and safe actor resume when checkpoint 2000 exists without an actor buffer. | `train_rlpd.py`, bottle `run_actor.sh`/`run_learner.sh`, `rokae_intervention.py`, focused tests, this ledger | 65 ROKAE tests and 8 train-safety tests pass; both v3 preflights pass; physical GPU 0 and GPU 1 probes both report `JAX backend=gpu`; actor start-step tests cover no-buffer fallback 0 and highest-buffer resume 1001; scoped diff check passes. |
| 24 | Diagnosed two resumed episodes ending near actor steps 597 and 899 with return 0 and classifier scores near 0.0008 as 300-step timeouts, not reward success. Confirmed the reset exception occurred because LB remained held for the 10-second release guard. Audited all annotated H5 gripper values. | Read-only runtime/data audit plus this ledger | All 2,769 source frames in the 50 place-positive windows have gripper state `0.0` (open); grasp windows are 93.8% state `1.0` (closed). Current reward remains image-only. Only `checkpoint_2000` exists; Ctrl-C around 1,540 resumed learner iterations occurred before checkpoint 4000 and therefore did not save those later updates. |
| 25 | Raised only the bottle episode budget to 600 steps, added a fail-closed optional gripper-state reward helper, enabled the open gate only for bottle insertion, and expanded classifier telemetry to show visual/gate/final success separately. | `rokae_grasp/config.py`, bottle `config.py`, actor/learner launch preflights, `test_rokae_env_reset.py`, this ledger | 67 ROKAE tests and 8 train-safety tests pass; Python compile, shell syntax, scoped diff check, and both hardware-free preflights pass. Preflights report `classifier=left+gripper_open` and `episode=600steps/20s`. |
| 26 | Audited the live termination and Cartesian action path. The HIL episode-ended prompt is emitted after either reward termination or truncation and therefore is not proof of classifier success. Bottle translation is capped at a 2.333 mm vector norm per 30 Hz step (70 mm/s), rotation at 0.833 deg/step (25 deg/s), and logs expose raw/applied/delta/clipping/current/target every 30 policy steps. | Read-only source/data audit plus this ledger | Success requires `visual_success=True`, `gripper_ok=True`, final `success=True`, and return 1. Across 14,857 v3 demo transitions, translation is median 0.709 mm/step, p95 1.976, max 2.333, and only 1.19% is at the cap. `clipped_xyz=True` identifies the limiter; small `delta_mm` with `clipped_xyz=False` identifies small policy output instead. |
| 27 | Confirmed the live open-gripper visual reward fired correctly at score 0.9615 and return 1. Added tqdm-safe multi-line Actor/Learner event blocks and an explicit actor episode-end reason. Recomputed uncapped repaired demo speeds for candidate limits without changing motion. | `rokae_operator_log.py`, `rokae_env.py`, `rokae_intervention.py`, `rokae_grasp/config.py`, `train_rlpd.py`, focused tests, this ledger | 68 ROKAE tests and 9 train-safety tests pass; both preflights, Python/shell syntax, and scoped diff checks pass. Raw demo clipping rates: 70 mm/s=1.191%, 80=0.512%, 90=0.007%; current cap remains 70 mm/s. |
| 28 | Added three-phase Home telemetry and first-five-post-Home policy diagnostics; explicit checkpoint `y/c`; right-controller reset readiness/manual success/cancel; classifier override preservation; and episode-level replay staging so B discards every policy/intervention row from an operator-mistake episode. | `rokae_env.py`, `rokae_intervention.py`, `rokae_wrappers.py`, bottle `config.py`/`run_actor.sh`, `train_rlpd.py`, focused tests, this ledger | 73 ROKAE tests and 13 train-safety tests pass; actor and learner preflights, Python compile, shell syntax, and scoped whitespace checks pass. Demo baseline: rotvec norm p50=0.052 deg/step, p95=0.203, max=0.270; measured joint-delta norm p50=0.159 deg/step, p95=0.440, max=0.808. No robot motion or training process was started. |
| 29 | Added real-run-only Actor/Learner tee logging with role-specific timestamped files and stable latest links. | bottle `runtime_logging.sh`, `run_actor.sh`, `run_learner.sh`, this ledger | `bash -n` passed. Isolated `/tmp/rokae-hil-logtest.RfvOM3` captured stdout, stderr, and interactive stdin while the latest symlink resolved to the timestamped file. Both hardware-free preflights passed. Existing processes were not restarted, so only the next real launches create `/home/zj/rokae_single/logs/hilserl_bottle_*`. |
| 30 | Completed the checked-in official Franka comparison. Franka runs at 10 Hz with `ACTION_SCALE=(0.01,0.06,1)`, builds every target from measured `currpos`, composes `Exp(rotvec) @ R_current`, sends an absolute quaternion pose, and RAM uses `RelativeFrame` to store/learn tool-frame actions. ROKAE uses the same measured-reference/left-multiply math but runs at 30 Hz, stores base-frame actions, writes Euler absolute targets, and has an additional public-IK acceptance layer. | Read-only source audit plus this ledger | The supplied logs show non-small saturated policy requests, correct `current + applied delta` Python targets, and ROS-reference/`armOut` agreement around micrometers/millidegrees. Thus stale feedback and a missing delta decode are disproven. Driver acceptance and rapidly varying stochastic actions remain live-motion candidates. |
| 31 | Audited the complete offline/online action contract. All 14,857 v3 demo rows exactly match repaired `state(t+1)-state(t)` base-frame deltas, not absolute actions; state order is `[gripper,joints]`. Legacy `action/end` is unusable. The step-10000 saved online buffer contains 465 policy rows at the 2.333 mm/0.833 deg caps and 587 intervention rows whose incorrectly recovered translation has 31.6 mm median and exceeds the policy cap in 100% of rows. | Read-only H5/PKL/source audit plus this ledger | Offline formula/state max error `0.0`; offline-to-online rotation compose max error `2.52e-10 rad`. Policy actual joint-delta norm median `0.00012 deg`; intervention median `0.0105 deg`. Current `step_passive()` uses `armIn_after - armOut_before`, so it labels accumulated tracker error as one-step expert action. No motion semantics were changed. |
| 32 | Implemented the RL-side v4 contract: raw Cartesian `armOut` observation, adjacent `armIn` command delta, 30 Hz all-row timing, 20 mm/axis translation without an extra norm cap, command-relative online decoding, and `armIn_before -> armIn_after` VR recovery. No arm/C++/shared-memory file was changed. | `rl_data_reward_classifer.py`, `rokae_env.py`, ROKAE/bottle configs, launch preflights, focused tests, this ledger | Converter suite: 12 passed. ROKAE environment suite: 74 passed. Source H5 median cadence is ~33.35 ms and replay code schedules formal replay by H5 timestamps; the 20 ms option only serves the handoff/transition. |
| 33 | Generated and audited immutable manifest-v4 data, updated launch defaults to a fresh checkpoint leaf, and completed hardware-free validation. | `record_data/2026-07-20/rl_derived/2026-07-22_11-52-02/`, bottle launchers, tests, this ledger | 50 episodes / 14,858 transitions; state/action recomputation errors `0.0` / `5.96e-8`; checksum and finiteness pass; 25 converter+trainer safety tests and 74 ROKAE tests pass; Actor/Learner preflights load the existing reward classifier with state `(1,7)`. |
| 34 | Added root `replay_rl.py`: manifest/episode resolution, one-H5-anchor normalized SE(3) reconstruction, exact source-timestamp selection, original-H5 audit, clipping diagnostics, fail-closed execution acknowledgements, and delegation to the existing H5 replay backend. No RL/arm/C++ file was changed. | `replay_rl.py`, this ledger | Python compile and help pass. All 50 episodes reconstruct offline: 2 translation-clipped and 1,082 rotation-clipped transitions match the manifest, with zero gripper mismatches. `10_59_51` matches within `0.000002 mm / 0.000004 deg`; `10_58_47` exposes `0.114001 deg` accumulated rotation loss; `14_46_05` exposes the known frames `5→6` and `25→26` plus large accumulated loss. No ROS client, shared-memory channel, or robot motion was started. |
| 35 | Confirmed the new GUI is invoked by omitting `--cli`; revalidated the immutable raw `align_camera` manifest-v4 contract; changed checkpoint choice to `y/n`; added recoverable whole-run archival with broad/non-checkpoint path refusal; and exposed the choice in both launchers. | `train_rlpd.py`, `test_train_rlpd_safety.py`, bottle `run_actor.sh`, `run_learner.sh`, `runtime_logging.sh`, `view_pkl.py`, this ledger | 16 focused trainer-safety tests pass. Actor and learner preflights pass independently against action `(7,)`, Cartesian state `(1,7)`, 50 manifest-v4 demos, 30 Hz, classifier `left+gripper_open`, and separate GPUs. Python/shell syntax and scoped diff checks pass. No v4 checkpoint directory, training process, or robot motion was created. |

## 7. Validation Commands
```bash
source /opt/ros/humble/setup.bash
export PYTHONPATH=/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples:/home/zj/rokae_single/src/reinforcement_learning/hil-serl/serl_launcher:/home/zj/rokae_single/src/reinforcement_learning/hil-serl/serl_robot_infra:${PYTHONPATH:-}
/home/zj/anaconda3/envs/hilserl/bin/python -m unittest tests.test_rl_data_tools tests.test_train_rlpd_safety
/home/zj/anaconda3/envs/hilserl/bin/python -m unittest discover -s src/reinforcement_learning/hil-serl/serl_robot_infra/tests -p 'test_rokae*.py'
PREFLIGHT_ONLY=1 bash src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_actor.sh
PREFLIGHT_ONLY=1 bash src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_learner.sh
git -C src/reinforcement_learning/hil-serl diff --check
python -m py_compile replay_rl.py
python replay_rl.py record_data/2026-07-20/rl_derived/2026-07-22_11-52-02/demo --episode 10_58_47
python replay_rl.py record_data/2026-07-20/rl_derived/2026-07-22_11-52-02/demo --episode 14_46_05
```

## 8. Open Questions / Blockers
- The v4 migration is complete and has no software blocker for a fresh training run, but real robot validation remains intentionally unexecuted by Codex.
- The user will set/verify the arm-side period independently; this phase changed only the RL side and fixes it at 30 Hz.
- Two transitions in episode `14_46_05` exceed 20 mm on one translation axis (frames 5→6 and 25→26), and the retained rotation budget clips 1,082/14,858 deltas. The user accepts both as small/non-blocking dataset effects for initial training.
- RL itself requires no joint target or RL-side IK: it emits Cartesian deltas. The current driver still performs an SDK public-IK finite/reachability guard and sends Cartesian ServoL commands; keep command/feedback telemetry visible if that lower-level guard rejects repeated targets.
- Old v3 demos and `bottle_7d_run_01` checkpoints/buffers are intentionally incompatible with the new 7D state/action semantics. Use only manifest-v4 `2026-07-22_11-52-02` and the fresh `bottle_cartesian_command_v4_run_01` checkpoint leaf.
- The current evaluation loop still ignores `truncated`; formal autonomous evaluation should first change it to stop on `done or truncated`.

## 9. Next Step
Start the default fresh manifest-v4 learner, then the real actor after the normal ROS/HIL hardware stack is ready. The default `bottle_cartesian_command_v4_run_01` path does not yet exist, so the first launch starts fresh without a prompt; later launches use `y=resume` or `n=archive-and-start-fresh`.
