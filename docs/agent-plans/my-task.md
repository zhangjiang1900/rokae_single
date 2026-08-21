# Task Ledger: my-task

## 0. Current Objective
Prepare the official 30Hz Rokae HIL-SERL workflow end to end up to the real-robot safety gate: validate 30Hz demonstrations, apply consistent ROI crops, reuse the validated reward classifier, switch Rokae grasp to official-style Cartesian end-effector delta actions, store BC/RLPD demo shards under `src/reinforcement_learning/hil-serl/data/BC`, train BC only as a sanity check, add a minimal RL-only Cartesian ServoL arm-side path for Cartesian online control, document the exact learner/actor flow, and stop before running real robot actor/eval without explicit safety confirmation.

## 1. Success Criteria
- [x] User-visible behavior: there is a repeatable documented command flow from 30Hz ROI demo shards to BC sanity check to reward classifier to actor/learner RL.
- [x] Data validation: 30Hz ROI demo shards are loadable, episode-consistent, reward-labelled, frequency-labelled, and max 300 steps.
- [x] Tests/checks: focused syntax and data-format checks pass for touched HIL-SERL files and generated artifacts.
- [x] Typecheck / lint: touched Python files compile; touched shell scripts pass `bash -n`.
- [x] Build: focused `system` ROS package build passes after adding the VR status topic.
- [x] VR classifier-collection wiring: `record_success_fail.py --control_source=vr` keeps Python passive while existing VR/system teleop owns `shmArmIn`; `/vr/teleop_active` is published by `system_node_vr`.
- [x] Reward data persistence: human-labelled reward samples save one-by-one under `data/reward/MM_DD/HH_MM/` with manifest and summary files.
- [x] VR reward labelling ergonomics: right-controller `A` starts a trajectory, right-controller `A` again saves success, and right-controller `B` cancels the current trajectory.
- [x] Reward reset ergonomics: in recommended VR A/B label mode, success/cancel ends recording only; the operator manually resets/homes before pressing right `A` for the next trajectory.
- [x] Absolute joint action semantics: demo conversion, BC eval, online `RokaeEnv.step()`, VR passive recovery, keyboard intervention, and reward-collection hold actions use the same normalized absolute joint-target convention.
- [x] H5 Cartesian fields: newly generated `*_normalize.h5` and `*_align.h5` write `joints/state/action/end/{position,orientation}` from arm-joint FK, with original `/sampler/end_pos` preserved under `joints/end_topic_backup` when present.
- [x] Official-style Cartesian action semantics: Rokae grasp uses `dx,dy,dz + gripper`, demo conversion writes Cartesian delta actions, and online env writes Cartesian ServoL targets to `shmArmIn.left_arm_cart`.
- [x] RL Cartesian ServoL path: `/arm/switch_servo_rl` can start SDK `cartesianPosition` ServoL, prime current Cartesian pose, and a control thread can send `CartesianPosition` commands from `shmArmIn.left_arm_cart` without changing shared-memory layout.
- [x] BC data location: generated Cartesian BC/RLPD demo shards live under `src/reinforcement_learning/hil-serl/data/BC/`.
- [x] Safety: no real robot actor/evaluation command has been run by Codex.
- [x] Must not change: hardware limits, shared-memory layouts, driver packages, VLA action semantics, credentials, unrelated dirty files, generated data not owned by this task, or `src/arm` outside the explicitly confirmed RL-only Cartesian ServoL path.
- [ ] Real robot RL milestone: actor/learner run only after explicit user confirmation, emergency stop readiness, and robot/camera/gripper preflight checks.

## 2. Scope
### In scope
- Planning and progress tracking in this ledger.
- `src/reinforcement_learning/hil-serl` experiment code and docs for Rokae grasp.
- Existing VR status/button topics needed for VR classifier collection.
- 30Hz pkl conversion/validation from `/mnt/data/rokae_data/grasp_read_bottle`.
- Root `bag_to_h5.py` H5 conversion path used by `record.py` for newly recorded demos.
- Cartesian BC/RLPD demo generation under `src/reinforcement_learning/hil-serl/data/BC`.
- Rokae grasp online EE-delta action decode and Cartesian ServoL target write path inside `src/reinforcement_learning/hil-serl`.
- ROI crop consistency between offline conversion, online env observations, and reward-classifier data.
- Bootstrap reward-classifier data/training for first bring-up, with caveat that human-labelled data is still the official path.
- BC training/evaluation commands as a sanity check only.
- Learner/actor script defaults and documentation that prevent mixing old 10Hz or non-ROI data.

### Out of scope
- Running real robot actor/eval without explicit safety confirmation.
- Changing `src/driver`, shared memory structs, hardware limits, VLA action semantics, or VR motion/IK/filter logic.
- Broad `src/arm` refactors outside the explicitly confirmed RL-only Cartesian ServoL path.
- New `src/system`, driver, or shared-memory behavior changes.
- Reverting unrelated dirty-tree changes.
- Treating BC performance as final RL success.
- Mixing old 10Hz demo pkl files with the current 30Hz ROI workflow.

## 3. Plan
### Phase 1: Discovery / Ledger Setup
- [x] Read active repository instructions in `AGENTS.md`.
- [x] Read this ledger and project structure/README/build/test configuration.
- [x] Record objective, success criteria, scope, plan, context, validation commands, and next step.

### Phase 2: 30Hz Data Analysis
- [x] Confirm 30Hz shard counts, transition counts, rewards, episode boundaries, and `conversion_hz`.
- [x] Check action/gripper alignment and image visibility.
- [x] Decide not to use old 10Hz data.
- [x] Prune complete episodes longer than 300 steps instead of trimming them.

### Phase 3: ROI Crop Pipeline
- [x] Add shared crop/resize helper in `serl_robot_infra/rokae_env/rokae_env.py`.
- [x] Export the helper from `serl_robot_infra/rokae_env/__init__.py`.
- [x] Define task crops in `examples/experiments/rokae_grasp/config.py`.
- [x] Make `examples/h5_to_hilserl_demos.py` use the same crop path as online env observations.
- [x] Generate ROI-cropped 30Hz short300 shards.

### Phase 4: Reward Classifier
- [x] Add `examples/make_classifier_data_from_demos.py` for demo-derived bootstrap classifier data.
- [x] Generate bootstrap success/failure classifier pkl files.
- [x] Train classifier checkpoint `classifier_ckpt/checkpoint_150`.
- [x] Configure conservative `reward_classifier_threshold = 0.95` plus gripper-closed gate.
- [x] Collect official human-labelled classifier data with `record_success_fail.py` before serious real RL.
- [x] Add VR passive control source for official human-labelled classifier data collection.
- [x] Save official reward-classifier samples as per-sample timestamped files under `data/reward`.
- [x] Add offline classifier scoring so the trained reward model is checked before live RL.

### Phase 5: BC Sanity Check
- [x] Train BC on ROI-cropped short300 30Hz shards into `examples/bc_ckpt_hz30_short300_roi`.
- [x] Confirm checkpoint tail through `checkpoint_19990`.
- [ ] Evaluate one real trajectory only after user confirms robot readiness.
- [ ] Use `--eval_debug` logs to verify policy action norm, commanded step, actual joint movement, gripper command sign, reward, done, and truncation.

### Phase 6: Real Actor/Learner RL
- [x] Update `run_learner.sh` and `run_actor.sh` defaults to the ROI short300 demo dir and a separate ROI checkpoint dir.
- [x] Fix auto-shard selection so a final partial shard such as `5_demos_..._shard004.pkl` is not dropped.
- [ ] Start learner only after user confirms the run.
- [ ] Start actor only after learner is ready and robot preflight passes.
- [ ] Use human intervention to correct unsafe/unproductive behavior; record intervention rate and examples.
- [ ] Monitor reward, episode length, intervention counts, checkpointing, and WandB/run logs.

### Phase 7: Cleanup / Handoff
- [x] Update official local workflow doc.
- [x] Record validation results and next exact safety-gated step in this ledger.
- [ ] Keep updating this ledger after any robot run, safety event, or context handoff.

### Phase 8: RL-Only Cartesian ServoL Bring-Up
- [x] Get explicit user confirmation to modify the safety-sensitive arm-side RL servo path.
- [x] Add failing static tests for the RL Cartesian ServoL path.
- [x] Add `_controlThreadFunc_Cas()` and switch the control-thread entry to the compatibility thread that preserves existing joint-servo branches.
- [x] Change only `/arm/switch_servo_rl` internals to start `RtControllerMode::cartesianPosition`, prime current Cartesian pose, and enable the RL Cartesian branch.
- [x] Build or syntax-validate the focused arm package without running hardware motion.

### Phase 9: HIL-SERL Online Cartesian Writer
- [x] Add failing tests proving `cartesian_delta` must write `left_arm_cart`, not `left_arm_joints`.
- [x] Preserve existing Cartesian command fields when joint sync writes happen, and preserve existing joint fields when Cartesian step writes happen.
- [x] Make `RokaeEnv.step()` read current Cartesian pose, add xyz delta, preserve orientation, and write `shmArmIn.left_arm_cart`.
- [x] Update BC eval debug to report Cartesian motion from `/arm/get_info.pose_left` when available.
- [x] Validate touched Python files without running real robot motion.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-02 | Use this ledger as the durable source of truth for the 30Hz HIL-SERL sequence. | The task spans data, ROI, classifier, BC, and real robot RL. | Continue with chat-only commands. |
| 2026-07-02 | Treat `demo_data_hz30*` 30Hz data as the only valid family for this run. | Prevent accidental mixing with old 10Hz pkl files. | Auto-globbing all `demo_data/*.pkl`. |
| 2026-07-02 | Follow official order: data validation, ROI, reward classifier, BC sanity, then actor/learner with intervention. | HIL-SERL depends on visual reward and human-in-the-loop correction. | Running long real RL directly from BC or weak heuristic reward. |
| 2026-07-02 | Keep `EnvConfig.HZ=30` and `MAX_EPISODE_LENGTH=300`. | User requested official-style 30Hz and short horizon. | Reverting to 10Hz; increasing episode budget before confirming behavior. |
| 2026-07-02 | Drop full demos longer than 300 steps instead of trimming. | Success labels are final-transition labels; trimming removes the reward. | Trim at 300; train on all 50 full demos. |
| 2026-07-02 | Use square 480x480 ROI crops: head `[0:480,80:560]`, left `[0:480,160:640]`, right `[0:480,0:480]`. | Keeps object/gripper visible and matches 128x128 policy input with less background. | Use raw full-frame resize for RL. |
| 2026-07-02 | Bootstrap classifier from demos is acceptable only for bring-up. | It is not independent human-labelled success/failure data and can overfit demo endings. | Treat bootstrap classifier as final official reward. |
| 2026-07-02 | Use threshold `0.95` for classifier reward. | Offline timeline had early false positives at lower threshold; false positives are unsafe for RL termination. | Threshold `0.7`. |
| 2026-07-02 | Disable the gripper-state reward gate by default. | Rokae demo gripper state is continuous and success frames sit near 0, so `state[-1] >= 0.5` rejects valid successes. | Keep the uncalibrated `state[-1] >= 0.5` gate. |
| 2026-07-02 | Store official human-labelled classifier data in `classifier_data_human/`. | Avoid silently mixing official labels with demo-derived bootstrap data. | Reuse `classifier_data/` for both bootstrap and human labels. |
| 2026-07-02 | Default learner/actor scripts to ROI short300 data and `checkpoints_hz30_short300_roi`. | Avoid resuming/mixing non-ROI runs by accident. | Keep old `demo_data_hz30` and `checkpoints` defaults. |
| 2026-07-02 | Select demo shards by latest timestamp group, not by filename prefix. | The final shard can be `5_demos_...`, so prefix-based matching only found one shard. | Use `${latest%_shard*.pkl}` prefix matching. |
| 2026-07-03 | Use VR passive classifier collection as the recommended path. | Keyboard joint-delta collection is too fast and unnatural; existing VR teleop already owns `shmArmIn` and is closer to how demos are collected. | Tune keyboard hold/scale first; make Python write VR-derived actions. |
| 2026-07-03 | Publish `/vr/teleop_active` from `system_node_vr` as `remote online && LB pressed`. | This matches the existing `left_arm_action = button_LB continuous` mapping without changing VR motion logic, filters, shared memory layout, arm RT, or SDK code. | Modify `remote_plan_rokae` internals; infer activity only from Python-side joint deltas. |
| 2026-07-03 | In classifier collection, reset by human `SPACE` by default, not by env reward or 300-step truncation. | `EnvConfig.MAX_EPISODE_LENGTH=300` at 30Hz caused automatic home/reset every 10 seconds during VR label collection, interrupting the intended human-labelled workflow. | Increase global RL horizon; keep automatic truncation reset in classifier collection. |
| 2026-07-03 | Store new reward labels in `data/reward/MM_DD/HH_MM/` as one pkl per sample. | Single-sample files make bad labels easy to inspect and delete; `manifest.jsonl` and `summary.json` preserve session-level traceability. | Continue saving large bundled partial pkl files under `classifier_data_human/`. |
| 2026-07-03 | Add `C` to cancel only the current reward-label trial and preserve raw camera images in reward pkl files. | Operators need a fast way to discard a bad placement/control segment without deleting previous trials; raw full-resolution images allow future reprocessing at higher input resolution. | Manually delete bad files after collection; only save 128x128 ROI observations. |
| 2026-07-03 | Use right-controller A/B as the default label source when `--control_source=vr`. | This matches `record.py`, removes per-trial keyboard/Enter friction, and keeps Python read-only on the VR motion path. | Continue using keyboard `SPACE/C` as the main VR label path. |
| 2026-07-03 | Add `--post_reset_wait_sec`, defaulting to 3 seconds, for reward collection resets. | After success/cancel the arm homes immediately; a short settle pause makes placing the next object and operating VR less rushed. | Require the operator to manually wait before pressing right `A`. |
| 2026-07-03 | Use `/arm/set_joint` for script-driven Rokae grasp reward resets and sync `shmArmIn` from measured joints before enabling RL servo. | This remains available for explicit automatic reset/debug mode. | Keep first-reset-only set_joint plus Python ramp; rely on sleep without syncing shared memory. |
| 2026-07-05 | Do not use `remote_plan_rokae.cpp` changes as the reward-collection fix. | The user explicitly requested no further changes to `remote_plan_rokae.cpp`; reward collection should be solved inside `src/reinforcement_learning`. | Continue system-side idle-hold modifications for this workflow. |
| 2026-07-05 | In recommended VR A/B reward collection, right `A` success and right `B` cancel end recording only; no auto home/reset follows. | This avoids servo-mode handoff jitter and stale system writer interactions after each label. The operator can manually reset using the trusted robot/VR workflow before starting the next sample. | Automatically call `env.reset()` after every success/cancel; emulate right-X/system reset from the RL script. |
| 2026-07-05 | In recommended VR A/B reward collection, also skip the startup `env.reset()`. | After restoring the system backup, `/arm/set_joint` can fail with `path_list.sys`/MoveAbsJ errors during startup reset. Reward collection should not depend on `/arm/set_joint`; the operator manually homes/resets before pressing right `A`. | Keep startup `env.reset()` and only avoid resets after labels; modify arm/system set_joint behavior. |
| 2026-07-05 | When startup `env.reset()` is skipped, still enable RL servo at the current measured pose. | VR teleop needs RL servo mode enabled to follow shared-memory targets, but reward collection must avoid `/arm/set_joint` on the restored system stack. | Leave servo mode entirely manual; re-enable full startup `env.reset()`. |
| 2026-07-05 | Curate the 12:31 reward session by dropping the last 4 failure samples before each success. | Visual inspection showed pre-success failure samples can look nearly identical to success frames, creating false-negative noise for the classifier. | Train directly on all 1245 failures; delete raw data. |
| 2026-07-05 | Switch Rokae grasp BC/RL actions from joint deltas to normalized absolute joint targets. | Live BC eval still showed large target gaps and negligible actual motion under delta-style action semantics. The Rokae servo consumes absolute joint targets, so the policy action should directly represent the intended absolute joint target instead of relying on delta accumulation. | Keep delta actions anchored at actual joints; keep accumulating on stale commanded targets. |
| 2026-07-05 | Encode keyboard intervention and reward-collection hold actions through the active env action convention. | In absolute mode, a zero action means `home`, not "hold current"; old keyboard deltas would decode to unsafe global targets. | Leave keyboard intervention as raw delta actions; disable keyboard fallback entirely. |
| 2026-07-06 | Generate primary H5 end-effector pose fields from arm-joint FK, not from `/sampler/end_pos`. | The user wants `normalize.h5` and `align.h5` to carry Cartesian pose computed from the recorded joint stream; this also makes action/end consistent with the currently written action/arm convention. | Require `/sampler/end_pos` for H5 conversion; leave topic end pose as the primary field; build a C++/pybind dependency around the system solver. |
| 2026-07-06 | Switch the next official Rokae grasp workflow to Cartesian `dx,dy,dz + gripper` actions. | This matches the official HIL-SERL emphasis on end-effector action space for manipulation and avoids joint-space BC/RL error amplification. | Continue tuning joint delta quantiles; jump directly to 6D pose deltas. |
| 2026-07-06 | Keep the first Cartesian policy to xyz deltas only and decode with local DLS IK inside `src/reinforcement_learning/hil-serl`. | The H5 data now has FK-derived end positions, and this avoids changing `src/system`, shared memory, or VR teleop behavior. | Modify `remote_plan_rokae.cpp`; add orientation deltas before xyz-only control is validated. |
| 2026-07-06 | Store the active Cartesian BC/RLPD shards under `data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi/`. | Separates official-style training data from legacy `examples/demo_data*` experiments and prevents script auto-globs from mixing action modes. | Continue writing new shards under `examples/demo_data_hz30_short300_roi_deltaq995/`. |
| 2026-07-06 | Add a minimal RL-only Cartesian ServoL path in `src/arm` after explicit user confirmation. | Live Cartesian BC eval showed model deltas are small but actual motion is much slower through Python IK plus ServoJ; SDK ServoL should let the arm consume Cartesian targets directly. | Keep tuning ServoJ/IK target following first; modify shared-memory layout or system VR path. |
| 2026-07-06 | Change online `cartesian_delta` execution to write `shmArmIn.left_arm_cart` directly instead of solving IK and writing `left_arm_joints`. | The arm-side RL path now runs SDK ServoL and reads Cartesian targets; continuing to write joints would hold pose or command the wrong branch. | Keep Python IK plus ServoJ; make arm thread read both command spaces simultaneously. |
| 2026-07-07 | Record the arm servo thread pairing and future minimal dispatch rule in a project-local `rokae-arm` skill before more arm-side changes. | The current issue spans VR/VLA joint ServoJ and RL Cartesian ServoL; preserving the conclusion outside chat reduces the risk of mixing modes or re-editing unrelated system code after context resets. | Leave the conclusion only in chat; immediately modify `threadFuncControl` without documenting the safety model. |
| 2026-07-07 | Rename the active joint servo internals to `switchServoMode_vr` and `_controlThreadFunc_joint`, and remove driver/header references to AR5 methods the user deleted. | The codebase now intentionally keeps a smaller arm API surface; stale declarations/calls caused linker failures and obscured the VR/VLA/RL servo split. | Reintroduce wrapper definitions for deleted methods; keep dispatching through old `v3/v5/v6/v7` names. |
| 2026-07-08 | Treat Cartesian VR as a target-generation layer, not as a complete Franka-style Cartesian impedance controller. Add an independent Cartesian target tracker/filter in `remote_plan_rokae_cas` instead of holding orientation fixed or reusing joint IK filtering. | RLinf/Franka uses Cartesian impedance tracking plus realtime reference clipping/target filtering; Rokae `switchServoMode_RL` currently starts SDK ServoL and `_controlThreadFunc_Cas()` directly transmits `left_arm_cart`, so the system-side Cartesian plan must provide continuous, bounded, reachable pose targets before ServoL. | Assume per-step clipping alone is equivalent to Franka impedance control; hold orientation fixed permanently; reuse joint-space IK filtering in Cartesian ServoL mode. |

## 5. Important Context
- Active repository instruction file: `/home/zj/rokae_single/AGENTS.md`.
- Project-local arm servo skill: `src/skill/rokae-arm/SKILL.md`. It captures the current conclusion that `switchServoMode_vr` and `switchServoMode_VLA` are joint ServoJ paths, `switchServoMode_RL` is the Cartesian ServoL path, `_controlThreadFunc_joint` and `_controlThreadFunc_Cas` must not both send to `rtCon_`, and `threadFuncControl` should wait for an enabled mode then dispatch to the correct loop.
- Task focus: `/home/zj/rokae_single/src/reinforcement_learning/hil-serl`.
- Official local workflow doc: `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md`.
- VR classifier collection status topic: `/vr/teleop_active`, published by `src/system/src/system_node_vr.cpp`.
- Legacy delta ROI data dir: `src/reinforcement_learning/hil-serl/examples/demo_data_hz30_short300_roi/`.
- Legacy delta ROI BC checkpoint dir: `src/reinforcement_learning/hil-serl/examples/bc_ckpt_hz30_short300_roi/`.
- Bootstrap classifier data dir: `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/classifier_data/`.
- Legacy official human-labelled classifier data dir: `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/classifier_data_human/`.
- Current official reward-label data root: `src/reinforcement_learning/hil-serl/data/reward/`.
- Current curated reward-label data dir for training: `src/reinforcement_learning/hil-serl/data/reward_curated/07_05_12_31_drop_last4/`.
- Current classifier checkpoint dir: `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/classifier_ckpt/`.
- Rokae grasp online policy execution now uses `EnvConfig.ACTION_MODE = "cartesian_delta"`: model actions are normalized `dx,dy,dz` in meters plus gripper; `RokaeEnv.step()` reads current `/arm/get_info.pose_left`, adds the xyz delta, preserves orientation, and writes `[x,y,z mm, rx,ry,rz deg]` to `shmArmIn.left_arm_cart`.
- Current Cartesian BC/RLPD demo dir: `src/reinforcement_learning/hil-serl/data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi/`.
- Current Cartesian BC checkpoint dir to train next: `src/reinforcement_learning/hil-serl/examples/bc_ckpt_cartesian_xyz_delta_30hz_roi/`.
- RL ServoL shared-memory convention: `shmArmIn.left_arm_cart = [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]`; arm code converts to SDK `CartesianPosition.pos` in meters/radians.
- ServoJ/ServoL mutual exclusion: `/arm/switch_servo_rl` sets `rt_use_control_loop_rl_cartesian_=true` and `rt_use_control_loop_v4_=false`, so the arm RT thread sends only `CartesianPosition` in RL mode. Shared memory has no ownership lock, so do not run another writer such as VR teleop/VLA actor at the same time as the RL actor.
- Current Cartesian RLPD checkpoint dir default: `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/checkpoints_cartesian_xyz_delta_30hz_roi/`.
- Historical absolute online policy used `EnvConfig.ACTION_MODE = "absolute"` with `home_rad + action[:7] * JOINT_RANGE_RAD`, then wrote directly to `shmArmIn`.
- Current absolute ROI demo dir: `src/reinforcement_learning/hil-serl/examples/demo_data_hz30_short300_roi_abs/`.
- Current absolute BC checkpoint dir: `src/reinforcement_learning/hil-serl/examples/bc_ckpt_hz30_short300_roi_abs/`.
- Current delta-quantile ROI demo dir: `src/reinforcement_learning/hil-serl/examples/demo_data_hz30_short300_roi_deltaq995/`.
- Historical delta-quantile BC checkpoint dir: `src/reinforcement_learning/hil-serl/examples/bc_ckpt_hz30_short300_roi_deltaq995/`.
- Historical joint-delta Rokae grasp action mode was `delta_quantile`, with `DELTA_QUANTILE=0.995` and per-joint `DELTA_SCALE_RAD=[0.017181, 0.026739, 0.014032, 0.041295, 0.029240, 0.041108, 0.028330]`.
- Current action scale is `EE_DELTA_SCALE_M=[0.02,0.02,0.02]` with `EE_MAX_STEP_M=0.03`; only xyz deltas are learned in this first Cartesian version, not orientation deltas.
- New recordings converted by root `bag_to_h5.py` now write `joints/state/end/*` and `joints/action/end/*` by applying a Python port of `vfa7_fk_tool(q, false)` to `joints/state/action/arm/position`; positions are meters and orientations are `wxyz` quaternions.
- If `/sampler/end_pos` exists in the bag, it is preserved under `joints/end_topic_backup/*` for comparison/debugging, but it is not the primary `joints/*/end/*` source.
- Use `TF_ENABLE_ONEDNN_OPTS=0` for HIL-SERL commands.
- For CPU-only JAX validation, prefer `JAX_PLATFORMS=cpu`.
- `train_bc.py` checkpoint is for BC sanity/eval; current `train_rlpd.py` does not automatically initialize SAC-RLPD from the BC checkpoint.
- `train_rlpd.py --learner` loads demos into the demo buffer and waits for online actor data before training. Current default `training_starts` is 100 online transitions.
- If automatic reset mode is explicitly enabled for debugging, `rokae_grasp` reset still uses `switch_servo_rl(False) -> /arm/set_joint -> sync/read back shmArmIn current joints -> switch_servo_rl(True) -> post-reset wait`.
- In recommended VR A/B reward collection, startup and A/B labels do not call `env.reset()` or `/arm/set_joint`. Startup still syncs the current joint target and calls `/arm/switch_servo_rl` with `servo_mode=True`; the operator manually resets/homes/places the object, then presses right `A` to start each trajectory.
- Do not modify `/home/zj/rokae_single/src/system/src/plan/remote_plan_rokae.cpp` for the current reward-collection fix.
- The worktree is dirty with many unrelated changes; do not revert them.

## 6. Progress Log
| Step | What changed | Files / artifacts | Validation |
|---|---|---|---|
| 1 | Read `long-task-ledger`, root `AGENTS.md`, initial ledger, README/build/test structure, and task template. | `AGENTS.md`, `README.md`, `build.sh`, `docs/agent-plans/my-task.md` | Discovery completed. |
| 2 | Completed read-only 30Hz shard analysis and contact sheet. | `docs/agent-plans/my-task-30hz-data-analysis.md`, `docs/agent-plans/my-task-30hz-contact-sheet.png` | 5 shards, 50 demos, 14088 transitions, 50 rewards, `conversion_hz=[30]`; h5-to-pkl action diff 0.0; gripper mismatches 0; saturation 0. |
| 3 | Generated official short-horizon 30Hz set by pruning 15 demos longer than 300 steps. | `examples/demo_data_hz30_short300/` | 4 shards, 35 demos, 9097 transitions, 35 rewards, max length 300. |
| 4 | Trained BC on non-ROI short300 data as an intermediate sanity check. | `examples/bc_ckpt_hz30_short300/` | Checkpoint tail through `checkpoint_19990`. |
| 5 | Implemented consistent ROI crop path for offline conversion and online observations. | `serl_robot_infra/rokae_env/rokae_env.py`, `serl_robot_infra/rokae_env/__init__.py`, `examples/experiments/rokae_grasp/config.py`, `examples/h5_to_hilserl_demos.py` | Python compile passed; fake-env observation compatibility previously checked. |
| 6 | Generated ROI short300 demo shards. | `examples/demo_data_hz30_short300_roi/` | 4 shards, 35 episodes, 9097 transitions, 35 rewards, `conversion_hz=[30]`, max episode length 300. |
| 7 | Built demo-derived bootstrap classifier dataset and trained classifier. | `examples/make_classifier_data_from_demos.py`, `classifier_data/rokae_grasp_30hz_roi_bootstrap_success.pkl`, `classifier_data/rokae_grasp_30hz_roi_bootstrap_failure.pkl`, `classifier_ckpt/checkpoint_150` | Success samples 210; failure samples 600; sample shapes `state=(1,8)`, images `(1,128,128,3)`; checkpoint exists. |
| 8 | Trained BC on ROI short300 data. | `examples/bc_ckpt_hz30_short300_roi/` | Checkpoint tail through `checkpoint_19990`; WandB run recorded earlier as `rokae_grasp_20260702_192946`. |
| 9 | Updated official workflow doc and learner/actor script defaults for ROI short300. | `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md`, `run_learner.sh`, `run_actor.sh` | `bash -n` passed; script shard resolution returns all 4 ROI shards. |
| 10 | Hardened reward-classifier collection/training/evaluation flow without running the robot. | `examples/record_success_fail.py`, `examples/train_reward_classifier.py`, `examples/eval_reward_classifier.py`, `examples/experiments/rokae_grasp/config.py`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md` | Python compile passed; eval smoke test on existing bootstrap classifier with `JAX_PLATFORMS=cpu` reported success/failure separation at threshold 0.95. |
| 11 | Fixed reward-classifier live collection keyboard control for SSH/terminal use. | `examples/record_success_fail.py`, `serl_robot_infra/rokae_env/rokae_intervention.py`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md` | Python compile passed; `KeyboardInterventionSource.feed_key()` smoke test produced joint/gripper intervention actions and `clear()` removed stale keys. |
| 12 | Added VR passive reward-classifier collection path. | `src/system/src/system_node_vr.{h,cpp}`, `src/system/CMakeLists.txt`, `src/system/package.xml`, `examples/record_success_fail.py`, `examples/experiments/rokae_grasp/config.py`, `serl_robot_infra/rokae_env/rokae_intervention.py`, `serl_robot_infra/tests/test_rokae_env_reset.py`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md` | Python compile passed; Rokae env unittest passed; `colcon build --packages-select system` passed with pre-existing warnings. |
| 13 | Fixed VR classifier collection auto-resetting every 10 seconds. | `examples/record_success_fail.py`, `serl_robot_infra/tests/test_rokae_env_reset.py`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md` | Red-green test added for reset policy; Rokae env unittest now has 12 tests passing. |
| 14 | Reworked reward-label persistence into timestamped per-sample files and recursive train/eval loading. | `examples/reward_data_utils.py`, `examples/record_success_fail.py`, `examples/train_reward_classifier.py`, `examples/eval_reward_classifier.py`, `serl_robot_infra/tests/test_rokae_env_reset.py`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md` | Python compile passed; unittest now has 15 tests passing; diff whitespace check passed. |
| 15 | Added cancel-current-trial key and raw full-resolution image preservation for reward labels. | `examples/reward_data_utils.py`, `examples/record_success_fail.py`, `serl_robot_infra/rokae_env/rokae_env.py`, `serl_robot_infra/tests/test_rokae_env_reset.py`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md` | Python compile passed; unittest now has 18 tests passing; diff whitespace check passed. |
| 16 | Added right-controller A/B reward-labelling mode modelled after `record.py`. | `examples/record_success_fail.py`, `serl_robot_infra/tests/test_rokae_env_reset.py`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md` | Red-green tests added for A/B edge detection and label state machine; Python compile passed; unittest now has 21 tests passing; touched-file whitespace check passed. |
| 17 | Added a configurable post-home settle wait for reward collection. | `examples/record_success_fail.py`, `serl_robot_infra/tests/test_rokae_env_reset.py`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md` | Red-green test added for reset option propagation; Python compile passed; unittest now has 22 tests passing. |
| 18 | Changed Rokae grasp reward reset back to set-joint every time, with shared-memory target sync/readback before servo re-engage. | `serl_robot_infra/rokae_env/rokae_env.py`, `examples/experiments/rokae_grasp/config.py`, `serl_robot_infra/tests/test_rokae_env_reset.py`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md`, `docs/agent-plans/my-task.md` | Red-green tests added for config and shm readback handoff; Python compile passed; 24 Rokae env tests OK; trailing-whitespace scan clean. |
| 19 | Superseded system-side VR idle/release direction; it is no longer the current reward-collection fix. | Historical note only. Do not use this row as current implementation guidance. | Superseded by step 20 after user requested no `remote_plan_rokae.cpp` changes. |
| 20 | Changed recommended VR reward collection to manual reset after labels. Right `A` starts; right `A` success or right `B` cancel ends the trajectory without script-driven reset/home/servo switching. | `src/reinforcement_learning/hil-serl/examples/record_success_fail.py`, `src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py`, `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md`, `docs/agent-plans/my-task.md` | Red-green tests added for manual-reset label default and reset suppression; 26 Rokae env tests OK. |
| 21 | Fixed restored-system reward collection startup by skipping initial env reset in recommended VR A/B manual-reset mode. | `src/reinforcement_learning/hil-serl/examples/record_success_fail.py`, `src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py`, `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md`, `docs/agent-plans/my-task.md` | Red-green tests added for startup reset skipping; 28 Rokae env tests OK. |
| 22 | Added startup RL-servo enable without home/set_joint for VR manual-reset reward collection. | `src/reinforcement_learning/hil-serl/examples/record_success_fail.py`, `src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py`, `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md`, `docs/agent-plans/my-task.md` | Red-green tests added for servo-on startup handoff; 30 Rokae env tests OK. |
| 23 | Collected and audited the official 12:31 reward session, then created a non-destructive curated training set. | `data/reward/07_05/12_31/`, `data/reward_curated/07_05_12_31_drop_last4/`, `docs/agent-plans/my-task.md` | Raw session complete: 50 success, 1245 failure, 3 cancels. Curated set: 50 success, 1045 failure, 200 near-success failures dropped. Shapes/labels/rewards/dones/masks validated; visual contact sheets checked. |
| 24 | Evaluated the human-labelled reward classifier on both curated and raw 12:31 data, then made it the active experiment classifier. | `classifier_ckpt_human_12_31_drop_last4/checkpoint_150`, `classifier_ckpt -> classifier_ckpt_human_12_31_drop_last4`, `classifier_ckpt_bootstrap_0705_131950/`, `data/reward_curated/07_05_12_31_drop_last4/`, `data/reward/07_05/12_31/` | Curated eval at threshold 0.95: 50 TP, 1045 TN, 0 FP, 0 FN. Raw eval: 50 TP, 1147 TN, 98 FP, 0 FN; raw FP samples are visually/temporally near-success negatives that were excluded from the curated set. Old bootstrap classifier was preserved before switching the active path. |
| 25 | Diagnosed BC eval drift and switched Rokae grasp online delta execution from commanded-target accumulation to actual-joint anchoring. | `examples/experiments/rokae_grasp/config.py`, `serl_robot_infra/tests/test_rokae_env_reset.py`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md`, `docs/agent-plans/my-task.md` | Offline BC checkpoint check on demo observations showed the policy is not constant and matches expert actions reasonably; live debug showed target accumulation outrunning actual joints. Added RED/GREEN tests for `ACTION_TARGET_REFERENCE="actual"` and actual-reference step behavior. |
| 26 | Switched the current Rokae grasp flow to normalized absolute joint targets and fixed action producers that were still delta/zero-action oriented. | `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_env.py`, `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_intervention.py`, `src/reinforcement_learning/hil-serl/examples/h5_to_hilserl_demos.py`, `src/reinforcement_learning/hil-serl/examples/record_success_fail.py`, `src/reinforcement_learning/hil-serl/examples/train_bc.py`, `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/config.py`, `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md`, `src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py`, `docs/agent-plans/my-task.md` | RED/GREEN tests added for absolute hold-current and keyboard small-step intervention; 36 Rokae env tests OK. Absolute demo shards validated: 4 shards, 9097 transitions, 35 episodes, `action_mode=absolute`, no saturation, decoded next-joint max error `4.75e-08` rad. BC checkpoint sanity on 64 demo observations: arm action MAE `0.0464`, RMSE `0.0776`, gripper sign accuracy `1.0`. |
| 27 | Added joint-FK Cartesian pose generation to the H5 conversion path used by `record.py`. | `bag_to_h5.py`, `tests/test_bag_to_h5_fk.py`, `docs/agent-plans/my-task.md` | RED/GREEN unittest added for missing `/sampler/end_pos`; Python compile passed; smoke-converted `/mnt/data/rokae_data/grasp_read_bottle/15_35_16/bag` to `/tmp/rokae_fk_h5_smoke` and confirmed both H5 outputs contain FK end pose, topic backup, nonzero action/end, and unit quaternions. |
| 28 | Implemented official-style Cartesian action conversion and online decode path. | `serl_robot_infra/rokae_env/rokae_env.py`, `serl_robot_infra/rokae_env/rokae_kinematics.py`, `serl_robot_infra/rokae_env/rokae_intervention.py`, `serl_robot_infra/rokae_env/__init__.py`, `examples/h5_to_hilserl_demos.py`, `examples/train_bc.py`, `serl_launcher/serl_launcher/agents/continuous/sac_hybrid_single.py`, `examples/experiments/rokae_grasp/config.py`, `examples/experiments/rokae_grasp/run_learner.sh`, `examples/experiments/rokae_grasp/run_actor.sh`, `examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md`, `serl_robot_infra/tests/test_rokae_env_reset.py`, `docs/agent-plans/my-task.md` | RED/GREEN tests added for `end_effector_delta_to_policy_action`, action-space shape `(4,)`, FK/IK small xyz solve, Cartesian env step, and keyboard xyz intervention; 44 Rokae env tests OK. |
| 29 | Generated and validated active Cartesian BC/RLPD shards under `data/BC`. | `data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi/` | 4 shards, 35 episodes, 9097 transitions, 35 success rewards, `conversion_hz=[30]`, `action_mode=['cartesian_delta']`, action shape `(4,)`, max episode length 300; xyz saturation 156/27291 values (`0.57%`); gripper values `[-1,1]`. BC and RLPD fake-env agent initialization passed with action_space `(4,)`. |
| 30 | Added a minimal RL-only Cartesian ServoL arm path. The compatibility control thread preserves existing v4/v7 joint-servo branches and adds an RL Cartesian branch reading `shmArmIn.left_arm_cart` as `[mm,deg]` and sending SDK `CartesianPosition`; `/arm/switch_servo_rl` now starts `RtControllerMode::cartesianPosition` and primes current TCP pose instead of zeroing Cartesian shared memory. | `src/arm/src/rokae_ar5_07.cpp`, `src/arm/src/rokae_ar5_07.h`, `tests/test_rokae_rl_cartesian_servo_static.py`, `docs/agent-plans/my-task.md` | RED static test failed before implementation; GREEN static test passed. `git diff --check` passed. `colcon build --packages-select rokae_arm` passed with pre-existing warnings. No live robot motion was run by Codex. |
| 31 | Changed online HIL-SERL `cartesian_delta` execution to write Cartesian ServoL targets. `RokaeEnv.step()` now writes `left_arm_cart` and no longer runs Python IK/write-joints for Cartesian policy actions; joint/cart shared-memory writers preserve the other command space; BC eval debug can use Cartesian pose debug fields. | `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_env.py`, `src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py`, `src/reinforcement_learning/hil-serl/examples/train_bc.py`, `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/config.py`, `src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md`, `docs/agent-plans/my-task.md` | RED/GREEN unittest: 45 tests OK after implementation. Python compile passed for touched files. `git diff --check` passed. No live robot motion was run by Codex. |
| 32 | Created a project-local `rokae-arm` skill documenting VR/VLA/RL servo pairing, command-space ownership, `threadFuncControl` dispatch guidance, and validation commands. No arm business code was changed in this step. | `src/skill/rokae-arm/SKILL.md`, `src/skill/rokae-arm/agents/openai.yaml`, `docs/agent-plans/my-task.md` | `quick_validate.py /home/zj/rokae_single/src/skill/rokae-arm` passed. |
| 33 | Renamed the active joint servo internals and implemented mode-gated control-thread dispatch. Removed stale header/driver references to deleted AR5 methods and replaced node-side Cartesian distance checks with a local helper. | `src/arm/src/rokae_ar5_07.cpp`, `src/arm/src/rokae_ar5_07.h`, `src/arm/src/rokae_arm_driver_node_ar5.cpp`, `tests/test_rokae_rl_cartesian_servo_static.py`, `src/skill/rokae-arm/SKILL.md`, `docs/agent-plans/my-task.md` | RED static test failed on old names/stale deleted-method calls; GREEN static test passed: 10 tests OK. `git diff --check` passed. `colcon build --packages-select rokae_arm` passed with warnings only. No live robot motion was run by Codex. |

## 7. Validation Commands Run
```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl
source env_hilserl.sh
TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile \
  examples/h5_to_hilserl_demos.py \
  examples/make_classifier_data_from_demos.py \
  examples/experiments/rokae_grasp/config.py \
  serl_robot_infra/rokae_env/rokae_env.py \
  serl_robot_infra/rokae_env/__init__.py

bash -n examples/experiments/rokae_grasp/run_learner.sh
bash -n examples/experiments/rokae_grasp/run_actor.sh

# ROI shard consistency:
# rokae_grasp_10_demos_30hz_2026-07-02_19-08-49_shard001.pkl 2815 10
# rokae_grasp_10_demos_30hz_2026-07-02_19-08-49_shard002.pkl 2501 10
# rokae_grasp_10_demos_30hz_2026-07-02_19-08-49_shard003.pkl 2500 10
# rokae_grasp_5_demos_30hz_2026-07-02_19-08-49_shard004.pkl 1281 5
# {'shards': 4, 'episodes': 35, 'transitions': 9097, 'success_rewards': 35, 'hzes': [30], 'max_len': 300}

# Classifier/BC artifact check:
# success 210 {'state': (1, 8), 'head': (1, 128, 128, 3), 'left': (1, 128, 128, 3), 'right': (1, 128, 128, 3)}
# failure 600 {'state': (1, 8), 'head': (1, 128, 128, 3), 'left': (1, 128, 128, 3), 'right': (1, 128, 128, 3)}
# classifier_ckpts ['checkpoint_150']
# bc_ckpts_tail ['checkpoint_19950', 'checkpoint_19960', 'checkpoint_19970', 'checkpoint_19980', 'checkpoint_19990']

# Run-script shard resolution check from examples/experiments/rokae_grasp:
# returns all 4 files under ../../demo_data_hz30_short300_roi/

# Final rerun on 2026-07-02:
# artifact_check=ok
# run_script_shard_count=4

# Reward classifier flow update on 2026-07-02:
# TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/record_success_fail.py examples/train_reward_classifier.py examples/eval_reward_classifier.py examples/experiments/rokae_grasp/config.py
# TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORMS=cpu python ../../eval_reward_classifier.py --exp_name=rokae_grasp --data_dir=classifier_data --checkpoint_dir=$(pwd)/classifier_ckpt --threshold=0.95 --max_samples=10
# success_scores n=10 min=0.9973 max=0.9991; failure_scores n=10 min=0.0005 max=0.0015; confusion tp=10 tn=10 fp=0 fn=0

# Reward classifier keyboard fix on 2026-07-03:
# TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/record_success_fail.py serl_robot_infra/rokae_env/rokae_intervention.py
# terminal_feed_key_check=ok

# VR passive classifier collection on 2026-07-03:
# TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile serl_robot_infra/rokae_env/rokae_intervention.py examples/experiments/rokae_grasp/config.py examples/record_success_fail.py serl_robot_infra/tests/test_rokae_env_reset.py
# TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select system
# Notes: local colcon did not recognize `--allow-overriding`; reran without it. Build passed with existing warnings.

# VR classifier auto-reset fix on 2026-07-03:
# TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: 12 tests OK.

# Timestamped per-sample reward data on 2026-07-03:
# TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/reward_data_utils.py examples/record_success_fail.py examples/train_reward_classifier.py examples/eval_reward_classifier.py serl_robot_infra/tests/test_rokae_env_reset.py
# TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# git diff --check on touched files
# Result: 15 tests OK; diff check clean.

# Reward trial cancel and raw images on 2026-07-03:
# TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/reward_data_utils.py examples/record_success_fail.py serl_robot_infra/rokae_env/rokae_env.py serl_robot_infra/tests/test_rokae_env_reset.py
# TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# git diff --check on touched files plus this ledger
# Result: 18 tests OK; diff check clean.

# VR right-controller A/B labels on 2026-07-03:
# RED: TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: ImportError for missing RewardLabelController, confirming the new tests failed before implementation.
# GREEN: TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/record_success_fail.py serl_robot_infra/tests/test_rokae_env_reset.py
# GREEN: TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# git diff --check on tracked touched files and explicit trailing-whitespace scan on touched/untracked files.
# Result: 21 tests OK; whitespace checks clean.

# Reward post-reset settle wait on 2026-07-03:
# RED: TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: ImportError for missing set_reward_collection_reset_options, confirming the new test failed before implementation.
# GREEN: TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/record_success_fail.py serl_robot_infra/tests/test_rokae_env_reset.py
# GREEN: TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: 22 tests OK.

# Reward reset set_joint + shm sync on 2026-07-03:
# RED: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: 24 tests ran with 1 failure and 1 error: rokae_grasp still had RESET_WITH_SET_JOINT_FIRST_RESET_ONLY=True, and _home_with_set_joint did not read back the published shm target before switch_servo_rl(True).
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile serl_robot_infra/rokae_env/rokae_env.py examples/experiments/rokae_grasp/config.py serl_robot_infra/tests/test_rokae_env_reset.py
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# whitespace: rg -n "[ \t]+$" touched files
# Result: py_compile OK; 24 tests OK; no trailing whitespace matches.

# System-side VR idle hold fix on 2026-07-03:
# RED: python -m unittest tests.test_remote_plan_rokae_idle
# Result: failed because remote_plan_rokae still contained "single-arm remote rokae release settle" and "quatIK_rokae failed after release" and did not contain the new idle-hold message.
# GREEN: python -m unittest tests.test_remote_plan_rokae_idle
# GREEN: source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select system
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# whitespace: rg -n "[ \t]+$" src/system/src/plan/remote_plan_rokae.cpp tests/test_remote_plan_rokae_idle.py src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md docs/agent-plans/my-task.md
# Result: source regression test OK; system package built successfully with existing warnings; 24 Rokae env tests OK; no trailing whitespace matches.

# Manual-reset VR reward collection update on 2026-07-05:
# RED: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: ImportError for missing resolve_manual_reset_after_label, confirming the new test failed before implementation.
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/record_success_fail.py serl_robot_infra/tests/test_rokae_env_reset.py
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# whitespace: rg -n "[ \t]+$" src/reinforcement_learning/hil-serl/examples/record_success_fail.py src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md docs/agent-plans/my-task.md
# diff check: git diff --check -- src/reinforcement_learning/hil-serl/examples/record_success_fail.py src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md docs/agent-plans/my-task.md
# Result: py_compile OK; 26 tests OK; no trailing whitespace matches; diff check clean.

# Skip startup reset for restored-system VR reward collection on 2026-07-05:
# RED: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: ImportError for missing resolve_skip_initial_reset, confirming the new tests failed before implementation.
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/record_success_fail.py serl_robot_infra/tests/test_rokae_env_reset.py
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# whitespace: rg -n "[ \t]+$" src/reinforcement_learning/hil-serl/examples/record_success_fail.py src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md docs/agent-plans/my-task.md
# diff check: git diff --check -- src/reinforcement_learning/hil-serl/examples/record_success_fail.py src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md docs/agent-plans/my-task.md
# Result: py_compile OK; 28 tests OK; no trailing whitespace matches; diff check clean.

# Startup servo enable without set_joint on 2026-07-05:
# RED: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: ImportError for missing engage_servo_for_collection, confirming the new tests failed before implementation.
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/record_success_fail.py serl_robot_infra/tests/test_rokae_env_reset.py
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# whitespace: rg -n "[ \t]+$" src/reinforcement_learning/hil-serl/examples/record_success_fail.py src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md docs/agent-plans/my-task.md
# diff check: git diff --check -- src/reinforcement_learning/hil-serl/examples/record_success_fail.py src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md docs/agent-plans/my-task.md
# Result: py_compile OK; 30 tests OK; no trailing whitespace matches; diff check clean.

# Actual-joint target reference for Rokae BC/RL eval on 2026-07-05:
# RED: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: 32 tests ran with 1 expected failure: rokae_grasp inherited ACTION_TARGET_REFERENCE='commanded' instead of the required 'actual'.
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/experiments/rokae_grasp/config.py serl_robot_infra/rokae_env/rokae_env.py serl_robot_infra/tests/test_rokae_env_reset.py
# GREEN: source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# whitespace: rg -n "[ \t]+$" examples/experiments/rokae_grasp/config.py serl_robot_infra/tests/test_rokae_env_reset.py examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md docs/agent-plans/my-task.md
# diff check: git diff --check -- examples/experiments/rokae_grasp/config.py serl_robot_infra/tests/test_rokae_env_reset.py examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md docs/agent-plans/my-task.md
# Result: py_compile OK; 32 tests OK; no trailing whitespace matches; diff check clean.

# Joint-FK H5 conversion on 2026-07-06:
# RED: python -m unittest tests.test_bag_to_h5_fk
# Result: failed because write_normalize returned 0 frames when /sampler/end_pos was absent.
# GREEN: python -m unittest tests.test_bag_to_h5_fk
# Result: 1 test OK.
# python -m py_compile bag_to_h5.py tests/test_bag_to_h5_fk.py
# Result: exit 0.
# Existing H5 comparison: FK recomputed from /mnt/data/rokae_data/grasp_read_bottle/15_35_16/15_35_16_align.h5
# vs prior /sampler/end_pos primary field had position diff min/p50/p95/max =
# 0.000059 / 0.000342 / 0.000988 / 0.002033 m.
# Smoke conversion:
# source /opt/ros/humble/setup.bash && source install/setup.bash && python - <<'PY'
# from pathlib import Path
# import bag_to_h5
# bag_to_h5.convert_both(Path('/mnt/data/rokae_data/grasp_read_bottle/15_35_16/bag'),
#                       out_dir=Path('/tmp/rokae_fk_h5_smoke'),
#                       name='15_35_16_fk_smoke', fps=30.0, on_camera=True)
# PY
# Result: normalize 1213 frames, align 290 frames.
# Generated H5 field check: both outputs contain joints/state/action/end/* from FK,
# joints/end_topic_backup/*, nonzero action/end, and unit quaternion norms in [0.99999994, 1.0].

# RL-only Cartesian ServoL arm path on 2026-07-06:
# RED: python -m unittest discover -s tests -p 'test_rokae_rl_cartesian_servo_static.py'
# Result: 4 tests failed before implementation on missing _controlThreadFunc_Cas,
# tcpPose_m, cartesianPosition, and left_arm_cart command path.
# GREEN: python -m unittest discover -s tests -p 'test_rokae_rl_cartesian_servo_static.py'
# Result: 4 tests OK.
# git diff --check -- src/arm/src/rokae_ar5_07.cpp src/arm/src/rokae_ar5_07.h tests/test_rokae_rl_cartesian_servo_static.py docs/agent-plans/my-task.md
# Result: exit 0.
# source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select rokae_arm
# Result: rokae_arm build passed with existing warnings; no live robot motion run by Codex.

# HIL-SERL online Cartesian writer on 2026-07-06:
# RED: cd src/reinforcement_learning/hil-serl && source env_hilserl.sh && \
#   TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: failed because cartesian_delta still wrote a joint target and _write_joint_target cleared left_arm_cart.
# GREEN: cd src/reinforcement_learning/hil-serl && source env_hilserl.sh && \
#   TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset
# Result: 45 tests OK.
# cd src/reinforcement_learning/hil-serl && source env_hilserl.sh && \
#   TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile serl_robot_infra/rokae_env/rokae_env.py \
#   serl_robot_infra/tests/test_rokae_env_reset.py examples/train_bc.py
# Result: exit 0.
# git diff --check -- src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_env.py \
#   src/reinforcement_learning/hil-serl/serl_robot_infra/tests/test_rokae_env_reset.py \
#   src/reinforcement_learning/hil-serl/examples/train_bc.py \
#   src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/config.py \
#   src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/OFFICIAL_30HZ_WORKFLOW.md \
#   docs/agent-plans/my-task.md
# Result: exit 0.
```

## 8. Open Questions / Blockers
- [ ] Real robot commands require explicit user safety confirmation before Codex runs or instructs a live run as the next action.
- [ ] Before collecting official human-labelled classifier data, runtime-check that `/vr/teleop_active` toggles true only while LB is held.
- [x] Collect official human-labelled classifier data in `data/reward/07_05/12_31/` using VR A/B labels.
- [x] Curate the 12:31 session into `data/reward_curated/07_05_12_31_drop_last4/` for classifier training.
- [ ] Decide whether to run one safety-gated BC eval first to inspect action/debug logs before actor/learner RL.

## 9. Next Step
Next step: do not start actor/learner yet. After sourcing the rebuilt arm install, run one short safety-gated BC eval only if the robot workspace, emergency stop, cameras, gripper, and object placement are ready. Ensure no other writer is active on `shmArmIn` (no VR teleop hold, no VLA actor). Watch `mode=cartesian_delta`, `command_space=cartesian`, `cmd_step_mm`, `actual_step_mm`, `target_gap_mm`, reward, and the arm-driver terminal for ServoL errors.

## 10. Current Implementation Plan: Timestamped Reward Data
- [x] Change `record_success_fail.py` so reward classifier data defaults to `data/reward/MM_DD/HH_MM/`.
- [x] Save each success/failure sample as its own single-transition pkl under `success/` or `failure/`.
- [x] Write a `manifest.jsonl` row for each saved sample and a `summary.json` on Ctrl+C or completion.
- [x] Keep `SPACE` as the only default success/reset trigger; keep VR passive control unchanged.
- [x] Update `train_reward_classifier.py` to recursively read both legacy bundled files and new per-sample directories.
- [x] Add tests for session directory naming, per-sample save format, recursive classifier-file discovery, and summary output.
- [x] Update `OFFICIAL_30HZ_WORKFLOW.md` with the new commands and post-collection steps.

## 11. Current Implementation Plan: Cancel Trial and Raw Images
- [x] Add `C`/`c` as a cancel-current-trial key in `record_success_fail.py`.
- [x] Track files saved during the current trial and delete them when cancelled.
- [x] Record cancel events in `manifest.jsonl` and include cancel count in `summary.json`.
- [x] Preserve raw full-resolution camera images in reward pkl files under `raw_observations`.
- [x] Keep reward-classifier training/eval unchanged: they continue to consume processed 128x128 `observations`.
- [x] Update tests, workflow docs, and final user commands.

## 12. Current Implementation Plan: VR A/B Reward Labels
- [x] Add a read-only `/system_vr/vr_state` subscriber in `record_success_fail.py`.
- [x] Edge-detect right-controller `A`/`B`, matching `record.py`.
- [x] Default `--label_source=auto` to `vr_buttons` when `--control_source=vr`.
- [x] In VR-button label mode, disable the per-reset `Enter` prompt and wait for right `A` before saving failure samples.
- [x] Map right `A`: inactive -> start trajectory; active -> save success.
- [x] Map right `B`: active -> cancel current trajectory and delete this trajectory's saved samples.
- [x] Keep keyboard `SPACE/C` available with `--label_source=keyboard`.
- [x] Add tests and update workflow docs.

## 13. Historical Implementation Plan: Reward Post-Reset Settle
- [x] Add `--post_reset_wait_sec` to `record_success_fail.py`.
- [x] Default the value to 3.0 seconds.
- [x] Apply it by overriding the live env `RESET_SETTLE_SEC` only inside reward collection.
- [x] Keep `--post_reset_wait_sec=0` available for fast/debug runs.
- [x] Add a focused test and update workflow docs.

## 14. Historical Implementation Plan: Set-Joint Reset Handoff
- [x] Set `rokae_grasp.EnvConfig.RESET_WITH_SET_JOINT_FIRST_RESET_ONLY = False`.
- [x] Add a RokaeEnv helper that writes measured joints into `shmArmIn` and reads the published target back.
- [x] Call the helper after `/arm/set_joint` succeeds and before `switch_servo_rl(True)`.
- [x] Sync again immediately after servo enable and after the servo-engage settle window.
- [x] Add focused tests and update workflow docs.

## 15. Superseded Direction: System VR Idle Hold
- [x] This direction is superseded for the reward-collection workflow.
- [x] Do not modify `src/system/src/plan/remote_plan_rokae.cpp` for the current fix.
- [x] Keep the current fix scoped to `src/reinforcement_learning/hil-serl` and this ledger.

## 16. Current Implementation Plan: Manual-Reset VR Reward Labels
- [x] Add `--manual_reset_after_label=auto`, defaulting to true for `--control_source=vr --label_source=vr_buttons`.
- [x] Make human success return no reset reason when manual-reset mode is active.
- [x] Make right `A` success and right `B` cancel end the active trial without calling `reset_for_collection()`.
- [x] Keep VR waiting mode passive: observe without writing joint targets while waiting for the next right `A`.
- [x] Update tests and workflow docs.
- [x] Run full focused validation and record results.
- [ ] Collect live reward labels only after user preflight.

## 17. Current Implementation Plan: Skip Initial Reward Reset
- [x] Add `--skip_initial_reset=auto`, defaulting to true only for VR-button manual-reset reward collection.
- [x] Start reward collection by passive observation instead of `env.reset()` when skip mode is active.
- [x] Keep explicit `--skip_initial_reset=false` available for debug runs that intentionally exercise `/arm/set_joint`.
- [x] Update tests and workflow docs.
- [x] Run final focused validation after doc/ledger updates.

## 18. Current Implementation Plan: Startup Servo Enable
- [x] Add `--initial_servo_on=auto`, defaulting to true when startup `env.reset()` is skipped in VR-button reward collection.
- [x] Enable RL servo by syncing the current joint target and calling `switch_servo_rl(True)`, without `/arm/set_joint`.
- [x] Keep explicit `--initial_servo_on=false` available if servo is already managed manually.
- [x] Add focused tests and update workflow docs.
- [x] Run final focused validation after doc/ledger updates.

## 19. Completed Implementation Plan: Reward Classifier From Human Labels
- [x] Audit raw 12:31 reward session structure and labels.
- [x] Visual-check all success samples and sampled failure/pre-success contexts.
- [x] Create non-destructive curated training dir by dropping last 4 failure samples before each success.
- [x] Train classifier into `classifier_ckpt_human_12_31_drop_last4`.
- [x] Evaluate classifier offline on the curated set and inspect score separation.
- [x] If offline reward is reliable, configure/choose that checkpoint for the next safety-gated BC/RL step.

## 20. Reward Classifier Eval Result: 12:31 Curated
- [x] Trained/evaluated `classifier_ckpt_human_12_31_drop_last4/checkpoint_150` on curated human labels.
- [x] Eval command used curated data dir `data/reward_curated/07_05_12_31_drop_last4` at threshold `0.95`.
- [x] Result: `success_scores n=50 min=0.9961 median=0.9989 max=0.9995`; `failure_scores n=1045 min=0.0004 median=0.0007 max=0.8994`; `confusion tp=50 tn=1045 fp=0 fn=0 acc=1.0000`.
- [x] Raw-set validation command used raw data dir `data/reward/07_05/12_31` at threshold `0.95`.
- [x] Raw-set result: `success_scores n=50 min=0.9961 median=0.9989 max=0.9995`; `failure_scores n=1245 min=0.0004 median=0.0008 p90=0.3026 max=0.9995`; `confusion tp=50 tn=1147 fp=98 fn=0 acc=0.9243`.
- [x] Interpretation: the 98 raw false positives are not a blocker for using the curated checkpoint; they are ambiguous near-success frames kept only in the raw audit set, while the curated train/eval set separates cleanly at threshold `0.95`.
- [x] Active checkpoint path updated: old `classifier_ckpt` was moved to `classifier_ckpt_bootstrap_0705_131950/`; `classifier_ckpt` now points to `classifier_ckpt_human_12_31_drop_last4`.
- [ ] Next validation: rerun the one-trajectory BC debug check with the absolute-action checkpoint and inspect `mode=absolute`, target gap, actual movement, reward, and truncation.

## 21. Historical Implementation Plan: Actual-Joint Delta Execution
- [x] Diagnose live BC debug output: policy was issuing about 1 deg/step commands while actual motion stayed near zero and `target_gap_deg` accumulated past 200 deg.
- [x] Verify offline that the BC checkpoint is not simply outputting a constant action on training observations.
- [x] Keep the model/dataset action as joint delta; do not retrain to absolute joints yet.
- [x] Set `rokae_grasp.EnvConfig.ACTION_TARGET_REFERENCE = "actual"` so `RokaeEnv.step()` writes an absolute target of `current_actual_joint + delta`.
- [x] Add tests that fail under the old rokae_grasp config and prove actual-reference mode does not accumulate stale targets when the robot does not move.
- [x] Superseded by the absolute joint-target plan after the user chose to retrain/use absolute actions.

## 22. Current Implementation Plan: Absolute Joint-Target Execution
- [x] Set `rokae_grasp.EnvConfig.ACTION_MODE = "absolute"` and define per-joint `JOINT_RANGE_RAD`.
- [x] Convert 30Hz ROI short300 demos into `demo_data_hz30_short300_roi_abs` with `infos.action_mode="absolute"`.
- [x] Train/check absolute BC checkpoint under `examples/bc_ckpt_hz30_short300_roi_abs/`; latest checkpoint is `checkpoint_19990`.
- [x] Ensure `RokaeEnv.step()` decodes `target_rad = home_rad + action[:7] * JOINT_RANGE_RAD` and writes that target to `shmArmIn`.
- [x] Ensure VR passive recovery, keyboard intervention, and reward-collection hold actions use the active action convention.
- [x] Update learner/actor defaults and workflow docs to the `_abs` demo/checkpoint family.
- [x] Rerun one safety-gated real BC eval with `--eval_debug` before actor/learner RL.
- [ ] Start safety-gated RLPD learner/actor only with manual intervention and emergency stop ready.

## 23. Real BC Eval Result: Absolute Joint Target
- [x] User ran one real `train_bc.py --eval_n_trajs=1 --eval_debug` with `bc_ckpt_hz30_short300_roi_abs`.
- [x] Debug showed `mode=absolute`, so the absolute action path is active.
- [x] Final steps had stable target gaps around `10 deg` and actual movement around `0.009-0.020 deg/step`; this is no longer stale delta-target accumulation.
- [x] Result was `0/1`, `success rate: 0.0`, truncated at step 299.
- [x] Interpretation: BC did not solve the task on the real robot; the current RL code should be treated as HIL-SERL/RLPD with demo buffer and human intervention, not as automatic continuation from the BC checkpoint.

## 24. BC Diagnosis: Absolute Action Error
- [x] Raw `/mnt/data/rokae_data/grasp_read_bottle/**/*_align.h5` uses `joints/state/arm/position`; 50 files, mean duration about `9.4s`, mean frames about `282.8`.
- [x] Raw adjacent joint norm distribution: p50 `0.556 deg`, p90 `1.578 deg`, p95 `2.411 deg`, max `5.843 deg`.
- [x] Current absolute pkl target adjacent norm matches raw data: p50 `0.572 deg`, p90 `1.602 deg`, p95 `2.462 deg`, max `5.843 deg`; the conversion did not introduce 10-degree per-step jumps.
- [x] Offline BC checkpoint on 256 demo observations predicts absolute targets far from the local next-step target: expert current-to-next-target p50 `0.547 deg`, but BC current-to-predicted-target p50 `7.169 deg`; predicted-target-to-expert-target p50 `7.261 deg`.
- [x] Interpretation: absolute-joint BC is too inaccurate for one-step control. A small normalized action error becomes several degrees of joint target error because `JOINT_RANGE_RAD` spans a large workspace. This supports reconsidering a delta/velocity policy action with actual-joint anchored absolute writes to `shmArmIn`.

## 25. Current Implementation Plan: Delta-Quantile Action Data
- [x] Add `ACTION_MODE="delta_quantile"` support to `RokaeEnv.step()`, `step_passive()`, `joint_delta_to_action()`, and `h5_to_hilserl_demos.py`.
- [x] Set `rokae_grasp` to per-joint 0.995-quantile delta scales computed from `/mnt/data/rokae_data/grasp_read_bottle/**/*_align.h5`.
- [x] Keep the low-level command as absolute joint targets: `target = current_actual_joint + action[:7] * DELTA_SCALE_RAD`.
- [x] Update keyboard intervention so one key step uses the active delta scale in `delta_quantile` mode.
- [x] Generate `examples/demo_data_hz30_short300_roi_deltaq995/` from the 50 raw h5 files.
- [x] Validate new data: 4 shards, 35 episodes, 9097 transitions, 35 success rewards, `action_mode=['delta_quantile']`, `conversion_hz=[30]`, action saturation on 193/9097 transitions (`2.12%`), action abs p50 `0.0689`, p95 `0.445`, p99 `0.9136`.
- [ ] User trains BC checkpoint under `examples/bc_ckpt_hz30_short300_roi_deltaq995/`.
- [ ] After BC training, run offline checkpoint sanity and one safety-gated real BC eval before RLPD actor/learner.

## 26. Current Implementation Plan: Cartesian XYZ Action Data
- [x] Add Python FK/IK helper matching the Rokae FK used for H5 Cartesian fields.
- [x] Set `rokae_grasp.EnvConfig.ACTION_MODE = "cartesian_delta"`.
- [x] Convert H5 demos into normalized `[dx,dy,dz,gripper]` pkl actions under `data/BC`.
- [x] Superseded online decode: initial version used `FK(current_q) + xyz_delta -> IK -> absolute joint target -> shmArmIn`; current version writes `[x,y,z mm, rx,ry,rz deg]` to `shmArmIn.left_arm_cart` for arm-side SDK ServoL.
- [x] Keep VR passive intervention and shared-memory ownership unchanged; keyboard fallback uses `q/a,w/s,e/d` as xyz moves in Cartesian mode.
- [x] Update learner/actor defaults to the Cartesian `data/BC` shard directory and a Cartesian RLPD checkpoint directory.
- [x] Validate generated data and fake-env BC/RLPD agent initialization with action_space `(4,)`.
- [x] User trains Cartesian BC checkpoint under `examples/bc_ckpt_cartesian_xyz_delta_30hz_roi/`.
- [x] After BC training, run offline checkpoint sanity; only then consider a safety-gated real BC eval.
- [ ] Start safety-gated RLPD learner/actor only after explicit user confirmation, classifier path check, emergency stop readiness, and intervention readiness.

## 27. Latest Validation: Cartesian XYZ 2026-07-06
- [x] RED: `TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset` failed on missing `end_effector_delta_to_policy_action`.
- [x] RED: Cartesian keyboard test failed because old keyboard logic encoded q/a as joint motion instead of xyz motion.
- [x] GREEN: `TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORM_NAME=cpu python -m unittest serl_robot_infra.tests.test_rokae_env_reset` passed: 44 tests OK.
- [x] Compile: `TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/h5_to_hilserl_demos.py examples/train_bc.py serl_robot_infra/rokae_env/rokae_env.py serl_robot_infra/rokae_env/rokae_intervention.py serl_robot_infra/rokae_env/rokae_kinematics.py serl_launcher/serl_launcher/agents/continuous/sac_hybrid_single.py examples/experiments/rokae_grasp/config.py` passed.
- [x] Shell syntax: `bash -n examples/experiments/rokae_grasp/run_learner.sh && bash -n examples/experiments/rokae_grasp/run_actor.sh` passed.
- [x] Diff check: `git diff --check -- <touched HIL-SERL files>` passed.
- [x] Conversion: generated `data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi/rokae_grasp_*_2026-07-06_10-44-38_shard*.pkl`.
- [x] Data validation: 4 shards, 35 episodes, 9097 transitions, 35 success rewards, `hzes=[30]`, `modes=['cartesian_delta']`, `shapes=[(4,)]`, max episode length 300.
- [x] Action validation: abs xyz quantiles p50 `[0.0375,0.0260,0.1181]`, p95 `[0.2154,0.1661,0.6103]`, p99 `[0.3451,0.3558,1.0]`; saturation 156/27291 values (`0.57%`); gripper close/open counts 3578/5519.
- [x] Fake-env network smoke: BC agent and SAC/RLPD hybrid single agent initialized with `action_space (4,)`.
- [x] User trained Cartesian BC through `checkpoint_19990` on 2026-07-06 13:28.
- [x] Offline BC checkpoint sanity on all 9097 demo transitions: action shape `(9097,4)`, xyz action MAE `[0.0214,0.0276,0.0586]`, xyz error norm mm p50 `0.656`, p90 `2.839`, p95 `6.845`, p99 `15.200`, max `25.473`; predicted step norm mm p50 `3.196`, p95 `7.994`; predicted xyz saturation `0/27291`; gripper sign accuracy `0.9962`.
- [x] Active reward classifier still resolves to `examples/experiments/rokae_grasp/classifier_ckpt_human_12_31_drop_last4/checkpoint_150`.
- [ ] Not run by Codex: real robot BC eval, real learner/actor.

## 28. Current Diagnosis: Cartesian Live Eval Stalls After Initial Motion
- [x] User ran one real `train_bc.py --eval_n_trajs=1 --eval_debug --eval_debug_every=5` with `bc_ckpt_cartesian_xyz_delta_30hz_roi`.
- [x] Debug confirmed `mode=cartesian_delta`, so the BC checkpoint and online env are using the current Cartesian action path.
- [x] Early steps showed ServoL feedback movement: e.g. `actual_step_mm` was nonzero through about t=80, with several steps near `0.3-1.7mm`.
- [x] Failure signature: around t=85 a large `actual_step_mm=10.790` / `target_gap_mm=10.608` appeared; from t=90 onward `actual_step_mm=0.000` while the policy still commanded about `1mm` steps.
- [x] Interpretation: this is not simply "BC outputs nothing". The next suspect is the online Cartesian control/feedback boundary: `/arm/get_info.pose_left` may be stale or inconsistent with the arm RT ServoL feedback, causing `RokaeEnv.step()` to keep writing a nearly one-step stationary target after feedback stops updating.
- [x] Added `examples/debug_cartesian_servo_smoke.py`, a live diagnostic that bypasses BC/RL and writes tiny incremental `left_arm_cart` targets while printing both `/arm/get_info.pose_left` and `shmArmOut.left_arm_cart`.
- [x] Validation: `cd src/reinforcement_learning/hil-serl && source env_hilserl.sh && TF_ENABLE_ONEDNN_OPTS=0 python -m py_compile examples/debug_cartesian_servo_smoke.py` passed.
- [x] User's first smoke attempt with default startup did not reach ServoL: `/arm/set_joint` home returned `success=False`, and `env.reset()` aborted before any Cartesian command was sent.
- [x] Updated the smoke script with `--startup=current`, which skips `/arm/set_joint`, writes the current Cartesian pose to `left_arm_cart`, enables `/arm/switch_servo_rl`, and then sends tiny Cartesian increments.
- [x] User ran the `--startup=current` smoke test with `--axis=z --step_mm=0.2 --steps=20`. `/arm/get_info.pose_left` z increased from about `455.63mm` to `459.40mm`, so the TCP did move about `3.8mm` under ServoL; this is small enough to be hard to see by eye.
- [x] The same run showed `shmArmOut.left_arm_cart` stayed around `455.54mm`, so shared-memory Cartesian feedback is stale in this mode even though `/arm/get_info.pose_left` moves.
- [x] Updated the smoke script to print summary total motion for node feedback and shared-memory feedback at the end of each run.
- [x] User ran a larger safe smoke test with `--axis=z --step_mm=0.5 --steps=40`. Summary: `/arm/get_info.pose_left` reported `node_total_delta_mm=[-0. -0.001 19.759]`, so the TCP followed the scripted ServoL z target by about `19.8mm`.
- [x] The same run reported `shm_total_delta_mm=[0. -0. 0.843]`, confirming shared-memory Cartesian feedback is much slower/stale compared with `/arm/get_info.pose_left`.
- [x] Clarification: `--startup=current` intentionally does not return home and does not run BC/RL inference; it only switches the RL-specific ServoL control mode on at the current pose and sends scripted Cartesian targets.
- [x] User chose to fix automatic `/arm/set_joint` home first, then rerun `train_bc.py --eval_n_trajs=1`.
- [x] Added C++ static regression checks requiring RL Cartesian servo switching and `setJoint_left()` to use an `rt_switching_` guard, stop residual RT/Servo state, and hand off to `MotionControlMode::NrtCommand` before `MoveAbsJ`.
- [x] Updated `switchServoMode_RL()` with an RAII switching guard and a stricter disable path that stops loop/move/ServoJoint, stops state receive, clears the RL Cartesian branch flag, and reports `setMotionControlMode(NrtCommand)` failures.
- [x] Updated `setJoint_left()` so `/arm/set_joint` first pauses RT control, disables residual servo branches including `rt_use_control_loop_rl_cartesian_`, stops RT controller/state receive, switches to `NrtCommand`, waits briefly, then calls `clearError()` and `MoveAbsJ`.
- [x] Updated `/arm/set_joint` service responses to fill `message`, so Python no longer prints an empty `msg=''` when home fails.
- [x] Validation: `python -m unittest discover -s tests -p 'test_rokae_rl_cartesian_servo_static.py'` passed: 6 tests OK.
- [x] Validation: `source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select rokae_arm` passed with pre-existing warnings.
- [ ] Next validation: restart the arm driver node so the rebuilt `rokae_arm` is loaded, call `/arm/set_joint` home once, and only if it succeeds run the one-trajectory BC eval.

## 29. Camera Metadata and H5 Replay Mode Update: 2026-07-07
- [x] Updated `src/config/sampler_config/config.toml` so `right` is the new RealSense D435 `342222071019`.
- [x] Updated `record.py` preview label from `right (Orbbec)` to `right (D435)` and telemetry fps marker from `15` to `30`.
- [x] Updated `bag_to_h5.py` so H5 `parameters/camera/{head,left,right}.json` uses current `sampler_config/config.toml` metadata instead of hard-coded Orbbec/Gemini and fps 15 values.
- [x] Added `replay_h5_rokae.py --command-space {joint,cartesian}`.
- [x] Added `replay_h5_rokae.py --servo-service {manual,vla,rl}` with safety validation: joint replay may use `/arm/switch_servo_vla`; Cartesian replay may use `/arm/switch_servo_rl`.
- [x] Preserved old default replay behavior: no service call unless explicitly requested or old `legacy_*` prepare modes are used.
- [x] Offline check on latest recording: `/home/zj/rokae_single/record_data/2026-07-07/15_06_31/15_06_31_align.h5` loads as both joint and Cartesian replay, 226 steps, 7.502s.
- [x] Temporary reconversion of the latest bag wrote `right` metadata as `RealSense D435 SN=342222071019 fps=30`; original H5 was not overwritten by Codex.
- [x] Validation: `python3 -m unittest tests.test_bag_to_h5_fk tests.test_replay_h5_rokae_modes` passed, 5 tests OK.
- [x] Validation: `python3 -m unittest discover -s tests -p 'test_*.py'` passed, 14 tests OK.
- [x] Validation: `python3 -m py_compile bag_to_h5.py record.py src/vla/openpi-client/replay_h5_rokae.py` passed.
- [x] Validation: `git diff --check -- bag_to_h5.py record.py src/vla/openpi-client/replay_h5_rokae.py tests/test_bag_to_h5_fk.py tests/test_replay_h5_rokae_modes.py docs/agent-plans/my-task.md` passed.
- [ ] Optional next step: regenerate the already-recorded `15_06_31_*h5` files from its bag if the stale embedded camera metadata matters for downstream analysis.

## 30. Project Skill: Rokae Arm Servo Notes 2026-07-07
- [x] User conclusion captured: `_controlThreadFunc_joint` pairs with joint ServoJ modes (`switchServoMode_vr` for VR and `switchServoMode_VLA` for VLA), while `_controlThreadFunc_Cas` pairs with Cartesian ServoL mode (`switchServoMode_RL`).
- [x] Captured the mutual-exclusion rule: `_controlThreadFunc_joint` and `_controlThreadFunc_Cas` must not both send commands to the same `rtCon_`; `threadFuncControl` should wait for an enabled mode and dispatch to the correct loop.
- [x] Captured VLA period rule: VLA may use 8 ms or 30 Hz, but `servo_period_vla_s_`, `setServoJoint(...)`, and `rt_active_servo_period_s_` must stay consistent.
- [x] Created project-local skill path `src/skill/rokae-arm/SKILL.md`; the requested name `rokae_arm` was normalized to valid skill name `rokae-arm` by the skill initializer.
- [x] Validation: `python3 /home/zj/.codex/skills/.system/skill-creator/scripts/quick_validate.py /home/zj/rokae_single/src/skill/rokae-arm` passed.
- [x] No `src/arm` business code was changed in this step.
- [x] Implementation completed in the following step with static tests and focused `rokae_arm` build.

## 31. Arm Servo Rename and Deleted-Method Cleanup 2026-07-07
- [x] Renamed C++ active joint servo method `switchServoMode_v4` to `switchServoMode_vr`.
- [x] Renamed C++ joint control loop `_controlThreadFunc_v2` to `_controlThreadFunc_joint`.
- [x] Updated `AR5::threadFuncControl` so it waits for an active servo mode and dispatches to `_controlThreadFunc_joint()` for joint modes or `_controlThreadFunc_Cas()` for RL Cartesian mode.
- [x] Added loop-return guards so joint and Cartesian control loops return to the dispatcher when the active mode changes.
- [x] Preserved external `/arm/switch_servo` behavior: parameter values `v4` and `vr` both use `switchServoMode_vr`; removed legacy values fall back to VR joint servo with a warning instead of calling deleted methods.
- [x] Removed stale AR5 declarations/calls for deleted `switchServoMode`, `switchServoMode_v2/v3/v5/v6/v7`, `ensureServoModeByCommandFlag`, and `calCartesionDistances`.
- [x] Replaced the remaining Cartesian distance waits in `rokae_arm_driver_node_ar5.cpp` with a node-local `cartesian_distance` helper.
- [x] Updated `src/skill/rokae-arm/SKILL.md` to use the new names.
- [x] Validation: `python3 -m unittest tests.test_rokae_rl_cartesian_servo_static` passed, 10 tests OK.
- [x] Validation: `git diff --check -- src/arm/src/rokae_ar5_07.cpp src/arm/src/rokae_ar5_07.h src/arm/src/rokae_arm_driver_node_ar5.cpp tests/test_rokae_rl_cartesian_servo_static.py src/skill/rokae-arm/SKILL.md` passed.
- [x] Validation: `source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select rokae_arm` passed; existing unused-variable/reorder warnings remain.
- [ ] Next step: restart `rokae_arm_driver_node_ar5` so the rebuilt binary is loaded, then test `/arm/switch_servo`, `/arm/switch_servo_vla`, and `/arm/switch_servo_rl` one at a time without running competing writers.

## 32. Arm Servo State Slimming 2026-07-07
- [x] Removed obsolete internal state fields from `AR5`: old fallback/v3/v5/v6/v7 loop flags, control-loop-started flags, follow-position pointers, callback counters, and unused v5 servo thread fields.
- [x] Replaced the old internal state names with three explicit flags: `rt_servo_started_`, `rt_joint_servo_active_`, and `rt_cartesian_servo_active_`.
- [x] Simplified `threadFuncControl()` so it dispatches only by `rt_cartesian_servo_active_` versus `rt_joint_servo_active_`.
- [x] Simplified `_controlThreadFunc_joint()` so it only reads `shmArmIn.left_arm_joints` and sends `cmd_joint_value_left`.
- [x] Simplified `_controlThreadFunc_Cas()` so it only reads `shmArmIn.left_arm_cart` and sends `rokae::CartesianPosition`.
- [x] Updated `switchServoMode_vr`, `switchServoMode_VLA`, `switchServoMode_RL`, and `setJoint_left()` to clear/set the new mutually exclusive flags.
- [x] Updated `rokae_arm_driver_node_ar5.cpp` so `/arm/switch_servo` and `ServoMoveEnable` use `switchServoMode_vr()` instead of deleted legacy switch methods.
- [x] Replaced remaining driver-node Cartesian wait checks with a local `cartesian_distance()` helper instead of deleted `AR5::calCartesionDistances()`.
- [x] Removed stale commented-out duplicate handler bodies whose old signatures confused static checks and future code reading.
- [x] Updated `src/skill/rokae-arm/SKILL.md` with the new flag names and the rule not to reintroduce old fallback/v3/v5/v6/v7/follow/callback state.
- [x] Validation: RED `python3 -m unittest tests.test_rokae_rl_cartesian_servo_static` failed before implementation on the old fields and old branches.
- [x] Validation: GREEN `python3 -m unittest tests.test_rokae_rl_cartesian_servo_static` passed, 11 tests OK.
- [x] Validation: precise old-symbol search found no deleted servo-loop or deleted driver-call symbols in `rokae_ar5_07.{h,cpp}` or `rokae_arm_driver_node_ar5.cpp`.
- [x] Validation: `git diff --check src/arm/src/rokae_ar5_07.cpp src/arm/src/rokae_ar5_07.h src/arm/src/rokae_arm_driver_node_ar5.cpp tests/test_rokae_rl_cartesian_servo_static.py src/skill/rokae-arm/SKILL.md docs/agent-plans/my-task.md` passed.
- [x] Validation: `source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select rokae_arm` passed; remaining warnings are unrelated existing unused-variable/reorder warnings in arm/driver-node code.
- [ ] Next step: restart the arm driver node to load the rebuilt binary, then test one servo service at a time with no competing writer: `/arm/switch_servo`, `/arm/switch_servo_vla`, then `/arm/switch_servo_rl`.

## 33. Driver Node Parameter Slimming 2026-07-07
- [x] Removed the `switch_servo_impl` ROS parameter. `/arm/switch_servo` now always calls `switchServoMode_vr()` directly.
- [x] Removed `vr_teleop_*` ROS parameter declarations from the arm driver node constructor. The arm-node internal VR planner is not started by the constructor, and live VR control should stay in the system/VR path.
- [x] Removed stale header declarations for nonexistent `handle_arm_switch_servo_v2()` and `handle_arm_switch_servo_v3()`.
- [x] Kept the historical internal `vr_teleop_loop_v2()` implementation for now because deleting that large block is a separate riskier cleanup; it is not started by the constructor.
- [x] Validation: RED `python3 -m unittest tests.test_rokae_rl_cartesian_servo_static` failed on the remaining `switch_servo_impl` and `vr_teleop_*` parameter declarations before implementation.
- [x] Validation: GREEN `python3 -m unittest tests.test_rokae_rl_cartesian_servo_static` passed, 12 tests OK.
- [x] Validation: `git diff --check src/arm/src/rokae_ar5_07.cpp src/arm/src/rokae_ar5_07.h src/arm/src/rokae_arm_driver_node_ar5.cpp src/arm/src/rokae_arm_driver_node_ar5.h tests/test_rokae_rl_cartesian_servo_static.py src/skill/rokae-arm/SKILL.md docs/agent-plans/my-task.md` passed.
- [x] Validation: `source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select rokae_arm` passed; remaining warnings are from pre-existing unused helper/legacy internal VR planner code.
- [ ] Optional next cleanup: remove or archive the unused arm-node `vr_teleop_loop_v2()` and its debug helpers in a separate focused pass.

## 34. Three-Way Servo Dispatch Cleanup 2026-07-07
- [x] Split arm-side real-time loop selection into three mutually exclusive paths: VR joint ServoJ, VLA joint ServoJ, and RL Cartesian ServoL.
- [x] Added `rt_vla_servo_active_` so `rt_joint_servo_active_` now means VR joint only, `rt_vla_servo_active_` means VLA joint only, and `rt_cartesian_servo_active_` means RL Cartesian only.
- [x] Added `_controlThreadFunc_VLA()` as the VLA-specific joint ServoJ sender. It reads `shmArmIn.left_arm_joints` and runs at `servo_period_vla_s_ = 1.0 / 30.0`.
- [x] Kept `_controlThreadFunc_joint()` as the VR-specific 8 ms joint ServoJ sender.
- [x] Simplified `_controlThreadFunc_Cas()` so it reads `shmArmIn.left_arm_cart`, converts `[x,y,z mm, rx,ry,rz deg]` to SDK Cartesian transform, and sends `rokae::CartesianPosition`; it no longer reads joint targets or maintains command-pose cache state.
- [x] Simplified `switchServoMode_RL()` so it only starts Cartesian RT mode, primes current TCP into `shmArmIn.left_arm_cart`, sends one current-pose `cmd_cart`, and enables the RL Cartesian flag.
- [x] Updated `/arm/switch_servo_vla` and `/arm/switch_servo_rl` comments to reflect VLA 30Hz joint and RL Cartesian semantics.
- [x] Updated `src/skill/rokae-arm/SKILL.md` with the new three-way pairing map.
- [x] Validation: RED `python3 -m unittest tests.test_rokae_rl_cartesian_servo_static` failed before implementation on missing VLA loop/flag and overly complex RL Cartesian cache updates.
- [x] Validation: GREEN `python3 -m unittest tests.test_rokae_rl_cartesian_servo_static` passed, 13 tests OK.
- [x] Validation: `git diff --check -- src/arm/src/rokae_ar5_07.cpp src/arm/src/rokae_ar5_07.h src/arm/src/rokae_arm_driver_node_ar5.cpp src/arm/src/rokae_arm_driver_node_ar5.h tests/test_rokae_rl_cartesian_servo_static.py` passed.
- [x] Validation: old-symbol search for `rt_active_servo_period`, `_controlThreadFunc_v2`, `switchServoMode_v4`, old loop flags, and old follow-position state found no matches in arm source/header files.
- [x] Validation: `python3 /home/zj/.codex/skills/.system/skill-creator/scripts/quick_validate.py /home/zj/rokae_single/src/skill/rokae-arm` passed.
- [x] Validation: `source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select rokae_arm` passed; warnings remain the existing unused/reorder warnings in arm driver code.
- [ ] Next step: restart the arm driver node so the rebuilt binary is loaded, then test one service at a time with no competing writer: `/arm/switch_servo` (VR joint), `/arm/switch_servo_vla` (VLA joint 30Hz), and `/arm/switch_servo_rl` (RL Cartesian ServoL).

## 35. Cartesian VR Remote Plan 2026-07-08
- [x] Added an independent `RemotePlanRokaeCasClass` in `src/system/src/plan/remote_plan_rokae_cas.{h,cpp}`.
- [x] Preserved the existing joint VR path: `src/system/src/plan/remote_plan_rokae.{h,cpp}` was not edited in this step.
- [x] `RemotePlanRokaeCasClass` reuses `VRHandler::processRawData()` and `QWheelMotion::getDeltaVR()` so Quest3 LB motion is interpreted the same way as the joint plan's Cartesian delta preprocessing.
- [x] The new Cartesian plan removes the IK step: it computes `target_tcp = anchor_tcp + VR_delta`, then writes `[x_mm,y_mm,z_mm,rx_deg,ry_deg,rz_deg]` to `shmArmIn.left_arm_cart`.
- [x] Added RLinf-style Cartesian target shaping: per-cycle translation/rotation slew limits plus per-LB-gesture bounded translation/rotation from the anchor TCP pose.
- [x] The new plan does not call `quatIK_rokae()`, does not use joint lowpass filters, and does not write `dc.armIn.left_arm_joints` as the active command target.
- [x] Added `RemoteCas = 5` to the system FSM and registered the new plan as `"RemoteCas"`.
- [x] Added `system_node_vr` parameter `remote_plan_type`, defaulting to `"joint"` / old `Remote=4`; values `"cartesian"`, `"cas"`, or `"remote_cas"` select `RemoteCas=5`.
- [x] Validation: `python3 -m unittest tests.test_rokae_remote_cas_static` passed, 5 tests OK.
- [x] Validation: `python3 -m unittest tests.test_rokae_remote_cas_static tests.test_rokae_rl_cartesian_servo_static` passed, 18 tests OK.
- [x] Validation: `git diff --check -- src/system/src/plan/remote_plan_rokae_cas.cpp src/system/src/plan/remote_plan_rokae_cas.h src/system/src/manager/manager.cpp src/system/src/manager/manager.h src/system/src/system_node_vr.cpp src/system/src/system_node_vr.h tests/test_rokae_remote_cas_static.py` passed.
- [x] Validation: `source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select system` passed; warnings were existing reorder/unused/deprecated/CMake RPATH warnings.
- [x] Re-read RLinf/PICO/Franka Cartesian references and Rokae SDK ServoL demo. Key finding: Franka uses a Cartesian impedance/tracker layer and still applies target slew limits; Rokae's current Cartesian path is a direct ServoL target transmitter, so trajectory continuity must be explicit in the Rokae upper layer or arm loop.
- [x] Downloaded `rail-berkeley/serl_franka_controllers` to `src/franka/serl_franka_controllers` for reference-only analysis. The controller clips Cartesian error in the realtime loop, filters target pose/stiffness/damping, computes torque through a Cartesian impedance law, and saturates torque-rate; this is materially stronger than the current Rokae ServoL passthrough.
- [x] Replaced the simple per-step Cartesian slew limiter in `RemotePlanRokaeCasClass` with a local Cartesian target tracker: translational error clipping + mm-space lowpass/velocity/acceleration/jerk limits, plus quaternion rotation error clipping + angular velocity/acceleration/jerk limits.
- [x] Validation: RED `python3 -m unittest tests.test_rokae_remote_cas_static` failed before implementation on the missing Cartesian tracker/filter.
- [x] Validation: GREEN `python3 -m unittest tests.test_rokae_remote_cas_static` passed, 5 tests OK.
- [x] Validation: `python3 -m unittest tests.test_rokae_remote_cas_static tests.test_rokae_rl_cartesian_servo_static` passed, 18 tests OK.
- [x] Validation: `python3 -m unittest discover -s tests -p 'test_*.py'` passed, 26 tests OK.
- [x] Validation: `git diff --check -- src/system/src/plan/remote_plan_rokae_cas.cpp src/system/src/plan/remote_plan_rokae_cas.h tests/test_rokae_remote_cas_static.py docs/agent-plans/my-task.md` passed.
- [x] Validation: `source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select system` passed; warnings were existing reorder/unused/deprecated/CMake RPATH warnings.
- [x] User live test on 2026-07-08: `system_node_vr` entered `RemoteCas` and `/arm/switch_servo_rl` entered `RL Cartesian ServoL`, but the arm was basically stationary while VR input appeared active. The console only showed a VR `button_X` rising-edge diagnostic, not RemoteCas action/command diagnostics.
- [x] Added low-rate `RemoteCas` diagnostics in `remote_plan_rokae_cas.cpp`: when idle it prints `action=0 ... hint=hold left LB`; when active it prints `action=1`, VR delta in mm, bounded target delta, filtered command delta, rotation command angle, and final Cartesian command pose.
- [x] Validation after diagnostics: `python3 -m unittest tests.test_rokae_remote_cas_static tests.test_rokae_rl_cartesian_servo_static` passed, 18 tests OK.
- [x] Validation after diagnostics: `git diff --check -- src/system/src/plan/remote_plan_rokae_cas.cpp src/system/src/plan/remote_plan_rokae_cas.h tests/test_rokae_remote_cas_static.py docs/agent-plans/my-task.md` passed.
- [x] Validation after diagnostics: `source /opt/ros/humble/setup.bash && source install/setup.bash && colcon build --packages-select system` passed; warnings were existing reorder/unused warnings.
- [ ] Next live test after rebuilding/restarting nodes: run Cartesian VR only with `/arm/switch_servo_rl` active and no joint writer active; start `system_node_vr` with `remote_plan_type:=cartesian`.
