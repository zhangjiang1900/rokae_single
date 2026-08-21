# Task Ledger: Bottle RL Reproduction Analysis

## Objective
Produce a read-only, evidence-backed explanation of the current 2026-08-17
Bottle HIL-SERL run: Demo bootstrap behavior, useful trajectory counts,
EEF-versus-joint motion appearance, SAC/RLPD transition updates, and the
camera-to-action-to-ServoL execution path.

## Success Criteria
- Explain whether offline Demo data is loaded and why a fresh Actor still asks
  for held-LB human transitions.
- Distinguish offline Demo quantity from online bootstrap requirements and give
  evidence-based collection guidance without inventing a universal count.
- Determine whether the desired joint-4 trend can be specified by the current
  7D Cartesian EEF action contract, and identify the correct validation path.
- Trace one transition from synchronized camera/state observations through
  policy inference, environment execution, reward, replay, critic/actor update,
  and network publication.
- Separate verified behavior, likely risks, and evidence gaps needed for a
  reproducible project.

## Scope

### In scope
- `bottle_insertion` launch/configuration, `train_rlpd.py`, SAC/RLPD agent code,
  replay/data code, ROKAE environment/wrappers, and the current converted Demo
  manifest and logs/artifacts.

### Out of scope
- Source/config changes, retraining, robot motion, changing safety limits,
  shared-memory contracts, reward semantics, or checkpoint contents.

## Plan
1. Trace Demo loading and fresh-run bootstrap gates.
2. Trace Cartesian action generation and robot-side execution/IK implications.
3. Trace SAC/RLPD losses, replay mixture, update cadence, and publication.
4. Trace camera synchronization, observation shapes, inference, reward, and
   transition storage.
5. Synthesize a reproducibility checklist and prioritized evidence gaps.

## Risks
- Robot motion is safety-sensitive; static logs cannot prove kinematic or SDK
  behavior seen on hardware.
- Training-set classifier metrics do not establish held-out generalization.
- The dirty worktree contains user changes; analysis must not revert or absorb
  unrelated edits.

## Validation Commands
- `rg`/`sed` source tracing along the active launcher-to-execution path.
- Read-only `jq` and pickle summaries of the selected 2026-08-17 dataset.
- `git diff -- docs/agent-plans/bottle-rl-reproduction-analysis.md` before handoff.

## Progress Log
- 2026-08-17: Created ledger; discovery in progress. No robot or training
  process started and no production code changed.
- 2026-08-17: Confirmed the live learner loaded all 30 offline Demo episodes
  (3134 real transitions; 3164 memory-buffer rows include 30 non-sampleable
  image-stack seeds). A fresh run separately waits for 100 online-buffer rows
  and publishes the first trained network after 50 outer learner iterations.
- 2026-08-17: Traced camera/state -> stochastic hybrid SAC action -> Python
  safety limits -> armIn -> reward/replay -> 128 online + 128
  Demo/intervention RLPD batch. No TD-convergence gate exists.
- 2026-08-17: Audited all 11 currently saved online episodes: 836 rows total
  (602 human, 233 policy, 1 manual-success boundary), nine classifier reward
  successes, and zero fully autonomous successes.
- 2026-08-17: Verified all 233 Policy rows numerically satisfy the configured
  EEF/body transform and recorded armIn composition. The observed failure is
  downstream: armIn advances while armOut/joints usually remain effectively
  stationary. Human rows show the same problem, so Policy takeover is not the
  primary explanation for difficult LB control.
- 2026-08-17: Confirmed steady-state LB ownership is exclusive by intent:
  Python computes but does not execute the Policy proposal, calls passive
  observation, and stores the recovered human action. The LB rising-edge
  handoff is not atomic and shared memory has no writer identity, so a one-cycle
  edge race cannot be ruled out from current telemetry.
- 2026-08-17: Found a Demo timing-contract defect: all approximately 30 Hz
  adjacent source rows are retained but labeled as 10 Hz while the learner also
  applies discount 0.97^3. Across 30 episodes, 104.55 s of source motion is
  represented as 313.4 s of logical motion.
- 2026-08-17: Distinguished persistence formats. checkpoint/demo_buffer is a
  learner-resume transition chunk without physical-command provenance;
  train_record_data is an enriched per-episode online trajectory. Read-only
  replay_rl audit passed for an online trajectory and an offline manifest Demo;
  direct audit of demo_buffer correctly failed because it has neither an online
  record schema nor an offline manifest/source H5.
- 2026-08-17 17:26 CST: Actor remained at reset on step 836 while the unpaced
  learner had reached approximately 24,570 outer iterations and checkpoint
  24000 on unchanged replay. The current run still had no periodic buffer/ or
  demo_buffer/ dump because the Actor had not reached step 1000.
- 2026-08-17 17:53 CST: The Actor and learner processes were no longer running.
  The learner log reached about 33,424 outer iterations and the latest complete
  checkpoint is 32000; Actor data remains 836 rows and still has no periodic
  replay-buffer dump.
- 2026-08-17: Verified that all 602 LB-held rows save the recovered human 6D
  EEF/body delta plus gripper, the unexecuted Policy proposal, armIn/armOut 6D
  Cartesian snapshots, and camera/timing provenance. They do not save the raw
  VR packet or actual seven joint angles; the Policy state remains
  `[gripper_pose, tcp_pose]`.
- 2026-08-17: Resolved the apparent 30 Hz/10 Hz ambiguity. The active HIL launch
  uses `remote_plan_type=rl_cart`, which enforces the `rl_cart` System and Arm
  profiles at 0.1 s, while the Actor also records at 10 Hz. The 30 Hz
  `vr_cart` profile is a separate standalone profile and is not active during
  this run; cameras/raw source recording may still be approximately 30 Hz.
- 2026-08-17: Audited the 233 Policy rows. Every proposal hit both the 10 mm
  translation and 1 degree rotation execution limits; 202/233 additionally hit
  the 40 mm armIn-to-armOut gap limiter, and 193/233 executed zero translation.
  The median proposed translation/rotation was about 601 mm/56.6 degrees per
  transition, versus Demo medians of 2.04 mm/0.248 degrees. Median maximum
  absolute normalized Policy action was 0.975, versus 0.080 for Demo rows.
- 2026-08-17: Identified a structural Policy/action mismatch. The default SAC
  stochastic policy starts with unit standard deviation and samples through a
  tanh, while `signed_rational_v1` has a singular physical inverse near
  normalized +/-1. Runtime safety then stores the limited executed action in
  replay, but actor optimization evaluates the raw sampled action. Removing the
  physical caps would expose meter-scale requests rather than improve learning.
- 2026-08-17: Final read-only diagnosis completed. The current run is a NO-GO
  for continued training or safety-cap relaxation: it has zero autonomous
  successes, unresolved command/feedback tracking, inconsistent Demo/online
  transition timing, and a confirmed actor/execution action mismatch.

## Files Changed
- `docs/agent-plans/bottle-rl-reproduction-analysis.md` only (diagnostic ledger).
- No training, control, safety, dataset, or robot-runtime source was changed.

## Validation Results
- Static source tracing confirms active `rl_cart` System, Arm, and Actor
  cadence is 0.1 s (10 Hz); the 30 Hz entries belong to `vr_cart`/VLA profiles.
- Artifact audit confirms 602/602 LB-held rows retain recovered human Cartesian
  actions and Policy proposals, but not raw VR packets or seven joint angles.
- Offline statistics confirm 233/233 Policy proposals hit translation and
  rotation limits; raw median requests are about 601 mm and 56.6 degrees per
  transition, so removing limits is unsafe and does not address convergence.
- No robot command, replay execution, training process, or build/test command
  was run during this diagnostic milestone.

## Decisions
- Perform static/artifact analysis only because the user requested analysis
  first.
- Treat the visible joint-motion concern as an unconfirmed symptom until the
  full Cartesian-command/IK/feedback chain is traced.
- Do not interpret J4 direction as an EEF-frame error. The current Policy sees
  no joint state and commands no joint/null-space target; the Arm path supplies
  measured J3 as the SDK redundancy hint.
- Treat ServoL/IK/controller tracking and Demo timing semantics as reproduction
  blockers before tuning Policy architecture, camera count, J4 posture, or
  safety limits.
- Do not execute replay_rl while command-to-feedback tracking is unresolved.
- Do not treat a learner checkpoint as independently resumable: weights and
  Actor buffer chunks must be preserved together. The enriched per-episode
  train_record_data is not automatically reloaded by the current resume path.
- Do not resume this checkpoint as a trusted training result or remove the
  Policy execution caps. First restore command/feedback truth, choose one
  consistent Demo/online transition cadence, and redesign the finite Policy
  action contract so Policy, environment execution, and critic replay use the
  same action meaning.

## Next Step
Obtain the user's approval for the recommended design direction: retain the
full RL stack at 10 Hz, truly compose 30 Hz source rows into 10 Hz Demo
transitions, and use one finite Policy action contract shared by actor, critic,
replay, and execution. Before any separately authorized motion, capture Arm
guard/SDK commanded/measured telemetry and resolve the armIn/armOut tracking
discrepancy.
