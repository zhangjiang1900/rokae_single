# Task Ledger: Bottle SAC Policy Repair

## 0. Current Objective
Diagnose and repair the Bottle HIL-SERL action/training contract so the raw
`left+right` SAC Policy output follows expert-scale 10 Hz EEF transitions before
the final 30 mm / 2 degree execution safety bound is applied.

## 1. Success Criteria
- [ ] A PKL-only, hardware-free evaluator compares expert labels, BC, and SAC
  deterministic actions on identical observations, including held-out episodes.
- [ ] Root cause is separated between source data, observation preprocessing,
  action normalization, actor initialization, critic/actor optimization, and
  runtime projection.
- [ ] The repaired action contract has a finite inverse and strictly bounds each
  0.1 s translation vector to 30 mm and rotation-vector norm to 2 degrees.
- [ ] Actor loss, critic replay actions, and executed actions have one consistent
  normalized meaning; fresh training cannot silently restore v7 artifacts.
- [ ] Focused tests fail on the current bad behavior and pass on the repair.
- [ ] Fresh offline BC/SAC checks show raw Policy actions remain inside the new
  contract and are materially closer to expert actions before any robot run.
- [ ] Final handoff includes exact fresh learner and actor commands.
- [ ] Must not create a real environment, attach robot SHM, initialize robot ROS,
  call `env.step()`, or modify files outside the user-approved RL/data scope
  except this repository-required task ledger.

## 2. Scope
### In scope
- `/home/zj/rokae_single/src/reinforcement_learning/`
- `/home/zj/rokae_single/record_data/2026-08-17/rl_derived/`
- PKL-only offline diagnostics and fresh derived artifacts.
- Bottle action contract, converter, SAC loss/data path, launch preflights, and
  focused tests after the user approves the design.

### Out of scope
- Robot motion or online rollout during Codex validation.
- Changes to arm/driver/shared-memory/ROS code, reward-classifier weights, raw H5
  recordings, crop configuration, or unrelated dirty worktree files.
- Reusing v7 SAC/BC/DAgger checkpoints as if compatible with a new contract.

## 3. Plan
### Phase 1: Discovery
- [x] Trace the v7 encode/decode, replay action, actor loss, and execution paths.
- [x] Run deterministic SAC teacher-forced replay over all 08-17 Demo PKLs.
- [x] Sweep SAC checkpoints and compare against an untrained actor baseline.
- [x] Evaluate the completed current `left+right` BC checkpoint on train and
  held-out episodes.
- [x] Inspect the equivalent bounded-action assumptions in local upstream
  HIL-SERL and LeRobot references.

### Phase 2: Design approval
- [x] Present 2-3 repair approaches, trade-offs, and a recommended design.
- [x] Obtain explicit approval before changing production behavior.
- [x] Write and self-review the approved design under the allowed RL tree.

### Phase 3: Implementation
- [x] Create failing action-contract/training-consistency tests.
- [ ] Implement the approved v8 repair and fresh-data migration.
- [x] Add a reproducible offline Policy evaluator.

### Phase 4: Verification / Handoff
- [ ] Run focused tests, syntax checks, manifest validation, and offline BC/SAC
  gates without hardware access.
- [ ] Review `git diff`, update this ledger, and provide fresh launch commands.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-08-17 | Treat raw Policy plausibility as the primary goal; 30 mm / 2 degree projection is only the safety envelope. | A shield can prevent one dangerous step but cannot make an OOD/saturated actor learn the task. | Declaring clipped execution sufficient. |
| 2026-08-17 | Use identical recorded observations for expert/BC/SAC comparison and never call `env.step()`. | This isolates learning/data semantics from IK, ServoL, and robot tracking. | Diagnosing Policy quality through another hardware rollout. |
| 2026-08-17 | Do not reuse v7 checkpoints after an action-contract change. | v7 `signed_rational_v1` assigns different and singular physical meaning to the same normalized output. | Restoring checkpoint 32000 into a bounded contract. |
| 2026-08-17 | Proceed with repair option B: v8 cube-to-ball bounds, SAC-native Demo warmup/anchor, small Policy initialization, pessimistic ensemble Q, true selective optimizers, corrected discount, and update-to-data credit. | The user explicitly requested all annotation issues be repaired together and then asked to continue toward the same goal. Offline BC/Q probes isolate the failure to SAC/action semantics rather than Demo alignment. | Continue v7 with a larger runtime clip; use a standalone BC checkpoint as the SAC checkpoint. |
| 2026-08-17 | Include a bounded Demo initialization for the hybrid gripper Q head before first publication. | A continuous-only BC warmup would still publish a random discrete gripper argmax, so the full 7D Policy would not yet have a demonstrated meaning. | Publish only the trained 6D head while leaving random gripper control active. |
| 2026-08-17 | Treat every runtime guard rewrite as analysis-only and exclude it from learner replay. | Otherwise actor queries raw actions while critic trains on a different re-encoded executed action, recreating the v7 mismatch. | Store projected actions as ordinary causal rows. |
| 2026-08-17 | Replay validates action contract version and normalization as one explicit compatibility matrix: v4/v5 linear, v6/v7 signed-rational, and v8 cube-to-ball. | Schema and action-contract versions are independent, while accepting contradictory normalization metadata would silently reinterpret actions. | Dispatch from normalization alone or require schema version to equal the action contract. |
| 2026-08-18 | Preserve a pure SAC online objective. Use BC-style Demo NLL/gripper supervision only as a configurable fresh-run bootstrap: default 20,000 steps, `0` for the human-only pure-SAC comparison, and no persistent BC anchor after initialization. | Human intervention transitions train SAC indirectly through replay and critic TD targets; they are not equivalent to a direct Actor imitation gradient. The default bootstrap makes the SAC-native Actor start from the already validated BC input/output mapping without replacing SAC online learning. | Permanent `SAC + BC` Actor loss; restoring the incompatible legacy BC checkpoint; publishing an ungated random Actor. |
| 2026-08-18 | Make the offline gate genuinely held out through `ROKAE_SAC_DEMO_SPLIT`: a canonical schema-v1 JSON containing the dataset-manifest digest plus 24 disjoint training episodes and 6 disjoint `policy_gate` episodes. | Using all 30 episodes for warmup and then calling six of them a gate would only measure memorization. A single hashed split also lets learner, evaluator, and launch preflight prove they used the same rows. | Gate on a subset that also enters warmup; duplicate PKLs into separate directories without a canonical split fingerprint. |
| 2026-08-18 | Treat Task 5 checkpoint tensors, gate evidence, accepted-row credit, and durable replay rows as one causal restore unit. | Independent Actor buffer flushing and Learner checkpointing can otherwise restore optimizer credit for rows that are absent on disk, or double-credit resent Agentlace rows after a server restart. | Trust circular replay length; trust the latest Actor chunk; record counters without a durable replay identity. |
| 2026-08-18 | Use a Bottle-only immutable episode replay journal on the existing single-node shared filesystem; Agentlace is notification-only for these rows. | A create-only, fsynced, contiguous `row_seq` hash chain gives learner and Actor crashes one idempotent source of truth without modifying the installed Agentlace package. | Agentlace transient `last_update_id`; periodic mutable buffer snapshots; patching site-packages; a multi-host transport protocol not needed by this run. |
| 2026-08-18 | Bind the held-out probe fingerprint to the ordered six PKL byte hashes, row counts, split/manifest hashes, camera order, inference seed/count/batch size, action contract, evaluator revision, and full thresholds. | The earlier path/count-only fingerprint would not change if a held-out PKL were edited in place, so it could not prove that resume evaluated the same probe. | Hash absolute paths and manifest only; reopen arbitrary directory globs during every gate. |
| 2026-08-18 | Make one canonical `ROKAE_SAC_DEMO_SPLIT` document the sole Bottle episode selector and move all four launchers to one ROS/factory-free Python v8 preflight before environment sourcing. | The current Aug-17 manifest is schema 8 but action contract 7; existing scripts source ROS, construct a fake environment, accept arbitrary Demo discovery, and inspect only sample rows. A content-addressed 24/6 split plus all-row validation keeps training and held-out evidence disjoint and makes `PREFLIGHT_ONLY=1` genuinely hardware-free. | Reuse `DEMO_DIR`; duplicate shell heredocs; import Bottle config/environment during preflight; reinterpret the old v7 root as v8. |
| 2026-08-18 | Authenticate the complete dynamic learner state and persist the last accepted Policy as a content-bound checkpoint artifact, even when the current committed candidate fails its gate. | Hashing only `params` would permit target/optimizer/RNG/step corruption, while memory-only last-pass retention leaves a restarted Actor without a safe network after a FAIL checkpoint. State, retained artifact, gate evidence, replay prefix, and provenance are now one provenance-last commit unit. | Bind only Policy params; discard failed learner checkpoints; keep the retained PASS only in RAM. |
| 2026-08-18 | Use a safe msgpack-v2 online WAL, a stable sibling learner checkpoint lease, and strict learner-XOR-actor startup roles. Bottle Actors never discover, archive, or restore local learner checkpoints. | Pickle would execute before schema validation; an in-run lock moves away when a fresh run archives the directory; ambiguous roles let an Actor take a destructive learner branch. These are fail-closed protocol properties, not robot-motion changes. | Read legacy pickle; keep the lock inside the archived run; rely on operators not to pass both flags. |
| 2026-08-18 | Expand Task 7 beyond four shell launchers to a dependency-light shared preflight plus Bottle enforcement in `train_rlpd.py`, `train_bc.py`, `train_hgdagger.py`, and `run_contract.py`, with separate SAC and imitation artifact-family markers. | Shell-only checks remain bypassable through direct Python invocation and trailing CLI flags; current run-contract validation also permits arbitrary covering partitions and does not bind PKL bytes. | Keep duplicated heredocs; trust launcher-only path selection; permit shape-compatible cross-family restores. |

## 5. Important Context
- User-confirmed control contract: 10 Hz, Policy cameras `left,right`, total EEF
  translation norm at most 30 mm per transition, total rotvec norm at most 2
  degrees per transition.
- Current v7 mapping is `a=d/(scale+abs(d))`, inverse
  `d=scale*a/(1-abs(a))`; its inverse is unbounded as tanh output approaches 1.
- All 30 current Demo PKLs are loaded (3134 actual transitions); 50/50 means 128
  online plus 128 Demo/intervention rows per optimizer batch, not equal episode
  counts.
- SAC checkpoint 32000, all 3134 teacher-forced Demo observations: expert
  continuous max `|a|=0.3655`; Policy has a component `|a|>=0.9` on 98.31% of
  frames. Median v7-decoded Policy request is 406.92 mm and 43.18 degrees.
- A fixed checkpoint sweep shows visible failure at step 2000 and broad collapse
  by step 4000. An untrained same-architecture SAC actor is already poorly
  matched to v7 physical semantics: median decoded translation 29.4 mm and
  rotation 29.5 degrees.
- On a fixed 256-row Demo probe, both checkpoint-32000 critic heads rank the raw
  Policy mode above the expert action on 100% of states. Raw-action ensemble
  disagreement is 5.33 times the expert-action disagreement; applying the
  runtime caps lowers Q optimism but does not reverse the ordering.
- Earlier `head+right` BC checkpoint demonstrates the supervised vision/data
  pipeline can learn smooth expert-scale actions. The controlled current-data
  `left+right` checkpoint confirms this on six entirely held-out episodes:
  normalized L2 error median 0.0577, decoded translation median 1.978 mm,
  decoded rotation median 0.228 degrees, and no continuous output reaches
  `|a|=0.5`.
- Relevant local references: `third/hil-serl`, `third/lerobot`, and LeRobot's
  HIL-SERL documentation.
- Both references rely on a bounded tanh coordinate with a finite physical
  decoder and assume policy, replay, and critic actions have one meaning.
  LeRobot additionally uses a small `init_final=0.05` policy head and the
  ensemble minimum for actor Q; neither reference includes a BC actor term.
- The fixed offline split contract uses 24 warmup/train episodes and 6 held-out
  gate episodes (609 transitions). The two sets must be nonempty, disjoint,
  duplicate-free, cover the manifest Demo set exactly, and carry both manifest
  and split SHA-256 fingerprints.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Completed a hardware-free `left+right` BC run and recorded the repair objective. | This ledger; derived diagnostic output only. | 20,000/20,000 updates completed; checkpoint 20000 saved. Training used 24 episodes and no real environment. |
| 2 | Completed full PKL-only SAC teacher-forced replay and checkpoint/init sweep. | No production files changed. | 30 episodes / 3134 frames; no environment creation or motion calls. |
| 3 | Evaluated BC checkpoint 20000 on the same observations, including six episode-held-out trajectories. | No production files changed. | Held-out actions remain expert-scale and smooth; SAC 32k normalized error is about 34x the held-out BC median and its decoded motion is orders of magnitude larger. |
| 4 | Compared the active implementation against local upstream JAX HIL-SERL, LeRobot, and the official HIL-SERL documentation. | No files changed. | The v7 singular inverse is the material contract deviation; bounded finite decode and consistent action coordinates are reference-faithful. |
| 5 | Quantified critic extrapolation on identical Demo observations and recorded the full offline diagnosis. | `record_data/2026-08-17/rl_derived/2026-08-17_16-39-20/offline_policy_diagnostics/README.md` | Both Q heads prefer raw saturated Policy actions on every probed state; the report records BC/SAC/checkpoint-sweep/Q evidence. |
| 6 | Completed two independent read-only design audits and wrote the approved design plus TDD implementation plan. | `src/reinforcement_learning/hil-serl/docs/superpowers/specs/2026-08-17-bottle-sac-v8-demo-anchoring-design.md`; `src/reinforcement_learning/hil-serl/docs/superpowers/plans/2026-08-17-bottle-sac-v8-demo-anchoring.md`; this ledger. | Self-review found no unresolved contract ambiguity. Audits additionally found inactive Adam optimizers were still advancing and the random discrete gripper head needed a publication gate/warmup. |
| 7 | Implemented and independently reviewed Task 1: strict v8 cube-to-ball normalization and Bottle contract/config constants. | `serl_robot_infra/rokae_env/rokae_action_normalization.py`; `examples/experiments/bottle_insertion/action_contract.py`; `examples/experiments/bottle_insertion/config.py`; `serl_robot_infra/tests/test_rokae_action_contract_v8.py`. | TDD RED observed before production changes. Fresh verification: 17/17 tests pass plus `py_compile`; spec review PASS and quality review APPROVED. Tests cover strict one-ULP boundaries and finite extreme overflow/underflow. Converter/runtime remain intentionally staged for Tasks 2/6. |
| 8 | Resumed the in-progress Task 2 converter/replay migration after context handoff and completed successive TDD/spec-review corrections for schema/action independence, legacy schema-8/contract-7 compatibility, full SE(3) reconstruction, and staging behavior. | `src/reinforcement_learning/rl_data_reward_classifer.py`; `src/reinforcement_learning/replay_rl.py`; `serl_robot_infra/tests/test_rl_data_tools_v8.py`; this ledger. | Intermediate reviews deliberately failed on version coupling and publication/audit quality gaps; each blocking finding received a focused regression before repair. No ROS, SHM, robot, or data-generation command ran. |
| 9 | Completed and independently reviewed the bounded Task 2 converter/manifest/replay repair. Added exact version parsing, offline/online shared contract-matrix checks, neutral online gripper preservation, spatial-base metadata validation, Linux atomic no-replace publication, safe staging cleanup, backend-isolated audit mode, and one-ULP-safe replay checks for converter-produced float32 ball-boundary actions. Converter physical-first bounds remain strict. | `src/reinforcement_learning/rl_data_reward_classifer.py`; `src/reinforcement_learning/replay_rl.py`; `serl_robot_infra/tests/test_rl_data_tools_v8.py`; this ledger. | Final spec review PASS and code-quality review APPROVED. Fresh controller verification: 28/28 focused tests, `py_compile`, and nested `git diff --check` pass. Real Aug-17 legacy audit reconstructs 100 transitions with max `0.000001 mm` / `0.000002 deg`, zero gripper mismatch, and explicit audit-only exit before hardware-backend import. No ROS, SHM, robot, or data generation ran. |
| 10 | Completed Task 3: true named optimizer updates for hybrid SAC. Critic-only CTA updates no longer call or advance Actor/temperature Adam optimizers, and all active gradients are computed from one old parameter tree before their updates are combined. | `serl_launcher/serl_launcher/common/common.py`; `serl_launcher/serl_launcher/agents/continuous/sac_hybrid_single.py`; `serl_launcher/tests/test_sac_hybrid_demo_bc.py`; amended design/plan; this ledger. | TDD RED: 5/5 tests failed only because the named API was absent. Final spec PASS and code-quality APPROVED. Fresh controller verification in the `hilserl` environment: 5/5 tests, `py_compile`, and scoped `git diff --check` pass. Tests create no environment and touch no ROS/SHM/hardware. |
| 11 | Completed Task 4: the SAC-native continuous Policy now uses optional small symmetric mean/log-std heads, pessimistic twin-Q `min`, bootstrap-only Demo continuous NLL plus three-class gripper supervision, and explicit target synchronization. Normal online `update()` remains pure SAC and never consumes a Demo target/mask/BC term. | `serl_launcher/serl_launcher/networks/actor_critic_nets.py`; `serl_launcher/serl_launcher/agents/continuous/sac_hybrid_single.py`; `serl_launcher/serl_launcher/utils/launcher.py`; `serl_launcher/tests/test_sac_hybrid_demo_bc.py`; this ledger. | TDD RED captured the old large init, mean-Q objective, and missing bootstrap APIs. Final spec review PASS and post-spec quality review APPROVED. Fresh controller verification: 13/13 hardware-free CPU tests pass in 5.229 s; only a pre-existing `jax.tree_map` deprecation warning remains. |
| 12 | Task 5 implementation reached a first full protocol candidate: accepted-row credit accounting, optional exact Demo warmup, fail-closed gate/retained envelopes, immutable run contract, checkpoint provenance, and live learner/Actor wiring. Independent review then rejected the candidate on exact restore causality. | `examples/train_rlpd.py`; `examples/experiments/bottle_insertion/config.py`; new `policy_gate.py`; new `run_contract.py`; `serl_robot_infra/tests/test_train_rlpd_safety.py`; this ledger. | Fresh controller run: 50/50 focused CPU tests, Ruff, `py_compile`, and scoped `git diff --check` pass. Reviews found uncovered blockers: gate/checkpoint update off-by-one, exact-path restore TOCTOU, non-monotonic resumed generation after a failed re-gate, asynchronous credit commit, and accepted-row provenance not aligned to durable replay chunks. No environment, ROS node, SHM, or hardware path ran. |
| 13 | Converted the Task 5 replay blocker and Task 7/8 audit findings into implementation-ready contracts. The replay contract uses an immutable per-episode hash-chain WAL with sequence-based idempotency and checkpoint prefix provenance. The evaluator contract is PKL-only, stacks `(B,1,H,W,C)`, hashes exact probe bytes/spec, and evaluates the exact candidate params. | This ledger only; read-only source/data inspection. | Verified installed Agentlace resets server cursors and inserts before callback; inspected one trusted Demo PKL shape; recomputed all 3,134 legacy physical labels under v8 with no rows at `>=0.8` saturation (maximum component `0.649756`). No training, environment, ROS node, SHM, or hardware path ran. |
| 14 | Completed the Task 7 read-only launcher/split audit. Defined a canonical split-v1 schema with 24 training episodes (2,525 rows) and six fixed held-out episodes (609 rows), content hashes, an all-row pure-Python preflight, family-specific artifact markers, and Bottle entry-point enforcement that prevents CLI injection of gate rows into training. | This ledger only; no launcher or data file changed yet. | Confirmed all four current launchers still contain stale v7 defaults and source ROS/build a fake environment before `PREFLIGHT_ONLY`; confirmed the current Aug-17 root must fail a correct v8 check because it is action contract 7. No import of a robot environment, ROS/SHM attachment, or hardware command ran. |
| 15 | Completed and independently reviewed Task 5. Added exact Demo bootstrap/publication state, pure-SAC accepted-row credit, full-state checkpoint provenance, retained-PASS recovery, a durable msgpack-v2 episode WAL with O(1) idempotent ingestion, stable cross-process learner/Actor writer leases, recoverable uncommitted-checkpoint quarantine, and side-effect-free role validation. | `examples/train_rlpd.py`; `examples/experiments/bottle_insertion/config.py`; new `policy_gate.py`; new `replay_journal.py`; new `run_contract.py`; `serl_robot_infra/tests/test_train_rlpd_safety.py`; this ledger. | Final original-reviewer verdicts: spec PASS and quality APPROVED. Fresh controller verification on the frozen snapshot: 84/84 hardware-free CPU tests, Ruff clean, `py_compile` exit 0, tracked `git diff --check` clean, and all five untracked no-index checks have empty diagnostic output. Legacy/unknown WAL chunks fail before decoding; dual/neither roles fail before any lifecycle side effect. No environment, ROS node, SHM, reset/step, or hardware path ran. |
| 16 | Completed a fresh read-only Task 8 evaluator seam audit. Froze a pure metric engine plus thin live-SAC/checkpoint-SAC/BC adapters, content-addressed six-episode probe fingerprints, deterministic sampled-action semantics, and exact-candidate Task 5 gate binding. | This ledger only; no evaluator or production file changed yet. | Confirmed the production evaluator is still intentionally `None`, existing retained-PASS behavior can remain unchanged, and Task 9—not Task 8—must choose numeric scale/smoothness thresholds from measured v8 distributions. No environment factory, ROS/SHM, reset/step, or hardware path ran. |
| 17 | Refreshed the Task 7 implementation map against the live tree. Fixed the exact chronological-complement split (24/2,525 train; 6/609 gate), canonical split-v1 bytes, all-row/hash validation order, pre-source `PREFLIGHT_ONLY`, reserved-flag rejection, and SAC-versus-imitation restore boundaries. | This ledger only; no launcher, preflight, training entry point, or data file changed yet. | Confirmed all four launchers currently source ROS/build a fake env too early; the legacy schema-8/action-7 manifest must fail; and shell-only changes would leave direct Python bypasses. No pickle was executed and no ROS/env/SHM/reset/step/hardware path ran. |
| 18 | Completed Task 6 runtime causality and schema-v4 replay compatibility. Policy proposals are Actor-thread activated with generation/readiness consistency; stale proposals are read-only resamples; Policy replay requires explicit acceptance; runtime rewrites and over-bound human motion remain truthful analysis-only telemetry; actionless schema-v4 rows replay without fabricated labels. | `examples/train_rlpd.py`; `examples/experiments/bottle_insertion/policy_gate.py`; `serl_robot_infra/rokae_env/{rokae_env.py,rokae_intervention.py,rokae_wrappers.py}`; `src/reinforcement_learning/replay_rl.py`; focused tests; Task 6 ledger. | Final review: Critical 0, Important 0, Ready yes. Hardware-free suites passed env/reset 114/114, train safety 107/107, data tools 32/32; focused schema-v4 producer→reader round trip, `py_compile`, scoped diff checks, and Task-6/replay Ruff passed. No real environment, ROS node, SHM attachment, reset/step, or robot command ran. |
| 19 | Completed Task 7 canonical split, shared preflight, direct entry-point enforcement, and artifact-family isolation. A checksummed split binds the exact 24 training / 6 held-out episodes to the v8 manifest and every PKL byte hash; all rows are validated before use; SAC and BC/HG-DAgger roots carry incompatible immutable markers; launcher-owned flags cannot append gate rows; all four `PREFLIGHT_ONLY=1` paths exit before sourcing ROS/JAX or constructing any environment. | New `examples/experiments/bottle_insertion/bottle_preflight.py`; four Bottle launchers; `run_contract.py`; `train_rlpd.py`; `train_bc.py`; `train_hgdagger.py`; new `test_bottle_rl_launch_static_v8.py`; approved plan; this ledger. | TDD RED captured the absent shared module/stale v7 launchers and later a run-contract physical-bound tamper. Final hardware-free verification: launch/preflight 11/11, SAC safety 107/107, imitation protocol 2/2, four `bash -n` checks, `py_compile`, Ruff, and scoped diff check pass. Synthetic `PREFLIGHT_ONLY` executions prove no `[env_hilserl]` source. No real environment, ROS node, SHM, reset/step, training, or robot command ran. |
| 20 | Completed Task 8's production PKL-only evaluator and closed the live learner gate seam. The evaluator verifies each held-out PKL hash before loading, preserves episode boundaries, decodes v8 actions to physical mm/deg, reports deterministic and sampled scale/saturation/smoothness, gripper agreement, expert-vs-Policy twin-Q values, and ensemble disagreement. SAC/BC adapters derive specs only from arrays; exact-checkpoint CLI restores require the matching v8 artifact family. The learner now gates the exact candidate params on the six fixed held-out episodes instead of returning `None`. | New `examples/eval_bottle_policy_offline.py`; `examples/train_rlpd.py`; new `serl_robot_infra/tests/test_eval_bottle_policy_offline.py`; `serl_robot_infra/tests/test_train_rlpd_safety.py`; this ledger. | TDD RED observed for the missing metric engine, SAC/BC adapters, sampled-action metrics, and live gate builder. Fresh verification: evaluator 7/7, learner safety 107/107, launch/preflight 11/11, `py_compile`, Ruff check, and scoped diff check pass. The probe fingerprint binds ordered PKL hashes/counts, manifest/split hashes, `left,right`, evaluator/action revisions, seed, sample count, batch size, and all thresholds. No real environment, ROS node, SHM, reset/step, training, or robot command ran. |
| 21 | Fixed the real learner launch failure caused by ROS/ament setup inheriting the launcher's `set -u`. `env_hilserl.sh` now temporarily suspends nounset only while sourcing external conda/ROS/workspace setup scripts, then restores the caller's original option. The earlier Actor missing-marker message is confirmed as the intended fail-closed result of starting Actor before learner creates the v8 artifact/run contract. | `env_hilserl.sh`; new `serl_robot_infra/tests/test_env_hilserl_shell.py`; this ledger. | TDD RED reproduced `/opt/ros/humble/setup.bash: line 8: AMENT_TRACE_SETUP_FILES: unbound variable` with the variable absent and nounset active. GREEN verification: exact source regression 1/1; launcher/static plus shell regression 12/12; three shell syntax checks; scoped diff check. Only setup scripts were sourced in a subprocess—no ROS node, environment, SHM, training, reset/step, or robot command ran. |
| 22 | Analyzed the first live v8 timeout episode before changing the requested horizon from 100 to 300. The Policy itself is smooth and Demo-scale, but this episode is dominated by command/feedback protection: the first 23 rows are learner-eligible; the remaining 77 hit `translation_command_feedback_gap_limited`. Command Z accumulates from about 292 mm to 252 mm while measured feedback remains about 292 mm, after which applied translation is effectively zero. | Read-only analysis of `train_record_data_v8_08_17_run_01/.../episode_000001_..._timeout_trajectory.pkl`; this ledger. | 100 analysis rows: Policy requested translation p50/p95/max 2.264/2.778/3.097 mm; actual recorded feedback step p50/p95/max 0.000184/0.000382/0.000574 mm; 23/100 learner-eligible and 77/100 runtime-rewritten. No code, process, ROS/SHM state, or robot command was changed. |
| 23 | Traced the flat `armOut` evidence through the RL Cartesian Arm loop. The loop does write SDK `tcpPose_m` into shared memory, but freshness is not established: `updateRobotState(1 ms)` has its byte-count/timeout result ignored, then `getStateData()` may republish the cached prior sample. The configured state producer is 1 ms while the RL Arm loop consumes once per 100 ms. | Read-only inspection of `src/arm/src/rokae_ar5_07.cpp`, vendor SDK headers, and `src/config/period_config/period_config.json`; this ledger. | Confirmed the SDK contract says `updateRobotState()` returns 0 on timeout and should be called at the configured receive frequency. No Arm/RL production code, ROS/SHM state, process, or robot command was changed. |
| 24 | Confirmed the live shared-memory symptom with a read-only monitor: `shmArmOut` heartbeat advances exactly once per 100 ms while its XYZ remains fixed, as `armIn` reaches the 40 mm command-feedback boundary. This proves the Arm loop is alive and publishing but does not publish advancing Cartesian feedback. | Operator-provided `armIn`/`armOut` samples; this ledger only. | `armOut` heartbeat 907481→907496, fixed XYZ approximately `[454.522, 0, 292.061]`; `armIn` fixed at exactly 40.000 mm translation gap after guard activation. No production code or robot state was changed by Codex. |
| 25 | Diagnosed the first post-build “Actor action but no motion” report as an old saturated episode, not evidence against the new Arm loop. Episode 8 ended at 16:48 with applied XYZ zero because its pre-existing command-feedback gap was already 40 mm; the rebuilt Arm driver did not start until 16:49:19. | Operator Actor log, process start times, `/arm/control_profile`, and read-only SHM monitor; this ledger. | Current driver reports `rl_cart`, period 0.008, revision `owner-only-schema-v2-rl-cart-8ms-feedback-2026-08-18`; current `armOut` heartbeat advances 12–13 times per 100 ms and idle `armIn-armOut` gap is approximately 0 mm. |
| 26 | Audited every recorded LB intervention from the first live v8 run. The VR controller still writes an absolute Cartesian target, but `step_passive()` differences consecutive sampled `armIn` targets, rotates translation into `eef_body`, computes the relative EEF rotation, and cube-to-ball encodes the result before replay insertion. | Read-only source inspection and 91 accepted intervention rows under `train_record_data_v8_08_17_run_01`; this ledger. | All 91 stored actions reproduce from recorded physical deltas with maximum normalized error `5.6e-8`; none is marked out of contract. Intervention translation is p50/max `3.22/12.52 mm`; rotation is p50/max `1.289/1.816 deg`, versus training Demo p50/max `1.977/11.577 mm` and `0.247/1.300 deg`. No code, ROS/SHM state, process, or robot command changed. |
| 27 | Established that LB rows did not cause the currently executed Policy to degrade. The live learner completed the configured 20k frozen-Demo warmup and published its initial PASS Policy; all later online SAC candidates shown in the learner log fail the held-out gate, so the Actor retains the initial generation. | Read-only learner/Actor runtime logs, run contract, and process state; this ledger. | `initial Policy gate=PASS`; later `candidate generation=1 gate=FAIL`. The current Actor therefore cannot be executing a Policy updated from LB/online rows. |
| 28 | Quantified the post-rebuild motion failure across all eleven accepted live episodes. New episodes begin near zero command/feedback gap, accumulate Demo-scale 1–3 mm Policy commands while measured XYZ remains essentially stationary, hit the 40 mm guard after roughly 22–34 steps, and then correctly record zero applied translation. | Read-only accepted trajectory analysis, Arm/xCore logs, and current source; this ledger. | The immediate failure is below SAC: command targets are not producing measured translation. Before the guard activates, those command-labelled rows can still enter online replay despite lacking confirmed low-level execution, so a fresh run is appropriate only after the Arm execution failure is fixed. |
| 29 | Reinterpreted the live monitor using both shared-memory heartbeats and the official v0.7.1 ServoL example/header. The current process receives SDK state at 1 ms and publishes fresh `armOut` about every 8 ms; the remaining mismatch is the running `setServoJoint(T=0.008, lookahead=0.1, gain=0)` profile, not a 100 ms state read. The official `servol_demo.cpp` sets lookahead equal to its command period. | Read-only `period_config.json`, current process startup log, `motion_control_rt.h`, `robot.h`, and official `example/rt/servol_demo.cpp`; this ledger. | Operator samples show about 12–13 `armOut` heartbeats per 100 ms and measured 0.1–0.2 mm responses to millimetre-scale targets. The on-disk config was independently changed at 17:07:59 to `0.1/0.1`, but the running driver still has the startup-loaded `0.008/0.1`; restarting now would reintroduce a 100 ms Arm loop. No behavior file was edited by Codex. |
| 30 | Compared the controlled live `20 ms / 20 ms` ServoL success episode against the following `100 ms / 100 ms` timeout under the same retained initial Policy. The 20 ms target path is directionally smooth, but measured feedback stays almost fixed for about 20 Policy steps and then chases old targets in bursts; the 100 ms profile does not translate at all. | Read-only ROS startup logs plus episodes `000002 ... reward_success` and `000003 ... timeout` from the 17:05 Actor run; this ledger. | 20 ms: reward 1, target-direction cosine p50 `0.976`, zero consecutive direction reversals, feedback step p95/max `6.58/29.81 mm`, 41/100 gap-limited rows. 100 ms: total feedback displacement `0.00025 mm`, first guard at step 20, 80/100 limited rows. This identifies low-level phase lag/bursty tracking, not Policy action jitter, as the primary shake source. No behavior file or process was changed. |
| 31 | Implemented the approved RL-only SE(3) latest-target interpolation path. Policy/Actor still writes exactly one 100 ms absolute endpoint; Arm samples it at the 20 ms ServoL cadence with linear XYZ and normalized shortest-path quaternion SLERP. An early endpoint retarget begins at the current interpolated pose; stale endpoints are never queued. | New `src/arm/include/rl_cartesian_se3_interpolator.hpp`; new focused test; `rokae_ar5_07.{h,cpp}`; `src/arm/CMakeLists.txt`; SE(3) design/plan docs; this ledger. | TDD RED: test failed because the new module did not exist. GREEN: standalone Release-style test and CTest `test_rl_cartesian_se3_interpolator` pass; focused `rokae_arm` build passes. Interpolation is Arm-process default-on and setting `ROKAE_RL_CART_SE3_INTERPOLATION=0` before starting the Arm driver restores direct endpoint forwarding. Existing 30 mm/2 degree/40 mm guards and public IK checking remain; no live ROS/SHM or robot motion was initiated by Codex. |

## 7. Validation Commands
```bash
# Hardware-free Task 5 protocol gate.
source /opt/ros/humble/setup.bash
export PYTHONPATH=examples:serl_launcher:serl_robot_infra:${PYTHONPATH}
TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORMS=cpu PYTHONDONTWRITEBYTECODE=1 \
  /home/zj/anaconda3/envs/hilserl/bin/python -m unittest -v \
  serl_robot_infra.tests.test_train_rlpd_safety
```

## 8. Open Questions / Blockers
- The Arm terminal's throttled `[RL Cartesian][JointGuard]` result is not
  persisted to ROS/xCore logs, so the current evidence cannot distinguish a
  negative public-IK result from a controller that accepts but does not track
  Cartesian translation.  The xCore log also contains intermittent
  `getRtMotionController, reconnect RCI server failed`, but episodes without
  that message exhibit the same flat XYZ.
- The current warmup loop has no progress display even though the initial PASS
  proves all 20,000 Demo updates completed.
- The operator must choose the safety-sensitive RL ServoL timing experiment:
  recommended `8 ms command / 8 ms lookahead / 1 ms state receive`, versus a
  higher-load `1 ms / 1 ms / 1 ms` loop.  The current on-disk `100 ms / 100 ms`
  profile is inconsistent with the already validated fast-feedback design.

## 9. Next Step
Implement the approved default-on RL-only 20 ms SE(3) latest-target
interpolator described in
`docs/superpowers/specs/2026-08-18-rl-cartesian-se3-interpolation-design.md`.
Use time-based pose-continuous retargeting rather than a FIFO, retain all
existing safety guards, and validate with hardware-free tests plus a focused
`rokae_arm` build before one short live Actor episode. Separately add a
Learner-only 20k warmup progress bar after this motion-path change is isolated.
