# Task Ledger: Bottle SAC v8 Runtime Causality

## 0. Current Objective

Complete Task 6 of the approved Bottle SAC v8 plan: make Policy execution,
runtime guard rewrites, VR recovery labels, replay eligibility, and accepted
policy-generation dispatch causally consistent without touching robot hardware.

## 1. Success Criteria

- [x] Bottle v8 runtime dispatches `cube_to_ball_v1` with scalar 30 mm and
  2 degree total-vector bounds while legacy normalizations retain legacy scales.
- [x] An in-contract v8 Policy action round-trips unchanged when all independent
  execution guards are idle.
- [x] Any Policy speed, rotation, or command-feedback-gap rewrite remains exact
  analysis telemetry but is excluded from all learner replay and update credit.
- [x] Exact-boundary v8 VR motion has one valid recovered normalized label;
  over-bound VR motion preserves exact physical/end-point telemetry, has no
  causal normalized label, and enters neither replay store.
- [x] Physical human takeover is distinct from the existence of a valid
  `intervene_action` label.
- [x] A proposal sampled before readiness or from an obsolete accepted network
  generation can never reach Policy dispatch; LB-held human takeover and A/B/X
  operator boundaries retain priority.
- [x] Read-only Policy resampling bypasses reward classification, replay,
  episode accounting, recording-as-executed, and accepted-row credit.
- [x] Manual-failure terminalization targets the last learner-eligible analysis
  row when later analysis-only rows exist.
- [x] Focused tests and syntax checks pass without constructing a real
  environment, attaching ROS/SHM, starting nodes, or invoking robot motion.
- [x] No hardware limits, shared-memory layouts, message contracts, ServoL
  behavior, or files outside the approved RL tree are changed.

## 2. Scope

### In scope

- `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_env.py`
- `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_intervention.py`
- `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_wrappers.py`
- `src/reinforcement_learning/hil-serl/examples/train_rlpd.py`
- `src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/policy_gate.py`
- Focused hardware-free tests under `serl_robot_infra/tests/`
- This task ledger and the approved Task 6 plan/decisions.

### Out of scope

- Arm, System, bridge, driver, ROS messages, shared-memory structures, ServoL,
  controller limits, or real robot validation.
- Task 5 learner gate/publication/provenance behavior except the minimal Actor
  generation getter/readiness integration Task 6 consumes.
- Task 7 launch preflight and Task 8 offline evaluator work.

## 3. Plan

### Phase 1: Discovery

- [x] Read repository instructions, approved design/plan, parent task ledger,
  current nested git diff, and live Task 5 receiver integration.
- [x] Trace v8 scale dispatch, guard rewriting, VR recovery, wrapper arbitration,
  Actor staging/recording, reward classification, and generation-readiness flow.

### Phase 2: Implementation

- [x] TDD normalization-specific runtime parameters and Policy guard eligibility.
- [x] TDD strict v8 VR recovery and intervention-label validity.
- [x] TDD generation-token read-only resampling and classifier bypass.
- [x] TDD defense-in-depth Actor eligibility and record alignment.

### Phase 3: Verification

- [x] Run the smallest focused hardware-free tests after each RED/GREEN cycle.
- [x] Run scoped regression tests, `py_compile`, and `git diff --check`.

### Phase 4: Cleanup / Handoff

- [x] Inspect both root and nested diffs, update both task ledgers, and report
  exactly what was tested and what remains operator-only.

## 4. Decisions

| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-08-18 | Dispatch action bounds by normalization, not only by contract version. | The normalization function determines whether it requires scalar ball bounds or legacy component scales; this preserves old tasks without coupling schema/version to math. | Replace legacy fields globally; version-only branching. |
| 2026-08-18 | Treat a Policy guard rewrite as analysis-only, never as an ordinary executed-action replay label. | The Actor queried the critic with the proposal; pairing the next observation with a rewritten action recreates the causal mismatch the v8 repair removes. | Store re-encoded guard output as a normal row. |
| 2026-08-18 | Never clip already-executed over-bound v8 human motion into a normalized label. | A clipped label would falsely claim causality; exact physical telemetry is still valuable for analysis. | Clip and duplicate into intervention replay. |
| 2026-08-18 | Use readiness plus accepted-generation tokens for Policy proposals, with operator/human arbitration before stale-policy rejection. | The first accepted envelope and later replacements can arrive after sampling; LB and A/B/X must remain available independently of Policy freshness. | Readiness Event alone; generation check before human arbitration. |
| 2026-08-18 | A read-only resample is not a Gym transition. | It must not consume reward classification, replay, recording-as-executed, episode length, or loop-step credit. | Let the pseudo-step fall through normal Actor bookkeeping with only a skip flag. |
| 2026-08-18 | Make the network callback validate and stage an owned envelope only; activate params/generation/readiness on the Actor thread at the final Policy branch. A dedicated `PolicyResampleRequired` control path unwinds all outer wrappers and retries arbitration with the same observation and RNG key. | This provides a linearization point after B/A/X/LB arbitration without holding a lock across the physical step. A callback arriving after the guard remains pending for the next boundary and cannot mutate the active agent asynchronously. | Activate at callback time; check only before `env.step`; encode resampling as a skipped Gym row; hold the receiver lock through hardware dispatch. |
| 2026-08-18 | Separate `intervention` (human control-source fact) from optional `intervene_action` (valid causal normalized label). | Over-bound v8 VR motion is genuinely human intervention but has no truthful in-contract action label. Counters/analysis must preserve takeover while both replay stores reject the row. | Infer human intervention from key presence; clip over-bound VR into a valid-looking label. |
| 2026-08-18 | Write v8 online-record metadata with scalar norm fields and preserve analysis-only physical telemetry when no normalized label exists. | The current recorder requires legacy `(3,)` scale fields and a 7D executed action, which would make the runtime repair fail during recording or invent a label. | Keep legacy metadata names in cube mode; drop invalid human telemetry entirely. |

## 5. Important Context

- Approved design:
  `src/reinforcement_learning/hil-serl/docs/superpowers/specs/2026-08-17-bottle-sac-v8-demo-anchoring-design.md`.
- Approved implementation plan Task 6:
  `src/reinforcement_learning/hil-serl/docs/superpowers/plans/2026-08-17-bottle-sac-v8-demo-anchoring.md`.
- Parent ledger: `docs/agent-plans/bottle-sac-policy-repair.md`.
- Task 5 receiver currently applies parameters, then advances generation, then
  sets readiness under one callback-thread lock. Task 6 changes this to staged
  receipt plus Actor-owned activation while preserving all Task 5 validation,
  retained-PASS, late-request, and generation monotonicity invariants.
- Current wrapper ordering places reward classification outside human
  intervention, so a read-only resample needs an explicit classifier bypass.
- Current dirty worktree contains extensive unrelated user work. Preserve it.
- Validation is hardware-free only: no real environment construction, ROS/SHM,
  reset, physical step, or robot command is authorized.

## 6. Progress Log

| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Restored the approved Task 6 context and independently confirmed every handoff seam against the live tree. | Read-only inspection; this ledger. | No environment, ROS, SHM, reset, step, or hardware path invoked. |
| 2 | Cleared the prior Task 5 overlap blocker after its final frozen-snapshot verification and original-reviewer PASS/APPROVED. Task 6 may now serialize its `train_rlpd.py` changes on top of the durable gate/checkpoint/WAL protocol. | Parent ledger and Task 5 scoped files; this ledger records status only. | Main controller reran 84/84 Task 5 safety tests plus Ruff, `py_compile`, and diff checks. No environment, ROS node, SHM, reset/step, or hardware path ran. |
| 3 | Completed two bounded read-only Task 6 seam audits and froze the implementation contract. Confirmed cube translation currently fails on a vector maximum, rotation uses about 0.833 degrees, guard rewrites enter replay, strict VR encoding drops over-bound telemetry, human-source and label-validity are conflated, and callback-thread parameter application creates first/stale-action races. | Read-only inspection; this ledger. | Mapped exact wrapper order and Actor accounting path; verified dedicated exception unwinding can bypass Chunking, classifier, filtering, episode statistics, Actor counters, recording, journal, and credit. No environment, ROS/SHM, reset/step, or hardware path ran. |
| 4 | Dispatched one fresh Task 6 implementer with exclusive ownership of the five runtime files and two focused test modules. Required strict RED/GREEN cycles and preserved all Task 5 publication/checkpoint/WAL invariants. | No implementation result recorded yet; this ledger records orchestration state only. | Implementation is in progress. Hardware-free fakes/pure helpers only; no environment factory, ROS/SHM, reset/step, or robot command is authorized. |
| 5 | Completed the first Task 6 TDD slice: Bottle cube-to-ball translation/rotation parameters now select scalar max norms instead of legacy vector scales in the pure EEF conversion path. | `serl_robot_infra/rokae_env/rokae_env.py`; `serl_robot_infra/tests/test_rokae_env_reset.py`. | RED reproduced `cube-to-ball maximum ... got shape (3,)`; the focused scalar-corner/round-trip test then passed GREEN. No environment factory, ROS/SHM, reset/step, or hardware path ran. |
| 6 | Completed the runtime-label and replay-eligibility TDD slice. Routed remaining Cartesian paths through normalization-aware parameters; guard rewrites are analysis-only; exact-bound v8 VR labels remain causal while either over-bound vector is actionless telemetry; human-source fact and optional label are separate; v8 record metadata is scalar; manual failure scans backward for the last exact eligible row. | `rokae_env.py`; `rokae_intervention.py`; `train_rlpd.py`; both focused test modules. | Focused GREEN evidence: 12/12 env helper/fake tests and 8/8 Actor/record tests. Tests covered cube corner plus axis round-trip, three guard reasons/no rewrite, VR exact/translation-over/rotation-over, source-vs-label, scalar keyboard/record contract, invalid-human exclusion/fail-closed, actionless analysis record, and eligible-row terminalization. No environment factory, ROS/SHM, reset/step, or hardware path ran. |
| 7 | Resumed after context handoff and collected both bounded Task 6 audit results. The receiver audit completed owned-snapshot staging and one-lock activation/generation/readiness commit; the Actor-record audit identified nullable human proposal, rewrite-reason propagation, and missing generation-setter fail-closed gaps. | Read-only restoration of both ledgers and live nested worktree; no new production edit in this step. | Receiver TDD evidence from the audit: focused 3/3 and receiver/generation regression 16/16, plus `py_compile`, duplicate-name scan, and scoped diff check. The earlier full-suite attempt failed only at import because ROS setup was not sourced (`rclpy` unavailable), so it must be rerun with ROS environment loaded but without starting a node. |
| 8 | Closed the remaining Actor-record and outer-wrapper causality gaps. A Policy-controlled record now requires an explicitly accepted proposal; human/analysis records retain nullable action semantics; Actor metadata is deep-copied before later `info` mutation; online record schema is v4; a real Human→Chunking→classifier→Filter→RecordEpisodeStatistics stack proves a stale proposal is resampled with the same observation/RNG and produces only one base dispatch/classifier/accounted step. Updated the generic passive-test fixture to use an in-range normalized action rather than the obsolete `0..7` vector. | `examples/train_rlpd.py`; `serl_robot_infra/tests/test_train_rlpd_safety.py`; `serl_robot_infra/tests/test_rokae_env_reset.py`. | TDD RED: missing snapshot helper, missing Policy-proposal rejection, and schema `3 != 4`; outer-wrapper behavior already passed as intended. GREEN: focused 5/5. Fresh isolated regression: env/reset 114/114 and train safety 105/105. `py_compile`, scoped `git diff --check`, and duplicate-test scan passed. Ruff passed for `train_rlpd.py`, `policy_gate.py`, and `test_train_rlpd_safety.py`; broader legacy env/test lint still reports 23 pre-existing semicolon/E402/unused-import findings outside this slice. No real environment, ROS node, SHM, reset/step, or robot motion ran. |
| 9 | Added schema-v4 consumer compatibility for truthful actionless human-analysis rows and runtime-rewrite rows while retaining schema-v3 eligible online trajectory support. | `src/reinforcement_learning/replay_rl.py`; `serl_robot_infra/tests/test_rl_data_tools_v8.py`. | Focused producer-to-reader schema-v4 round trip passed; the full data-tools suite passed 32/32. No fabricated normalized action is introduced. |
| 10 | Completed final Task 6 regression and independent review. The reviewer found two Important issues (unaccepted Policy replay when recording was disabled and missing schema-v4 reader support); both received focused fixes and follow-up review reported Critical 0, Important 0, Ready yes. | Task 6 scoped runtime, Actor, replay, and test files; both ledgers. | Final hardware-free evidence: env/reset 114/114, train safety 107/107, data tools 32/32, `py_compile`, scoped `git diff --check`, and Task-6/replay Ruff clean. No real environment, ROS node, SHM attachment, reset/step, or robot command ran. |

## 7. Validation Commands

```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl
PYTHONPATH=examples:serl_launcher:serl_robot_infra python -m unittest -v \
  serl_robot_infra.tests.test_rokae_env_reset \
  serl_robot_infra.tests.test_train_rlpd_safety
python -m py_compile \
  serl_robot_infra/rokae_env/rokae_env.py \
  serl_robot_infra/rokae_env/rokae_intervention.py \
  serl_robot_infra/rokae_env/rokae_wrappers.py \
  examples/train_rlpd.py
git diff --check -- \
  serl_robot_infra/rokae_env/rokae_env.py \
  serl_robot_infra/rokae_env/rokae_intervention.py \
  serl_robot_infra/rokae_env/rokae_wrappers.py \
  examples/train_rlpd.py \
  serl_robot_infra/tests/test_rokae_env_reset.py \
  serl_robot_infra/tests/test_train_rlpd_safety.py
```

Only hardware-free fakes or pure helpers may be exercised by focused tests.
No live environment factory, reset, ROS/SHM attachment, or robot command path
may be invoked.

## 8. Open Questions / Blockers

None for Task 6. Real hardware behavior remains intentionally untested and is
outside this hardware-free implementation milestone.

## 9. Next Step

Task 6 is complete. Continue with parent-plan Task 7: canonical split,
dependency-light v8 preflight, entry-point enforcement, and artifact-family
isolation, all through hardware-free RED/GREEN tests.
