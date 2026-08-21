# Task Ledger: RL Training Effect Diagnosis

## 0. Current Objective
Read-only analysis of why the ROKAE HIL-SERL pipeline in `RL_execute.sh` produces weak RL results, from recorded H5 data through reward classifier and actor/learner training.

## 1. Success Criteria
- [x] Trace the exact commands, inputs, checkpoints, crop configuration, and data contracts used by the pipeline.
- [x] Quantify converted dataset size, episode/transition balance, action and reward-label distributions, and available train/eval evidence.
- [x] Verify by inspection that actor rewards reach learner updates and identify the action/timing semantic breaks.
- [x] Produce ranked, evidence-backed causes and low-risk validation experiments.
- [x] Must not change source code, runtime configuration, robot behavior, hardware limits, datasets, checkpoints, or training outputs.

## 2. Scope
### In scope
- `RL_execute.sh`, H5 conversion/label tooling, HIL-SERL bottle experiment scripts/configuration, logs, dataset/checkpoint metadata, and read-only diagnostics.

### Out of scope
- Source/config changes, retraining, robot motion, deletion or rewriting of artifacts, and safety-setting changes.

## 3. Plan
### Phase 1: Discovery
- [x] Inventory pipeline files, current dirty tree, existing task ledgers, logs, and artifacts.

### Phase 2: Data and reward diagnosis
- [x] Audit H5-to-RL conversion outputs and observation/action/time alignment.
- [x] Audit reward-classifier dataset construction, crop consistency, class balance, evaluation, and runtime threshold.

### Phase 3: Actor/learner diagnosis
- [x] Trace rollout, reward, replay, update, and checkpoint flow.
- [x] Inspect logs/metrics for falsifiable evidence of failure modes.

### Phase 4: Handoff
- [x] Rank root causes by evidence and impact; provide read-only validation experiments.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-08-07 | Perform static and artifact-based diagnosis only | User explicitly requested analysis without code changes | Instrumentation, fixes, retraining, and robot-side experiments |
| 2026-08-07 | Treat `RL_execute.sh` paths as potentially inconsistent until verified | Script visibly mixes 2026-07-27 and 2026-08-07 assets | Assuming comments and paths describe one coherent dataset |
| 2026-08-07 | Treat action saturation/safety rewriting as the immediate failure mechanism | All 321 recorded Policy rows were translation-clipped; 320/321 were rotation-clipped; 263/321 hit the command-feedback-gap limiter | Blaming the reward classifier without checking executed actions |
| 2026-08-07 | Treat BC as disconnected from SAC-RLPD | `train_rlpd.py` creates a new SAC agent and restores only SAC checkpoints; no BC checkpoint is passed or loaded | Assuming the earlier `train_bc.py` command initializes learner weights |
| 2026-08-07 | Escalate v8 timing/discount mismatch to a primary upstream cause | v8 retains all 30 Hz adjacent actions but labels each as 0.1 s while using `0.97**3` per retained step | Treating v8 as conventional three-frame endpoint decimation |
| 2026-08-07 | Treat classifier quality as unproven rather than wholly broken | Online scores separate observed human completions, but training/eval reuse the same episodes and negatives omit failed grasps | Declaring the classifier either correct or the sole root cause |

## 5. Important Context
- Relevant files: `RL_execute.sh`, `rl_mark.py`, `rl_data_reward_classifer.py`, `src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/`.
- Related docs: existing ledgers under `docs/agent-plans/` for RL data, classifier crop, retiming, and actor failures.
- Known risks: robot motion is safety-sensitive; worktree has extensive pre-existing user changes; runtime data may be large.
- The current algorithm is HIL-SERL SAC-RLPD with learned gripper, not PPO.
- Current Policy cameras are `head/right`; reward classifier uses `head`; actor and learner use the 2026-08-07 crop and classifier checkpoint consistently.
- `RL_execute.sh` itself is not one reproducible lineage: annotation points to 07-20, conversion to 07-27, classifier/demo/actor to 08-07, and the classifier eval switches back to the 07-27 crop (whose classifier camera is `right`, not `head`).

### Ranked findings
1. Immediate mechanism: the online SAC Policy is near saturation and the safety layer executes a different action. Demo continuous-action absolute p99 is `[0.2258, 0.0799, 0.1229, 0.1292, 0.1727, 0.1395]`; no Demo component exceeds 0.5. Of 321 Policy rows, 26.74% of proposed continuous components exceed 0.9, all 321 translation actions are clipped, 320 rotations are clipped, and 81.93% are command-feedback-gap limited. Mean absolute proposed/executed gap is 0.582 per continuous component. By Policy step 10 translation is frozen at zero because the outstanding `armIn-armOut` gap reaches 40 mm.
2. Upstream cause: BC is not an initializer for SAC. `RL_execute.sh` trains BC, but `run_learner.sh` passes only Demo and SAC checkpoint arguments. `train_rlpd.py` instantiates a fresh `SACAgentHybridSingleArm`; only a prior SAC checkpoint can be restored. BC and SAC checkpoint/module structures also differ.
3. Upstream cause: v8 time semantics and discount contradict each other. `v8_10hz` retains 2011/2011 original adjacent 30 Hz actions but advances logical time by 0.1 s per row. The 18 trajectories are physically 2.83--4.97 s but become logically 8.5--14.9 s. At the same time `discount=0.97**3` assumes each 10 Hz step replaced three 30 Hz steps. With one terminal reward per trajectory and median length 107, terminal reward weight at the first state is `(.97**3)^107 = 5.67e-5`, versus `.97^107 = 3.84e-2` for retained 30 Hz adjacency (about 677x larger).
4. Training is far too short and fragile for the above setup. Online learning starts after 100 rows, batches are 50% online/50% Demo, and the first Policy network is published after 50 learner updates. One run was stopped before its first saved checkpoint, a duplicate learner failed on occupied port 5588, and the fresh 16:42 run saved only `checkpoint_2000`. `--debug` disables W&B, so critic loss, actor loss, Q scale, entropy, and temperature are not available for diagnosis.
5. Reported success is human-assisted. Across 14 saved episodes there are 10 reward successes, 4 failures/resets, and no zero-intervention reward success. The best success still has 18 Policy + 2 intervention rows. Two terminal reward rows happen on Policy steps, but both episodes contain substantial earlier human intervention, so they are not autonomous successes.
6. Classifier generalization is not validated. Training has 276 success and 628 failure samples from the same 18 episodes; the trainer has no validation split and prints only train accuracy. The evaluator reads the same files. Samples are contiguous 10 Hz frames, so random replay sampling does not create independent examples. Negatives are only clear pre-stage frames, not post-close failed grasps/hard negatives. The runtime closed-gripper gate helps, and observed online scores do separate recorded human completions, so this is a secondary risk rather than the best explanation for current motion failure.
7. The first post-training actor cycle also shows robot-side tracking/rejection symptoms: `armIn` accumulates while `armOut` and joints barely move. Existing evidence excludes continuous System HIL overwrite after LB release, but cannot distinguish arm IK/joint guard rejection, ServoL/SDK non-tracking, or telemetry lag because those guard messages are not in the actor log. This should be measured before more RL collection.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Created read-only diagnosis ledger and captured initial pipeline inconsistency hypothesis | This ledger only | `git status --short`; `sed -n '1,260p' RL_execute.sh` |
| 2 | Traced BC, SAC-RLPD, Demo, crop, classifier, replay, checkpoint, and actor/learner launch flow | This ledger only | Static inspection of launchers, configs, `train_rlpd.py`, reward scripts, and manifests |
| 3 | Quantified v8 Demo actions, timing, sparse rewards, classifier labels, and online trajectories | This ledger only | Read-only Python/pickle and `jq` summaries over 18 Demos, 904 classifier samples, and 14 online episodes |
| 4 | Correlated online proposed/executed action divergence with actor safety logs and checkpoint history | This ledger only | Parsed 321 Policy rows; inspected 3 learner logs and 2 actor logs |

## 7. Validation Commands
```bash
git status --short
sed -n '1,260p' RL_execute.sh
rg -n "reward|threshold|demo|crop|checkpoint|replay|actor|learner" src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion
python3 -  # read-only aggregate of Demo and online trajectory pickle metadata/actions
jq       # read-only manifest and online episode metadata summaries
git diff -- docs/agent-plans/rl-training-effect-diagnosis.md
```

## 8. Open Questions / Blockers
- [ ] No independent episode-held-out classifier evaluation artifact exists.
- [ ] `--debug` disabled W&B, so optimizer/Q/entropy histories cannot be recovered from the inspected run.
- [ ] Arm-side IK/SDK rejection rate cannot be determined from actor logs alone; no robot-side experiment was authorized or run.

## 9. Next Step
Hand off the ranked diagnosis and a no-code-change validation sequence to the user. Do not collect more RL trajectories until deterministic Policy behavior, time/discount semantics, and command execution tracking are separately measured.
