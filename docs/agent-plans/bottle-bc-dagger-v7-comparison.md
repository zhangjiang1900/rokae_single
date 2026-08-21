# Task Ledger: bottle-bc-dagger-v7-comparison

## 0. Current Objective
Make Bottle BC and one-iteration HG-DAgger runnable and comparable using the
same current v7 EEF Demo, crop, reward classifier, `head+right` Policy cameras,
and Bottle environment contract as SAC/RLPD.

## 1. Success Criteria
- [x] BC launcher accepts the current v7 10 Hz EEF Demo and trains exactly
  20,000 offline updates into a camera-tagged imitation checkpoint.
- [x] BC pure-Policy evaluation runs 20 deterministic episodes and reports
  parseable success/intervention/step/time metrics.
- [x] HG-DAgger restores the BC checkpoint, collects at most 1,000 LB
  intervention transitions, then runs a fixed supervised fine-tuning phase.
- [x] HG-DAgger pure-Policy evaluation restores the final checkpoint and runs
  20 deterministic episodes with the same metrics.
- [x] Demo, crop, reward classifier, observation/action contract, and Policy
  camera tuple match the Bottle SAC configuration.
- [x] BC/HG-DAgger checkpoints remain separate from and are never advertised
  as compatible with SAC checkpoints.
- [x] No robot driver, shared memory, motion limits, camera topics, Demo PKLs,
  reward checkpoint, or non-RL code is changed.

## 2. Scope
### In scope
- `examples/train_bc.py`
- `examples/train_hgdagger.py`
- Bottle `train_bc.sh`, `train_dagger.sh`, and focused tests.
- Reproducible offline-BC, one-iteration DAgger, and deterministic evaluation
  launch behavior.

### Out of scope
- Changing SAC training or SAC network architecture.
- Executing real robot motion during Codex validation.
- Retraining the reward classifier or regenerating v7 Demo data.
- Changing current Bottle cameras or safety limits.

## 3. Plan
### Phase 1: Discovery
- [x] Trace BC/HG-DAgger architecture, data loading, checkpoints, Actor
  intervention storage, evaluation behavior, and launcher defaults.

### Phase 2: Implementation
- [x] Upgrade BC launcher/preflight/defaults from v4 to the current v7 Bottle
  contract and camera-tagged checkpoint.
- [x] Add exact final BC checkpoint and pure-evaluation metrics.
- [x] Add bounded one-iteration DAgger collection/fine-tuning and an eval role.

### Phase 3: Verification
- [x] Add focused unit/static tests for the fixed experiment protocol.
- [x] Run Python compile, shell syntax, BC v7 preflight, and hardware-free
  smoke tests.

### Phase 4: Cleanup / Handoff
- [x] Give exact terminal commands and a fair comparison protocol for BC,
  HG-DAgger, and existing SAC.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-27 | Use current `POLICY_CAMERA_KEYS=("head","right")` for both imitation baselines. | User explicitly confirmed this camera pair; camera count/order is part of the checkpoint contract. | Training BC/DAgger with the earlier `head,left` example. |
| 2026-07-27 | Keep BC and HG-DAgger in one imitation checkpoint directory, with BC fixed at step 20,000 and DAgger saved at a later step. | Both use the same `BCAgent`; a fixed BC eval step preserves the offline baseline after DAgger checkpoints are added. | Treating the imitation checkpoint as a SAC checkpoint. |
| 2026-07-27 | Implement one reproducible DAgger iteration: collect 1,000 corrections using the frozen BC Policy, then run fixed supervised updates. | This matches the accepted experiment and avoids timing-dependent continuous learner updates during human collection. | Letting the learner update indefinitely while correction data arrives. |

## 5. Important Context
- Current v7 Demo:
  `/home/zj/rokae_single/record_data/2026-07-27/rl_derived/2026-07-27_10hz_eef_v7/demo`
- Current crop:
  `/home/zj/rokae_single/record_data/2026-07-27/rl_crop.json`
- Current reward classifier:
  `examples/classifier_ckpt_2026-07-27_grasp`
- Current Bottle Policy cameras: `head,right`.
- The upgraded launchers validate v7, 10 Hz, EEF/body,
  `signed_rational_v1`, 7D actions, and the configured Policy camera tuple
  before training or robot execution.
- BC models all 7 action dimensions with one continuous Policy; SAC uses a
  6D continuous Actor plus a separate ternary grasp critic. Checkpoints are
  structurally incompatible.
- Real evaluation remains safety-sensitive; validation must use preflight/fake
  environments only.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Created task ledger after confirming current v7 BC preflight fails on the stale v4 manifest check. | This ledger only. | `PREFLIGHT_ONLY=1 train_bc.sh train` reproduced `expected v4 demo manifest`. |
| 2 | Upgraded BC defaults/preflight to v7, added a camera-tagged checkpoint, exact step-20000 save/restore, 20-episode deterministic evaluation, and pure-Policy contamination metrics. Offline BC no longer loads the reward classifier. | `train_bc.sh`, `train_bc.py` | Python compile and shell syntax pass; BC train preflight passes with 49 v7 Demo files and `head+right`. |
| 3 | Implemented one bounded DAgger iteration: frozen-BC collection capped at 1,000 LB corrections, exact Agentlace insert counting, per-correction replay boundaries, 5,000 fixed aggregate supervised updates, checkpoint 25000, and a 20-episode deterministic eval role. | `train_hgdagger.py`, `train_dagger.sh` | Python compile/shell syntax pass; learner/actor/eval preflights pass against a hardware-free checkpoint stub; correction replay tests pass. |
| 4 | Added tests proving sparse correction pixels do not leak across unrelated LB events and persisted chunks are counted without overwrite. | `test_train_imitation_protocol.py` | 2/2 focused tests pass. |
| 5 | Completed final configuration and execution-path validation. The current dataset has 49 v7 Demo PKLs and the configured Policy cameras are `head+right`. | No production files changed. | BC v7 preflight passes; a one-Demo/one-update fake-environment BC smoke run completes and saves `checkpoint_1`; DAgger learner and actor preflights pass with a temporary compatible checkpoint. No robot motion was run. |

## 7. Validation Commands
```bash
python -m py_compile \
  src/reinforcement_learning/hil-serl/examples/train_bc.py \
  src/reinforcement_learning/hil-serl/examples/train_hgdagger.py

bash -n \
  src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/train_bc.sh \
  src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/train_dagger.sh

PREFLIGHT_ONLY=1 \
  bash src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/train_bc.sh train --debug

source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
source src/reinforcement_learning/hil-serl/env_hilserl.sh
python -m unittest -v \
  serl_robot_infra.tests.test_train_imitation_protocol
```

## 8. Open Questions / Blockers
- [x] Use 5,000 post-collection supervised updates by default; expose
  `DAGGER_FINETUNE_STEPS` for controlled follow-up experiments.

## 9. Next Step
User starts the full 20,000-update offline BC run, then performs 20
deterministic pure-Policy BC episodes. If that is complete, run one bounded
HG-DAgger iteration (1,000 LB correction transitions plus 5,000 supervised
updates) and its 20 deterministic pure-Policy evaluation episodes.
