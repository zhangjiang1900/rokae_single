# Task Ledger: Bottle BC and HG-DAgger launchers

## 0. Current Objective
Add isolated Bottle Insertion launch scripts for offline BC and online
HG-DAgger experiments without changing `train_rlpd.py` or its SAC checkpoints.

## 1. Success Criteria
- [x] `bottle_insertion/train_bc.sh` trains the existing `BCAgent` on the 50
  converted v4 demos and supports explicitly authorized deterministic real
  evaluation.
- [x] `bottle_insertion/train_dagger.sh` supports separate learner/actor roles,
  restores the compatible BC checkpoint, and stores only LB expert corrections.
- [x] BC/HG-DAgger checkpoints and logs are isolated from the existing SAC-RLPD
  run.
- [x] Real BC/HG-DAgger Actor startup fails closed unless
  `ROKAE_ALLOW_MOTION=1`.
- [x] Episode termination stops ServoL before waiting for X/Home.
- [x] Focused syntax/preflight/tests pass.
- [x] Must not change `examples/train_rlpd.py`, its run scripts, action
  contract, robot limits, shared-memory layout, or existing SAC checkpoints.

## 2. Scope
### In scope
- Two Bottle-specific shell launchers.
- Minimal safety/compatibility fixes in the existing BC/HG-DAgger Python
  entrypoints required by the ROKAE VR-HIL environment.
- Separate BC/HG-DAgger checkpoint and log paths.

### Out of scope
- Loading a BC checkpoint directly into SAC.
- Changing SAC/RLPD losses or architecture.
- Changing robot motion limits or reset implementation.
- Starting real robot motion during validation.

## 3. Plan
### Phase 1: Discovery
- [x] Compare BC, HG-DAgger, and SAC agent/checkpoint structures.
- [x] Inspect current Bottle scripts and ROKAE VR-HIL episode boundaries.
- [x] Identify unsafe gaps in generic BC/HG-DAgger real-actor paths.

### Phase 2: Implementation
- [x] Add isolated BC train/eval launcher.
- [x] Add isolated HG-DAgger learner/actor launcher.
- [x] Add the smallest BC/HG-DAgger stop/gating changes needed for ROKAE.

### Phase 3: Verification
- [x] Run shell syntax and Python compile checks.
- [x] Run no-motion preflight for all modes.
- [x] Run focused unit tests for new safety behavior.

### Phase 4: Cleanup / Handoff
- [x] Document commands and checkpoint compatibility boundaries.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-23 | Use one isolated `BCAgent` checkpoint directory for BC followed by HG-DAgger. | BC and HG-DAgger instantiate the same agent/architecture, so HG-DAgger can continue the latest BC checkpoint. | Mixing either checkpoint with the structurally different SAC Hybrid checkpoint. |
| 2026-07-23 | Refuse real actor modes without explicit motion authorization. | Existing generic entrypoints do not provide a shell-level hardware guard. | Allowing accidental robot creation/motion from a training command. |
| 2026-07-23 | Keep `train_rlpd.py` untouched. | The user requested an isolated comparison path. | Reworking SAC to accept BC initialization in this task. |

## 5. Important Context
- BC uses a single `actor` module with a `[512, 512, 512]` MLP and a
  non-tanh-squashed distribution.
- Bottle RLPD uses `SACAgentHybridSingleArm` with actor, critic,
  grasp-critic, and temperature modules; its actor MLP is `[256, 256]`.
- Therefore BC/HG-DAgger checkpoints are mutually compatible, but neither is
  a valid SAC checkpoint.
- Current generic HG-DAgger publishes an untrained network before BC restore
  and does not call the ROKAE episode stop barrier.
- Current generic BC evaluation also does not call the episode stop barrier.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Completed read-only compatibility and safety audit. | No runtime files changed. | Source inspection. |
| 2 | Added isolated BC train/eval and HG-DAgger learner/actor launchers with separate checkpoint/log paths and explicit motion guards. | `bottle_insertion/train_bc.sh`, `bottle_insertion/train_dagger.sh` | Pending Phase 3. |
| 3 | Added episode ServoL-stop barriers to BC/HG-DAgger and delayed HG-DAgger publication until a BC checkpoint is restored/trained; deterministic policy mode is now the default for imitation execution. | `examples/train_bc.py`, `examples/train_hgdagger.py` | Python compile passed once during implementation; full validation pending. |
| 4 | Fixed ROS source ordering and checkpoint-step parsing found by preflight. Added an explicit pre-first-action wait so no local random DAgger action can reach the robot. | Both new shell scripts; `examples/train_hgdagger.py` | All four no-motion preflights passed. |
| 5 | Verified stop reasons/barriers, policy-ready routing, buffer resume step, existing ROKAE reset behavior, syntax, and fail-closed motion guards. | No further runtime changes. | Focused checks passed; 78 ROKAE tests passed; Python compile, `bash -n`, `shellcheck`, and both motion-guard checks passed. |

## 7. Validation Commands
```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl
python -m py_compile examples/train_bc.py examples/train_hgdagger.py
bash -n examples/experiments/bottle_insertion/train_bc.sh
bash -n examples/experiments/bottle_insertion/train_dagger.sh
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/train_bc.sh train
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/train_bc.sh eval
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/train_dagger.sh learner
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/train_dagger.sh actor
```

## 8. Open Questions / Blockers
- [x] Resolved: the DAgger launcher discovers the highest numeric
  `checkpoint_*` directory and passes that exact step.
- [ ] Real robot behavior remains intentionally unvalidated; all validation
  was no-motion.

## 9. Next Step
The user runs offline BC training first, then deterministic BC evaluation, and
only after that starts the HG-DAgger learner/actor pair.
