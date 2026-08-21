# Task Ledger: Actor manual failure

## 0. Current Objective
Treat right-controller B as a valid zero-reward manual failure episode that is
committed to replay, rather than an operator-mistake episode that is discarded.

## 1. Success Criteria
- [x] User-visible behavior: right B ends the current episode as
  `manual_failure` with reward 0.
- [x] Replay behavior: all staged real transitions are committed to online
  replay; intervention transitions retain the existing intervention-buffer
  behavior.
- [x] Terminal semantics: the last real transition is
  `reward=0, done=True, mask=0`.
- [x] Recording behavior: the trajectory is saved under `accepted/` with
  `discarded=false` and end reason `manual_failure`.
- [x] Tests: classifier success cannot override a B manual-failure label;
  staging terminalization and end-reason behavior are covered.
- [x] Must not change: A success, reward classifier success, timeout, LB,
  motion-stop, X/Home/ServoL, or generic discard infrastructure.

## 2. Scope
### In scope
- B event labeling and operator logs.
- One small Actor helper that terminalizes the last real transition.
- Focused tests and run-script text.

### Out of scope
- Adding negative rewards.
- Reusing B as both failure and operator-mistake discard.
- Reward-classifier retraining.
- Robot motion or ownership changes.

## 3. Plan
### Phase 1: Discovery
- [x] Confirm ordinary reward-0 transitions enter replay.
- [x] Confirm current B sets `discard_episode=True` and only persists under
  analysis `discarded/`.
- [x] Inspect latest real timeout/B records.

### Phase 2: Implementation
- [x] Change B to a manual-failure label and preserve the read-only stop boundary.
- [x] Commit staged rows and terminalize the last real row.
- [x] Update operator-facing text.

### Phase 3: Verification
- [x] Run focused ROKAE wrapper and Actor safety tests.
- [x] Run Python/shell syntax checks.

### Phase 4: Cleanup / Handoff
- [x] Record final semantics and remaining limitation.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-23 | Terminalize the last real transition instead of storing the synthetic B button boundary. | B labels the state reached by the preceding robot action; the button itself executes no Policy/VR motion. | Saving a fake hold action or leaving the failure nonterminal like a timeout. |
| 2026-07-23 | Keep generic discard code but stop using it for B. | Existing analysis/tests may still need explicit discard infrastructure later. | Removing all discard support. |

## 5. Important Context
- Current real timeout record: 600 zero-reward rows, accepted, last
  `done=False/mask=1`.
- Current real B record: zero-reward rows saved under `discarded/` but not sent
  to Learner.
- A terminal manual failure should be distinct from time-limit truncation.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Confirmed current source and latest real on-disk behavior. | No runtime files changed. | Read-only source/PKL inspection. |
| 2 | Changed right B from discard to accepted `manual_failure`; the B boundary stays read-only/skipped and the preceding real transition is terminalized with reward 0. | `rokae_intervention.py`, `rokae_wrappers.py`, `train_rlpd.py`, `run_actor.sh` | Focused tests added for wrapper precedence, end reason, replay terminalization, and no-real-row behavior. |
| 3 | Updated focused tests and removed stale right-B discard wording. | `test_rokae_env_reset.py`, `test_train_rlpd_safety.py`, `train_rlpd.py` | 78 reset/wrapper tests passed; 23 Actor safety tests passed; Python compile and shell syntax passed. |

## 7. Validation Commands
```bash
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
source /home/zj/anaconda3/etc/profile.d/conda.sh
conda activate hilserl
PYNPUT_BACKEND=dummy PYTHONDONTWRITEBYTECODE=1 python -m unittest \
  serl_robot_infra.tests.test_rokae_env_reset
PYNPUT_BACKEND=dummy PYTHONDONTWRITEBYTECODE=1 python -m unittest \
  serl_robot_infra.tests.test_train_rlpd_safety
python -m py_compile \
  src/reinforcement_learning/hil-serl/examples/train_rlpd.py \
  src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_intervention.py \
  src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_wrappers.py
bash -n \
  src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_actor.sh
```

## 8. Open Questions / Blockers
- [x] Known limitation: after this change there is no controller button dedicated to discarding an
  invalid/operator-mistake episode; generic code support remains available.

## 9. Next Step
Run one hardware smoke-test episode: start normally, allow Policy and/or LB
intervention transitions, press right B after a genuine failed attempt, and
verify the Actor log reports `end reason=manual_failure`,
`committed_rows=staged_rows`, and `discarded=False`.
