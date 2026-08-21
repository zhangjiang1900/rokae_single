# Task Ledger: RL Demo v8 full-action retiming

## 0. Current Objective
Implement the approved v8 Demo timing contract: preserve every adjacent source
action and let 10/30 Hz change only logical transition time.

## 1. Success Criteria
- [x] Conversion retains every adjacent source transition through terminal.
- [x] 10 Hz and 30 Hz outputs have identical actions and different logical time only.
- [x] Replay v8 uses logical timing and never skips PKL rows.
- [x] v4-v7 replay compatibility remains intact.
- [x] Real `11_01_35` offline validation passes for v8.
- [x] No automated robot motion is performed.

## 2. Scope

### In scope
- `src/reinforcement_learning/rl_data_reward_classifer.py`
- `src/reinforcement_learning/replay_rl.py`
- Focused RL data/replay tests
- New v8 derived outputs after implementation validation

### Out of scope
- Reward-classifier sampling behavior
- Arm/System/ROS/shared-memory/safety behavior
- In-place mutation of v7 data

## 3. Plan
- [x] Diagnose current endpoint resampling and agree on full-action retiming semantics.
- [x] Write the v8 design contract.
- [x] Write the implementation plan after design review.
- [x] Implement test-first conversion and replay changes.
- [x] Validate synthetic and real data offline.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-08-07 | Preserve all adjacent actions; Hz changes logical time only. | This is the operator-defined dataset contract. | Conventional temporal decimation. |
| 2026-08-07 | Introduce manifest schema v8 while preserving the existing action math contract. | Timing semantics changed; EEF normalization did not. | Reinterpret v7 or unnecessarily change the online action contract. |
| 2026-08-07 | Keep classifier sampling unchanged. | Classifier samples are not a continuous action trajectory. | Expanding this repair into classifier dataset semantics. |
| 2026-08-07 | Continue in the current shared workspace. | The target scripts and tests are untracked user files in the dirty checkout, so a new worktree would not contain the implementation context. | Creating a clean worktree and copying untracked files. |

## 5. Important Context
- Approved design: `docs/superpowers/specs/2026-08-07-rl-demo-retiming-v8-design.md`.
- Current v7 uses nearest-period endpoint selection and drops intermediate source transitions.
- `11_01_35` has 136 command rows through terminal and must produce 135 v8 transitions.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Diagnosed the cadence misunderstanding and recorded the approved v8 semantics. | Design and ledger only | No production code changed. |
| 2 | Wrote, self-reviewed, and committed the v8 conversion/replay design contract. | `docs/superpowers/specs/2026-08-07-rl-demo-retiming-v8-design.md` | Placeholder, consistency, ambiguity, scope, and whitespace checks passed; commit `073e41d`. |
| 3 | Wrote the test-first implementation plan and kept period config explicitly out of scope. | `docs/superpowers/plans/2026-08-07-rl-demo-retiming-v8.md` | Plan covers converter, schema v8, replay timing, compatibility, and real-data offline audit. |
| 4 | Implemented manifest v8 conversion: all adjacent source commands are retained and 10/30 Hz changes only explicit logical timestamps. | `src/reinforcement_learning/rl_data_reward_classifer.py`, `tests/test_rl_data_tools.py` | Focused conversion regression passed: 1 test, 0 failures. |
| 5 | Added v8 fail-closed replay validation and rebuilt replay timestamps from manifest logical timing. | `src/reinforcement_learning/replay_rl.py`, `tests/test_rl_data_tools.py` | Focused red test first reproduced 33.3 ms instead of 100 ms; after implementation the focused test passed and `tests.test_rl_data_tools` passed 16/16. |
| 6 | Generated separate 10 Hz and 30 Hz v8 Demo-only datasets and audited `11_01_35` without ROS/shared-memory writes. | `record_data/2026-08-07/rl_derived/v8_10hz`, `record_data/2026-08-07/rl_derived/v8_30hz` | Both have 135 transitions/136 commands, exact H5 reconstruction, no gripper mismatch, and resolve `vr_cart`; durations are 13.5 s and 4.5 s. Actions are byte-identical (`max_abs_diff=0`). |
| 7 | Ran syntax and compatibility validation. | Production scripts and focused tests | `py_compile` passed; RL data and relocation tests passed 19/19. `tests.test_online_trajectory_tools` remains blocked by the pre-existing `tools/view_pkl.py` dependency path `/tools/src/...`, outside this task. |

## 7. Validation Commands
```bash
python3 -m unittest -v tests.test_rl_data_tools tests.test_replay_rl_relocation
python3 -m py_compile \
  src/reinforcement_learning/rl_data_reward_classifer.py \
  src/reinforcement_learning/replay_rl.py
python3 src/reinforcement_learning/replay_rl.py <v8-demo-pkl>
```

## 8. Open Questions / Blockers
- No implementation blocker. `tests.test_online_trajectory_tools` cannot import
  the independent `tools/view_pkl.py` utility because that utility still
  resolves its normalization dependency relative to `tools/` instead of the
  repository root; this was not changed because it is outside manifest v8.
- Real robot execution remains operator-only.

## 9. Next Step
Review final target diffs and hand the operator the v8 replay commands. Do not
run `--execute --confirm-motion` automatically.
