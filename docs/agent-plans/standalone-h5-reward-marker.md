# Task Ledger: standalone-h5-reward-marker

## 0. Current Objective
Remove conversion-time rewards and implement a fully isolated offline GUI that writes reward-marked H5 copies.

## 1. Success Criteria
- [ ] New normalize/camera/joint H5 files contain no root `reward` or reward metadata.
- [ ] GUI independently discovers camera/joint episodes and previews their frames.
- [ ] Operator can assign ordered, inclusive frame ranges to arbitrary finite float rewards.
- [ ] Output is a complete source copy with a rebuilt `float32 reward` dataset.
- [ ] Output contains a required operator-selected scalar `uint8 is_success` (`0` or `1`).
- [ ] Legacy source rewards are replaced only in the output copy.
- [ ] Output naming is `<episode>_{camera|joint}_reward.h5` below `<date>/rollout/{camera|joint}`.
- [ ] Focused automated tests pass and the provided sample is validated offline.
- [ ] Source H5 files, `rl_mark.py`, robot motion, ROS, hardware, and safety behavior do not change.

## 2. Scope
### In scope
- Remove reward creation and metadata from `bag_to_h5.py`.
- Add standalone `src/reinforcement_learning/reward_mark.py`.
- Add or update focused offline tests and documentation.

### Out of scope
- Existing source-H5 migration.
- Changes to `record.py` flow, `rl_mark.py`, robot control, replay, or training.
- Automatic batch export.

## 3. Plan
### Phase 1: Discovery and design
- [x] Inspect `record.py`, `bag_to_h5.py`, `rl_mark.py`, tests, and sample H5 structure.
- [x] Confirm output-copy semantics, naming, ranges, overlap behavior, and legacy reward handling.
- [x] Write design specification.
- [x] Receive user approval and write implementation plan.

### Phase 2: Implementation
- [x] Write failing converter test.
- [x] Remove conversion-time reward behavior.
- [x] Write and pass standalone reward rule and `is_success` tests.
- [x] Implement pure discovery, validation, reward-array, and atomic H5-copy functions.
- [x] Implement the isolated Tkinter marker GUI.

### Phase 3: Verification
- [ ] Run focused unit tests and Python compilation.
- [ ] Validate an output generated from a temporary copy of the provided sample.
- [ ] Confirm source hashes and schemas remain unchanged.

### Phase 4: Cleanup / Handoff
- [ ] Review `git diff`, update ledger, and report tested/untested behavior.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-08-25 | Standalone Tkinter program with no `rl_mark.py` imports | User requires complete isolation | Shared GUI module; command-only tool |
| 2026-08-25 | Complete source copy plus rebuilt root reward | Preserves all recording data while keeping source immutable | Reward-only sidecar H5; in-place editing |
| 2026-08-25 | 1-based inclusive ordered range rules; later wins | Matches `rl_mark.py` frame convention and requested flexibility | 0-based ranges; rejecting overlap |
| 2026-08-25 | Atomic destination replacement with confirmation | Prevents partial outputs and accidental overwrite | Direct in-place destination writes |
| 2026-08-25 | Root scalar `uint8 is_success`, selected as success 1 or failure 0 | User requested an episode-level result field | Per-frame vector; inferred success |
| 2026-08-25 | Execute directly on current `v1` branch | Explicit user choice after worktree check | Linked worktree |

## 5. Important Context
- Relevant files: `record.py`, `bag_to_h5.py`, `src/reinforcement_learning/rl_mark.py`, `tests/test_bag_to_h5_fk.py`, new reward-marker tests.
- Related docs: `docs/superpowers/specs/2026-08-25-standalone-h5-reward-marker-design.md`.
- Sample: `record_data/2026-08-17/16_18_59/{16_18_59_align_camera,16_18_59_align_joint}.h5`.
- Known risks: large H5 copies, stale legacy reward metadata, destination overwrite, frame-count mismatch, GUI display not available in headless validation.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Confirmed reward is created by converter, not directly by recorder; inspected sample schemas | none | Read-only inspection of source and sample H5 |
| 2 | Recorded approved standalone design and task state | design spec, this ledger | Manual self-review pending commit |
| 3 | User approved written design; created task-by-task TDD implementation plan | implementation plan, this ledger | Plan checked against design; placeholder and whitespace scans pass |
| 4 | Added approved episode-level `is_success` contract and selected in-place execution | design spec, implementation plan, this ledger | Baseline `tests.test_bag_to_h5_fk`: 9 tests pass |
| 5 | Removed converter-created terminal reward dataset and stale reward metadata | `bag_to_h5.py`, `tests/test_bag_to_h5_fk.py` | RED: output still had reward; GREEN: focused suite 8 tests pass |
| 6 | Added standalone ordered reward rules and strict scalar success validation | `reward_mark.py`, `tests/test_reward_mark.py` | RED: standalone module missing; GREEN: 3 rule tests pass |
| 7 | Added camera/joint discovery, exact rollout naming, source inspection, metadata provenance, and atomic full-H5 copying | `reward_mark.py`, `tests/test_reward_mark.py` | RED: four writer interfaces missing; GREEN: all 7 reward-marker tests pass |
| 8 | Added standalone CLI/listing and Tkinter preview/rule/result/output workflow | `reward_mark.py`, `tests/test_reward_mark.py` | RED: four CLI/GUI entry points missing; GREEN: all 10 marker tests pass; py_compile passes |

## 7. Validation Commands
```bash
python3 -m unittest tests.test_bag_to_h5_fk tests.test_reward_mark
python3 -m py_compile bag_to_h5.py src/reinforcement_learning/reward_mark.py
git diff --check
```

## 8. Open Questions / Blockers
- None.

## 9. Next Step
Codex next runs full focused checks and temporary-output validation on the provided sample.
