# Task Ledger: replay_rl relocation path fix

## 0. Current Objective
Keep the completed relocation repair and make offline Demo execution inherit
the exact servo profile from the original H5 episode's `control_profile.json`
instead of always selecting the legacy RL Cartesian service.

## 1. Success Criteria
- [x] `replay_rl.py --help` starts from its new location.
- [x] The normalization module and H5 replay backend resolve to existing files.
- [x] The newest Demo PKL passes offline reconstruction audit.
- [x] Offline Demo execution resolves the original H5 sidecar profile and exact service.
- [x] `11_01_35` resolves `vr_cart`, whose current Arm period is 1/30 s.
- [ ] Must not call ROS services, write shared memory, or change replay/action semantics.

## 2. Scope

### In scope
- `src/reinforcement_learning/replay_rl.py` repository-root resolution.
- A focused relocation regression test.
- Read-only selection and offline audit of the newest Demo PKL.
- Source-H5 control-profile propagation into offline Demo execution.

### Out of scope
- Real robot execution.
- Profile configuration, Home, filtering, trajectory/action semantics, or safety limits.

## 3. Plan
- [x] Inspect the relocated script, backend paths, data directories, and dirty tree.
- [x] Add and run a failing relocation regression test.
- [x] Apply the minimal path fix and rerun the test.
- [x] Audit the newest Demo PKL offline and provide the operator command.
- [x] Trace the incorrect legacy service to the hard-coded CLI default.
- [x] Add a failing source-sidecar propagation test.
- [x] Reuse the H5 backend selection logic and verify `11_01_35` offline.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-08-07 | Change only repository-root resolution in production code. | Both broken dependency paths share the same stale root assumption. | Rewriting imports or moving files again. |
| 2026-08-07 | Do not run real replay from Codex. | Robot motion needs the operator's live supervision. | Invoking `--execute --confirm-motion` automatically. |
| 2026-08-07 | Default offline Demo execution to the source H5 control-profile sidecar. | A converted Demo retains its source H5 in the manifest; that immutable episode metadata identifies the actual Arm/System profile used for recording. | Inferring `rl_cart` from the fact that the file is now used by RL; retaining hard-coded legacy `rl`. |
| 2026-08-07 | Reuse `replay_h5_rokae.py` profile validation and legacy fallback. | Keeps six-profile mapping, geometry checks, and old-data behavior consistent in one implementation. | Duplicate JSON parsing/mapping in `replay_rl.py`. |

## 5. Important Context
- Script: `src/reinforcement_learning/replay_rl.py`.
- Current stale `ROOT` is the script directory, causing a duplicated `src/reinforcement_learning` path.
- Candidate newest run: `record_data/2026-07-27/rl_derived/2026-07-27_10hz_eef_v7`.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Recorded the minimal relocation repair and motion-safety boundary. | This ledger | Read-only inspection complete. |
| 2 | Added a subprocess/import regression test and reproduced the duplicated path failure. | `tests/test_replay_rl_relocation.py` | RED: `--help` returned 1 and normalization import resolved under duplicated `src/reinforcement_learning`. |
| 3 | Changed `ROOT` to the repository root (`Path(__file__).resolve().parents[2]`). | `src/reinforcement_learning/replay_rl.py` | 2/2 relocation tests pass; `--help` exits 0; H5 backend imports successfully. |
| 4 | Selected the newest generated Demo PKL and ran the default offline audit. | Read-only dataset access | `14_13_02_demo.pkl`: 45 transitions, max 0.000002 mm / 0.000002 deg error, zero gripper mismatches/clips. No ROS/SHM access. |
| 5 | Traced the real `11_01_35` Demo through manifest -> source H5 -> episode sidecar. Confirmed the sidecar records `vr_cart` at 1/30 s while execution forced legacy `rl`. | Read-only inspection | Root cause reproduced from code and real metadata; no ROS/SHM access. |
| 6 | Added a failing integration test for source-sidecar service propagation. | `tests/test_replay_rl_relocation.py` | RED: parser produced fixed `rl` instead of `auto`. |
| 7 | Made offline execution reuse the H5 backend's strict profile/geometry resolver, retained explicit/manual and sidecar-free legacy behavior, and exposed the planned source profile/service during audit. | `src/reinforcement_learning/replay_rl.py` | 3/3 relocation/profile tests pass; real audit reports `vr_cart -> /arm/switch_servo_vr_cart`. |
| 8 | Compared the real sidecar periods with current centralized period config. | Read-only config/data access | Recorded/current Arm and System periods all equal `0.03333333333333333 s`. |

## 7. Validation Commands
```bash
python3 -m unittest -v tests.test_replay_rl_relocation
python3 src/reinforcement_learning/replay_rl.py --help
python3 src/reinforcement_learning/replay_rl.py <newest-demo-pkl>
```

## 8. Open Questions / Blockers
- No code blocker. Real motion validation remains operator-controlled.

## 9. Next Step
Operator first runs audit-only and checks the printed source profile/service,
then performs the supervised real replay and confirms the Arm log reports
`profile=vr_cart period_s=0.03333333333333333`.
