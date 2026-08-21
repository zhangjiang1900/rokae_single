# Task Ledger: ROKAE EEF/body-frame action migration

## 0. Current Objective
Complete Bottle action contract v6 with a shared, reversible signed-rational
normalization for EEF/body-frame Cartesian deltas. Preserve every trusted H5
transition without clipping or deletion, retain independent online Policy
physical speed limits, regenerate all 50 Demo episodes, and validate offline
replay plus online LB recording before starting a fresh SAC run.

## 1. Success Criteria
- [ ] User-visible behavior: a positive EEF axis always follows the current
  commanded tool frame, while ROKAE still receives absolute base-frame armIn.
- [ ] Offline data: all 50 annotated H5 episodes produce a new, versioned EEF
  Demo set without modifying source H5 or the existing base-frame derived set.
- [ ] Replay: `replay_rl.py` reconstructs commands as
  `T_next = T_command @ T_delta_eef`, reports exact/lossy rows, and passes a
  user-run real replay before online EEF control is enabled.
- [ ] Intervention: held-LB absolute armIn changes are recovered as
  `inv(T_before) @ T_after`; out-of-contract human actions are never silently
  stored with a false clipped action.
- [ ] Online recording: Policy and human rows declare the EEF contract and
  record the actually executed normalized EEF action.
- [ ] Training: old base-frame Demo/online buffers/checkpoints are rejected or
  kept separate; EEF training starts under a new checkpoint path only after
  replay and VR tests pass.
- [ ] Tests: transform round trips, 90-degree tool-axis examples, H5 conversion,
  replay reconstruction, Policy execution, safety limiting, and intervention
  recovery are covered.
- [ ] Must not change: ROS/shared-memory layouts, C++ system/arm code, Home and
  X/A/B state machines, cameras, reward classifier, gripper contract, or
  current numeric motion limits without separate explicit approval.

## 2. Scope

### In scope
- `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_rotation.py`
- `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_env.py`
- `src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/action_contract.py`
- `src/reinforcement_learning/hil-serl/examples/train_rlpd.py` metadata only
- Focused RL tests
- `rl_data_reward_classifer.py`
- `replay_rl.py`
- New derived EEF dataset output under `record_data/2026-07-20/rl_derived/`

### Out of scope
- C++ VR/HIL, arm driver, ServoL service, shared-memory schema, or control period.
- Changing observation state away from absolute dc.armOut.
- Changing 20 mm translation scale, 40 mm command-feedback gap, or angular
  limits during the frame-only migration.
- Reusing the current base-frame SAC checkpoint or online replay buffers.

## 3. Plan

### Phase 1: Contract and pure math
- [x] Add an explicit EEF/body action-frame/version contract.
- [x] Add inverse EEF pose-delta encode/decode helpers beside existing spatial
  helpers; keep the old helpers until all callers migrate.
- [x] Add pure round-trip and rotated-axis tests.

### Phase 2: Offline H5 conversion and replay
- [x] Convert adjacent absolute H5 armIn commands with
  `T_delta = inv(T_current) @ T_next`.
- [x] Bump manifest/action metadata so old base data cannot be mixed silently.
- [x] Update `replay_rl.py` contract validation and EEF accumulation.
- [x] Generate a new timestamped EEF dataset and run lossless/lossy audits.
- [x] Stop and explicitly ask the user to real-replay selected EEF demos.

### Phase 3: Online Policy and intervention
- [x] Decode Policy EEF action into an absolute base armIn command.
- [x] Apply the existing base Euclidean command-feedback gap after converting
  EEF translation to base; re-encode the actually applied EEF action for replay.
- [x] Recover LB intervention with `inv(T_before) @ T_after`.
- [x] Keep out-of-contract intervention rows in analysis recordings but skip
  them from learner replay with clear telemetry.
- [x] Update online trajectory contract metadata and replay audit.

### Phase 4: Hardware validation
- [x] User real-replayed offline v6 EEF episode `10_59_51` successfully.
- [ ] Preflight and low-speed Policy EEF axis test.
- [x] Held-LB intervention test, trajectory audit, and replay.
- [ ] Confirm X/A/B/Home regression behavior remains unchanged.

### Phase 5: Fresh training
- [x] Select a new EEF checkpoint/buffer path.
- [x] Start learner with new EEF Demo only.
- [ ] Start Actor after all prior gates pass and monitor intervention/clip rates.

### Phase 6: Lossless v6 normalization
- [x] Centralize legacy linear and v6 signed-rational encode/decode helpers.
- [x] Make offline Demo, online Policy, LB intervention, online recording, and
  replay use the declared normalization mode.
- [x] Preserve all 14,858 finite H5 transitions with zero clipping/deletion.
- [x] Keep Policy translation/rotation physical execution caps independent of
  the normalization representation.
- [x] Update focused tests and v6 Actor/Learner preflight checks.
- [x] Generate and audit `2026-07-24_eef_v6`.
- [x] Require real v6 replay and a new LB trajectory validation before training.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-24 | Stage offline conversion/replay before live execution. | It verifies the action contract without moving the robot under unvalidated online math. | Changing offline and online paths in one unreviewed step. |
| 2026-07-24 | Define current EEF as the transition-start dc.armIn command frame. | H5 expert actions and VR intervention are recorded as adjacent absolute armIn commands; this makes conversion and execution exact inverses despite armOut lag. | Using lagging armOut orientation to decode an armIn-command increment. |
| 2026-07-24 | Keep numeric limits unchanged in the frame-only phase. | User authorized frame migration, not wider hardware permissions; statistics can inform a later explicit limit decision. | Raising rotation permissions during the coordinate migration. |
| 2026-07-24 | Never silently clip an external human action and pair it with the larger resulting next state. | That creates a false `(s, a, s')` transition for SAC. | Storing clipped intervention actions as though they were physically executed. |
| 2026-07-24 | Judge Bottle LB rotation replay eligibility against the 25 deg/s training contract, not the stricter 20 deg/s Policy-only execution cap. | An already-executed expert action between 20 and 25 deg/s is exactly representable by the v5 normalized action and must not be discarded. | Treating every action above the online Policy safety cap as an unrepresentable expert action. |
| 2026-07-24 | Recover each LB action from the previous camera-aligned armIn endpoint to the current endpoint. | RemoteHil can continue writing armIn between Python Actor calls; using a fresh step-entry command silently omits that part of the physical transition. | Treating the step-entry armIn read as the action start. |
| 2026-07-24 | Keep Policy execution tuning separate from the Demo normalization contract. | A Policy-only linear vector-norm speed cap and the existing rotation speed cap can be tuned without changing the meaning of saved v5 Demo actions; the actually limited EEF action is stored online. | Reusing `EE_DELTA_SCALE_M` or `EE_ROT_DELTA_SCALE_RAD` as an online-only speed knob. |
| 2026-07-24 | Contract v6 uses `signed_rational_v1`: `a=d/(s+abs(d))`, `d=s*a/(1-abs(a))`. | It is invertible for every finite delta, keeps actions bounded in `(-1,1)`, and preserves all trusted H5 rows without pairing clipped actions with larger next states. | Franka-style linear clip (lossy for this dataset), deleting trusted rows, or using source maxima as coarse linear scales. |
| 2026-07-24 | Signed-rational is a ROKAE-specific representation, not claimed as the official Franka implementation. | Official Franka uses linear scaling/clipping; the ROKAE data contains trusted deltas outside a single useful linear bound. | Describing the v6 transform as upstream/official behavior. |
| 2026-07-24 | v6 soft scales remain 20 mm/component and 3 deg/component; they set normalization curvature, not physical step limits. | This preserves useful resolution near normal expert actions while large finite Demo deltas remain exactly representable. | Treating soft scales as online hardware permissions. |

## 5. Important Context
- Source H5 stores absolute command pose in `joints/action/end/*` and absolute
  feedback pose in `joints/state/end/*`.
- Observation remains `[gripper, armOut absolute Cartesian pose]`; only action
  coordinates change.
- Offline read-only statistics over 14,858 H5 transitions:
  - EEF translation over 20 mm/component: 2 known `14_46_05` initialization rows.
  - rotation over 0.833 deg/step: 1,082 rows; over 1 deg/step: 3 rows.
- Read-only statistics over 42,926 recorded human-intervention rows:
  - EEF translation over 20 mm/component: 4 rows.
  - rotation over 0.833 deg/step: 25.388%; p99 2.400 deg/step.
- Because the numeric angular contract is not being widened here, Phase 3 must
  skip and count physically larger intervention rows instead of falsifying them.
- Reward classifier depends on images/gripper, not Cartesian action frame, so
  it can remain unchanged.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Established staged migration and recorded offline/online EEF limit statistics. | This ledger only. | Read-only H5 and accepted Actor trajectory audit complete. |
| 2 | Added action contract v5 EEF/body declarations plus inverse EEF translation, rotation, and full-pose helpers without changing any live caller. | `action_contract.py`, `rokae_rotation.py`, `test_rokae_env_reset.py` | Python compile passes; 90-degree tool-axis, body right-multiply, full pose round-trip, and legacy spatial regressions all pass (5 tests). |
| 3 | Converted offline actions to `inv(T_command_t) @ T_command_t+1`, emitted manifest v5/eef_body metadata, and made replay support both legacy v4/base and v5/EEF accumulation. | `rl_data_reward_classifer.py`, `replay_rl.py`, `test_rl_data_tools.py`, `test_online_trajectory_tools.py` | 17 data/replay tests pass; all 50 annotations validate. |
| 4 | Generated a separate EEF dataset and audited every episode against its source H5. | `record_data/2026-07-20/rl_derived/2026-07-24_eef_v5/` | 50 episodes/14,858 transitions; 5 exact episodes and 45 lossy only because unchanged converter limits clipped rows. `10_59_51` reconstructs within 0.000001 mm / 0.000002 deg with zero clipped rows. |
| 5 | User executed real replay of EEF episode `10_59_51` and reported that motion was correct. | No code change. | Offline-to-hardware EEF replay gate passed. |
| 6 | Resumed Phase 3 after the real replay gate; reviewed the in-progress Bottle-only online EEF implementation and preserved all existing numeric limits. | `rokae_env.py`, `train_rlpd.py`, `replay_rl.py` (review only at this milestone). | All three files and the shared EEF/action-contract modules pass `py_compile`; focused behavioral tests are the next gate. |
| 7 | Completed Bottle-only online EEF decode, base-gap limiting/re-encoding, exact LB body-frame recovery, and analysis-only handling for unrepresentable human commands. Added schema-v3 online provenance and replay audit coverage. | `rokae_env.py`, `train_rlpd.py`, `replay_rl.py`, `test_rokae_env_reset.py`, `test_train_rlpd_safety.py`, `test_online_trajectory_tools.py`. | 94 ROKAE environment tests, 25 train safety tests, and 18 data/replay tests pass. |
| 8 | Locked Bottle SAC startup defaults and preflight checks to the generated v5 EEF Demo and a new checkpoint namespace so v4 data/checkpoints cannot be loaded accidentally. | `run_actor.sh`, `run_learner.sh`. | `bash -n` passes; Actor and Learner `PREFLIGHT_ONLY=1` both report `action_contract=v5/eef_body`; Learner validates 50 v5 Demo files. |
| 9 | User completed the first held-LB v5 hardware episode and audited the saved online trajectory. EEF action decoding is numerically exact and every left-camera anchor is fresh, but the audit exposed remaining training-data eligibility issues. | No production code change; read-only audit of `episode_000001_2026-07-24_15-54-49_manual_success_trajectory.pkl`. | 332 rows; action/command error 0.000056 mm / 0.000022 deg; 332/332 fresh increasing left frames; 245 eligible and 87 rotation-only analysis rows. There are 48 nontrivial inter-row RemoteHil command gaps, 47 leading into currently eligible rows; one startup gap is 31.275 mm / 7.942 deg. |
| 10 | Fixed LB recovery to cover the complete previous-sample-to-current-sample interval and added an independently tunable Policy translation vector-norm speed cap. The default linear cap remains disabled, so the current hardware permission is unchanged. | `rokae_env.py`, `bottle_insertion/config.py`, `bottle_insertion/run_actor.sh`, `test_rokae_env_reset.py`. | Python/shell syntax passes; 96 environment tests, 25 train safety tests, and 18 data/replay tests pass. Actor `PREFLIGHT_ONLY=1` reports v5/eef_body, 30 Hz, translation cap disabled, and the existing 20 deg/s rotation execution cap. |
| 11 | Implemented contract v6 signed-rational normalization end to end. Demo conversion never clips finite H5 actions; Policy decodes before applying independent physical caps and re-encodes the executed action; LB records the full camera-aligned external command; replay and online metadata declare the normalization. Updated the PKL viewer so v6 values are decoded correctly. | `rokae_action_normalization.py`, `action_contract.py`, `config.py`, `rokae_env.py`, `train_rlpd.py`, `rl_data_reward_classifer.py`, `replay_rl.py`, `view_pkl.py`, Bottle run scripts, focused tests. | Python/shell syntax passes; 97 environment tests, 25 train safety tests, and 19 data/replay/viewer tests pass. Actor preflight reports v6 EEF, 2 mm/step Policy translation cap and 0.667 deg/step rotation cap. |
| 12 | Generated the immutable v6 EEF Demo candidate without reward-classifier duplication and audited every episode in an isolated process against its source H5. | `record_data/2026-07-20/rl_derived/2026-07-24_eef_v6/` | 50 episodes; 14,858 source/converted transitions; dropped=0; translation clips=0; rotation clips=0. All 50 reconstruct exactly within tolerance. Worst case `14_46_05`: 0.000055 mm / 0.000013 deg. Learner preflight accepts all 50 files. |
| 13 | User executed real robot replay of v6 EEF episode `10_59_51` and reported no problem. The v6 offline Demo is now frozen. | No code or data change. | Offline H5 -> v6 signed-rational EEF PKL -> inverse decode -> absolute ROKAE command hardware gate passed. No v6 checkpoint or v6 online Actor trajectory exists yet. |
| 14 | Audited the first complete held-LB v6 hardware episode and confirmed the repaired online EEF action recovery. The fresh learner/Actor processes use `bottle_cartesian_eef_v6_run_01`, and `checkpoint_2000` exists. | No production code or Demo change; read-only audit of `episode_000001_2026-07-27_09-11-16_reward_success_trajectory.pkl` and metadata. | 212/212 learner-eligible human rows; zero inter-row armIn gap; decode error 0.000059 mm / 0.000023 deg; all left anchors fresh/increasing; no missing/stale/timeout camera rows; reward/done/mask only terminal at row 211; gripper closes once and opens once. Excluding the first compile cycle, Actor averages 30.08 Hz with p90 33.84 ms. The first cycle took 6.04 s and caused one later 834 ms camera interval with a 53.99 mm / 10.42 deg recovered human delta; this is a startup warm-up row, not a v6 transform mismatch. |

## 7. Validation Commands
```bash
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
source /home/zj/anaconda3/etc/profile.d/conda.sh
conda activate hilserl
export PYTHONPATH="$PWD/serl_robot_infra:$PWD/serl_launcher:$PWD/examples:${PYTHONPATH:-}"

python -m py_compile \
  serl_robot_infra/rokae_env/rokae_rotation.py \
  serl_robot_infra/rokae_env/rokae_env.py \
  examples/experiments/bottle_insertion/action_contract.py \
  examples/train_rlpd.py

PYNPUT_BACKEND=dummy python -m unittest -v \
  serl_robot_infra.tests.test_rokae_env_reset \
  serl_robot_infra.tests.test_train_rlpd_safety

cd /home/zj/rokae_single
python -m py_compile rl_data_reward_classifer.py replay_rl.py
python rl_data_reward_classifer.py record_data/2026-07-20 --validate-only
python replay_rl.py <new-eef-demo-dir> --episode 10_58_47
```

## 8. Open Questions / Blockers
- [x] User real v6 replay approval is required before fresh training.
- [x] User real VR intervention approval is required between Phase 4 and fresh
  training.
- [ ] A later explicit decision is required if angular limits should be changed
  instead of dropping out-of-contract human rows.
- [x] v6 removes the former clipped-action mismatch without deleting rows:
  every finite trusted H5 delta maps strictly inside `(-1,1)`.
- [x] LB recovery covers the complete interval from the previous sampled armIn
  endpoint to the current endpoint. The first v6 held-LB hardware episode has
  zero inter-row command gap and numerically exact action decoding.
- [ ] Actor warm-up/overrun rows need explicit replay handling. The first v6
  episode contains one 6.04 s compile cycle and one following 834 ms
  camera-to-camera interval while replay discount assumes a 33.3 ms
  transition. All later cycles average 33.24 ms; this does not indicate a
  persistent 30 Hz failure.

## 9. Next Step
Continue the existing `bottle_cartesian_eef_v6_run_01` learner/actor workflow
from `checkpoint_2000`. Release LB for a cautious low-speed Policy EEF test,
keep LB ready for immediate intervention, and audit the first mixed
Policy/intervention episode for Policy physical limiting rates, camera
freshness, intervention ratio, reward termination, and gripper switching.
