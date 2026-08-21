# Task Ledger: rokae-10hz-rl-30hz-servo

## 0. Current Objective
Keep Cartesian ServoL and cameras at 30 Hz while changing the complete RL
interaction/transition cadence to 10 Hz, with timestamp-based 30 Hz H5 to
10 Hz EEF Demo conversion.

## 1. Success Criteria
- [x] User-visible behavior: each online RL transition ends at a 100 ms
  absolute deadline and uses the latest camera snapshot available then.
- [x] User-visible behavior: Policy and LB/VR intervention transitions share
  the same 10 Hz EEF action and observation timing semantics.
- [x] User-visible behavior: trusted 30 Hz H5 recordings convert directly into
  10 Hz endpoint-to-endpoint EEF transitions without clipping or dropping.
- [x] Tests: focused camera timing, intervention, converter, manifest, and
  launcher preflight tests pass.
- [x] Typecheck / lint: changed Python files compile and targeted lint passes
  where configured.
- [x] Build: no C++ build is required because Cartesian ServoL remains 30 Hz
  and only RL configuration/Python code changes.
- [x] Must not change: Cartesian ServoL period, camera publisher period,
  armOut telemetry period, shared-memory layout, established EEF action math,
  hardware limits, or unrelated dirty-tree changes.
- [ ] Safety gate: a newly generated 10 Hz Demo must pass audit and physical
  replay before a fresh training checkpoint is started.

## 2. Scope
### In scope
- RL transition period configuration.
- Bottle insertion SAC discount and episode wall-clock semantics.
- Online camera deadline snapshot behavior in the ROKAE RL environment.
- Policy and passive intervention transition cadence.
- Offline H5 timestamp endpoint selection and 10 Hz EEF action generation.
- Manifest/preflight/replay compatibility and focused tests.

### Out of scope
- C++ Cartesian ServoL, System, arm driver, camera publisher, or telemetry
  control-loop changes.
- Reward classifier crop, checkpoint, or visual-label semantics.
- Changing the configured policy linear/rotation speed limits.
- Starting hardware motion or training before the user replays the new Demo.

## 3. Plan
### Phase 1: Discovery
- [x] Inspect current period config, action contract, Bottle config, online
  camera path, converter, replay, launcher preflight, and focused tests.

### Phase 2: Implementation
- [x] Set only the RL transition period to 0.1 s and preserve 30 Hz ServoL.
- [x] Preserve real-time discount horizon and episode wall-clock duration.
- [x] Capture the latest valid camera snapshot at each 100 ms deadline.
- [x] Resample 30 Hz H5 endpoints at 100 ms targets and compute direct EEF
  relative transforms between selected endpoints.
- [x] Record explicit source/target cadence and timing-selection metadata.
- [x] Update dynamic preflight and replay consumers without fixed row counts.

### Phase 3: Verification
- [x] Run changed-file compilation/lint and focused unit tests.
- [x] Run learner and actor preflight-only checks.
- [x] Generate a new derived 10 Hz Demo using the hilserl environment.
- [x] Audit the generated manifest and every Demo replay reconstruction.

### Phase 4: Cleanup / Handoff
- [x] Review diffs for scope and preserve unrelated user work.
- [ ] Provide exact replay command; stop before training until replay passes.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-27 | Keep ServoL and cameras at 30 Hz; set only RL transitions to 10 Hz. | Gives each action 100 ms of plant response while retaining smooth lower-level motion and camera updates. | Slowing ServoL itself to 10 Hz. |
| 2026-07-27 | Use the latest camera snapshot available at the absolute 100 ms deadline. | Matches the user's desired transition boundary and prevents returning on the first 33 ms frame. | Using the first new camera frame. |
| 2026-07-27 | Use H5 timestamps to select 100 ms endpoints, but keep timestamps out of Policy observations. | Robust conversion does not require changing the network observation contract. | Blind fixed-stride slicing; adding timestamps to the neural input. |
| 2026-07-27 | Preserve `POLICY_MAX_LINEAR_SPEED_M_S = 0.06`. | A speed limit is per second; at 10 Hz it naturally becomes 6 mm per Policy transition. | Reinterpreting it as a per-step limit. |
| 2026-07-27 | Use per-transition discount `0.97 ** 3 = 0.912673` at 10 Hz. | Preserves the former 30 Hz real-time discount horizon. | Leaving 0.97 per 100 ms transition. |
| 2026-07-27 | Bump the Bottle action/data contract from v6 to v7. | EEF math is unchanged, but a transition now spans about 100 ms instead of 33 ms; old Demo/checkpoints must fail closed. | Reusing v6 and risking mixed temporal semantics. |
| 2026-07-27 | Preserve the user's current 10 deg/s online rotation cap. | It is a physical per-second limit; at 10 Hz it becomes 1 deg/transition without silently changing safety tuning. | Restoring an older 20 deg/s value. |

## 5. Important Context
- Relevant files:
  - `src/config/period_config/period_config.json`
  - `src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/action_contract.py`
  - `src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/config.py`
  - `src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_env.py`
  - `src/reinforcement_learning/hil-serl/examples/train_rlpd.py`
  - `rl_data_reward_classifer.py`
  - `replay_rl.py`
- Current crop/classifier remain unchanged:
  - `record_data/2026-07-27/rl_crop.json`
  - `src/reinforcement_learning/hil-serl/examples/classifier_ckpt_2026-07-27_grasp`
- Known risks:
  - The working tree and hil-serl submodule are already heavily modified.
  - 100 ms deadline and freshness timeout must not create double pacing.
  - Multi-frame EEF rotations must use relative matrices, not summed rotvecs.
  - Existing v6 checkpoints/Demo timing semantics are incompatible with the
    new 10 Hz transitions; a fresh contract/checkpoint is required.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Created task ledger and recorded accepted timing/action semantics. | `docs/agent-plans/rokae-10hz-rl-30hz-servo.md` | Pending discovery. |
| 2 | Set the central RL period to 0.1 s, bumped Bottle to contract v7, preserved 10 s episodes, and converted the SAC discount to `0.97 ** 3`. ServoL remains 30 Hz; Policy translation remains 0.06 m/s and rotation remains 10 deg/s. | `src/config/period_config/period_config.json`, `src/config/period_config/test_period_config.py`, `bottle_insertion/action_contract.py`, `bottle_insertion/config.py` | Period loader unit tests: 3 passed. Contract probe: v7, 10 Hz, 0.1 s; summary confirms Cartesian 0.0333333 s. |
| 3 | Added absolute-deadline camera snapshots. Policy and passive VR use the previous observation boundary +100 ms, while reset/boundary reads remain immediate. | `rokae_env.py`, `test_rokae_env_reset.py` | Focused deadline tests: 4 passed. Full ROKAE env suite: 98 passed. |
| 4 | Converted 30 Hz H5 into timestamp-selected 10 Hz EEF endpoint transitions, retained exact terminal frames, added cadence/duration/frame-gap metadata, enabled replay v7, and made learner preflight distinguish raw vs selected counts. | `rl_data_reward_classifer.py`, `replay_rl.py`, `test_rl_data_tools.py`, `run_learner.sh`, `run_actor.sh` | RL data tools: 16 passed. Train safety: 25 passed. Python compile and shell syntax passed. |
| 5 | Generated the real 2026-07-27 v7 dataset and updated launcher defaults to its crop, classifier, Demo, and a fresh v7 checkpoint path. | `record_data/2026-07-27/rl_derived/2026-07-27_10hz_eef_v7`, `run_learner.sh`, `run_actor.sh` | 49 episodes, 2292 selected transitions from 6830 raw intervals, longest 77, dropped/clipped 0. All 49 reconstructed: max 0.000002914 mm / 0.000002958 deg, no gripper mismatch. Learner and actor default preflights passed. |
| 6 | Reviewed scope and whitespace. | All task files | No trailing whitespace in task files. Repository-wide `git diff --check` remains blocked only by pre-existing trailing whitespace in `src/system/include/system/qwheel_data.h:104`, which was not touched. |

## 7. Validation Commands
```bash
python -m py_compile rl_data_reward_classifer.py replay_rl.py

python -m unittest -v tests.test_rl_data_tools

cd src/reinforcement_learning/hil-serl
python -m unittest -v serl_robot_infra.tests.test_rokae_env_reset
python -m unittest -v serl_robot_infra.tests.test_train_rlpd_safety

PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/run_learner.sh --debug
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/run_actor.sh
```

## 8. Open Questions / Blockers
- [ ] Physical replay remains a required user safety gate before training.

## 9. Next Step
The user physically replays one representative v7/10 Hz Demo. If motion is
correct, start the fresh v7 learner and then the Actor.
