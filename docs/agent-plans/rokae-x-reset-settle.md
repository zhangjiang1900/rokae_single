# Task Ledger: ROKAE X reset read-only stop and settle

## 0. Current Objective
Make an in-motion X reset use the same read-only episode boundary as right A/B,
then fail closed through ServoL-off, external-writer release, measured armOut
settling, SetJoint Home, and ServoL-on.

## 1. Success Criteria
- [x] User-visible behavior: X writes neither policy nor hold/passive arm targets
  after its rising edge.
- [x] User-visible behavior: ServoL-off completes before waiting for armOut to
  settle, and SetJoint is refused if settling times out.
- [x] User-visible behavior: an LB-held X cannot reach SetJoint until RemoteHil
  releases shared-memory ownership.
- [x] Tests: Policy-X and LB-X both use the read-only boundary; no armIn write
  occurs before ServoL-off; settle success and timeout ordering are covered.
- [x] Typecheck / lint: changed Python files compile.
- [x] Build: no C++ change/build is required unless discovery proves Python
  cannot revoke physical actuation through the existing ServoL service.
- [ ] Must not change: A/B reward semantics, LB takeover math, Home target,
  camera freshness, EEF/base-frame action semantics, action scales, replay
  schema, shared-memory layout, or C++ control periods.

## 2. Scope

### In scope
- `serl_robot_infra/rokae_env/rokae_intervention.py`
- `serl_robot_infra/rokae_env/rokae_env.py`
- Bottle reset/stop configuration only if a task override is needed.
- Focused ROKAE reset/intervention safety tests.

### Out of scope
- Converting translation/rotation actions to EEF/tool-frame deltas.
- Changing `action_contract.py`, Demo PKLs, checkpoints, or online Policy
  distance/rotation limits.
- Changing RemoteHil LB retargeting, gripper semantics, camera timing, or
  reward behavior.

## 3. Plan

### Phase 1: Discovery
- [x] Trace X from VR state through HumanInterventionWrapper and Actor stop.
- [x] Confirm RemoteHil becomes physically ineffective after RL ServoL-off and
  reset already refuses SetJoint while LB remains active.

### Phase 2: Implementation
- [x] Replace X `step_hold_current`/`step_passive` with the A/B read-only
  boundary.
- [x] Latch reset-in-progress as soon as Python consumes the X edge.
- [x] Install the existing VR release waiter into the ServoL-off stop barrier.
- [x] Add bounded consecutive-sample armOut settling before armIn sync.

### Phase 3: Verification
- [x] Add and run focused ordering, no-write, settle, and timeout tests.
- [x] Run existing A/B/LB/X/Home regression tests and Python compile/preflight.
- [x] Review the scoped changes to confirm EEF and action-limit files are
  untouched.

### Phase 4: Cleanup / Handoff
- [x] Record exact validation results and the real-robot low-speed test flow.
- [x] Report Annotation 2/3 analysis separately without implementing it.

## 4. Decisions
| Date | Decision | Reason | Alternatives rejected |
|---|---|---|---|
| 2026-07-24 | X uses `observe_episode_boundary()` exactly like A/B. | It preserves the last accepted armIn and cannot rewind a moving command to lagging armOut. | `step_hold_current()` and one final `step_passive()`. |
| 2026-07-24 | ServoL is disabled immediately; any two-second allowance is a bounded post-off settle timeout. | Letting ServoL continue for a fixed two seconds can continue chasing a distant outstanding command. | Two seconds of continued ServoL motion. |
| 2026-07-24 | Wait for external-writer/LB release after ServoL-off and before final armIn synchronization. | RemoteHil may still write armIn while LB is held, even though ServoL-off prevents physical actuation. | Synchronizing armIn while the external writer is still active. |

## 5. Important Context
- Policy-X currently calls `step_hold_current()`, copying moving armOut into
  armIn before Actor disables ServoL.
- LB-X currently performs one final `step_passive()` transition before stop.
- Actor already stages transitions and calls `stop_episode_motion()` before
  `env.reset()`.
- `VRHILInterventionSource.wait_until_released()` already checks HIL mode and
  refuses SetJoint after a bounded LB-release timeout.
- Arm shared memory has positions but no joint velocities, so settling must use
  time-separated armOut joint samples.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Established narrow scope and traced the current ownership sequence. | This ledger only. | Source inspection complete. |
| 2 | X now uses the A/B read-only boundary; consuming X latches reset state; the existing LB release waiter is installed into the environment stop barrier. | `rokae_intervention.py` | Policy-X, LB-X, X edge-latch, A/B, and LB-release tests pass. |
| 3 | Episode stop now requires ServoL-off success, external-writer release, and five consecutive low-speed armOut samples before armOut-to-armIn synchronization. Timeout fails closed before SetJoint. | `rokae_env.py` | Stop ordering, settle success, and settle timeout tests pass. |
| 4 | Added focused regression coverage and updated the old repeated-X assertion for the reset latch. | `test_rokae_env_reset.py` | 14 focused reset tests pass; 24 Actor safety tests pass; Python compile and Actor preflight pass. |

Full `test_rokae_env_reset` was also inspected. The new reset tests pass. The
remaining failures are unrelated pre-existing fake-environment gripper fixture
errors plus one gripper expectation mismatch; this task did not modify those
tests or gripper behavior.

## 7. Validation Commands
```bash
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
source /home/zj/anaconda3/etc/profile.d/conda.sh
conda activate hilserl
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl
export PYTHONPATH="$PWD/serl_robot_infra:$PWD/serl_launcher:$PWD/examples:${PYTHONPATH:-}"
PYNPUT_BACKEND=dummy python -m unittest \
  serl_robot_infra.tests.test_rokae_env_reset
PYNPUT_BACKEND=dummy python -m unittest \
  serl_robot_infra.tests.test_train_rlpd_safety
python -m py_compile \
  serl_robot_infra/rokae_env/rokae_env.py \
  serl_robot_infra/rokae_env/rokae_intervention.py
PREFLIGHT_ONLY=1 bash examples/experiments/bottle_insertion/run_actor.sh
```

## 8. Open Questions / Blockers
- [ ] Real hardware must confirm the chosen position-derived stopped threshold
  is above armOut encoder jitter but below visible residual motion.

## 9. Next Step
Run one guarded real-robot episode at low speed. During an in-motion X reset,
verify the terminal shows `EPISODE` read-only boundary, then
`EPISODE_STOP/before_servo_off`, writer release if LB is held, and
`servo_off_motion_stopped` before SetJoint Home. If settling exceeds two
seconds, leave ServoL off and inspect the arm driver instead of restarting
motion automatically.
