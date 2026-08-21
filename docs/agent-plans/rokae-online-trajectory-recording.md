# Task Ledger: ROKAE online policy/intervention trajectory recording

## 0. Current Objective
Record every bottle Actor episode after right-A start as one demo-compatible
transition PKL, while preserving both the Policy proposal and the command that
was actually executed by Policy or held-LB VR intervention.

## 1. Success Criteria
- [x] Actor saves one atomic trajectory PKL and metadata JSON per completed episode.
- [x] Top-level PKL rows retain the existing demo transition contract.
- [x] Each row identifies Policy versus human control and keeps both proposed and executed actions.
- [x] Cartesian command/feedback telemetry is sufficient for offline inspection and direct replay without a source H5.
- [x] Right-B discarded episodes are saved separately for analysis but never committed to Learner replay.
- [x] `view_pkl.py` accepts and clearly presents online training trajectories.
- [x] `replay_rl.py` audits online files and remains fail-closed before real motion.
- [x] Existing LB, Home, ServoL, action limits, reward, and Learner commit behavior remain unchanged.

## 2. Scope
### In scope
- `examples/train_rlpd.py`: record-only episode rows and atomic persistence.
- Bottle `run_actor.sh`: default/override output directory.
- ROKAE environment: read-only action trace returned through `info`.
- `view_pkl.py` and `replay_rl.py`: online trajectory support.
- Focused non-hardware tests.

### Out of scope
- Robot control semantics, shared-memory layout, reset sequencing, reward logic,
  Policy sampling, Learner batch construction, or offline demo regeneration.

## 3. Plan
- [x] Inspect current episode staging, action replacement, Cartesian telemetry, viewer, and replay path.
- [x] Implement demo-compatible record rows and atomic per-episode files.
- [x] Expose Policy/VR Cartesian action traces without adding fields to Learner replay rows.
- [x] Add viewer and replay support for the online schema.
- [x] Add focused tests and run compilation/shell checks.

## 4. Decisions
| Date | Decision | Reason |
|---|---|---|
| 2026-07-23 | Keep `actions` as the actual executed normalized action and store Policy proposals under `infos.policy_proposed_action`. | Preserves the demo/training meaning while enabling counterfactual comparison during intervention. |
| 2026-07-23 | Store discarded right-B episodes under a separate `discarded` directory. | Operator-error and unsafe Policy behavior remain useful for diagnosis but must not reach Learner replay. |
| 2026-07-23 | Record absolute Cartesian commands in addition to normalized deltas. | Online VR deltas can be clipped by the 7D Policy contract; absolute `dc.armIn` commands allow faithful direct replay without an H5 anchor. |
| 2026-07-23 | Persistence runs only after the existing episode motion-stop barrier. | Disk I/O must never delay the safety stop at an episode boundary. |

## 5. Important Context
- Offline demo root: `record_data/2026-07-20/rl_derived/2026-07-22_11-52-02/demo`.
- Requested output root: `examples/experiments/bottle_insertion/train_record_data`.
- Policy and online observations use `head`, `left`, and `right`; reward classification uses only `left`.
- Current training rows intentionally omit `infos`; analysis rows must therefore be a separate deep copy.

## 6. Progress Log
| Step | What changed | Files | Validation |
|---|---|---|---|
| 1 | Confirmed existing buffer limitations and established a separate record-only schema. | This ledger | Source inspection complete. |
| 2 | Added per-episode accepted/discarded PKL+JSON persistence after the existing motion-stop barrier. | `train_rlpd.py`, bottle `run_actor.sh` | 21 train safety tests passed; shell preflight passed. |
| 3 | Exposed read-only Policy, VR, and A/B boundary command telemetry in `info.action_trace`; Actor removes it before Learner replay construction. | `rokae_env.py` | 78 ROKAE environment tests passed. |
| 4 | Added online trajectory validation, Policy/executed comparison, three-camera GUI display, and direct absolute-command replay without H5. | `view_pkl.py`, `replay_rl.py` | 3 online tool tests passed; existing offline demo view and replay audit passed. |
| 5 | Completed compilation, shell syntax, whitespace, and bottle Actor preflight checks. | All scoped files | All checks passed; no hardware motion was invoked. |

## 7. Validation Commands
```bash
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
source /home/zj/anaconda3/etc/profile.d/conda.sh
conda activate hilserl
export PYTHONPATH=/home/zj/rokae_single/src/reinforcement_learning/hil-serl/examples:/home/zj/rokae_single/src/reinforcement_learning/hil-serl/serl_launcher:/home/zj/rokae_single/src/reinforcement_learning/hil-serl/serl_robot_infra:${PYTHONPATH:-}
cd /home/zj/rokae_single/src/reinforcement_learning/hil-serl
PYNPUT_BACKEND=dummy python -m unittest serl_robot_infra.tests.test_train_rlpd_safety
PYNPUT_BACKEND=dummy python -m unittest serl_robot_infra.tests.test_rokae_env_reset
cd /home/zj/rokae_single
python -m unittest tests.test_online_trajectory_tools
python -m py_compile \
  src/reinforcement_learning/hil-serl/examples/train_rlpd.py \
  src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_env.py \
  view_pkl.py replay_rl.py
bash -n src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_actor.sh
PREFLIGHT_ONLY=1 bash src/reinforcement_learning/hil-serl/examples/experiments/bottle_insertion/run_actor.sh
```

## 8. Open Questions / Blockers
- A live Actor run is still needed to generate the first real file and inspect
  its Policy/VR command gaps. This is hardware validation, not a code blocker.
- Online VR replay reproduces the 30 Hz command snapshots visible to Actor;
  RemoteHil may have written additional commands between those samples.

## 9. Next Step
Run one short, low-speed accepted episode and inspect the emitted PKL with
`view_pkl.py` before authorizing any replay motion.
