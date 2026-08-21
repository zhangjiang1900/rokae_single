# Bottle SAC v8 Demo Anchoring Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Build a fresh, bounded Bottle v8 SAC pipeline whose raw `left+right` Policy remains Demo-scale and passes a PKL-only gate before any robot publication.

**Architecture:** A dependency-free v8 action contract feeds the converter,
runtime, launch preflight, replay tools, and evaluator. The hybrid SAC agent gets
true named optimizer updates, Demo NLL/gripper warmup, pessimistic ensemble
actor values, and a pure SAC online objective with no persistent BC anchor. The
learner gates publications and spends update credit only when accepted online
rows arrive; immutable run/checkpoint metadata prevents v7 reuse.

**Tech Stack:** Python 3.10, NumPy, JAX/Flax/Optax/Distrax, Gymnasium, unittest,
Bash, Orbax/Flax checkpoints, existing HIL-SERL replay stores.

---

### Task 1: Implement the v8 cube-to-ball action contract

**Files:**
- Modify: `serl_robot_infra/rokae_env/rokae_action_normalization.py`
- Modify: `examples/experiments/bottle_insertion/action_contract.py`
- Modify: `examples/experiments/bottle_insertion/config.py`
- Test: `serl_robot_infra/tests/test_rokae_env_reset.py`
- Test: `serl_robot_infra/tests/test_rokae_action_contract_v8.py`

- [x] **Step 1: Write failing normalization tests**

Add tests for zero, axes, diagonals, corners, random batched round trips,
direction preservation, exact boundaries, legacy modes, and rejection of wrong
shape/non-finite/non-positive/out-of-cube/out-of-ball input. The core assertions
are:

```python
action = np.array([1.0, 1.0, 1.0])
delta = decode_action(action, 0.03, "cube_to_ball_v1")
np.testing.assert_allclose(np.linalg.norm(delta), 0.03, atol=1e-12)
np.testing.assert_allclose(
    encode_delta(delta, 0.03, "cube_to_ball_v1"), action, atol=1e-12
)
with self.assertRaisesRegex(ValueError, "outside.*ball"):
    encode_delta(np.array([0.030001, 0.0, 0.0]), 0.03, "cube_to_ball_v1")
```

- [x] **Step 2: Run the focused tests and observe the expected RED**

Run:

```bash
PYTHONPATH=serl_robot_infra python -m unittest -v \
  serl_robot_infra.tests.test_rokae_env_reset.RokaeActionNormalizationTests
```

Expected: failures because `cube_to_ball_v1` and v8 constants do not exist.

- [x] **Step 3: Implement the minimal mapping and constants**

Add `CUBE_TO_BALL_V1` to supported modes. Dispatch it before the legacy scale
broadcast helper. Validate `values.shape[-1] == 3`, a scalar positive maximum,
closed cube/ball membership, and use safe explicit zero masks rather than a
`np.where` expression that evaluates `0/0`.

Set:

```python
ACTION_CONTRACT_VERSION = 8
CARTESIAN_ACTION_NORMALIZATION = "cube_to_ball_v1"
EE_TRANSLATION_MAX_NORM_M = 0.03
EE_ROTATION_MAX_NORM_RAD = math.radians(2.0)
```

Bottle runtime caps become exactly 0.30 m/s and 2 degrees/transition. Set the
Bottle discount to `0.97` once per transition. Keep legacy scale fields only for
non-v8 ROKAE tasks.

- [x] **Step 4: Run focused tests and observe GREEN**

Run the command from Step 2 plus:

```bash
PYTHONPATH=serl_robot_infra:examples python -m unittest -v \
  serl_robot_infra.tests.test_rokae_action_contract_v8
```

Expected: all focused contract tests pass; legacy mapping tests remain green.

### Task 2: Make conversion, manifests, and replay v8-exact

**Files:**
- Modify: `../rl_data_reward_classifer.py`
- Modify: `../replay_rl.py`
- Create: `serl_robot_infra/tests/test_rl_data_tools_v8.py`

- [ ] **Step 1: Write failing converter and replay tests**

Cover exact 30 mm/2 degree acceptance, epsilon-over-bound failure with episode
and source-frame context, schema/action-version independence, metadata names,
full encode/decode reconstruction, and legacy v7 read-only replay.

```python
with self.assertRaisesRegex(ConversionError, r"episode_.*source frames 10->11"):
    build_transition_with_delta(translation_m=[0.030001, 0.0, 0.0])
```

- [ ] **Step 2: Run tests and confirm RED**

```bash
PYTHONPATH=serl_robot_infra:examples python -m unittest -v \
  serl_robot_infra.tests.test_rl_data_tools_v8
```

Expected: missing v8 metadata/validation and legacy parser dispatch failures.

- [ ] **Step 3: Implement physical-first validation and metadata**

Import the explicit max-norm constants, validate physical norms before encoding,
and emit `translation_max_norm_m` / `rotation_max_norm_rad`. Never clip trusted
Demo rows. Convert into a staging directory and atomically rename only after all
episodes, manifest, and checksum are complete.

Update replay parsing to dispatch by normalization/version: v8 accepts exact
normalized boundary values and verifies decoded Euclidean norms; v7 retains its
legacy signed-rational decoder but is never labeled v8.

- [ ] **Step 4: Run converter/replay tests and confirm GREEN**

Run Step 2. Expected: all tests pass and no test constructs a robot environment.

### Task 3: Add true named optimizer updates

**Files:**
- Modify: `serl_launcher/serl_launcher/common/common.py`
- Modify: `serl_launcher/serl_launcher/agents/continuous/sac_hybrid_single.py`
- Create: `serl_launcher/tests/test_sac_hybrid_demo_bc.py`

- [x] **Step 1: Write a failing momentum-isolation test**

Create a tiny `JaxRLTrainState` with actor and critic Adam optimizers. Establish
nonzero actor momentum, perform a critic-only named update, and tree-compare both
actor parameters and actor optimizer state byte-for-byte.

```python
state_after, _ = state.apply_named_loss_fns({"critic": critic_loss}, has_aux=True)
assert_tree_equal(state_after.opt_states["actor"], state.opt_states["actor"])
assert_tree_equal(state_after.params["actor"], state.params["actor"])
```

- [x] **Step 2: Run and verify RED**

```bash
PYTHONPATH=serl_launcher python -m unittest discover \
  -s serl_launcher/tests -p 'test_sac_hybrid_demo_bc.py' -v
```

Expected: `apply_named_loss_fns` is absent.

- [x] **Step 3: Implement mapping-only optimizer application**

Compute all active gradients from the same old params, call only
`txs[name].update()` for active names, sum active parameter updates, replace only
active optimizer states, and increment global state step once. Make
`SACAgentHybridSingleArm.update()` pass only active losses and remove zero-loss
stand-ins.

- [x] **Step 4: Run the isolation test and existing agent tests**

Expected: actor and its Adam state do not move on a critic-only update; normal
multi-network updates still pass.

### Task 4: Add small Policy initialization and optional SAC-native Demo bootstrap

**Files:**
- Modify: `serl_launcher/serl_launcher/networks/actor_critic_nets.py`
- Modify: `serl_launcher/serl_launcher/agents/continuous/sac_hybrid_single.py`
- Modify: `serl_launcher/serl_launcher/utils/launcher.py`
- Test: `serl_launcher/tests/test_sac_hybrid_demo_bc.py`

- [ ] **Step 1: Write failing Policy/loss tests**

Test that `init_final=0.05` bounds both mean and learned log-std head initial
weights/biases; continuous NLL ignores gripper; target `+/-1` stays finite;
the Demo bootstrap changes only actor/grasp modules; and an ensemble `[10,1]`
gives actor Q `1`, not `5.5`. Test separately that the normal online Policy
loss has no Demo mask/BC target input and remains pure SAC.

- [ ] **Step 2: Run tests and verify RED**

Expected: the Policy ignores `init_final`, actor uses ensemble mean, and the
optional Demo-bootstrap APIs are absent.

- [ ] **Step 3: Implement minimal bootstrap-only supervised objectives**

Add:

```text
continuous_bc = weighted mean(-log pi(a_demo[:6]|s_demo))
grasp_bc = mean((Q_grasp(s_demo) - one_hot(gripper_demo))^2)
bootstrap = continuous_bc + grasp_bc
online_actor = SAC(min ensemble Q)
online_grasp = TD loss
```

Implement `update_demo_bc()` using only actor and grasp-critic optimizers, with
the same unpack/augmentation path as normal SAC. Synchronize target parameters
after a completed nonzero fresh warmup. The bootstrap call is never invoked from
the normal online `update()` path. Pass `init_final=0.05` only from the Bottle
factory/config so unrelated tasks preserve their behavior. Configure fresh
Bottle runs with `demo_warmup_steps=20000` by default and allow `0` as the
explicit pure-SAC/human-bootstrap comparison.

- [ ] **Step 4: Run tests and verify GREEN**

Also train the tiny synthetic batch for several bootstrap updates and assert
both continuous NLL and gripper classification error decrease while critic and
temperature optimizer states remain unchanged. Then perform a normal online
update and prove it uses only SAC losses.

### Task 5: Add update credit, optional bootstrap, publication gate, and provenance

**Files:**
- Modify: `examples/train_rlpd.py`
- Modify: `examples/experiments/bottle_insertion/config.py`
- Create: `examples/experiments/bottle_insertion/policy_gate.py`
- Create: `examples/experiments/bottle_insertion/run_contract.py`
- Modify: `serl_robot_infra/tests/test_train_rlpd_safety.py`

- [ ] **Step 1: Write failing protocol tests**

Test default 20k warmup-before-first-publish, explicit zero-warmup behavior,
human-only Actor bootstrap until a zero-warmup candidate passes, no random fresh
publish, failed-candidate retention, accepted-row credits, no duplicate
intervention credit, replay wrap monotonicity, and rejection of missing or
mismatched run/checkpoint provenance.

For 100 accepted online rows, assert exactly 400 outer actor updates and 800
critic updates are available at CTA 2.

- [ ] **Step 2: Run protocol tests and verify RED**

```bash
PYTHONPATH=examples:serl_launcher:serl_robot_infra \
python -m unittest -v serl_robot_infra.tests.test_train_rlpd_safety
```

- [ ] **Step 3: Implement credit accounting**

Count successful inserts received through `actor_env` using a TrainerServer
data callback/counter. Spend one actor and two critic credits per outer CTA-2
update and wait on a condition when credit is empty. Demo rows and duplicated
intervention-store rows add no credit. Do not add `demo_mask`; the online SAC
loss has no supervised term.

- [ ] **Step 4: Implement warmup and publication state machine**

For a fresh run: start the server; if the configured count is nonzero, train
Demo-only for exactly that many updates and synchronize targets; run the fixed
probe; then publish only on PASS. If the count is zero, skip supervised updates
but keep the Actor human-only/read-only until a pure-SAC candidate passes the
same probe. For resume and later publications: validate provenance and probe
first; retain the last passing params on failure.

- [ ] **Step 5: Implement immutable and per-checkpoint metadata**

Atomically create/validate `run_contract.json`. Save each checkpoint with a
matching `.provenance.json` containing Demo checksum/count,
configured/completed bootstrap counts, the `pure_sac_no_bc_anchor` algorithm
revision, update counters, accepted rows, and gate result. Never restore a
checkpoint lacking its matching metadata.

- [ ] **Step 6: Run protocol tests and verify GREEN**

No protocol test may create a real env, ROS node, SHM attachment, or call
hardware `step()`.

### Task 6: Make v8 runtime and intervention labels causal

**Files:**
- Modify: `serl_robot_infra/rokae_env/rokae_env.py`
- Modify: `serl_robot_infra/rokae_env/rokae_intervention.py`
- Modify: `examples/train_rlpd.py`
- Test: `serl_robot_infra/tests/test_rokae_env_reset.py`
- Test: `serl_robot_infra/tests/test_train_rlpd_safety.py`

- [ ] **Step 1: Write failing hardware-free runtime tests**

Using `RokaeEnv.__new__`/existing fakes only, test that a cube corner means
30 mm total and 2 degrees total, valid actions round-trip unchanged when the gap
guard is idle, a gap-modified Policy row is marked skip, exact-boundary VR is
accepted, and over-bound VR keeps exact telemetry but has no learner-eligible
causal action.

- [ ] **Step 2: Run tests and verify RED**

Expected: runtime still dispatches v7 scales and the Policy gap-limited row is
currently stored as a re-encoded ordinary transition.

- [ ] **Step 3: Implement normalization-specific runtime dispatch**

Use explicit translation/rotation max norms in cube mode. Keep legacy fields for
legacy modes. Mark every speed/rotation/gap rewrite as skipped replay telemetry.
For invalid VR, do not call strict v8 encoder on the over-bound physical delta;
store physical vectors and command endpoints, mark action label invalid, and
exclude it from both replay stores.

- [x] **Step 4: Run runtime and actor-record tests and verify GREEN**

Confirm no test reaches ROS/SHM and existing reset/safety behavior remains green.

### Task 7: Repair all launch preflights and artifact isolation

**Files:**
- Modify: `examples/experiments/bottle_insertion/run_learner.sh`
- Modify: `examples/experiments/bottle_insertion/run_actor.sh`
- Modify: `examples/experiments/bottle_insertion/train_bc.sh`
- Modify: `examples/experiments/bottle_insertion/train_dagger.sh`
- Create: `serl_robot_infra/tests/test_bottle_rl_launch_static_v8.py`

- [x] **Step 1: Write failing static/preflight tests**

Protect independent manifest schema and action-contract checks in learner, BC,
and DAgger; v8 default names; cube/max-norm text; checksum verification; same
manifest for every selected Demo; and v7/missing marker rejection.

- [x] **Step 2: Run and verify RED**

```bash
PYTHONPATH=serl_robot_infra:examples python -m unittest -v \
  serl_robot_infra.tests.test_bottle_rl_launch_static_v8
```

- [x] **Step 3: Implement shared v8 preflight semantics**

Set v8 default checkpoint names, validate `cube_to_ball_v1`, 30 mm/2 degrees,
left+right cameras, Demo checksum and every row. BC/DAgger use an independent
`MANIFEST_SCHEMA_VERSION=8`; they never compare schema to contract. Actor and
learner validate the same immutable run contract before restoring/publishing.

- [x] **Step 4: Run shell syntax and preflight-only checks**

```bash
bash -n examples/experiments/bottle_insertion/run_learner.sh
bash -n examples/experiments/bottle_insertion/run_actor.sh
bash -n examples/experiments/bottle_insertion/train_bc.sh
bash -n examples/experiments/bottle_insertion/train_dagger.sh
```

Expected: syntax clean. `PREFLIGHT_ONLY=1` must not start a learner, actor, or
real environment.

### Task 8: Build the reproducible PKL-only evaluator

**Files:**
- Create: `examples/eval_bottle_policy_offline.py`
- Create: `serl_robot_infra/tests/test_eval_bottle_policy_offline.py`
- Update: `/home/zj/rokae_single/record_data/2026-08-17/rl_derived/2026-08-17_eef_v8_cube_ball_10hz/offline_policy_diagnostics/README.md` (generated result only)

- [x] **Step 1: Write failing pure-metric tests**

Use synthetic episode arrays to verify split-by-episode, no cross-episode jump,
percentiles, saturation, direction cosine, physical decoding, gripper accuracy,
sampled-std summaries, Q disagreement, deterministic JSON, and threshold PASS/
FAIL behavior.

- [x] **Step 2: Run and verify RED**

```bash
PYTHONPATH=serl_robot_infra:examples python -m unittest -v \
  serl_robot_infra.tests.test_eval_bottle_policy_offline
```

- [x] **Step 3: Implement evaluator and hardware guard**

Load config constants without calling `get_environment`. Load PKLs directly,
construct SAC/BC agents from array-derived observation/action specs, restore a
checkpoint, and evaluate teacher-forced observations. Add a test/guard that
fails if a real environment factory or `env.step()` is invoked.

- [ ] **Step 4: Run evaluator tests and reproduce the existing BC/v7 baseline**

Expected: metrics match the recorded diagnosis within deterministic tolerance.

### Task 9: Regenerate v8 data and run fresh offline gates

**Files:**
- Create only under: `/home/zj/rokae_single/record_data/2026-08-17/rl_derived/2026-08-17_eef_v8_cube_ball_10hz/`
- Create only under: `/home/zj/rokae_single/record_data/2026-08-17/rl_derived/2026-08-17_eef_v8_cube_ball_10hz/offline_policy_diagnostics/`

- [ ] **Step 1: Generate into a new non-existing root**

```bash
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
source /home/zj/rokae_single/src/reinforcement_learning/hil-serl/env_hilserl.sh
OUT=/home/zj/rokae_single/record_data/2026-08-17/rl_derived/2026-08-17_eef_v8_cube_ball_10hz
test ! -e "$OUT"
TF_ENABLE_ONEDNN_OPTS=0 JAX_PLATFORMS=cpu \
python /home/zj/rokae_single/src/reinforcement_learning/rl_data_reward_classifer.py \
  /home/zj/rokae_single/record_data/2026-08-17 \
  --crop-config /home/zj/rokae_single/record_data/2026-08-17/rl_crop.json \
  --output-dir "$OUT" --demo-hz 10 --demo-feedback-repair none \
  --classifier-hz 10 --reward-action action1 --seed 0
```

- [ ] **Step 2: Verify manifest, checksum, count, and physical round trip**

Expected: 30 episodes, 3,134 transitions, zero dropped/projected rows, maximum
11.57735 mm and 1.299512 degrees.

- [ ] **Step 3: Run fresh SAC Demo warmup and checkpoint gates**

Evaluate the zero-warmup baseline plus 2k, 4k, and 20k bootstrap checkpoints on
six held-out episodes, including deterministic mode and sampled actions. Record
all commands, seeds, splits, hashes, and metrics. Use the default 20k candidate
for the first operator command unless the measured gate proves a shorter count
equivalent.

- [ ] **Step 4: Run hardware-free fresh SAC replay experiments**

Use v8-re-encoded copies of accepted old online rows only for diagnostic
simulation, never as a resumable v8 live buffer. Check that actor outputs remain
finite, non-saturated, Demo-scale, and smooth as critic updates begin.

- [ ] **Step 5: Decide gate thresholds from measured distributions**

Record explicit thresholds in the run contract and evaluator report. If any
checkpoint fails, stop before launch instructions and return to the failing
algorithm task; do not weaken the 30 mm/2 degree safety contract to hide it.

### Task 10: Final verification and operator handoff

**Files:**
- Update: `/home/zj/rokae_single/docs/agent-plans/bottle-sac-policy-repair.md`
- Review: all files changed by Tasks 1-9

- [ ] **Step 1: Run the complete focused test suite**

```bash
PYTHONPATH=serl_robot_infra:examples python -m unittest -v \
  serl_robot_infra.tests.test_rl_data_tools_v8 \
  serl_robot_infra.tests.test_bottle_rl_launch_static_v8 \
  serl_robot_infra.tests.test_eval_bottle_policy_offline
PYTHONPATH=serl_launcher python -m unittest discover \
  -s serl_launcher/tests -p 'test_sac_hybrid_demo_bc.py' -v
PYTHONPATH=examples:serl_launcher:serl_robot_infra \
python -m unittest -v \
  serl_robot_infra.tests.test_rokae_env_reset \
  serl_robot_infra.tests.test_train_rlpd_safety \
  serl_robot_infra.tests.test_train_imitation_protocol
```

- [ ] **Step 2: Run syntax/static checks and both preflight-only launchers**

Record exit codes and complete output. No command may opt into motion.

- [ ] **Step 3: Review the exact diff and ledger success criteria**

```bash
git -C /home/zj/rokae_single/src/reinforcement_learning/hil-serl diff --check
git -C /home/zj/rokae_single/src/reinforcement_learning/hil-serl status --short
```

Separate Codex changes from pre-existing user changes; do not revert or include
unrelated files.

- [ ] **Step 4: Provide fresh learner/actor commands only after every offline gate passes**

Commands must point to the new v8 Demo root and a new empty v8 checkpoint path.
State clearly that the first true robot run is still a safety-sensitive operator
decision and that v7 artifacts cannot be resumed.
