# Bottle SAC v8 Demo Anchoring Design

## Status

Approved direction, based on the user's request to repair the SAC Policy and
continue with a fresh training run. On 2026-08-18 the user refined the design:
BC may initialize the SAC-native Actor, but the online Actor objective must
remain pure SAC without a persistent BC anchor. This document converts that
direction into an implementation contract. It does not authorize a robot
rollout; the Policy must pass the offline gates below first.

## Problem and evidence

The current Bottle v7 data path is internally coherent, but the SAC action and
optimization contracts are not:

- Thirty Demo episodes contain 3,134 adjacent 10 Hz transitions. Their maximum
  motion is 11.57735 mm and 1.299512 degrees.
- A `left+right` BC model trained on 24 episodes predicts the six held-out
  episodes at approximately 1.98 mm and 0.23 degrees per transition, with no
  continuous output reaching `|a|=0.5`.
- The v7 SAC checkpoint at step 32,000 predicts a median 406.92 mm and 43.18
  degrees on the same recorded observations; 98.31% of rows contain a
  continuous component with `|a|>=0.9`.
- Both critic heads prefer the saturated raw SAC action over the expert action
  on every state in a fixed 256-row probe. Critic disagreement on the raw action
  is 5.33 times the disagreement on the expert action.
- The current actor loss queries the critic with the raw Policy action, while
  replay stores an action re-encoded after runtime projection. The v7 inverse
  is singular near `|a|=1`, so this mismatch lets the actor exploit critic
  extrapolation far outside the demonstrated physical support.
- The current `networks_to_update` implementation replaces inactive losses with
  zero but still calls every Adam optimizer. Inactive optimizer counters advance
  and existing momentum may continue moving an allegedly frozen network.
- The learner can perform unlimited optimizer updates while online replay is
  unchanged. The observed run performed roughly 33,000 outer updates from only
  836 accepted online rows.

The controlled BC result falsifies the hypothesis that the primary fault is RGB
alignment or Demo action labels. The repair therefore targets action semantics,
SAC initialization/losses, optimizer isolation, and update-to-data ratio.

## Goals

1. Give every normalized Policy action a finite physical meaning.
2. Make Demo, replay, actor, critic, and runtime use the same normalized action.
3. Start the SAC-native Policy from the demonstrated action distribution.
4. Prevent a critic trained on fixed data from driving the actor into unsupported
   saturated actions.
5. Reject v7 checkpoints and buffers rather than silently reinterpreting them.
6. Prove raw Policy quality with PKL-only evaluation before any robot motion.

## Non-goals

- No arm, driver, shared-memory, ROS-message, or lower-level ServoL change.
- No real environment creation or robot `reset()`/`step()` during validation.
- No overwrite or in-place mutation of v7 Demo/checkpoint artifacts.
- No claim that the first proposed hyperparameters are optimal; they must pass
  empirical offline gates.

## v8 action contract

The Policy continues to output seven values:

```text
[translation_eef(3), rotation_vector_eef(3), gripper(1)]
```

The continuous coordinates are in the closed cube `[-1,1]^3`. Translation and
rotation independently use the following cube-to-Euclidean-ball bijection.
For normalized vector `a` and physical maximum norm `M`:

```text
decode(a): d = M * ||a||inf * a / ||a||2
encode(d): y = d / M; a = y * ||y||2 / ||y||inf
```

Zero maps to zero without division. Encoding rejects `||d||2 > M` instead of
clipping. Decoding rejects components outside the closed cube. Both operations
support arrays shaped `(..., 3)` and reject non-finite input.

Contract constants:

- `ACTION_CONTRACT_VERSION = 8`
- normalization: `cube_to_ball_v1`
- frame: `eef_body`
- transition period: 0.1 s / 10 Hz
- translation vector norm: at most 0.03 m per transition
- rotation-vector norm: at most 2 degrees per transition
- Policy cameras: `left`, `right`
- reward-classifier camera: selected by `rl_crop.json` (currently `right`)

The corner `[1,1,1]` decodes to approximately 17.3205 mm per axis and exactly
30 mm total norm. The same property holds for the 2-degree rotation ball.
There is no unbounded inverse and no component-wise diagonal loophole.

Legacy normalization modes remain readable for legacy tools, but a v7 artifact
cannot enter a v8 learner or actor.

## Dataset and manifest

Manifest schema and action-contract version are independent fields. Both happen
to be 8 for this dataset generation, but launchers must validate each against
its own constant and must never compare them to one another.

The converter computes physical adjacent EEF command deltas first, validates
their norms, then encodes them. Trusted Demo rows are never projected. A row
over 30 mm or 2 degrees makes conversion fail with episode and source-frame
context. Manifest metadata uses explicit names:

- `translation_max_norm_m`
- `rotation_max_norm_rad`
- `cartesian_action_normalization`
- `action_contract_version`

The existing Aug-17 data fits without loss: all 3,134 transitions are below
both bounds. A new derived root is generated from the annotated H5 source using
a staging directory and atomic final rename. Existing v7 derived data remains
untouched.

Every learner, BC, and DAgger selected Demo file must resolve to the same
manifest; its checksum, action contract, normalization, camera schema, row
count, timing semantics, finite values, and physical decoded norms are checked.

## Runtime action semantics

For an in-contract v8 Policy action, decode followed by encode is the identity.
The configured translation speed and rotation caps equal the v8 contract bounds
(0.30 m/s at 10 Hz and 2 degrees per transition), so they do not silently
rewrite a valid action. The independent 40 mm armIn-to-armOut gap guard remains
a robot tracking safety barrier.

If any runtime guard changes a Policy action, that row is retained as exact
analysis telemetry but excluded from learner replay. This prevents pairing an
observation transition with a false causal action label. The same rule applies
to VR intervention: an already-executed human motion above 30 mm or 2 degrees is
recorded with its exact command-before/after and physical delta, marked
out-of-contract, and excluded rather than clipped into a valid-looking row.

## SAC model and losses

### Initialization

The continuous tanh-Gaussian Policy initializes both mean and learned log-std
heads with uniform weights and biases in `[-0.05,0.05]`, matching the local
LeRobot HIL-SERL reference. Other tasks retain their existing default unless
they explicitly pass `init_final`.

### True named optimizer updates

`JaxRLTrainState` gains a mapping-based loss API that updates only named
optimizers. Inactive parameters and optimizer states remain exactly unchanged.
This is required for both critic-only CTA steps and Demo pretraining.

### SAC-native Demo warmup

A fresh Bottle SAC agent defaults to 20,000 supervised updates using only the
Demo buffer before its first network publication. The count is an immutable run
setting; `0` selects a pure-SAC/bootstrap-control comparison run:

```text
continuous NLL = -mean(log pi(a_demo[0:6] | s_demo))
```

Targets are clipped only by a numerical epsilon before the tanh distribution's
inverse; physical Demo actions were already contract-validated. NLL trains both
the mode and exploration std, which matters because the Actor samples with
`argmax=False`.

The hybrid gripper head is also initialized from Demo labels with a bounded
one-hot Q regression target in `[0,1]`. This gives its initial argmax a
demonstrated meaning without allowing an untrained discrete head to control the
gripper. Target parameters are synchronized after the fresh supervised warmup.

This warmup does not replace SAC and is not part of the online SAC objective.
It trains the SAC agent's own Actor/gripper modules through the same
`left,right,state -> normalized v8 EEF/gripper` interface already validated by
BC. After the configured count completes, the supervised loss is disabled.
When the count is `0`, the learner skips supervised updates, but the publication
gate remains mandatory and the Actor stays in its existing human-only bootstrap
mode until a candidate passes. Human intervention transitions help pure SAC
through replay rewards and critic TD learning; they are not direct Actor
imitation gradients.

### Online actor and critic objectives

The actor uses the pessimistic critic ensemble value:

```text
Q_policy = min_j Q_j(s, a_policy)
L_SAC = mean(alpha * log_pi(a_policy|s) - Q_policy)
L_actor = L_SAC
```

No BC term or Demo mask enters the online Actor or grasp-critic objective.
Demo/intervention transitions remain in replay and affect SAC through ordinary
critic TD targets. This preserves the SAC algorithm after the optional
initialization phase while preventing accidental permanent imitation.

The critic target and actor query both see the same bounded v8 action space.
The Bottle discount is `0.97` once per 0.1 s transition, not `0.97**3`.

## Update-to-data budget

Accepted online rows arriving through `actor_env` are the sole source of RL
update credit. Demo rows and the duplicated intervention store do not add
credit. For each accepted online transition:

- at most 4 actor outer updates;
- at most 8 continuous/discrete critic updates.

With `cta_ratio=2`, one outer update consumes one actor credit and two critic
credits. When the credit is exhausted, the learner waits for new accepted
online data instead of repeatedly fitting a static replay buffer. The cumulative
accepted-row counter must not depend on circular replay length.

## Run and checkpoint provenance

Every v8 run has an immutable `run_contract.json` containing at least:

- algorithm revision;
- action-contract version, normalization, frame, and physical maxima;
- Policy camera order;
- Demo manifest checksum and transition count;
- configured and completed Demo warmup counts (`0` or the selected count);
- online Actor objective revision (`pure_sac_no_bc_anchor`);
- discount, CTA ratio, and update budgets.

Each checkpoint has matching atomic provenance containing RL outer updates,
actor/critic update counts, accepted online count, and offline gate results.
Resume requires both the immutable run contract and matching checkpoint
provenance. A v7/missing/mismatched marker is rejected even when tensor shapes
happen to match.

## Offline Policy gate

A reproducible PKL-only evaluator loads recorded observations and deterministic
or sampled Policy outputs without constructing an environment. It reports at
least:

- normalized MAE/RMSE and action-error norms against Demo;
- decoded translation/rotation p50, p95, max;
- saturation rates at 0.8 and 0.9;
- adjacent-action jump p95/max within episode;
- direction cosine for nonzero translation;
- gripper agreement;
- Policy std statistics;
- expert vs Policy critic values and ensemble disagreement when critics exist.

The first publication, every later publication, and every resume must pass a
fixed held-out probe. Initial acceptance thresholds are based on the controlled
BC evidence and are recorded in the report; they can be tightened after the
fresh SAC-native warmup is measured. At minimum, output must be finite, no
continuous mode may exceed the v8 physical bound, saturation must be absent in
the deterministic mode, and the held-out scale/smoothness must remain within a
small multiple of the BC baseline. A failed candidate is not published; the
Actor retains the last passing network.

## Validation and rollout order

1. Unit-test the cube-to-ball mapping and legacy compatibility.
2. Unit-test true selective optimizers, Demo-only losses, pessimistic Q, and
   gripper warmup.
3. Generate the new v8 derived root and verify all 3,134 rows round-trip.
4. Train/evaluate fresh SAC-native Demo warmup on held-out PKLs.
5. Perform hardware-free fresh SAC replay experiments at init and intermediate
   checkpoints, verifying that raw actions remain bounded and Demo-scale.
6. Run learner/actor `PREFLIGHT_ONLY=1` contract checks.
7. Only after all gates pass, provide the operator with fresh learner and actor
   commands. Actual robot execution remains the operator's separate decision.
