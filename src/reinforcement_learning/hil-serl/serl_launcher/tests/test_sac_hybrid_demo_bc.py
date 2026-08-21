import unittest
from unittest import mock

import distrax
import flax.linen as nn
import jax
import jax.numpy as jnp
import numpy as np
import optax
from flax.core import freeze

from serl_launcher.agents.continuous.sac_hybrid_single import (
    SACAgentHybridSingleArm,
)
from serl_launcher.common.common import JaxRLTrainState
from serl_launcher.networks.actor_critic_nets import (
    Policy,
    TanhMultivariateNormalDiag,
)
from serl_launcher.networks.lagrange import GeqLagrangeMultiplier
from serl_launcher.networks.mlp import MLP
from serl_launcher.utils import launcher


def _assert_tree_exact_equal(test_case, actual, expected):
    actual_leaves, actual_treedef = jax.tree_util.tree_flatten(actual)
    expected_leaves, expected_treedef = jax.tree_util.tree_flatten(expected)
    test_case.assertEqual(actual_treedef, expected_treedef)
    test_case.assertEqual(len(actual_leaves), len(expected_leaves))
    for actual_leaf, expected_leaf in zip(actual_leaves, expected_leaves):
        actual_array = np.asarray(actual_leaf)
        expected_array = np.asarray(expected_leaf)
        test_case.assertEqual(actual_array.dtype, expected_array.dtype)
        test_case.assertEqual(actual_array.shape, expected_array.shape)
        np.testing.assert_array_equal(actual_array, expected_array)
        test_case.assertEqual(actual_array.tobytes(), expected_array.tobytes())


def _module_param_key(params, module_name):
    for candidate in (module_name, f"modules_{module_name}"):
        if candidate in params:
            return candidate
    raise KeyError(module_name)


class _IdentityNetwork(nn.Module):
    def __call__(self, inputs, train=False):
        del train
        return inputs


class _StateEncoder(nn.Module):
    def __call__(
        self, observations, train=False, stop_gradient=False
    ):
        del train
        state = observations["state"]
        if stop_gradient:
            state = jax.lax.stop_gradient(state)
        return state


class _TinyContinuousCritic(nn.Module):
    @nn.compact
    def __call__(self, observations, actions, train=False):
        del train
        inputs = jnp.concatenate([observations["state"], actions], axis=-1)
        first = nn.Dense(1, name="q0")(inputs)[..., 0]
        second = nn.Dense(1, name="q1")(inputs)[..., 0]
        return jnp.stack([first, second], axis=0)


class _TinyGraspCritic(nn.Module):
    @nn.compact
    def __call__(self, observations, train=False):
        del train
        return nn.Dense(3)(observations["state"])


class _RecordingDistribution:
    def __init__(self, distribution):
        self.distribution = distribution
        self.log_prob_inputs = []

    def log_prob(self, actions):
        self.log_prob_inputs.append(np.asarray(actions))
        return self.distribution.log_prob(actions)


class NamedOptimizerUpdateTest(unittest.TestCase):
    def _new_state(self, params, txs):
        return JaxRLTrainState(
            step=0,
            apply_fn=lambda *args, **kwargs: None,
            params=params,
            target_params=params,
            txs=txs,
            opt_states={name: tx.init(params) for name, tx in txs.items()},
            rng=jax.random.PRNGKey(7),
        )

    def _apply_named(self, state, loss_fns, *, has_aux=False):
        self.assertTrue(
            hasattr(state, "apply_named_loss_fns"),
            "JaxRLTrainState must expose apply_named_loss_fns",
        )
        return state.apply_named_loss_fns(loss_fns, has_aux=has_aux)

    def assertTreeExactEqual(self, actual, expected):
        actual_leaves, actual_treedef = jax.tree_util.tree_flatten(actual)
        expected_leaves, expected_treedef = jax.tree_util.tree_flatten(expected)
        self.assertEqual(actual_treedef, expected_treedef)
        self.assertEqual(len(actual_leaves), len(expected_leaves))
        for actual_leaf, expected_leaf in zip(actual_leaves, expected_leaves):
            actual_array = np.asarray(actual_leaf)
            expected_array = np.asarray(expected_leaf)
            self.assertEqual(actual_array.dtype, expected_array.dtype)
            self.assertEqual(actual_array.shape, expected_array.shape)
            np.testing.assert_array_equal(actual_array, expected_array)
            self.assertEqual(actual_array.tobytes(), expected_array.tobytes())

    def test_critic_only_update_preserves_actor_parameters_and_adam_state(self):
        params = {
            "actor": jnp.array(1.0, dtype=jnp.float32),
            "critic": jnp.array(2.0, dtype=jnp.float32),
        }
        txs = {
            "actor": optax.adam(learning_rate=0.1),
            "critic": optax.adam(learning_rate=0.1),
        }
        state = self._new_state(params, txs)

        def actor_loss(current_params, rng):
            del rng
            loss = jnp.square(current_params["actor"])
            return loss, {"actor_loss": loss}

        state, _ = self._apply_named(
            state, {"actor": actor_loss}, has_aux=True
        )
        actor_float_state_leaves = [
            np.asarray(leaf)
            for leaf in jax.tree_util.tree_leaves(state.opt_states["actor"])
            if np.issubdtype(np.asarray(leaf).dtype, np.floating)
        ]
        self.assertTrue(
            any(np.any(leaf != 0) for leaf in actor_float_state_leaves),
            "actor Adam moments must be nonzero before the isolation check",
        )

        def critic_loss(current_params, rng):
            del rng
            loss = jnp.square(current_params["critic"])
            return loss, {"critic_loss": loss}

        state_before_critic = state
        expected_rng, _ = jax.random.split(state_before_critic.rng, 2)
        state_after_critic, aux = self._apply_named(
            state_before_critic, {"critic": critic_loss}, has_aux=True
        )

        self.assertTreeExactEqual(
            state_after_critic.opt_states["actor"],
            state_before_critic.opt_states["actor"],
        )
        self.assertTreeExactEqual(
            state_after_critic.params["actor"],
            state_before_critic.params["actor"],
        )
        self.assertFalse(
            np.array_equal(
                np.asarray(state_after_critic.params["critic"]),
                np.asarray(state_before_critic.params["critic"]),
            )
        )
        self.assertEqual(state_after_critic.step, state_before_critic.step + 1)
        self.assertTreeExactEqual(state_after_critic.rng, expected_rng)
        self.assertEqual(set(aux), {"critic"})
        self.assertEqual(set(aux["critic"]), {"critic_loss"})

    def test_active_losses_share_old_params_and_apply_one_combined_update(self):
        params = {"shared": jnp.array(2.0, dtype=jnp.float32)}
        txs = {
            "actor": optax.sgd(learning_rate=0.1),
            "critic": optax.sgd(learning_rate=0.1),
        }
        state = self._new_state(params, txs)

        def actor_loss(current_params, rng):
            del rng
            value = current_params["shared"]
            return 0.5 * jnp.square(value), {"param_seen": value}

        def critic_loss(current_params, rng):
            del rng
            value = current_params["shared"]
            return 0.5 * jnp.square(value + 1.0), {"param_seen": value}

        new_state, aux = self._apply_named(
            state,
            {"actor": actor_loss, "critic": critic_loss},
            has_aux=True,
        )

        np.testing.assert_allclose(np.asarray(new_state.params["shared"]), 1.5)
        np.testing.assert_array_equal(np.asarray(aux["actor"]["param_seen"]), 2.0)
        np.testing.assert_array_equal(np.asarray(aux["critic"]["param_seen"]), 2.0)
        self.assertEqual(new_state.step, state.step + 1)

    def test_empty_loss_mapping_is_rejected(self):
        state = self._new_state(
            {"value": jnp.array(1.0)}, {"actor": optax.sgd(0.1)}
        )
        with self.assertRaisesRegex(ValueError, "non-empty"):
            self._apply_named(state, {})

    def test_unknown_optimizer_name_is_rejected(self):
        state = self._new_state(
            {"value": jnp.array(1.0)}, {"actor": optax.sgd(0.1)}
        )

        def loss(current_params, rng):
            del rng
            return jnp.square(current_params["value"])

        with self.assertRaisesRegex(ValueError, "unknown"):
            self._apply_named(state, {"critic": loss})

    def test_loss_functions_must_be_a_mapping(self):
        state = self._new_state(
            {"value": jnp.array(1.0)}, {"actor": optax.sgd(0.1)}
        )
        with self.assertRaisesRegex(TypeError, "mapping"):
            self._apply_named(state, [])


class PolicyFinalInitializationTest(unittest.TestCase):
    def _init_policy(self, *, init_final):
        policy = Policy(
            encoder=None,
            network=_IdentityNetwork(),
            action_dim=64,
            init_final=init_final,
            std_parameterization="exp",
        )
        return policy.init(
            jax.random.PRNGKey(11), jnp.ones((2, 5), dtype=jnp.float32)
        )["params"]

    def test_symmetric_final_init_bounds_mean_and_log_std_kernels_and_biases(self):
        params = self._init_policy(init_final=0.05)

        self.assertEqual(set(params), {"Dense_0", "Dense_1"})
        for head_name in ("Dense_0", "Dense_1"):
            self.assertEqual(set(params[head_name]), {"kernel", "bias"})
            for parameter_name in ("kernel", "bias"):
                values = np.asarray(params[head_name][parameter_name])
                self.assertGreaterEqual(values.min(), -0.05)
                self.assertLessEqual(values.max(), 0.05)
                self.assertTrue(
                    np.any(values < 0.0),
                    f"{head_name}/{parameter_name} must use the negative half",
                )
                self.assertTrue(
                    np.any(values > 0.0),
                    f"{head_name}/{parameter_name} must use the positive half",
                )

    def test_none_preserves_default_values_and_parameter_names(self):
        default_policy = Policy(
            encoder=None,
            network=_IdentityNetwork(),
            action_dim=64,
            std_parameterization="exp",
        )
        explicit_none_policy = Policy(
            encoder=None,
            network=_IdentityNetwork(),
            action_dim=64,
            init_final=None,
            std_parameterization="exp",
        )
        inputs = jnp.ones((2, 5), dtype=jnp.float32)
        default_params = default_policy.init(jax.random.PRNGKey(19), inputs)["params"]
        explicit_none_params = explicit_none_policy.init(
            jax.random.PRNGKey(19), inputs
        )["params"]

        _assert_tree_exact_equal(self, explicit_none_params, default_params)
        self.assertEqual(set(default_params), {"Dense_0", "Dense_1"})
        for head_name in ("Dense_0", "Dense_1"):
            np.testing.assert_array_equal(
                np.asarray(default_params[head_name]["bias"]), 0.0
            )
        self.assertGreater(
            max(
                np.max(np.abs(np.asarray(default_params[name]["kernel"])))
                for name in ("Dense_0", "Dense_1")
            ),
            0.05,
        )


class PureSacPolicyLossTest(unittest.TestCase):
    def _new_agent(self):
        def apply_fn(variables, *args, name=None, **kwargs):
            del variables, kwargs
            if name == "actor":
                batch_size = args[0].shape[0]
                return distrax.MultivariateNormalDiag(
                    loc=jnp.zeros((batch_size, 2), dtype=jnp.float32),
                    scale_diag=jnp.full(
                        (batch_size, 2), 0.5, dtype=jnp.float32
                    ),
                )
            if name == "critic":
                batch_size = args[0].shape[0]
                return jnp.stack(
                    [
                        jnp.full((batch_size,), 10.0),
                        jnp.full((batch_size,), 1.0),
                    ],
                    axis=0,
                )
            if name == "temperature":
                return jnp.array(0.25, dtype=jnp.float32)
            raise AssertionError(f"unexpected module {name}")

        params = {"unused": jnp.array(0.0, dtype=jnp.float32)}
        state = JaxRLTrainState(
            step=0,
            apply_fn=apply_fn,
            params=params,
            target_params=params,
            txs={},
            opt_states={},
            rng=jax.random.PRNGKey(3),
        )
        return SACAgentHybridSingleArm(state=state, config={})

    def test_actor_uses_minimum_ensemble_q_and_ignores_expert_action_labels(self):
        agent = self._new_agent()
        observations = jnp.zeros((4, 3), dtype=jnp.float32)
        first_batch = freeze(
            {
                "observations": observations,
                "actions": jnp.zeros((4, 3), dtype=jnp.float32),
                "rewards": jnp.zeros((4,), dtype=jnp.float32),
            }
        )
        relabeled_batch = first_batch.copy(
            add_or_replace={
                "actions": jnp.array(
                    [
                        [0.9, -0.7, 1.0],
                        [-0.8, 0.6, -1.0],
                        [0.4, 0.2, 0.0],
                        [-0.1, -0.3, 1.0],
                    ],
                    dtype=jnp.float32,
                )
            }
        )
        rng = jax.random.PRNGKey(29)

        loss, _ = agent.policy_loss_fn(first_batch, agent.state.params, rng)
        relabeled_loss, _ = agent.policy_loss_fn(
            relabeled_batch, agent.state.params, rng
        )

        _, _, sample_rng, _ = jax.random.split(rng, 4)
        distribution = distrax.MultivariateNormalDiag(
            loc=jnp.zeros((4, 2), dtype=jnp.float32),
            scale_diag=jnp.full((4, 2), 0.5, dtype=jnp.float32),
        )
        _, log_prob = distribution.sample_and_log_prob(seed=sample_rng)
        expected_min_q_loss = jnp.mean(0.25 * log_prob - 1.0)
        mean_q_loss = jnp.mean(0.25 * log_prob - 5.5)

        np.testing.assert_allclose(np.asarray(loss), np.asarray(expected_min_q_loss))
        np.testing.assert_allclose(np.asarray(relabeled_loss), np.asarray(loss))
        self.assertFalse(
            np.isclose(np.asarray(loss), np.asarray(mean_q_loss)),
            "[10, 1] must reduce to 1, not mean 5.5",
        )
        self.assertEqual(
            set(agent.loss_fns(first_batch)),
            {"actor", "critic", "grasp_critic", "temperature"},
        )


class DemoBootstrapLossTest(unittest.TestCase):
    def _agent_with_apply_fn(self, apply_fn):
        params = {"unused": jnp.array(0.0, dtype=jnp.float32)}
        state = JaxRLTrainState(
            step=0,
            apply_fn=apply_fn,
            params=params,
            target_params=params,
            txs={},
            opt_states={},
            rng=jax.random.PRNGKey(5),
        )
        return SACAgentHybridSingleArm(state=state, config={})

    def test_continuous_nll_excludes_gripper_and_clips_only_tanh_boundaries(self):
        recording_distribution = _RecordingDistribution(
            TanhMultivariateNormalDiag(
                loc=jnp.zeros((3, 2), dtype=jnp.float32),
                scale_diag=jnp.full((3, 2), 0.5, dtype=jnp.float32),
            )
        )

        def apply_fn(variables, *args, name=None, **kwargs):
            del variables, args, kwargs
            self.assertEqual(name, "actor")
            return recording_distribution

        agent = self._agent_with_apply_fn(apply_fn)
        continuous_actions = jnp.array(
            [[-1.0, 1.0], [0.25, -0.5], [0.999, -0.999]],
            dtype=jnp.float32,
        )
        batch = freeze(
            {
                "observations": jnp.zeros((3, 2), dtype=jnp.float32),
                "actions": jnp.concatenate(
                    [continuous_actions, jnp.array([[-1.0], [0.0], [1.0]])],
                    axis=-1,
                ),
                "rewards": jnp.zeros((3,), dtype=jnp.float32),
            }
        )
        different_gripper_batch = batch.copy(
            add_or_replace={
                "actions": batch["actions"].at[..., -1].set(
                    jnp.array([1.0, -1.0, 0.0])
                )
            }
        )

        loss, _ = agent.demo_policy_loss_fn(
            batch, agent.state.params, jax.random.PRNGKey(7)
        )
        relabeled_loss, _ = agent.demo_policy_loss_fn(
            different_gripper_batch,
            agent.state.params,
            jax.random.PRNGKey(7),
        )

        self.assertTrue(np.isfinite(np.asarray(loss)))
        np.testing.assert_allclose(np.asarray(relabeled_loss), np.asarray(loss))
        self.assertEqual(len(recording_distribution.log_prob_inputs), 2)
        clipped = recording_distribution.log_prob_inputs[0]
        self.assertEqual(clipped.shape, (3, 2))
        self.assertGreater(clipped[0, 0], -1.0)
        self.assertLess(clipped[0, 1], 1.0)
        self.assertLess(abs(clipped[0, 0] + 1.0), 1e-5)
        self.assertLess(abs(clipped[0, 1] - 1.0), 1e-5)
        np.testing.assert_array_equal(clipped[1:], np.asarray(continuous_actions)[1:])
        np.testing.assert_array_equal(
            recording_distribution.log_prob_inputs[0],
            recording_distribution.log_prob_inputs[1],
        )

    def test_gripper_labels_map_to_three_one_hot_q_regression_targets(self):
        predictions = jnp.array(
            [
                [1.0, 0.4, 0.2],
                [0.3, 1.0, 0.7],
                [0.2, 0.4, 1.0],
            ],
            dtype=jnp.float32,
        )

        def apply_fn(variables, *args, name=None, **kwargs):
            del variables, args, kwargs
            self.assertEqual(name, "grasp_critic")
            return predictions

        agent = self._agent_with_apply_fn(apply_fn)
        batch = freeze(
            {
                "observations": jnp.zeros((3, 2), dtype=jnp.float32),
                "actions": jnp.array(
                    [[0.1, 0.2, -1.0], [0.3, 0.4, 0.0], [0.5, 0.6, 1.0]],
                    dtype=jnp.float32,
                ),
                "rewards": jnp.zeros((3,), dtype=jnp.float32),
            }
        )

        loss, _ = agent.demo_grasp_critic_loss_fn(
            batch, agent.state.params, jax.random.PRNGKey(9)
        )

        expected_targets = jnp.eye(3, dtype=jnp.float32)
        expected_loss = jnp.mean(jnp.square(predictions - expected_targets))
        np.testing.assert_allclose(np.asarray(loss), np.asarray(expected_loss))
        self.assertGreater(float(loss), 0.0)


class DemoBootstrapUpdateTest(unittest.TestCase):
    def _new_agent(self, *, augmentation_function=None):
        sample_observations = freeze(
            {
                "state": jnp.eye(3, dtype=jnp.float32),
                "image": jnp.zeros((3, 1, 2, 2, 1), dtype=jnp.float32),
            }
        )
        sample_actions = jnp.array(
            [[0.6, -0.4, -1.0], [-0.3, 0.5, 0.0], [0.2, 0.1, 1.0]],
            dtype=jnp.float32,
        )
        actor_def = Policy(
            encoder=_StateEncoder(),
            network=MLP(
                hidden_dims=(12,),
                activations=nn.tanh,
                activate_final=True,
            ),
            action_dim=2,
            init_final=0.05,
            std_parameterization="exp",
            std_min=1e-5,
            std_max=5.0,
            tanh_squash_distribution=True,
            name="actor",
        )
        return SACAgentHybridSingleArm.create(
            jax.random.PRNGKey(31),
            sample_observations,
            sample_actions,
            actor_def=actor_def,
            critic_def=_TinyContinuousCritic(name="critic"),
            grasp_critic_def=_TinyGraspCritic(name="grasp_critic"),
            temperature_def=GeqLagrangeMultiplier(
                init_value=0.1,
                constraint_shape=(),
                constraint_type="geq",
                name="temperature",
            ),
            actor_optimizer_kwargs={"learning_rate": 2e-2},
            critic_optimizer_kwargs={"learning_rate": 2e-2},
            grasp_critic_optimizer_kwargs={"learning_rate": 2e-2},
            temperature_optimizer_kwargs={"learning_rate": 2e-2},
            critic_ensemble_size=2,
            image_keys=("image",),
            augmentation_function=augmentation_function,
        )

    def _batch(self, *, packed_images=False):
        states = jnp.tile(jnp.eye(3, dtype=jnp.float32), (2, 1))
        continuous_actions = jnp.tile(
            jnp.array(
                [[0.6, -0.4], [-0.3, 0.5], [0.2, 0.1]],
                dtype=jnp.float32,
            ),
            (2, 1),
        )
        gripper_actions = jnp.tile(
            jnp.array([[-1.0], [0.0], [1.0]], dtype=jnp.float32),
            (2, 1),
        )
        image_stack = 2 if packed_images else 1
        observations = freeze(
            {
                "state": states,
                "image": jnp.zeros(
                    (6, image_stack, 2, 2, 1), dtype=jnp.float32
                ),
            }
        )
        next_observations = {"state": states}
        if not packed_images:
            next_observations["image"] = observations["image"]
        return freeze(
            {
                "observations": observations,
                "actions": jnp.concatenate(
                    [continuous_actions, gripper_actions], axis=-1
                ),
                "next_observations": freeze(next_observations),
                "rewards": jnp.zeros((6,), dtype=jnp.float32),
                "masks": jnp.ones((6,), dtype=jnp.float32),
                "grasp_penalty": jnp.zeros((6,), dtype=jnp.float32),
            }
        )

    def _losses(self, agent, batch):
        actor_loss, _ = agent.demo_policy_loss_fn(
            batch, agent.state.params, jax.random.PRNGKey(37)
        )
        grasp_loss, _ = agent.demo_grasp_critic_loss_fn(
            batch, agent.state.params, jax.random.PRNGKey(41)
        )
        return float(actor_loss), float(grasp_loss)

    def test_updates_only_actor_and_grasp_lowers_both_losses_and_syncs_targets(self):
        agent = self._new_agent()
        batch = self._batch()
        initial_actor_loss, initial_grasp_loss = self._losses(agent, batch)
        actor_key = _module_param_key(agent.state.params, "actor")
        critic_key = _module_param_key(agent.state.params, "critic")
        grasp_key = _module_param_key(agent.state.params, "grasp_critic")
        temperature_key = _module_param_key(agent.state.params, "temperature")
        critic_params_before = agent.state.params[critic_key]
        temperature_params_before = agent.state.params[temperature_key]
        critic_opt_state_before = agent.state.opt_states["critic"]
        temperature_opt_state_before = agent.state.opt_states["temperature"]
        target_params_before = agent.state.target_params

        for _ in range(30):
            agent, info = agent.update_demo_bc(batch)

        final_actor_loss, final_grasp_loss = self._losses(agent, batch)
        self.assertLess(final_actor_loss, initial_actor_loss)
        self.assertLess(final_grasp_loss, initial_grasp_loss)
        self.assertEqual(set(info), {"actor", "grasp_critic"})
        _assert_tree_exact_equal(
            self, agent.state.params[critic_key], critic_params_before
        )
        _assert_tree_exact_equal(
            self, agent.state.params[temperature_key], temperature_params_before
        )
        _assert_tree_exact_equal(
            self, agent.state.opt_states["critic"], critic_opt_state_before
        )
        _assert_tree_exact_equal(
            self,
            agent.state.opt_states["temperature"],
            temperature_opt_state_before,
        )
        _assert_tree_exact_equal(
            self, agent.state.target_params, target_params_before
        )

        actor_changed = any(
            not np.array_equal(np.asarray(after), np.asarray(before))
            for after, before in zip(
                jax.tree_util.tree_leaves(agent.state.params[actor_key]),
                jax.tree_util.tree_leaves(target_params_before[actor_key]),
            )
        )
        grasp_changed = any(
            not np.array_equal(np.asarray(after), np.asarray(before))
            for after, before in zip(
                jax.tree_util.tree_leaves(agent.state.params[grasp_key]),
                jax.tree_util.tree_leaves(target_params_before[grasp_key]),
            )
        )
        self.assertTrue(actor_changed)
        self.assertTrue(grasp_changed)

        synced_agent = agent.sync_target_networks()
        _assert_tree_exact_equal(
            self, synced_agent.state.target_params, synced_agent.state.params
        )

    def test_update_demo_bc_unpacks_before_using_normal_augmentation_path(self):
        augmentation_calls = []

        def augmentation_function(batch, rng):
            del rng
            augmentation_calls.append(
                (
                    "image" in batch["next_observations"],
                    batch["observations"]["image"].shape[1],
                    batch["next_observations"]["image"].shape[1],
                )
            )
            return batch

        agent = self._new_agent(augmentation_function=augmentation_function)
        with jax.disable_jit():
            _, info = agent.update_demo_bc(self._batch(packed_images=True))

        self.assertEqual(augmentation_calls, [(True, 1, 1)])
        self.assertEqual(set(info), {"actor", "grasp_critic"})


class HybridLauncherPolicyInitTest(unittest.TestCase):
    def test_policy_init_final_is_forwarded_only_when_explicit(self):
        sample_observations = freeze(
            {"image": jnp.zeros((1, 1, 2, 2, 1), dtype=jnp.float32)}
        )
        sample_actions = jnp.zeros((1, 3), dtype=jnp.float32)

        with mock.patch.object(
            launcher.SACAgentHybridSingleArm,
            "create_pixels",
            return_value=object(),
        ) as create_pixels:
            launcher.make_sac_pixel_agent_hybrid_single_arm(
                0, sample_observations, sample_actions
            )
            default_policy_kwargs = create_pixels.call_args.kwargs["policy_kwargs"]
            self.assertNotIn("init_final", default_policy_kwargs)

            launcher.make_sac_pixel_agent_hybrid_single_arm(
                0,
                sample_observations,
                sample_actions,
                policy_init_final=0.05,
            )
            configured_policy_kwargs = create_pixels.call_args.kwargs[
                "policy_kwargs"
            ]
            self.assertEqual(configured_policy_kwargs["init_final"], 0.05)


if __name__ == "__main__":
    unittest.main()
