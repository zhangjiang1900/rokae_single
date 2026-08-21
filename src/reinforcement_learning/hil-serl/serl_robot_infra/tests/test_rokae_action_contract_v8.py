import importlib.util
import math
import pathlib
import sys
import types
import unittest
from unittest import mock

import numpy as np


HIL_SERL_ROOT = pathlib.Path(__file__).resolve().parents[2]
for _path in (
    HIL_SERL_ROOT / "serl_robot_infra",
    HIL_SERL_ROOT / "examples",
):
    if str(_path) not in sys.path:
        sys.path.insert(0, str(_path))

from experiments.bottle_insertion import action_contract


_NORMALIZATION_PATH = (
    HIL_SERL_ROOT
    / "serl_robot_infra"
    / "rokae_env"
    / "rokae_action_normalization.py"
)
_NORMALIZATION_SPEC = importlib.util.spec_from_file_location(
    "_rokae_action_normalization_contract_test", _NORMALIZATION_PATH
)
normalization = importlib.util.module_from_spec(_NORMALIZATION_SPEC)
_NORMALIZATION_SPEC.loader.exec_module(normalization)


CUBE_TO_BALL_V1 = "cube_to_ball_v1"


class CubeToBallNormalizationTest(unittest.TestCase):
    def test_mode_is_supported(self):
        self.assertIn(CUBE_TO_BALL_V1, normalization.SUPPORTED_NORMALIZATIONS)

    def test_zero_maps_to_zero_for_single_and_batched_vectors(self):
        for values in (np.zeros(3), np.zeros((2, 4, 3))):
            with self.subTest(shape=values.shape, direction="decode"):
                np.testing.assert_array_equal(
                    normalization.decode_action(values, 0.03, CUBE_TO_BALL_V1),
                    values,
                )
            with self.subTest(shape=values.shape, direction="encode"):
                np.testing.assert_array_equal(
                    normalization.encode_delta(values, 0.03, CUBE_TO_BALL_V1),
                    values,
                )

    def test_axes_and_cube_corner_decode_to_expected_ball_radii(self):
        maximum = 0.03
        cases = (
            (np.array([1.0, 0.0, 0.0]), np.array([maximum, 0.0, 0.0])),
            (np.array([0.0, -0.5, 0.0]), np.array([0.0, -0.5 * maximum, 0.0])),
            (
                np.array([1.0, 1.0, 1.0]),
                np.full(3, maximum / math.sqrt(3.0)),
            ),
        )
        for action, expected in cases:
            with self.subTest(action=action):
                delta = normalization.decode_action(
                    action, maximum, CUBE_TO_BALL_V1
                )
                np.testing.assert_allclose(delta, expected, atol=1e-15)
                np.testing.assert_allclose(
                    normalization.encode_delta(
                        delta, maximum, CUBE_TO_BALL_V1
                    ),
                    action,
                    atol=1e-14,
                )

        corner_delta = normalization.decode_action(
            np.ones(3), maximum, CUBE_TO_BALL_V1
        )
        self.assertAlmostEqual(np.linalg.norm(corner_delta), maximum, places=14)

    def test_exact_closed_cube_and_ball_boundaries_are_accepted(self):
        maximum = 0.03
        cube_boundary = np.array(
            [[1.0, -1.0, 1.0], [-1.0, 0.25, 0.5]], dtype=np.float64
        )
        physical = normalization.decode_action(
            cube_boundary, maximum, CUBE_TO_BALL_V1
        )
        self.assertTrue(np.all(np.linalg.norm(physical, axis=-1) <= maximum))
        np.testing.assert_allclose(
            normalization.encode_delta(
                physical, maximum, CUBE_TO_BALL_V1
            ),
            cube_boundary,
            atol=1e-14,
        )

        ball_boundary = np.array([maximum, 0.0, 0.0], dtype=np.float64)
        encoded = normalization.encode_delta(
            ball_boundary, maximum, CUBE_TO_BALL_V1
        )
        self.assertAlmostEqual(np.max(np.abs(encoded)), 1.0, places=14)
        np.testing.assert_allclose(
            normalization.decode_action(encoded, maximum, CUBE_TO_BALL_V1),
            ball_boundary,
            atol=1e-14,
        )

    def test_random_batched_round_trips_preserve_values_and_direction(self):
        rng = np.random.default_rng(20260817)
        maximum = 0.03
        actions = rng.uniform(-1.0, 1.0, size=(7, 11, 3))

        physical = normalization.decode_action(
            actions, maximum, CUBE_TO_BALL_V1
        )
        reconstructed_actions = normalization.encode_delta(
            physical, maximum, CUBE_TO_BALL_V1
        )
        np.testing.assert_allclose(reconstructed_actions, actions, atol=2e-14)

        action_directions = actions / np.linalg.norm(
            actions, axis=-1, keepdims=True
        )
        physical_directions = physical / np.linalg.norm(
            physical, axis=-1, keepdims=True
        )
        np.testing.assert_allclose(
            physical_directions, action_directions, atol=2e-14
        )

        directions = rng.normal(size=(5, 13, 3))
        directions /= np.linalg.norm(directions, axis=-1, keepdims=True)
        radii = rng.uniform(0.0, maximum, size=(5, 13, 1))
        deltas = directions * radii
        reconstructed_deltas = normalization.decode_action(
            normalization.encode_delta(
                deltas, maximum, CUBE_TO_BALL_V1
            ),
            maximum,
            CUBE_TO_BALL_V1,
        )
        np.testing.assert_allclose(reconstructed_deltas, deltas, atol=2e-14)

    def test_large_finite_maximum_corner_round_trip_is_stable(self):
        maximum = 1e300
        action = np.array([1.0, -1.0, 1.0])

        delta = normalization.decode_action(
            action, maximum, CUBE_TO_BALL_V1
        )

        self.assertTrue(np.all(np.isfinite(delta)))
        self.assertGreater(np.max(np.abs(delta)), 0.0)
        np.testing.assert_allclose(
            normalization.encode_delta(delta, maximum, CUBE_TO_BALL_V1),
            action,
            rtol=2e-15,
            atol=0.0,
        )

    def test_tiny_nonzero_action_decodes_to_representable_radius(self):
        maximum = 1e100
        action = np.array([1e-200, -5e-201, 2.5e-201])

        delta = normalization.decode_action(
            action, maximum, CUBE_TO_BALL_V1
        )

        self.assertTrue(np.all(np.isfinite(delta)))
        self.assertGreater(np.max(np.abs(delta)), 0.0)
        self.assertAlmostEqual(
            math.hypot(*delta) / 1e-100,
            1.0,
            places=14,
        )
        np.testing.assert_allclose(
            normalization.encode_delta(delta, maximum, CUBE_TO_BALL_V1),
            action,
            rtol=2e-15,
            atol=0.0,
        )

    def test_tiny_finite_maximum_round_trip_and_boundary_are_stable(self):
        maximum = 1e-300
        action = np.array([1.0, 1.0, -1.0])

        delta = normalization.decode_action(
            action, maximum, CUBE_TO_BALL_V1
        )

        self.assertTrue(np.all(np.isfinite(delta)))
        self.assertGreater(np.max(np.abs(delta)), 0.0)
        np.testing.assert_allclose(
            normalization.encode_delta(delta, maximum, CUBE_TO_BALL_V1),
            action,
            rtol=2e-15,
            atol=0.0,
        )
        with self.assertRaisesRegex(ValueError, r"outside.*ball"):
            normalization.encode_delta(
                np.array([np.nextafter(maximum, math.inf), 0.0, 0.0]),
                maximum,
                CUBE_TO_BALL_V1,
            )

    def test_wrong_vector_shapes_are_rejected(self):
        wrong_shapes = (
            np.array(0.0),
            np.zeros(2),
            np.zeros(4),
            np.zeros((3, 1)),
            np.zeros((2, 3, 2)),
        )
        for operation in (
            normalization.encode_delta,
            normalization.decode_action,
        ):
            for values in wrong_shapes:
                with self.subTest(operation=operation.__name__, shape=values.shape):
                    with self.assertRaisesRegex(ValueError, r"shape.*\.\.\., 3"):
                        operation(values, 0.03, CUBE_TO_BALL_V1)

    def test_non_finite_vectors_are_rejected(self):
        for invalid in (math.nan, math.inf, -math.inf):
            values = np.array([invalid, 0.0, 0.0])
            for operation in (
                normalization.encode_delta,
                normalization.decode_action,
            ):
                with self.subTest(operation=operation.__name__, invalid=invalid):
                    with self.assertRaisesRegex(ValueError, "finite"):
                        operation(values, 0.03, CUBE_TO_BALL_V1)

    def test_maximum_must_be_a_finite_positive_scalar(self):
        invalid_maxima = (
            0.0,
            -0.03,
            math.nan,
            math.inf,
            np.array([0.03]),
            np.array([0.03, 0.03, 0.03]),
            True,
        )
        for operation in (
            normalization.encode_delta,
            normalization.decode_action,
        ):
            for maximum in invalid_maxima:
                with self.subTest(operation=operation.__name__, maximum=maximum):
                    with self.assertRaisesRegex(
                        (ValueError, TypeError), "maximum|scalar"
                    ):
                        operation(np.zeros(3), maximum, CUBE_TO_BALL_V1)

    def test_decode_rejects_values_outside_closed_cube_without_clipping(self):
        for action in (
            np.array([1.0 + 1e-12, 0.0, 0.0]),
            np.array([0.0, -1.0 - 1e-12, 0.0]),
        ):
            with self.subTest(action=action):
                with self.assertRaisesRegex(ValueError, r"outside.*cube"):
                    normalization.decode_action(
                        action, 0.03, CUBE_TO_BALL_V1
                    )

    def test_encode_rejects_values_outside_closed_ball_without_clipping(self):
        for delta in (
            np.array([np.nextafter(0.03, math.inf), 0.0, 0.0]),
            np.array([0.030001, 0.0, 0.0]),
            np.array([-0.030001, 0.0, 0.0]),
            np.array([0.02, 0.02, 0.02]),
        ):
            with self.subTest(delta=delta):
                with self.assertRaisesRegex(ValueError, r"outside.*ball"):
                    normalization.encode_delta(
                        delta, 0.03, CUBE_TO_BALL_V1
                    )


class LegacyNormalizationRegressionTest(unittest.TestCase):
    def test_linear_scale_mode_keeps_elementwise_broadcast_behavior(self):
        delta = np.array([[0.02, -0.04], [0.01, 0.08]])
        scale = np.array([0.02, 0.04])
        action = normalization.encode_delta(
            delta, scale, normalization.LINEAR_SCALE_CLIP_V1
        )
        np.testing.assert_allclose(action, [[1.0, -1.0], [0.5, 2.0]])
        np.testing.assert_allclose(
            normalization.decode_action(
                action, scale, normalization.LINEAR_SCALE_CLIP_V1
            ),
            delta,
        )

    def test_signed_rational_mode_keeps_unbounded_legacy_round_trip(self):
        delta = np.array([0.1339, -0.031, math.radians(55.8)])
        scale = np.array([0.02, 0.02, math.radians(3.0)])
        action = normalization.encode_delta(
            delta, scale, normalization.SIGNED_RATIONAL_V1
        )
        self.assertTrue(np.all(np.abs(action) < 1.0))
        np.testing.assert_allclose(
            normalization.decode_action(
                action, scale, normalization.SIGNED_RATIONAL_V1
            ),
            delta,
            atol=1e-12,
        )

        boundary = normalization.decode_action(
            np.array([1.0, -1.0]),
            2.0,
            normalization.SIGNED_RATIONAL_V1,
        )
        outside = normalization.decode_action(
            np.array([1.5, -1.5]),
            2.0,
            normalization.SIGNED_RATIONAL_V1,
        )
        self.assertTrue(np.all(np.isfinite(boundary)))
        np.testing.assert_array_equal(outside, boundary)


class BottleV8ContractConstantsTest(unittest.TestCase):
    @staticmethod
    def _load_config_with_lightweight_dependencies():
        fake_gym = types.ModuleType("gymnasium")
        fake_gym.wrappers = types.SimpleNamespace(
            FilterObservation=lambda env, filter_keys: (env, filter_keys)
        )

        fake_rokae_package = types.ModuleType("experiments.rokae_grasp")
        fake_rokae_package.__path__ = []
        fake_rokae_config = types.ModuleType("experiments.rokae_grasp.config")

        class FakeEnvConfig:
            CAMERAS = {"head": object(), "left": object(), "right": object()}

        class FakeTrainConfig:
            discount = 0.97
            classifier_keys = []

            def get_environment(self, **_kwargs):
                raise AssertionError("config contract test must not create an env")

        fake_rokae_config.EnvConfig = FakeEnvConfig
        fake_rokae_config.TrainConfig = FakeTrainConfig
        fake_rokae_package.config = fake_rokae_config

        config_path = (
            HIL_SERL_ROOT
            / "examples"
            / "experiments"
            / "bottle_insertion"
            / "config.py"
        )
        spec = importlib.util.spec_from_file_location(
            "_bottle_v8_config_contract_test", config_path
        )
        module = importlib.util.module_from_spec(spec)
        with mock.patch.dict(
            sys.modules,
            {
                "gymnasium": fake_gym,
                "experiments.rokae_grasp": fake_rokae_package,
                "experiments.rokae_grasp.config": fake_rokae_config,
            },
        ):
            spec.loader.exec_module(module)
        return module

    def test_dependency_free_contract_declares_v8_max_norm_semantics(self):
        self.assertEqual(action_contract.ACTION_CONTRACT_VERSION, 8)
        self.assertEqual(
            action_contract.CARTESIAN_ACTION_NORMALIZATION,
            CUBE_TO_BALL_V1,
        )
        self.assertEqual(action_contract.CARTESIAN_ACTION_FRAME, "eef_body")
        self.assertAlmostEqual(action_contract.CONTROL_PERIOD_S, 0.1)
        self.assertEqual(action_contract.CONTROL_HZ, 10)
        self.assertAlmostEqual(
            action_contract.EE_TRANSLATION_MAX_NORM_M, 0.03
        )
        self.assertAlmostEqual(
            action_contract.EE_ROTATION_MAX_NORM_RAD,
            math.radians(2.0),
        )

    def test_bottle_config_uses_v8_caps_discount_and_camera_order(self):
        bottle_config = self._load_config_with_lightweight_dependencies()
        env_config = bottle_config.EnvConfig()
        train_config = bottle_config.TrainConfig()

        self.assertEqual(env_config.ACTION_CONTRACT_VERSION, 8)
        self.assertEqual(
            env_config.CARTESIAN_ACTION_NORMALIZATION, CUBE_TO_BALL_V1
        )
        self.assertEqual(env_config.CARTESIAN_ACTION_FRAME, "eef_body")
        self.assertAlmostEqual(env_config.EE_TRANSLATION_MAX_NORM_M, 0.03)
        self.assertAlmostEqual(
            env_config.EE_ROTATION_MAX_NORM_RAD, math.radians(2.0)
        )
        self.assertAlmostEqual(env_config.POLICY_MAX_LINEAR_SPEED_M_S, 0.30)
        self.assertAlmostEqual(
            env_config.POLICY_MAX_LINEAR_SPEED_M_S / env_config.HZ,
            env_config.EE_TRANSLATION_MAX_NORM_M,
        )
        self.assertAlmostEqual(
            env_config.EE_MAX_ROT_STEP_RAD,
            env_config.EE_ROTATION_MAX_NORM_RAD,
        )
        self.assertAlmostEqual(env_config.POLICY_MAX_ROTATION_SPEED_DEG_S, 20.0)
        self.assertAlmostEqual(train_config.discount, 0.97)
        self.assertEqual(bottle_config.POLICY_CAMERA_KEYS, ("left", "right"))
        self.assertNotIn("EE_DELTA_SCALE_M", bottle_config.EnvConfig.__dict__)
        self.assertNotIn(
            "EE_ROT_DELTA_SCALE_RAD", bottle_config.EnvConfig.__dict__
        )


if __name__ == "__main__":
    unittest.main()
