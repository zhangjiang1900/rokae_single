import hashlib
import importlib.util
import json
import tempfile
import unittest
from pathlib import Path

import numpy as np


EVALUATOR_PATH = (
    Path(__file__).resolve().parents[2] / "examples/eval_bottle_policy_offline.py"
)


def _load_evaluator():
    if not EVALUATOR_PATH.is_file():
        raise AssertionError(f"offline evaluator is missing: {EVALUATOR_PATH}")
    spec = importlib.util.spec_from_file_location(
        "eval_bottle_policy_offline", EVALUATOR_PATH
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class EvalBottlePolicyOfflineTest(unittest.TestCase):
    def _episodes(self, module):
        expert_1 = np.asarray(
            [
                [0.0, 0, 0, 0, 0, 0, 1],
                [0.1, 0, 0, 0.1, 0, 0, 1],
                [0.2, 0, 0, 0.2, 0, 0, -1],
            ],
            dtype=np.float32,
        )
        policy_1 = np.asarray(
            [
                [0.0, 0, 0, 0, 0, 0, 1],
                [0.2, 0, 0, 0.2, 0, 0, 1],
                [0.4, 0, 0, 0.4, 0, 0, -1],
            ],
            dtype=np.float32,
        )
        # The episode boundary deliberately contains a huge sign change.  It
        # must never enter an adjacent-action smoothness metric.
        expert_2 = np.asarray(
            [
                [-0.9, 0, 0, 0, 0, 0, 1],
                [-0.8, 0, 0, 0, 0, 0, 1],
            ],
            dtype=np.float32,
        )
        policy_2 = expert_2.copy()
        sampled_1 = np.stack(
            [policy_1 - 0.03, policy_1 - 0.01, policy_1 + 0.01, policy_1 + 0.03]
        )
        sampled_2 = np.stack(
            [policy_2 - 0.03, policy_2 - 0.01, policy_2 + 0.01, policy_2 + 0.03]
        )
        sampled_1[..., 6] = policy_1[None, :, 6]
        sampled_2[..., 6] = policy_2[None, :, 6]
        return (
            module.EpisodeEvaluation(
                episode="ep1",
                expert_actions=expert_1,
                deterministic_actions=policy_1,
                sampled_actions=sampled_1,
                expert_q=np.asarray([[0.1, 0.2, 0.3], [0.2, 0.3, 0.4]]),
                policy_q=np.asarray([[0.3, 0.4, 0.5], [0.5, 0.6, 0.7]]),
            ),
            module.EpisodeEvaluation(
                episode="ep2",
                expert_actions=expert_2,
                deterministic_actions=policy_2,
                sampled_actions=sampled_2,
                expert_q=np.asarray([[0.1, 0.2], [0.2, 0.3]]),
                policy_q=np.asarray([[0.2, 0.3], [0.3, 0.4]]),
            ),
        )

    def test_metrics_decode_physical_scale_without_cross_episode_jumps(self):
        module = _load_evaluator()
        metrics = module.compute_policy_metrics(self._episodes(module))

        self.assertEqual(metrics["episodes"], 2)
        self.assertEqual(metrics["transitions"], 5)
        self.assertAlmostEqual(
            metrics["deterministic"]["translation_norm_mm"]["max"],
            27.0,
            places=5,
        )
        self.assertAlmostEqual(
            metrics["deterministic"]["rotation_norm_deg"]["max"],
            0.8,
            places=5,
        )
        # Within-episode jumps are 6 mm at most.  A mistaken cross-episode
        # calculation would include 39 mm between +0.4 and -0.9.
        self.assertAlmostEqual(
            metrics["deterministic"]["adjacent_translation_jump_mm"]["max"],
            6.0,
            places=5,
        )
        self.assertEqual(
            metrics["deterministic"]["adjacent_translation_jump_mm"]["count"],
            3,
        )
        self.assertGreater(
            metrics["deterministic"]["translation_direction_cosine"]["mean"],
            0.99,
        )
        self.assertEqual(metrics["deterministic"]["gripper_sign_accuracy"], 1.0)

    def test_metrics_report_sampled_std_and_critic_disagreement(self):
        module = _load_evaluator()
        metrics = module.compute_policy_metrics(self._episodes(module))

        self.assertGreater(metrics["sampled"]["continuous_std"]["mean"], 0.0)
        self.assertEqual(metrics["sampled"]["sample_count"], 4)
        self.assertAlmostEqual(
            metrics["sampled"]["translation_norm_mm"]["max"], 27.9, places=5
        )
        self.assertGreater(metrics["sampled"]["saturation_rate_ge_0_9"], 0.0)
        # Global transition-weighted mean: the ten ensemble values sum to 2.3.
        self.assertAlmostEqual(metrics["critic"]["expert_q_mean"], 0.23)
        self.assertAlmostEqual(metrics["critic"]["policy_q_mean"], 0.42)
        self.assertEqual(metrics["critic"]["policy_q_exceeds_expert_rate"], 1.0)
        self.assertGreater(metrics["critic"]["policy_ensemble_disagreement_mean"], 0.0)

    def test_thresholds_fail_closed_and_json_is_deterministic(self):
        module = _load_evaluator()
        metrics = module.compute_policy_metrics(self._episodes(module))
        passing = {
            "deterministic.continuous_abs_max": {"max": 0.91},
            "deterministic.saturation_rate_ge_0_9": {"max": 0.0},
            "deterministic.translation_norm_mm.p95": {"max": 30.0},
            "deterministic.gripper_sign_accuracy": {"min": 0.9},
        }
        result = module.evaluate_thresholds(metrics, passing)
        self.assertTrue(result["passed"])
        failing = {
            **passing,
            "deterministic.translation_norm_mm.max": {"max": 20.0},
        }
        failed = module.evaluate_thresholds(metrics, failing)
        self.assertFalse(failed["passed"])
        self.assertFalse(
            next(
                item["passed"]
                for item in failed["checks"]
                if item["metric"] == "deterministic.translation_norm_mm.max"
            )
        )

        report = module.build_evaluation_report(
            metrics,
            thresholds=passing,
            probe_fingerprint="a" * 64,
            policy_family="synthetic",
        )
        first = module.canonical_report_bytes(report)
        second = module.canonical_report_bytes(json.loads(first))
        self.assertEqual(first, second)
        self.assertNotIn(b"NaN", first)

    def test_probe_fingerprint_binds_content_inference_and_thresholds(self):
        module = _load_evaluator()
        entries = (
            {
                "episode": "ep1",
                "path": "demo/ep1.pkl",
                "sha256": "1" * 64,
                "transitions": 3,
            },
            {
                "episode": "ep2",
                "path": "demo/ep2.pkl",
                "sha256": "2" * 64,
                "transitions": 2,
            },
        )
        kwargs = {
            "manifest_sha256": "3" * 64,
            "split_sha256": "4" * 64,
            "entries": entries,
            "thresholds": {"x.y": {"max": 1.0}},
            "seed": 7,
            "sample_count": 8,
            "batch_size": 64,
        }
        baseline = module.probe_fingerprint(**kwargs)
        self.assertRegex(baseline, r"^[0-9a-f]{64}$")
        changed_entry = tuple(dict(item) for item in entries)
        changed_entry[0]["sha256"] = "9" * 64
        self.assertNotEqual(
            baseline, module.probe_fingerprint(**{**kwargs, "entries": changed_entry})
        )
        self.assertNotEqual(
            baseline,
            module.probe_fingerprint(**{**kwargs, "thresholds": {"x.y": {"max": 0.5}}}),
        )
        self.assertNotEqual(
            baseline, module.probe_fingerprint(**{**kwargs, "sample_count": 16})
        )

    def test_probe_loader_and_source_are_environment_free(self):
        module = _load_evaluator()
        source = EVALUATOR_PATH.read_text(encoding="utf-8")
        self.assertNotIn("CONFIG_MAPPING", source)
        self.assertNotIn("get_environment", source)
        self.assertNotIn("env.step", source)
        self.assertNotIn("rclpy", source)

        observation = {
            "state": np.zeros((1, 7), dtype=np.float32),
            "left": np.zeros((1, 128, 128, 3), dtype=np.uint8),
            "right": np.zeros((1, 128, 128, 3), dtype=np.uint8),
            "head": np.zeros((1, 128, 128, 3), dtype=np.uint8),
        }
        transition = {
            "observations": observation,
            "next_observations": observation,
            "actions": np.zeros(7, dtype=np.float32),
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "ep.pkl"
            with path.open("wb") as stream:
                import pickle

                pickle.dump([transition, transition], stream)
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            loaded = module.load_probe_episodes(
                (
                    {
                        "episode": "ep",
                        "path": path,
                        "sha256": digest,
                        "transitions": 2,
                    },
                )
            )
        self.assertEqual(len(loaded), 1)
        self.assertEqual(loaded[0].expert_actions.shape, (2, 7))
        self.assertEqual(set(loaded[0].observations), {"state", "left", "right"})
        self.assertEqual(loaded[0].observations["left"].shape, (2, 1, 128, 128, 3))

    def test_sac_candidate_adapter_evaluates_exact_params_without_rollout(self):
        module = _load_evaluator()

        class FakeState:
            def __init__(self, params):
                self.params = params

            def replace(self, **changes):
                return FakeState(changes.get("params", self.params))

        class FakeAgent:
            def __init__(self, params):
                self.state = FakeState(params)

            def replace(self, **changes):
                result = FakeAgent(self.state.params)
                result.state = changes.get("state", self.state)
                return result

            def sample_actions(self, observations, *, seed, argmax):
                del seed
                count = np.asarray(observations["state"]).shape[0]
                action = np.zeros((count, 7), dtype=np.float32)
                action[:, 0] = float(self.state.params["translation"])
                action[:, 6] = 1.0
                if not argmax:
                    action[:, 0] += 0.01
                return action

            def forward_critic(self, observations, actions, rng, *, train):
                del observations, rng, train
                values = np.sum(np.asarray(actions), axis=-1)
                return np.stack((values, values + 0.1), axis=0)

        observations = {
            "state": np.zeros((3, 1, 7), dtype=np.float32),
            "left": np.zeros((3, 1, 8, 8, 3), dtype=np.uint8),
            "right": np.zeros((3, 1, 8, 8, 3), dtype=np.uint8),
        }
        episode = module.EpisodeEvaluation(
            episode="heldout",
            observations=observations,
            expert_actions=np.asarray([[0.1, 0, 0, 0, 0, 0, 1]] * 3, dtype=np.float32),
        )
        report = module.evaluate_sac_candidate(
            FakeAgent({"translation": 0.9}),
            {"translation": 0.1},
            (episode,),
            thresholds={"deterministic.continuous_abs_max": {"max": 0.2}},
            probe_fingerprint="f" * 64,
            seed=3,
            sample_count=2,
            batch_size=2,
        )

        self.assertTrue(report["passed"])
        self.assertEqual(report["policy_family"], "sac_hybrid_single")
        self.assertAlmostEqual(
            report["metrics"]["deterministic"]["continuous_abs_max"], 0.1
        )
        self.assertTrue(report["metrics"]["critic"]["available"])

    def test_bc_candidate_adapter_uses_array_derived_agent_spec(self):
        module = _load_evaluator()

        class FakeState:
            def __init__(self, params):
                self.params = params

            def replace(self, **changes):
                return FakeState(changes.get("params", self.params))

        class FakeAgent:
            def __init__(self, params):
                self.state = FakeState(params)

            def replace(self, **changes):
                result = FakeAgent(self.state.params)
                result.state = changes.get("state", self.state)
                return result

            def sample_actions(self, observations, *, seed, argmax):
                del seed, argmax
                count = np.asarray(observations["state"]).shape[0]
                action = np.zeros((count, 7), dtype=np.float32)
                action[:, 0] = float(self.state.params["translation"])
                action[:, 6] = 1.0
                return action

        observations = {
            "state": np.zeros((2, 1, 7), dtype=np.float32),
            "left": np.zeros((2, 1, 8, 8, 3), dtype=np.uint8),
            "right": np.zeros((2, 1, 8, 8, 3), dtype=np.uint8),
        }
        episode = module.EpisodeEvaluation(
            episode="heldout",
            observations=observations,
            expert_actions=np.asarray([[0.1, 0, 0, 0, 0, 0, 1]] * 2, dtype=np.float32),
        )
        sample_observation, sample_action = module.probe_sample_spec((episode,))
        self.assertEqual(sample_observation["state"].shape, (1, 7))
        self.assertEqual(sample_observation["left"].shape, (1, 8, 8, 3))
        self.assertEqual(sample_action.shape, (7,))

        report = module.evaluate_bc_candidate(
            FakeAgent({"translation": 0.9}),
            {"translation": 0.1},
            (episode,),
            thresholds={"deterministic.continuous_abs_max": {"max": 0.2}},
            probe_fingerprint="e" * 64,
            seed=4,
            sample_count=2,
            batch_size=1,
        )
        self.assertTrue(report["passed"])
        self.assertEqual(report["policy_family"], "bc")
        self.assertFalse(report["metrics"]["critic"]["available"])


if __name__ == "__main__":
    unittest.main()
