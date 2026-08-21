import contextlib
import io
import pickle
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np


ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import replay_rl
import view_pkl


def _observation(x_m: float):
    state = np.asarray([[0.0, x_m, 0.0, 0.0, 0.0, 0.0, 0.0]], dtype=np.float32)
    return {
        "state": state,
        "head": np.zeros((1, 4, 4, 3), dtype=np.uint8),
        "left": np.zeros((1, 4, 4, 3), dtype=np.uint8),
        "right": np.zeros((1, 4, 4, 3), dtype=np.uint8),
    }


def _row(index: int, source: str):
    before_x = float(index * 10)
    after_x = float((index + 1) * 10)
    action = np.asarray([0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0], dtype=np.float32)
    return {
        "observations": _observation(before_x / 1000.0),
        "actions": action,
        "next_observations": _observation(after_x / 1000.0),
        "rewards": float(index == 1),
        "masks": float(index != 1),
        "dones": bool(index == 1),
        "grasp_penalty": np.float32(0.0),
        "infos": {
            "record_schema": "rokae_hilserl_online_trajectory",
            "record_schema_version": 1,
            "source_episode": "episode_000001",
            "source_alignment": "online_actor",
            "source_frame": index + 1,
            "next_source_frame": index + 2,
            "episode_step": index,
            "actor_step": 100 + index,
            "wall_time_ns": 1_000_000_000 + index * 33_000_000,
            "monotonic_time_ns": 2_000_000_000 + index * 33_000_000,
            "control_source": source,
            "intervened": source == "human_intervention",
            "policy_action_was_executed": source == "policy",
            "policy_proposed_action": np.full(7, -0.25, dtype=np.float32),
            "executed_action": action.copy(),
            "action_mode": "cartesian_armIn_command_delta_rotvec",
            "action_reference": "test actual action",
            "conversion_hz": 30.0,
            "ee_delta_scale_m": np.full(3, 0.02, dtype=np.float32),
            "ee_rotation_delta_scale_rad": np.deg2rad(25.0 / 30.0),
            "rotation_frame": "spatial_base",
            "observation_source": "test",
            "translation_component_clipped": False,
            "translation_command_feedback_gap_limited": False,
            "rotation_delta_clipped": False,
            "stage_events": [],
            "succeed": bool(index == 1),
            "action_trace": {
                "command_space": "cartesian",
                "cartesian_command_before_mm_deg": np.asarray(
                    [before_x, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32
                ),
                "cartesian_command_after_mm_deg": np.asarray(
                    [after_x, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32
                ),
                "cartesian_feedback_before_mm_deg": np.asarray(
                    [before_x, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32
                ),
                "cartesian_feedback_after_mm_deg": np.asarray(
                    [after_x, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32
                ),
                "gripper_command_before_raw": np.float32(0.0),
                "gripper_command_after_raw": np.float32(0.0),
            },
        },
    }


class OnlineTrajectoryToolsTest(unittest.TestCase):
    def test_viewer_accepts_policy_and_intervention_rows(self):
        rows = [_row(0, "policy"), _row(1, "human_intervention")]

        dataset = view_pkl.validate_rl_dataset(rows)

        self.assertEqual(dataset.kind, "online_trajectory")
        self.assertEqual(dataset.episode, "episode_000001")
        summary = "\n".join(view_pkl.rl_row_summary(dataset, 1))
        self.assertIn("control=human_intervention", summary)
        self.assertIn("policy proposed", summary)
        self.assertIn("actually executed", summary)
        self.assertIn("dc.armIn before", summary)

    def test_replayer_uses_recorded_absolute_commands_without_h5(self):
        rows = [_row(0, "policy"), _row(1, "human_intervention")]
        with tempfile.TemporaryDirectory() as tmp_dir:
            path = Path(tmp_dir) / "episode_trajectory.pkl"
            with path.open("wb") as handle:
                pickle.dump(rows, handle)

            trajectory = replay_rl.load_online_actor_trajectory(path, 30.0)

        self.assertEqual(trajectory.episode, "episode_000001")
        self.assertEqual(trajectory.cart_mm_deg.shape, (3, 6))
        np.testing.assert_allclose(
            trajectory.cart_mm_deg[:, 0], [0.0, 10.0, 20.0]
        )
        np.testing.assert_allclose(
            trajectory.translation_action_error_mm, 0.0, atol=1e-5
        )
        np.testing.assert_allclose(
            trajectory.angular_action_error_deg, 0.0, atol=1e-8
        )
        np.testing.assert_allclose(
            trajectory.command_translation_discontinuity_mm, 0.0
        )
        self.assertEqual(
            trajectory.control_sources, ("policy", "human_intervention")
        )

    def test_replayer_decodes_eef_action_against_absolute_command(self):
        row = _row(0, "human_intervention")
        info = row["infos"]
        info["record_schema_version"] = 3
        info["action_mode"] = "cartesian_armIn_command_eef_delta_rotvec"
        info["action_contract_version"] = 5
        info["cartesian_action_frame"] = "eef_body"
        info["rotation_frame"] = "eef_body"
        trace = info["action_trace"]
        trace["cartesian_command_before_mm_deg"] = np.asarray(
            [0.0, 0.0, 0.0, 0.0, 0.0, 90.0], dtype=np.float32
        )
        # EEF +x at base yaw=90 degrees is base +y.
        trace["cartesian_command_after_mm_deg"] = np.asarray(
            [0.0, 10.0, 0.0, 0.0, 0.0, 90.0], dtype=np.float32
        )
        with tempfile.TemporaryDirectory() as tmp_dir:
            path = Path(tmp_dir) / "eef_trajectory.pkl"
            with path.open("wb") as handle:
                pickle.dump([row], handle)

            trajectory = replay_rl.load_online_actor_trajectory(path, 30.0)

        self.assertEqual(trajectory.action_contract_version, 5)
        self.assertEqual(trajectory.cartesian_action_frame, "eef_body")
        np.testing.assert_allclose(
            trajectory.translation_action_error_mm, 0.0, atol=1e-5
        )
        np.testing.assert_allclose(
            trajectory.angular_action_error_deg, 0.0, atol=1e-8
        )

    def test_replayer_decodes_v6_large_eef_action_without_analysis_fallback(self):
        row = _row(0, "human_intervention")
        row["actions"] = np.asarray(
            [
                replay_rl.encode_cartesian_delta(
                    np.array([0.03]),
                    np.array([0.02]),
                    "signed_rational_v1",
                )[0],
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                -1.0,
            ],
            dtype=np.float32,
        )
        info = row["infos"]
        info["record_schema_version"] = 3
        info["action_mode"] = (
            "cartesian_armIn_command_eef_delta_rotvec"
        )
        info["action_contract_version"] = 6
        info["cartesian_action_frame"] = "eef_body"
        info["cartesian_action_normalization"] = "signed_rational_v1"
        info["rotation_frame"] = "eef_body"
        info["ee_rotation_delta_scale_rad"] = np.deg2rad(3.0)
        info["learner_replay_eligible"] = True
        info["intervention_action_out_of_contract"] = False
        trace = info["action_trace"]
        trace["cartesian_action_normalization"] = "signed_rational_v1"
        trace["cartesian_command_before_mm_deg"] = np.asarray(
            [0.0, 0.0, 0.0, 0.0, 0.0, 90.0],
            dtype=np.float32,
        )
        trace["cartesian_command_after_mm_deg"] = np.asarray(
            [0.0, 30.0, 0.0, 0.0, 0.0, 90.0],
            dtype=np.float32,
        )
        dataset = view_pkl.validate_rl_dataset([row])
        summary = "\n".join(view_pkl.rl_row_summary(dataset, 0))
        self.assertIn("normalization=signed_rational_v1", summary)
        self.assertIn("frame=eef_body", summary)
        self.assertIn("dx_mm=30.00000", summary)
        self.assertIn("decoded EEF/body rotation", summary)
        with tempfile.TemporaryDirectory() as tmp_dir:
            path = Path(tmp_dir) / "eef_v6_trajectory.pkl"
            with path.open("wb") as handle:
                pickle.dump([row], handle)

            trajectory = replay_rl.load_online_actor_trajectory(path, 30.0)

        self.assertEqual(trajectory.action_contract_version, 6)
        self.assertEqual(
            trajectory.cartesian_action_normalization,
            "signed_rational_v1",
        )
        self.assertEqual(trajectory.learner_replay_eligible, (True,))
        np.testing.assert_allclose(
            trajectory.translation_action_error_mm, 0.0, atol=1e-5
        )
        np.testing.assert_allclose(
            trajectory.angular_action_error_deg, 0.0, atol=1e-8
        )

    def test_replayer_audits_analysis_only_eef_intervention_with_unclipped_action(self):
        row = _row(0, "human_intervention")
        row["actions"] = np.asarray(
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0],
            dtype=np.float32,
        )
        info = row["infos"]
        info["record_schema_version"] = 3
        info["action_mode"] = (
            "cartesian_armIn_command_eef_delta_rotvec"
        )
        info["action_contract_version"] = 5
        info["cartesian_action_frame"] = "eef_body"
        info["rotation_frame"] = "eef_body"
        info["learner_replay_eligible"] = False
        info["skip_replay_reason"] = (
            "intervention_action_out_of_contract"
        )
        info["intervention_action_out_of_contract"] = True
        info["intervention_action_unclipped"] = np.asarray(
            [1.5, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0],
            dtype=np.float32,
        )
        trace = info["action_trace"]
        trace["cartesian_command_before_mm_deg"] = np.asarray(
            [0.0, 0.0, 0.0, 0.0, 0.0, 90.0],
            dtype=np.float32,
        )
        trace["cartesian_command_after_mm_deg"] = np.asarray(
            [0.0, 30.0, 0.0, 0.0, 0.0, 90.0],
            dtype=np.float32,
        )
        with tempfile.TemporaryDirectory() as tmp_dir:
            path = Path(tmp_dir) / "eef_analysis_only.pkl"
            with path.open("wb") as handle:
                pickle.dump([row], handle)

            trajectory = replay_rl.load_online_actor_trajectory(
                path, 30.0
            )

        self.assertEqual(
            trajectory.learner_replay_eligible, (False,)
        )
        self.assertEqual(trajectory.action_contract_version, 5)
        self.assertEqual(trajectory.cartesian_action_frame, "eef_body")
        np.testing.assert_allclose(
            trajectory.translation_action_error_mm, 0.0, atol=1e-5
        )
        np.testing.assert_allclose(
            trajectory.angular_action_error_deg, 0.0, atol=1e-8
        )

    def test_replay_cli_audits_online_file_without_ros_or_h5(self):
        rows = [_row(0, "policy"), _row(1, "human_intervention")]
        with tempfile.TemporaryDirectory() as tmp_dir:
            path = Path(tmp_dir) / "episode_trajectory.pkl"
            with path.open("wb") as handle:
                pickle.dump(rows, handle)
            output = io.StringIO()
            with contextlib.redirect_stdout(output):
                status = replay_rl.main([str(path)])

        self.assertEqual(status, 0)
        text = output.getvalue()
        self.assertIn("ONLINE ACTOR TRAJECTORY", text)
        self.assertIn("No ROS service was called", text)
        self.assertIn("human_intervention", text)


if __name__ == "__main__":
    unittest.main()
