import contextlib
import copy
import io
import json
import os
import pickle
import runpy
import sys
import tempfile
import types
import unittest
from pathlib import Path
from unittest import mock

import cv2
import h5py
import numpy as np

import rl_data_reward_classifer as converter
import rl_mark
import replay_rl


TEST_STAGES = (
    ("grasp", "action1", "grasp object"),
    ("place", "action2", "place object"),
)
ORIGINAL_STAGES = rl_mark.STAGES


def setUpModule():
    # Most converter regression cases use the historical two-stage bottle
    # annotation, independently of the operator's current rl_mark.py setup.
    rl_mark.STAGES = TEST_STAGES


def tearDownModule():
    rl_mark.STAGES = ORIGINAL_STAGES


def _jpeg(camera_index: int, frame_index: int) -> np.ndarray:
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    image[..., camera_index] = np.uint8(30 + frame_index * 5)
    cv2.putText(
        image,
        f"cam={camera_index} frame={frame_index}",
        (30, 240),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.8,
        (255, 255, 255),
        2,
        cv2.LINE_AA,
    )
    ok, encoded = cv2.imencode(".jpg", image)
    if not ok:
        raise RuntimeError("test JPEG encoding failed")
    return encoded.reshape(-1)


def make_episode(root: Path, name: str, alignment: str, frames: int, fps: float):
    episode_dir = root / name
    episode_dir.mkdir(parents=True)
    h5_path = episode_dir / f"{name}_{alignment}.h5"
    timestamps = np.rint(np.arange(frames) * (1e9 / fps)).astype(np.int64)
    with h5py.File(h5_path, "w") as hf:
        hf.create_dataset("timestamp", data=timestamps)
        variable_uint8 = h5py.vlen_dtype(np.dtype("uint8"))
        for camera_index, camera in enumerate(rl_mark.CAMERAS):
            group = hf.require_group(f"cameras/{camera}/color")
            data = group.create_dataset("data", shape=(frames,), dtype=variable_uint8)
            for frame_index in range(frames):
                data[frame_index] = _jpeg(camera_index, frame_index)
            group.create_dataset("timestamp", data=timestamps)
            group.create_dataset("source_timestamp", data=timestamps)

        t = np.arange(frames, dtype=np.float32)[:, None]
        joints = t * 0.001 + np.arange(7, dtype=np.float32)[None, :] * 0.01
        hf.create_dataset("joints/state/arm/position", data=joints)
        hf.create_dataset("joints/action/arm/position", data=joints + 0.001)
        hf.create_dataset("joints/state/arm/velocity", data=np.zeros_like(joints))
        hf.create_dataset("joints/state/arm/torque", data=np.zeros_like(joints))
        gripper_state = (t >= frames // 3).astype(np.float32)
        hf.create_dataset("joints/state/effector/position", data=gripper_state)
        hf.create_dataset("joints/action/effector/position", data=gripper_state)
        end_position = np.column_stack(
            (
                0.4 + np.arange(frames) * 0.001,
                np.full(frames, 0.1),
                0.2 + np.arange(frames) * 0.002,
            )
        ).astype(np.float32)
        # H5 stores wxyz. Use a small spatial z rotation on every frame so the
        # converter test exercises the 7D rotation-vector action contract.
        angle = np.arange(frames, dtype=np.float64) * 0.005
        orientation = np.column_stack(
            (
                np.cos(angle / 2.0),
                np.zeros(frames),
                np.zeros(frames),
                np.sin(angle / 2.0),
            )
        ).astype(np.float32)
        hf.create_dataset("joints/state/end/position", data=end_position)
        hf.create_dataset("joints/state/end/orientation", data=orientation)
        command_position = np.column_stack(
            (
                0.45 + np.arange(frames) * 0.004,
                np.full(frames, -0.02),
                0.31 + np.arange(frames) * 0.003,
            )
        ).astype(np.float32)
        command_angle = np.arange(frames, dtype=np.float64) * 0.007
        command_orientation = np.column_stack(
            (
                np.cos(command_angle / 2.0),
                np.zeros(frames),
                np.zeros(frames),
                np.sin(command_angle / 2.0),
            )
        ).astype(np.float32)
        hf.create_dataset("joints/action/end/position", data=command_position)
        hf.create_dataset("joints/action/end/orientation", data=command_orientation)
        hf.create_dataset(
            "metadata.json",
            data=json.dumps(
                {
                    "time_align_info": {
                        "mode": alignment,
                        "fps": fps,
                        "frame_count": frames,
                    }
                }
            ),
        )
    source = rl_mark.EpisodeSource(name, episode_dir, h5_path, alignment)
    summary = rl_mark.inspect_h5_source(source)
    return source, summary, timestamps


def write_annotation(
    source: rl_mark.EpisodeSource,
    summary: rl_mark.H5Summary,
    timestamps: np.ndarray,
    grasp=(4, 6),
    place=(9, 11),
):
    value = rl_mark.build_annotation(
        source,
        summary,
        {"grasp": grasp, "place": place},
        timestamps,
    )
    rl_mark.atomic_write_json(rl_mark.annotation_path(source), value)
    return value


def make_crop_config(
    source: rl_mark.EpisodeSource,
    summary: rl_mark.H5Summary,
    *,
    classifier_camera: str = "left",
):
    return rl_mark.build_crop_config(
        source,
        summary,
        frame_number=1,
        image_shapes={camera: (480, 640) for camera in rl_mark.CAMERAS},
        rectangles={
            "head": (0, 0, 480, 640),
            "left": (40, 80, 360, 480),
            "right": (20, 60, 400, 500),
        },
        classifier_camera=classifier_camera,
    )


class RLMarkSchemaTest(unittest.TestCase):
    def test_stage_configuration_supports_one_or_many_stages(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, summary, timestamps = make_episode(
                Path(tmp), "10_00_00", "align_camera", 20, 30.0
            )

            one_stage = (("grasp", "action1", "grasp object"),)
            with mock.patch.object(rl_mark, "STAGES", one_stage):
                value = rl_mark.build_annotation(
                    source,
                    summary,
                    {"grasp": (4, 8)},
                    timestamps,
                )
                self.assertEqual(
                    rl_mark.validate_annotation(value, source, summary),
                    {"grasp": (4, 8)},
                )
                self.assertEqual(
                    [action["stage"] for action in value["actions"]],
                    ["grasp"],
                )

            three_stages = (
                ("approach", "action1", "approach object"),
                ("grasp", "action2", "grasp object"),
                ("place", "action3", "place object"),
            )
            ranges = {
                "approach": (2, 4),
                "grasp": (6, 9),
                "place": (12, 16),
            }
            with mock.patch.object(rl_mark, "STAGES", three_stages):
                value = rl_mark.build_annotation(
                    source, summary, ranges, timestamps
                )
                self.assertEqual(
                    rl_mark.validate_annotation(value, source, summary),
                    ranges,
                )
                overlap = dict(ranges)
                overlap["place"] = (9, 16)
                value = rl_mark.build_annotation(
                    source, summary, overlap, timestamps
                )
                with self.assertRaisesRegex(
                    rl_mark.AnnotationError,
                    "grasp window must end before stable place",
                ):
                    rl_mark.validate_annotation(value, source, summary)

    def test_discovery_is_alignment_specific_and_annotation_is_one_based(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            camera, camera_summary, camera_ts = make_episode(
                root, "10_00_00", "align_camera", 12, 30.0
            )
            joint, _, _ = make_episode(root, "10_00_01", "align_joint", 20, 50.0)

            camera_sources = rl_mark.discover_episode_sources(root, "align_camera")
            joint_sources = rl_mark.discover_episode_sources(root, "align_joint")
            annotation = write_annotation(camera, camera_summary, camera_ts)

            self.assertEqual([item.episode for item in camera_sources], ["10_00_00"])
            self.assertEqual([item.episode for item in joint_sources], ["10_00_01"])
            self.assertEqual(annotation["frame_index_base"], 1)
            self.assertEqual(annotation["range_semantics"], "stable_stage_positive_window")
            self.assertEqual(annotation["source"]["alignment"], "align_camera")
            self.assertEqual(annotation["actions"][0]["start_frame"], 4)
            self.assertEqual(annotation["actions"][1]["end_frame"], 11)
            self.assertEqual(
                rl_mark.validate_annotation(annotation, camera, camera_summary),
                {"grasp": (4, 6), "place": (9, 11)},
            )
            self.assertEqual(rl_mark.alignment_from_filename(joint.h5_path), "align_joint")

    def test_annotation_rejects_overlap_and_source_mismatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            source, summary, timestamps = make_episode(
                Path(tmp), "10_00_00", "align_camera", 12, 30.0
            )
            overlap = rl_mark.build_annotation(
                source,
                summary,
                {"grasp": (4, 9), "place": (9, 11)},
                timestamps,
            )
            with self.assertRaisesRegex(rl_mark.AnnotationError, "must end before"):
                rl_mark.validate_annotation(overlap, source, summary)

            mismatch = rl_mark.build_annotation(
                source,
                summary,
                {"grasp": (4, 6), "place": (9, 11)},
                timestamps,
            )
            mismatch["source"]["frame_count"] = 99
            with self.assertRaisesRegex(rl_mark.AnnotationError, "frame_count mismatch"):
                rl_mark.validate_annotation(mismatch, source, summary)

    def test_crop_schema_round_trip_and_bounds_validation(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source, summary, _ = make_episode(
                root, "10_00_00", "align_camera", 12, 30.0
            )
            config = make_crop_config(source, summary)
            path = rl_mark.crop_config_path(root)
            rl_mark.atomic_write_json(path, config)
            loaded = rl_mark.load_crop_config(path)
            crops, classifier_camera = rl_mark.validate_crop_config(loaded)

            self.assertEqual(classifier_camera, "left")
            self.assertEqual(crops["head"].mode, "full_frame")
            self.assertEqual(crops["left"].rectangle, (40, 80, 360, 480))
            self.assertEqual(config["source"]["frame"], 1)
            self.assertEqual(config["output"]["width"], 128)
            self.assertEqual(
                converter.validate_crop_provenance(root, loaded, crops), source
            )

            invalid = json.loads(json.dumps(config))
            invalid["cameras"]["right"]["left"] = 200
            with self.assertRaisesRegex(rl_mark.AnnotationError, "exceeds"):
                rl_mark.validate_crop_config(invalid)

            invalid_mode = json.loads(json.dumps(config))
            invalid_mode["cameras"]["head"]["mode"] = "roi"
            with self.assertRaisesRegex(rl_mark.AnnotationError, "mode does not match"):
                rl_mark.validate_crop_config(invalid_mode)

            stale = json.loads(json.dumps(config))
            stale["source"]["frame_count"] = 99
            stale_crops, _ = rl_mark.validate_crop_config(stale)
            with self.assertRaisesRegex(converter.ConversionError, "has 12 frames"):
                converter.validate_crop_provenance(root, stale, stale_crops)

    def test_decode_policy_image_applies_configured_roi(self):
        encoded = _jpeg(camera_index=1, frame_index=3)
        crop = rl_mark.CameraCrop(
            top=40,
            left=80,
            height=360,
            width=480,
            source_height=480,
            source_width=640,
            mode="roi",
        )
        actual = converter.decode_policy_image(encoded, "left", crop)
        decoded = cv2.imdecode(np.asarray(encoded, dtype=np.uint8), cv2.IMREAD_COLOR)
        expected = cv2.resize(
            decoded[40:400, 80:560],
            (128, 128),
            interpolation=cv2.INTER_AREA,
        )
        self.assertEqual(actual.shape, (128, 128, 3))
        np.testing.assert_array_equal(actual, expected)


class RLDataConversionTest(unittest.TestCase):
    def test_converter_uses_bottle_action_contract(self):
        from experiments.bottle_insertion import action_contract
        from experiments.bottle_insertion.config import (
            EnvConfig as BottleEnvConfig,
            TrainConfig as BottleTrainConfig,
            reward_gripper_requirements,
        )

        self.assertEqual(converter.DEMO_HZ, float(action_contract.CONTROL_HZ))
        self.assertEqual(converter.CLASSIFIER_HZ, 10.0)
        parser = converter.build_arg_parser()
        classifier_action = next(
            action for action in parser._actions
            if action.dest == "classifier_hz"
        )
        self.assertEqual(classifier_action.default, converter.CLASSIFIER_HZ)
        np.testing.assert_allclose(
            converter.EE_DELTA_SCALE_M,
            action_contract.EE_DELTA_SCALE_M,
        )
        self.assertEqual(
            converter.EE_ROT_DELTA_SCALE_RAD,
            action_contract.EE_ROT_DELTA_SCALE_RAD,
        )
        self.assertEqual(
            converter.EE_MAX_ROT_STEP_RAD,
            action_contract.EE_MAX_ROT_STEP_RAD,
        )
        self.assertEqual(converter.MANIFEST_VERSION, 8)
        self.assertEqual(
            converter.ACTION_CONTRACT_VERSION,
            action_contract.ACTION_CONTRACT_VERSION,
        )
        self.assertEqual(action_contract.ACTION_CONTRACT_VERSION, 7)
        self.assertEqual(action_contract.CONTROL_HZ, 10)
        self.assertAlmostEqual(action_contract.CONTROL_PERIOD_S, 0.1)
        self.assertEqual(action_contract.CARTESIAN_ACTION_FRAME, "eef_body")
        self.assertEqual(
            action_contract.CARTESIAN_ACTION_NORMALIZATION,
            "signed_rational_v1",
        )
        self.assertEqual(
            BottleEnvConfig.EE_ROT_DELTA_SCALE_RAD,
            action_contract.EE_ROT_DELTA_SCALE_RAD,
        )
        self.assertAlmostEqual(
            np.degrees(BottleEnvConfig.EE_ROT_DELTA_SCALE_RAD),
            3.0,
        )
        self.assertAlmostEqual(
            np.degrees(BottleEnvConfig.EE_MAX_ROT_STEP_RAD)
            * BottleEnvConfig.HZ,
            10.0,
        )
        self.assertEqual(BottleTrainConfig.annotation_reward_action, "action1")
        self.assertEqual(BottleTrainConfig.annotation_reward_stage, "grasp")
        self.assertEqual(BottleTrainConfig.reward_gripper_state, 1)
        self.assertFalse(BottleTrainConfig.reward_requires_gripper_open)
        self.assertTrue(BottleTrainConfig.reward_requires_gripper_closed)
        self.assertEqual(reward_gripper_requirements(-1), (False, False))
        self.assertEqual(reward_gripper_requirements(0), (True, False))
        self.assertEqual(reward_gripper_requirements(1), (False, True))
        with self.assertRaisesRegex(ValueError, "must be -1, 0, or 1"):
            reward_gripper_requirements(2)

    def test_relative_rotation_vector_is_shortest_arc_and_sign_invariant(self):
        angle = 0.01
        identity = np.array([1.0, 0.0, 0.0, 0.0])
        z_rotation = np.array(
            [np.cos(angle / 2.0), 0.0, 0.0, np.sin(angle / 2.0)]
        )

        expected = np.array([0.0, 0.0, angle])
        np.testing.assert_allclose(
            converter.relative_rotation_vector_wxyz(identity, z_rotation),
            expected,
            atol=1e-9,
        )
        np.testing.assert_allclose(
            converter.relative_rotation_vector_wxyz(-identity, z_rotation),
            expected,
            atol=1e-9,
        )
        np.testing.assert_allclose(
            converter.relative_rotation_vector_wxyz(identity, -z_rotation),
            expected,
            atol=1e-9,
        )

    def test_rotation_action_preserves_large_finite_delta_without_clipping(self):
        raw = np.radians(np.array([8.0, -4.0, 11.0]))
        action, clipped = converter.rotation_vector_to_policy_action(raw)

        self.assertFalse(clipped)
        self.assertTrue(np.all(np.abs(action) < 1.0))
        np.testing.assert_allclose(
            converter.decode_cartesian_action(
                action,
                converter.EE_ROT_DELTA_SCALE_RAD,
                converter.CARTESIAN_ACTION_NORMALIZATION,
            ),
            raw,
            rtol=2e-6,
            atol=2e-8,
        )

    def test_sparse_feedback_repair_interpolates_refreshes_and_slerps(self):
        frames = 11
        joints = np.zeros((frames, 7), dtype=np.float64)
        position = np.zeros((frames, 3), dtype=np.float64)
        orientation = np.tile(
            np.array([1.0, 0.0, 0.0, 0.0]), (frames, 1)
        )
        joints[5:] = 0.1
        joints[10:] = 0.2
        position[5:, 0] = 0.01
        position[10:, 0] = 0.02
        orientation[5:] = np.array(
            [np.cos(0.05), 0.0, 0.0, np.sin(0.05)]
        )
        orientation[10:] = np.array(
            [np.cos(0.10), 0.0, 0.0, np.sin(0.10)]
        )

        repaired_joints, repaired_position, repaired_orientation, stats = (
            converter.repair_sparse_feedback(
                joints,
                position,
                orientation,
                mode="interpolate_sparse",
            )
        )

        self.assertEqual(stats["refresh_frames"], [6, 11])
        self.assertEqual(stats["refresh_count"], 2)
        np.testing.assert_allclose(
            np.diff(repaired_position[:, 0]), np.full(10, 0.002)
        )
        np.testing.assert_allclose(
            np.diff(repaired_joints[:, 0]), np.full(10, 0.02)
        )
        repaired_angles = np.asarray(
            [
                2.0 * np.arctan2(value[3], value[0])
                for value in repaired_orientation
            ]
        )
        np.testing.assert_allclose(
            np.diff(repaired_angles), np.full(10, 0.02), atol=1e-10
        )
        self.assertGreater(
            stats["translation_step_mm"]["raw"]["max"],
            stats["translation_step_mm"]["repaired"]["max"],
        )

    def test_smooth_large_feedback_steps_are_not_misclassified_as_sparse(self):
        frames = 8
        joints = np.zeros((frames, 7), dtype=np.float64)
        position = np.column_stack(
            (np.arange(frames) * 0.003, np.zeros(frames), np.zeros(frames))
        )
        orientation = np.tile(
            np.array([1.0, 0.0, 0.0, 0.0]), (frames, 1)
        )

        _, repaired_position, _, stats = converter.repair_sparse_feedback(
            joints,
            position,
            orientation,
            mode="interpolate_sparse",
        )

        self.assertEqual(stats["refresh_count"], 0)
        np.testing.assert_allclose(repaired_position, position)

    def test_demo_and_selected_reward_action_outputs(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "recordings"
            root.mkdir()
            source, summary, timestamps = make_episode(
                root, "10_00_00", "align_camera", 12, 30.0
            )
            write_annotation(source, summary, timestamps)
            episodes, issues = converter.discover_annotated_episodes(root)
            self.assertEqual(issues, [])
            self.assertEqual(len(episodes), 1)
            crop_config = make_crop_config(source, summary)
            crop_path = rl_mark.crop_config_path(root)
            rl_mark.atomic_write_json(crop_path, crop_config)
            with mock.patch(
                "sys.argv",
                ["rl_data_reward_classifer.py", str(root), "--validate-only"],
            ):
                self.assertEqual(converter.main(), 0)

            output = Path(tmp) / "derived"
            manifest = converter.convert_dataset(
                episodes,
                output,
                crop_config=crop_config,
                crop_config_file=crop_path,
                demo_hz=30.0,
                classifier_hz=30.0,
                boundary_gap_seconds=1.0 / 30.0,
                negative_ratio=10.0,
                seed=0,
            )

            demo_path = output / "demo" / "10_00_00_demo.pkl"
            with demo_path.open("rb") as stream:
                demo = pickle.load(stream)
            self.assertEqual(len(demo), 8)  # frame 1 -> first stable place frame 9
            self.assertEqual(demo[-1]["rewards"], 1.0)
            self.assertEqual(demo[-1]["masks"], 0.0)
            self.assertTrue(demo[-1]["dones"])
            self.assertEqual(demo[-1]["infos"]["next_source_frame"], 9)
            self.assertIn("place", demo[-1]["infos"]["stage_events"])
            self.assertTrue(any("grasp" in row["infos"]["stage_events"] for row in demo))
            self.assertEqual(demo[0]["observations"]["state"].shape, (1, 7))
            np.testing.assert_allclose(
                demo[0]["observations"]["state"][0],
                [0.0, 0.4, 0.1, 0.2, 0.0, 0.0, 0.0],
                atol=1e-6,
            )
            self.assertEqual(demo[0]["observations"]["head"].shape, (1, 128, 128, 3))
            self.assertEqual(demo[0]["actions"].shape, (7,))
            self.assertEqual(demo[0]["actions"].dtype, np.float32)
            self.assertTrue(np.all(np.abs(demo[0]["actions"]) <= 1.0))
            np.testing.assert_allclose(
                demo[0]["actions"][:3],
                converter.encode_cartesian_delta(
                    np.array([0.004, 0.0, 0.003]),
                    converter.EE_DELTA_SCALE_M,
                    converter.CARTESIAN_ACTION_NORMALIZATION,
                ),
                atol=1e-6,
            )
            current_q = np.array(
                [np.cos(0.007 / 2.0), 0.0, 0.0, np.sin(0.007 / 2.0)]
            )
            expected_second_translation = (
                converter.quaternion_wxyz_to_matrix(current_q).T
                @ np.array([0.004, 0.0, 0.003])
            )
            np.testing.assert_allclose(
                demo[1]["actions"][:3],
                converter.encode_cartesian_delta(
                    expected_second_translation,
                    converter.EE_DELTA_SCALE_M,
                    converter.CARTESIAN_ACTION_NORMALIZATION,
                ),
                atol=2e-6,
            )
            expected_rotation = converter.encode_cartesian_delta(
                np.array([0.007]),
                converter.EE_ROT_DELTA_SCALE_RAD,
                converter.CARTESIAN_ACTION_NORMALIZATION,
            )[0]
            np.testing.assert_allclose(
                demo[0]["actions"][3:6],
                [0.0, 0.0, expected_rotation],
                atol=1e-6,
            )
            self.assertEqual(float(demo[0]["actions"][6]), 1.0)
            self.assertEqual(
                demo[0]["infos"]["action_mode"],
                "cartesian_armIn_command_eef_delta_rotvec",
            )
            self.assertEqual(
                demo[0]["infos"]["cartesian_action_frame"], "eef_body"
            )

            self.assertEqual(
                manifest["counts"]["classifier"],
                {"place": {"success": 3, "failure": 7}},
            )
            self.assertEqual(manifest["config"]["reward_action"], "action2")
            self.assertEqual(manifest["config"]["reward_stage"], "place")
            self.assertEqual(manifest["config"]["classifier_keys"], ["left"])
            self.assertEqual(manifest["schema_version"], 8)
            self.assertEqual(
                manifest["config"]["action_contract_version"], 7
            )
            self.assertEqual(
                manifest["config"]["cartesian_action_frame"], "eef_body"
            )
            self.assertEqual(
                manifest["config"]["cartesian_action_normalization"],
                "signed_rational_v1",
            )
            self.assertEqual(
                manifest["counts"][
                    "translation_component_clipped_transitions"
                ],
                0,
            )
            self.assertEqual(
                manifest["counts"]["source_adjacent_transitions"],
                len(demo),
            )
            self.assertEqual(
                manifest["counts"]["dropped_demo_transitions"],
                0,
            )
            self.assertEqual(
                manifest["counts"]["rotation_clipped_transitions"],
                0,
            )
            self.assertEqual(
                manifest["config"]["action_order"],
                [
                    "normalized_dx",
                    "normalized_dy",
                    "normalized_dz",
                    "normalized_drot_x",
                    "normalized_drot_y",
                    "normalized_drot_z",
                    "gripper",
                ],
            )
            self.assertEqual(
                manifest["config"]["rotation_composition"],
                "R_command_next = R_command @ Exp(drot_eef)",
            )
            self.assertEqual(
                manifest["config"]["translation_composition"],
                "p_command_next = p_command + R_command @ dp_eef",
            )
            self.assertFalse(manifest["config"]["translation_vector_norm_limiter"])
            self.assertEqual(
                manifest["config"]["observation_source"]["cartesian"],
                "joints/state/end recorded dc.armOut",
            )
            self.assertEqual(
                manifest["config"]["action_source"]["cartesian"],
                "joints/action/end recorded dc.armIn",
            )
            self.assertIn("command_delta_stats", manifest["episodes"][0]["demo"])
            self.assertEqual(manifest["crop"]["classifier_camera"], "left")
            self.assertEqual(manifest["crop"]["config"], crop_config)
            self.assertEqual(manifest["crop"]["source_path"], str(crop_path))
            selection = replay_rl.resolve_demo_selection(
                str(demo_path), episode=None
            )
            reconstructed = replay_rl.reconstruct_demo(
                selection, fallback_frame_hz=30.0
            )
            audit = replay_rl.audit_reconstruction(
                reconstructed, gripper_threshold=0.5
            )
            self.assertLessEqual(
                audit.max_translation_error_mm,
                replay_rl.EXACT_TRANSLATION_TOLERANCE_MM,
            )
            self.assertLessEqual(
                audit.max_angular_error_deg,
                replay_rl.EXACT_ANGULAR_TOLERANCE_DEG,
            )
            self.assertEqual(audit.gripper_mismatch_rows, ())
            expected_frames = {
                ("place", "success"): [9, 10, 11],
                ("place", "failure"): [1, 2, 3, 4, 5, 6, 7],
            }
            for (stage, label), frames in expected_frames.items():
                path = (
                    output / "reward_classifier" / stage / label
                    / f"10_00_00_{stage}_{label}.pkl"
                )
                with path.open("rb") as stream:
                    samples = pickle.load(stream)
                self.assertEqual(
                    [sample["infos"]["source_frame"] for sample in samples], frames
                )
                self.assertTrue(
                    all(sample["observations"] is sample["next_observations"] for sample in samples)
                )
            self.assertFalse((output / "reward_classifier" / "grasp").exists())
            self.assertTrue((output / "manifest.json").is_file())
            self.assertTrue((output / "manifest.sha256").is_file())

            grasp_output = Path(tmp) / "derived_grasp"
            grasp_manifest = converter.convert_dataset(
                episodes,
                grasp_output,
                crop_config=crop_config,
                crop_config_file=crop_path,
                classifier_hz=30.0,
                boundary_gap_seconds=1.0 / 30.0,
                negative_ratio=10.0,
                seed=0,
                reward_action="action1",
                write_demo=False,
            )
            self.assertEqual(
                grasp_manifest["counts"]["classifier"],
                {"grasp": {"success": 3, "failure": 2}},
            )
            self.assertEqual(grasp_manifest["config"]["reward_stage"], "grasp")
            self.assertTrue(
                (grasp_output / "reward_classifier" / "grasp").is_dir()
            )
            self.assertFalse(
                (grasp_output / "reward_classifier" / "place").exists()
            )

    def test_30hz_h5_retains_all_actions_at_10hz_and_30hz(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp) / "recordings"
            root.mkdir()
            source, summary, timestamps = make_episode(
                root, "10_00_00", "align_camera", 12, 30.0
            )
            write_annotation(
                source,
                summary,
                timestamps,
                grasp=(4, 6),
                place=(9, 11),
            )
            episodes, issues = converter.discover_annotated_episodes(root)
            self.assertEqual(issues, [])
            crop_config = make_crop_config(source, summary)
            output_10hz = Path(tmp) / "derived_10hz"
            output_30hz = Path(tmp) / "derived_30hz"

            manifest_10hz = converter.convert_dataset(
                episodes,
                output_10hz,
                crop_config=crop_config,
                demo_hz=10.0,
                classifier_hz=10.0,
                boundary_gap_seconds=0.1,
                negative_ratio=1.0,
                seed=0,
            )
            manifest_30hz = converter.convert_dataset(
                episodes,
                output_30hz,
                crop_config=crop_config,
                demo_hz=30.0,
                classifier_hz=10.0,
                boundary_gap_seconds=0.1,
                negative_ratio=1.0,
                seed=0,
            )

            with (
                output_10hz / "demo" / "10_00_00_demo.pkl"
            ).open("rb") as stream:
                demo_10hz = pickle.load(stream)
            with (
                output_30hz / "demo" / "10_00_00_demo.pkl"
            ).open("rb") as stream:
                demo_30hz = pickle.load(stream)

            self.assertEqual(len(demo_10hz), 8)
            self.assertEqual(len(demo_30hz), 8)
            self.assertEqual(
                [
                    (
                        row["infos"]["source_frame"],
                        row["infos"]["next_source_frame"],
                    )
                    for row in demo_10hz
                ],
                [(index, index + 1) for index in range(1, 9)],
            )
            np.testing.assert_allclose(
                np.stack([row["actions"] for row in demo_10hz]),
                np.stack([row["actions"] for row in demo_30hz]),
                atol=1e-7,
            )
            np.testing.assert_allclose(
                [
                    row["infos"]["transition_duration_s"]
                    for row in demo_10hz
                ],
                np.full(8, 0.1),
                atol=1e-12,
            )
            np.testing.assert_allclose(
                [
                    row["infos"]["transition_duration_s"]
                    for row in demo_30hz
                ],
                np.full(8, 1.0 / 30.0),
                atol=1e-12,
            )
            self.assertTrue(
                all(
                    row["infos"]["source_frame_gap"] == 1
                    for row in demo_10hz
                )
            )
            for step, row in enumerate(demo_10hz):
                self.assertAlmostEqual(
                    row["infos"]["logical_timestamp_s"], step * 0.1
                )
                self.assertAlmostEqual(
                    row["infos"]["next_logical_timestamp_s"],
                    (step + 1) * 0.1,
                )

            self.assertEqual(manifest_10hz["schema_version"], 8)
            self.assertEqual(
                manifest_10hz["config"]["action_contract_version"], 7
            )
            self.assertEqual(
                manifest_10hz["config"]["timing_semantics"],
                "all_adjacent_source_transitions_retimed",
            )
            self.assertEqual(
                manifest_10hz["counts"]["raw_source_adjacent_transitions"],
                8,
            )
            self.assertEqual(
                manifest_10hz["counts"]["retained_adjacent_transitions"],
                8,
            )
            self.assertEqual(
                manifest_10hz["counts"]["demo_transitions"], 8
            )
            self.assertNotIn(
                "selected_endpoint_transitions", manifest_10hz["counts"]
            )
            timing = manifest_10hz["episodes"][0]["demo"][
                "command_delta_stats"
            ]["timing"]
            self.assertAlmostEqual(
                timing["source_median_hz"], 30.0, places=5
            )
            self.assertEqual(
                timing["retained_adjacent_transitions"], 8
            )
            self.assertTrue(timing["terminal_exactly_retained"])
            self.assertEqual(timing["terminal_source_frame"], 9)

            selection_10hz = replay_rl.DemoSelection(
                manifest_path=output_10hz / "manifest.json",
                manifest=manifest_10hz,
                episode_entry=manifest_10hz["episodes"][0],
                demo_path=output_10hz / "demo" / "10_00_00_demo.pkl",
                source_h5=source.h5_path,
            )
            selection_30hz = replay_rl.DemoSelection(
                manifest_path=output_30hz / "manifest.json",
                manifest=manifest_30hz,
                episode_entry=manifest_30hz["episodes"][0],
                demo_path=output_30hz / "demo" / "10_00_00_demo.pkl",
                source_h5=source.h5_path,
            )
            reconstructed_10hz = replay_rl.reconstruct_demo(
                selection_10hz, fallback_frame_hz=30.0
            )
            reconstructed_30hz = replay_rl.reconstruct_demo(
                selection_30hz, fallback_frame_hz=30.0
            )
            np.testing.assert_allclose(
                np.diff(reconstructed_10hz.timestamps_s),
                np.full(8, 0.1),
                atol=1e-12,
            )
            np.testing.assert_allclose(
                np.diff(reconstructed_30hz.timestamps_s),
                np.full(8, 1.0 / 30.0),
                atol=1e-12,
            )
            self.assertAlmostEqual(reconstructed_10hz.duration_s, 0.8)
            self.assertAlmostEqual(
                reconstructed_30hz.duration_s, 8.0 / 30.0
            )
            for reconstructed in (reconstructed_10hz, reconstructed_30hz):
                audit = replay_rl.audit_reconstruction(
                    reconstructed, gripper_threshold=0.5
                )
                self.assertLessEqual(
                    audit.max_translation_error_mm,
                    replay_rl.EXACT_TRANSLATION_TOLERANCE_MM,
                )
                self.assertLessEqual(
                    audit.max_angular_error_deg,
                    replay_rl.EXACT_ANGULAR_TOLERANCE_DEG,
                )
                self.assertEqual(audit.gripper_mismatch_rows, ())

            audit_output = io.StringIO()
            with contextlib.redirect_stdout(audit_output):
                replay_rl.print_audit(
                    reconstructed_10hz,
                    replay_rl.audit_reconstruction(
                        reconstructed_10hz, gripper_threshold=0.5
                    ),
                    detail_limit=0,
                )
            self.assertIn(
                "duration:      0.800000 s (manifest logical timestamps)",
                audit_output.getvalue(),
            )

            corruptions = (
                ("source frame gap", "source_frame_gap", 2),
                ("transition duration", "transition_duration_s", 0.2),
                ("logical timestamp", "logical_timestamp_s", -1.0),
            )
            for label, field, value in corruptions:
                with self.subTest(corruption=label):
                    bad_demo = copy.deepcopy(demo_10hz)
                    bad_demo[0]["infos"][field] = value
                    bad_path = output_10hz / f"bad_{field}.pkl"
                    with bad_path.open("wb") as stream:
                        pickle.dump(bad_demo, stream)
                    bad_selection = replay_rl.DemoSelection(
                        manifest_path=selection_10hz.manifest_path,
                        manifest=manifest_10hz,
                        episode_entry=selection_10hz.episode_entry,
                        demo_path=bad_path,
                        source_h5=selection_10hz.source_h5,
                    )
                    with self.assertRaises(replay_rl.ReplayDataError):
                        replay_rl.reconstruct_demo(
                            bad_selection, fallback_frame_hz=30.0
                        )

            bad_manifest = copy.deepcopy(manifest_10hz)
            bad_manifest["counts"]["retained_adjacent_transitions"] -= 1
            bad_selection = replay_rl.DemoSelection(
                manifest_path=selection_10hz.manifest_path,
                manifest=bad_manifest,
                episode_entry=selection_10hz.episode_entry,
                demo_path=selection_10hz.demo_path,
                source_h5=selection_10hz.source_h5,
            )
            with self.assertRaises(replay_rl.ReplayDataError):
                replay_rl.reconstruct_demo(
                    bad_selection, fallback_frame_hz=30.0
                )

    def test_one_stage_annotation_drives_demo_terminal_and_classifier(self):
        one_stage = (("grasp", "action1", "grasp object"),)
        with tempfile.TemporaryDirectory() as tmp, mock.patch.object(
            rl_mark, "STAGES", one_stage
        ):
            root = Path(tmp) / "recordings"
            root.mkdir()
            source, summary, timestamps = make_episode(
                root, "10_00_00", "align_camera", 12, 30.0
            )
            annotation = rl_mark.build_annotation(
                source,
                summary,
                {"grasp": (4, 6)},
                timestamps,
            )
            rl_mark.atomic_write_json(rl_mark.annotation_path(source), annotation)
            episodes, issues = converter.discover_annotated_episodes(root)
            self.assertEqual(issues, [])
            self.assertEqual(
                converter.common_action_definitions(episodes),
                (("action1", "grasp", "grasp object"),),
            )
            self.assertEqual(
                converter.resolve_reward_action(episodes, None),
                ("action1", "grasp"),
            )

            crop_config = make_crop_config(source, summary, classifier_camera="right")
            crop_path = rl_mark.crop_config_path(root)
            rl_mark.atomic_write_json(crop_path, crop_config)
            output = Path(tmp) / "derived"
            manifest = converter.convert_dataset(
                episodes,
                output,
                crop_config=crop_config,
                crop_config_file=crop_path,
                demo_hz=30.0,
                classifier_hz=30.0,
                boundary_gap_seconds=1.0 / 30.0,
                negative_ratio=10.0,
                seed=0,
                reward_action="action1",
            )

            demo_path = output / "demo" / "10_00_00_demo.pkl"
            with demo_path.open("rb") as stream:
                demo = pickle.load(stream)
            self.assertEqual(len(demo), 3)
            self.assertEqual(demo[-1]["infos"]["next_source_frame"], 4)
            self.assertEqual(demo[-1]["infos"]["stage_events"], ["grasp"])
            self.assertEqual(demo[-1]["rewards"], 1.0)
            self.assertTrue(demo[-1]["dones"])

            self.assertEqual(manifest["config"]["reward_action"], "action1")
            self.assertEqual(manifest["config"]["reward_stage"], "grasp")
            self.assertEqual(
                manifest["config"]["available_actions"],
                [
                    {
                        "id": "action1",
                        "stage": "grasp",
                        "name": "grasp object",
                    }
                ],
            )
            self.assertEqual(
                manifest["counts"]["classifier"],
                {"grasp": {"success": 3, "failure": 2}},
            )
            self.assertEqual(
                manifest["episodes"][0]["demo"]["terminal_action"],
                "action1",
            )
            self.assertEqual(
                manifest["episodes"][0]["demo"]["terminal_stage"],
                "grasp",
            )
            self.assertEqual(
                manifest["episodes"][0]["demo"]["terminal_source_frame"],
                4,
            )
            self.assertTrue(
                (output / "reward_classifier" / "grasp" / "success").is_dir()
            )
            self.assertFalse((output / "reward_classifier" / "place").exists())

    def test_json_selects_mixed_alignment_sources_and_missing_is_reported(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            camera, camera_summary, camera_ts = make_episode(
                root, "10_00_00", "align_camera", 12, 30.0
            )
            joint, joint_summary, joint_ts = make_episode(
                root, "10_00_01", "align_joint", 20, 50.0
            )
            make_episode(root, "10_00_02", "align_camera", 12, 30.0)
            write_annotation(camera, camera_summary, camera_ts)
            write_annotation(joint, joint_summary, joint_ts, grasp=(5, 8), place=(15, 18))

            with self.assertRaisesRegex(converter.ConversionError, "missing rl_annotation.json"):
                converter.discover_annotated_episodes(root, require_all=True)

            episodes, issues = converter.discover_annotated_episodes(root, require_all=False)
            self.assertEqual(len(episodes), 2)
            self.assertEqual(len(issues), 1)
            self.assertEqual(
                {episode.source.episode: episode.source.alignment for episode in episodes},
                {"10_00_00": "align_camera", "10_00_01": "align_joint"},
            )

            sampled = converter.resample_indices(joint_ts, 30.0, end_index=14)
            self.assertEqual(sampled[0], 0)
            self.assertEqual(sampled[-1], 14)
            self.assertEqual(sampled, sorted(set(sampled)))

    def test_cli_validation_fails_when_shared_crop_is_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source, summary, timestamps = make_episode(
                root, "10_00_00", "align_camera", 12, 30.0
            )
            write_annotation(source, summary, timestamps)
            with mock.patch(
                "sys.argv",
                ["rl_data_reward_classifer.py", str(root), "--validate-only"],
            ):
                self.assertEqual(converter.main(), 2)


class OnlineCropConfigTest(unittest.TestCase):
    def test_online_config_uses_same_roi_and_classifier_camera(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source, summary, _ = make_episode(
                root, "10_00_00", "align_camera", 12, 30.0
            )
            crop_config = make_crop_config(source, summary)
            crop_path = rl_mark.crop_config_path(root)
            rl_mark.atomic_write_json(crop_path, crop_config)

            class DummyRokaeEnvConfig:
                pass

            class DummyTrainingConfig:
                pass

            jax_module = types.ModuleType("jax")
            jax_numpy = types.ModuleType("jax.numpy")
            jax_module.numpy = jax_numpy
            jax_module.random = types.SimpleNamespace(PRNGKey=lambda _seed: None)
            rokae_env = types.ModuleType("rokae_env")
            rokae_env.RokaeEnv = object
            rokae_env.RokaeEnvConfig = DummyRokaeEnvConfig
            rokae_env.HumanInterventionWrapper = object
            rokae_env.KeyboardInterventionSource = object
            rokae_env.VRInterventionSource = object
            rokae_env.VRHILInterventionSource = object
            rokae_env.MultiCameraBinaryRewardClassifierWrapper = object
            rokae_operator_log = types.ModuleType("rokae_env.rokae_operator_log")
            rokae_operator_log.operator_log = lambda *_args, **_kwargs: None
            serl_launcher = types.ModuleType("serl_launcher")
            serl_wrappers = types.ModuleType("serl_launcher.wrappers")
            serl_obs = types.ModuleType("serl_launcher.wrappers.serl_obs_wrappers")
            serl_obs.SERLObsWrapper = object
            chunking = types.ModuleType("serl_launcher.wrappers.chunking")
            chunking.ChunkingWrapper = object
            serl_networks = types.ModuleType("serl_launcher.networks")
            reward_classifier = types.ModuleType(
                "serl_launcher.networks.reward_classifier"
            )
            reward_classifier.load_classifier_func = lambda **_kwargs: None
            experiments = types.ModuleType("experiments")
            experiments_config = types.ModuleType("experiments.config")
            experiments_config.DefaultTrainingConfig = DummyTrainingConfig
            stubs = {
                "jax": jax_module,
                "jax.numpy": jax_numpy,
                "rokae_env": rokae_env,
                "rokae_env.rokae_operator_log": rokae_operator_log,
                "serl_launcher": serl_launcher,
                "serl_launcher.wrappers": serl_wrappers,
                "serl_launcher.wrappers.serl_obs_wrappers": serl_obs,
                "serl_launcher.wrappers.chunking": chunking,
                "serl_launcher.networks": serl_networks,
                "serl_launcher.networks.reward_classifier": reward_classifier,
                "experiments": experiments,
                "experiments.config": experiments_config,
            }
            config_path = (
                Path(__file__).resolve().parents[1]
                / "src/reinforcement_learning/hil-serl/examples/experiments/rokae_grasp/config.py"
            )
            with (
                mock.patch.dict(sys.modules, stubs),
                mock.patch.dict(
                    os.environ, {"ROKAE_RL_CROP_CONFIG": str(crop_path)}
                ),
            ):
                namespace = runpy.run_path(str(config_path))

            env_config = namespace["EnvConfig"]
            train_config = namespace["TrainConfig"]
            image = np.zeros((480, 640, 3), dtype=np.uint8)
            self.assertEqual(
                env_config.IMAGE_CROP["left"](image).shape,
                (360, 480, 3),
            )
            self.assertEqual(train_config.classifier_keys, ["left"])
            with self.assertRaisesRegex(ValueError, "expects 640x480"):
                env_config.IMAGE_CROP["left"](
                    np.zeros((240, 320, 3), dtype=np.uint8)
                )


if __name__ == "__main__":
    unittest.main()
