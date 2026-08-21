"""Focused v8 contract tests for the standalone RL dataset tools."""

from __future__ import annotations

import importlib.util
import math
import pickle
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import h5py
import numpy as np


REINFORCEMENT_ROOT = Path(__file__).resolve().parents[3]


def _load_file_module(name: str, filename: str):
    """Import a tool by file path, without importing a robot environment."""
    root_text = str(REINFORCEMENT_ROOT)
    if root_text not in sys.path:
        sys.path.insert(0, root_text)
    path = REINFORCEMENT_ROOT / filename
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise AssertionError(f"cannot import {path}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


class StandaloneImportV8Test(unittest.TestCase):
    def test_tools_file_import_and_keep_manifest_schema_independent(self):
        converter = _load_file_module(
            "_rl_data_reward_classifier_v8_test",
            "rl_data_reward_classifer.py",
        )
        replay = _load_file_module("_replay_rl_v8_test", "replay_rl.py")

        self.assertEqual(converter.MANIFEST_VERSION, 8)
        self.assertEqual(converter.ACTION_CONTRACT_VERSION, 8)
        converter.ACTION_CONTRACT_VERSION = 99
        self.assertEqual(converter.MANIFEST_VERSION, 8)
        self.assertEqual(replay.V8_TIMING_SEMANTICS, converter.TIMING_SEMANTICS)


class ConverterBoundaryV8Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.converter = _load_file_module(
            "_rl_data_reward_classifier_v8_boundaries",
            "rl_data_reward_classifer.py",
        )

    def _build_one_transition(
        self,
        translation_delta_m: np.ndarray,
        rotation_delta_rad: float,
        *,
        state_gripper: tuple[float, float] = (0.0, 0.0),
        command_gripper: tuple[float, float] = (0.0, 0.0),
    ):
        converter = self.converter
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        h5_path = Path(temporary.name) / "episode_align_camera.h5"
        quaternion = np.asarray(
            [
                math.cos(rotation_delta_rad / 2.0),
                math.sin(rotation_delta_rad / 2.0),
                0.0,
                0.0,
            ],
            dtype=np.float64,
        )
        with h5py.File(h5_path, "w") as hf:
            hf.create_dataset("timestamp", data=np.asarray([0, 100_000_000]))
            hf.create_dataset(
                "joints/state/effector/position",
                data=np.asarray(state_gripper, dtype=np.float64)[:, None],
            )
            hf.create_dataset(
                "joints/action/effector/position",
                data=np.asarray(command_gripper, dtype=np.float64)[:, None],
            )
            hf.create_dataset(
                "joints/state/end/position", data=np.zeros((2, 3))
            )
            hf.create_dataset(
                "joints/state/end/orientation",
                data=np.asarray([[1.0, 0.0, 0.0, 0.0], quaternion]),
            )
            hf.create_dataset(
                "joints/action/end/position",
                data=np.asarray([np.zeros(3), translation_delta_m]),
            )
            hf.create_dataset(
                "joints/action/end/orientation",
                data=np.asarray([[1.0, 0.0, 0.0, 0.0], quaternion]),
            )
            for camera in converter.CAMERAS:
                hf.create_dataset(
                    f"cameras/{camera}/color/data",
                    data=np.zeros((2, 1), dtype=np.uint8),
                )

        source = converter.EpisodeSource(
            episode="boundary_episode",
            episode_dir=h5_path.parent,
            h5_path=h5_path,
            alignment="camera",
        )
        summary = converter.H5Summary(
            frame_count=2,
            first_timestamp_ns=0,
            last_timestamp_ns=100_000_000,
            fps=10.0,
            cameras=tuple(converter.CAMERAS),
        )
        episode = converter.AnnotatedEpisode(
            source=source,
            summary=summary,
            annotation={},
            ranges={"terminal": (2, 2)},
        )
        observation = {"state": np.zeros((1, 7), dtype=np.float32)}
        with h5py.File(h5_path, "r") as hf, mock.patch.object(
            converter,
            "observation_from_h5",
            return_value=observation,
        ):
            return converter.build_demo_transitions(
                hf,
                episode,
                {},
                hz=10.0,
                terminal_stage="terminal",
            )

    def test_exact_translation_and_rotation_maxima_are_accepted(self):
        transitions, _stats = self._build_one_transition(
            np.asarray([0.03, 0.0, 0.0]),
            math.radians(2.0),
        )

        self.assertEqual(len(transitions), 1)
        np.testing.assert_array_equal(
            transitions[0]["actions"][:6],
            np.asarray([1.0, 0.0, 0.0, 1.0, 0.0, 0.0], dtype=np.float32),
        )

    def test_physical_overshoots_fail_with_episode_and_frame_context(self):
        converter = self.converter
        translation_overshoots = (
            np.nextafter(converter.EE_TRANSLATION_MAX_NORM_M, math.inf),
            converter.EE_TRANSLATION_MAX_NORM_M
            + np.finfo(np.float64).eps,
        )
        rotation_overshoots = (
            np.nextafter(converter.EE_ROTATION_MAX_NORM_RAD, math.inf),
            converter.EE_ROTATION_MAX_NORM_RAD
            + np.finfo(np.float64).eps,
        )

        for value in translation_overshoots:
            with self.subTest(kind="translation", value=value):
                with self.assertRaisesRegex(
                    converter.ConversionError,
                    r"boundary_episode.*source frames 1->2.*translation",
                ):
                    self._build_one_transition(
                        np.asarray([value, 0.0, 0.0]),
                        0.0,
                    )
        for value in rotation_overshoots:
            with self.subTest(kind="rotation", value=value):
                with self.assertRaisesRegex(
                    converter.ConversionError,
                    r"boundary_episode.*source frames 1->2.*rotation",
                ):
                    self._build_one_transition(np.zeros(3), value)

    def test_generated_transition_round_trips_and_uses_v8_metadata(self):
        converter = self.converter
        transitions, stats = self._build_one_transition(
            np.asarray([0.006, -0.008, 0.010]),
            math.radians(1.25),
        )
        transition = transitions[0]
        info = transition["infos"]

        self.assertEqual(
            info["cartesian_action_normalization"],
            "cube_to_ball_v1",
        )
        self.assertEqual(
            info["translation_max_norm_m"],
            converter.EE_TRANSLATION_MAX_NORM_M,
        )
        self.assertEqual(
            info["rotation_max_norm_rad"],
            converter.EE_ROTATION_MAX_NORM_RAD,
        )
        self.assertNotIn("ee_delta_scale_m", info)
        self.assertNotIn("ee_rotation_delta_scale_rad", info)
        self.assertNotIn("translation_component_clipped", info)
        self.assertNotIn("rotation_delta_clipped", info)

        decoded_translation = converter.decode_cartesian_action(
            transition["actions"][:3],
            info["translation_max_norm_m"],
            info["cartesian_action_normalization"],
        )
        decoded_rotation = converter.decode_cartesian_action(
            transition["actions"][3:6],
            info["rotation_max_norm_rad"],
            info["cartesian_action_normalization"],
        )
        np.testing.assert_allclose(
            decoded_translation,
            info["translation_delta_eef_m"],
            rtol=1e-7,
            atol=1e-10,
        )
        np.testing.assert_allclose(
            decoded_rotation,
            info["rotation_delta_eef_rotvec_rad"],
            rtol=1e-7,
            atol=1e-10,
        )
        self.assertEqual(
            stats["translation_max_norm_m"],
            converter.EE_TRANSLATION_MAX_NORM_M,
        )
        self.assertEqual(
            stats["rotation_max_norm_rad"],
            converter.EE_ROTATION_MAX_NORM_RAD,
        )
        self.assertNotIn("translation_scale_m_per_component", stats)

    def test_encoder_output_must_be_exact_finite_three_vector(self):
        converter = self.converter
        with mock.patch.object(
            converter,
            "encode_cartesian_delta",
            return_value=np.zeros(2),
        ):
            with self.assertRaisesRegex(
                converter.ConversionError,
                r"rotation conversion.*normalized rotation action.*shape \(3,\)",
            ):
                converter.rotation_vector_to_policy_action(np.zeros(3))

    def test_nonfinite_h5_grippers_fail_with_episode_frame_context(self):
        converter = self.converter
        cases = (
            (
                {"state_gripper": (math.nan, 0.0)},
                r"boundary_episode.*state gripper.*frame 1",
            ),
            (
                {"command_gripper": (0.0, math.nan)},
                r"boundary_episode.*action gripper.*frame 2",
            ),
        )
        for kwargs, message in cases:
            with self.subTest(kwargs=kwargs):
                with self.assertRaisesRegex(converter.ConversionError, message):
                    self._build_one_transition(
                        np.zeros(3),
                        0.0,
                        **kwargs,
                    )


class ConverterManifestV8Test(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.converter = _load_file_module(
            "_rl_data_reward_classifier_v8_manifest",
            "rl_data_reward_classifer.py",
        )

    def _episode(self, root: Path):
        converter = self.converter
        h5_path = root / "manifest_episode_align_camera.h5"
        with h5py.File(h5_path, "w"):
            pass
        return converter.AnnotatedEpisode(
            source=converter.EpisodeSource(
                episode="manifest_episode",
                episode_dir=root,
                h5_path=h5_path,
                alignment="camera",
            ),
            summary=converter.H5Summary(
                frame_count=2,
                first_timestamp_ns=0,
                last_timestamp_ns=100_000_000,
                fps=10.0,
                cameras=tuple(converter.CAMERAS),
            ),
            annotation={
                "actions": [
                    {
                        "id": "action1",
                        "stage": "terminal",
                        "name": "Terminal",
                    }
                ]
            },
            ranges={"terminal": (2, 2)},
        )

    def _transition_and_stats(self):
        converter = self.converter
        action = np.asarray(
            [0.2, -0.1, 0.3, 0.1, 0.0, -0.2, 1.0],
            dtype=np.float32,
        )
        transition = {
            "observations": {"state": np.zeros((1, 7), dtype=np.float32)},
            "actions": action,
            "next_observations": {
                "state": np.zeros((1, 7), dtype=np.float32)
            },
            "rewards": 1.0,
            "masks": 0.0,
            "dones": True,
            "grasp_penalty": 0.0,
            "infos": {
                "source_episode": "manifest_episode",
                "source_frame": 1,
                "next_source_frame": 2,
                "source_frame_gap": 1,
                "action_contract_version": 8,
                "cartesian_action_frame": "eef_body",
                "cartesian_action_normalization": "cube_to_ball_v1",
                "translation_max_norm_m": converter.EE_TRANSLATION_MAX_NORM_M,
                "rotation_max_norm_rad": converter.EE_ROTATION_MAX_NORM_RAD,
            },
        }
        stats = {
            "source_adjacent_transitions": 1,
            "raw_source_adjacent_transitions": 1,
            "retained_adjacent_transitions": 1,
            "dropped_transitions": 0,
            "translation_max_norm_m": converter.EE_TRANSLATION_MAX_NORM_M,
            "rotation_max_norm_rad": converter.EE_ROTATION_MAX_NORM_RAD,
        }
        return [transition], stats

    def _convert(self, root: Path, output_dir: Path):
        converter = self.converter
        transitions, stats = self._transition_and_stats()
        with mock.patch.object(
            converter,
            "validate_crop_config",
            return_value=({}, "head"),
        ), mock.patch.object(
            converter,
            "validate_required_h5_datasets",
            return_value=None,
        ), mock.patch.object(
            converter,
            "build_demo_transitions",
            return_value=(transitions, stats),
        ):
            return converter.convert_dataset(
                [self._episode(root)],
                output_dir,
                crop_config={},
                demo_hz=10.0,
                write_classifier=False,
            )

    def test_manifest_uses_scalar_v8_max_norm_contract(self):
        converter = self.converter
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            output_dir = root / "derived"
            manifest = self._convert(root, output_dir)

        self.assertEqual(manifest["schema_version"], 8)
        config = manifest["config"]
        self.assertEqual(config["action_contract_version"], 8)
        self.assertEqual(
            config["cartesian_action_normalization"],
            "cube_to_ball_v1",
        )
        self.assertEqual(
            config["translation_max_norm_m"],
            converter.EE_TRANSLATION_MAX_NORM_M,
        )
        self.assertEqual(
            config["rotation_max_norm_rad"],
            converter.EE_ROTATION_MAX_NORM_RAD,
        )
        self.assertNotIn("ee_delta_scale_m", config)
        self.assertNotIn("ee_rotation_delta_scale_rad", config)
        self.assertNotIn(
            "translation_component_clipped_transitions",
            manifest["counts"],
        )
        self.assertNotIn("rotation_clipped_transitions", manifest["counts"])
        self.assertNotIn("signed-rational", str(config).lower())

    def test_generator_rejects_non_v8_imported_action_contract(self):
        converter = self.converter
        with tempfile.TemporaryDirectory() as temporary, mock.patch.object(
            converter,
            "ACTION_CONTRACT_VERSION",
            7,
        ):
            with self.assertRaisesRegex(
                converter.ConversionError,
                r"generator requires action_contract_version 8.*got 7.*independent",
            ):
                self._convert(Path(temporary), Path(temporary) / "derived")

    def test_generator_rejects_non_cube_imported_normalization(self):
        converter = self.converter
        with tempfile.TemporaryDirectory() as temporary, mock.patch.object(
            converter,
            "CARTESIAN_ACTION_NORMALIZATION",
            "signed_rational_v1",
        ):
            with self.assertRaisesRegex(
                converter.ConversionError,
                r"generator requires cube_to_ball_v1 normalization.*signed_rational_v1",
            ):
                self._convert(Path(temporary), Path(temporary) / "derived")

    def test_conversion_never_overwrites_and_publishes_only_after_success(self):
        converter = self.converter
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            occupied = root / "occupied"
            occupied.mkdir()
            marker = occupied / "keep.txt"
            marker.write_text("user data", encoding="utf-8")
            with self.assertRaises(FileExistsError):
                self._convert(root, occupied)
            self.assertEqual(marker.read_text(encoding="utf-8"), "user data")

            output_dir = root / "failed-derived"
            original_dump_pickle = converter.dump_pickle

            def fail_after_partial_write(path, value):
                original_dump_pickle(path, value)
                raise RuntimeError("injected conversion failure")

            with mock.patch.object(
                converter,
                "dump_pickle",
                side_effect=fail_after_partial_write,
            ):
                with self.assertRaisesRegex(
                    RuntimeError, "injected conversion failure"
                ):
                    self._convert(root, output_dir)

            self.assertFalse(output_dir.exists())
            self.assertFalse((output_dir / "manifest.json").exists())
            self.assertFalse((output_dir / "manifest.sha256").exists())
            self.assertEqual(
                list(root.glob(f".{output_dir.name}.staging-*")),
                [],
            )

            published = root / "successful-derived"
            publication_observations = []
            original_publish = converter._publish_directory_noreplace

            def observe_publication(source, target):
                target_path = Path(target)
                if target_path == published:
                    publication_observations.append(
                        {
                            "manifest": (source / "manifest.json").is_file(),
                            "checksum": (source / "manifest.sha256").is_file(),
                            "final_absent": not target_path.exists(),
                        }
                    )
                return original_publish(source, target)

            with mock.patch.object(
                converter,
                "_publish_directory_noreplace",
                new=observe_publication,
            ):
                self._convert(root, published)

            self.assertEqual(
                publication_observations,
                [
                    {
                        "manifest": True,
                        "checksum": True,
                        "final_absent": True,
                    }
                ],
            )
            self.assertTrue((published / "manifest.json").is_file())
            self.assertTrue((published / "manifest.sha256").is_file())
            self.assertEqual(
                list(root.glob(f".{published.name}.staging-*")),
                [],
            )

    def test_atomic_publication_never_replaces_competing_empty_directory(self):
        converter = self.converter
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            staging = root / ".dataset.staging-real"
            destination = root / "dataset"
            marker = root / "keep.txt"
            staging.mkdir()
            (staging / "payload.pkl").write_bytes(b"payload")
            destination.mkdir()
            marker.write_text("user marker", encoding="utf-8")

            with self.assertRaises(FileExistsError):
                converter._publish_directory_noreplace(staging, destination)

            self.assertEqual(
                (staging / "payload.pkl").read_bytes(), b"payload"
            )
            self.assertTrue(destination.is_dir())
            self.assertEqual(list(destination.iterdir()), [])
            self.assertEqual(
                marker.read_text(encoding="utf-8"), "user marker"
            )

    def test_staging_cleanup_never_masks_conversion_error(self):
        converter = self.converter
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            with mock.patch.object(
                converter,
                "dump_pickle",
                side_effect=RuntimeError("original conversion failure"),
            ), mock.patch.object(
                converter,
                "_cleanup_private_staging",
                side_effect=OSError("cleanup failure"),
            ):
                with self.assertRaisesRegex(
                    RuntimeError, "original conversion failure"
                ):
                    self._convert(root, root / "failed")

    def test_success_never_deletes_recreated_staging_path(self):
        converter = self.converter
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            published = root / "published"
            replacements = []
            original_publish = converter._publish_directory_noreplace

            def publish_then_recreate(source, target):
                original_publish(source, target)
                source.mkdir()
                replacement_marker = source / "replacement.txt"
                replacement_marker.write_text("new owner", encoding="utf-8")
                replacements.append(replacement_marker)

            with mock.patch.object(
                converter,
                "_publish_directory_noreplace",
                new=publish_then_recreate,
            ):
                self._convert(root, published)

            self.assertTrue((published / "manifest.json").is_file())
            self.assertEqual(len(replacements), 1)
            self.assertEqual(
                replacements[0].read_text(encoding="utf-8"), "new owner"
            )


class ReplayContractDispatchTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.replay = _load_file_module("_replay_rl_v8_dispatch", "replay_rl.py")

    def _base_config(self):
        replay = self.replay
        return {
            "action_order": list(replay.EXPECTED_ACTION_ORDER),
            "action_contract_version": 8,
            "cartesian_action_frame": "eef_body",
            "cartesian_action_normalization": "cube_to_ball_v1",
            "translation_composition": (
                "p_command_next = p_command + R_command @ dp_eef"
            ),
            "rotation_composition": (
                "R_command_next = R_command @ Exp(drot_eef)"
            ),
            "action_source": {
                "cartesian": "joints/action/end recorded dc.armIn"
            },
            "gripper_convention": (
                "H5 0=open/1=close; policy +1=open/-1=close"
            ),
        }

    def _v8_selection_and_transition(self):
        replay = self.replay
        period_s = 0.1
        config = {
            **self._base_config(),
            "translation_max_norm_m": 0.03,
            "rotation_max_norm_rad": math.radians(2.0),
            "timing_semantics": replay.V8_TIMING_SEMANTICS,
            "source_timestamps_role": "provenance_only",
            "demo_transition_period_s": period_s,
        }
        manifest = {
            "schema": "rokae_rl_derived_dataset",
            "schema_version": 8,
            "config": config,
            "counts": {
                "demo_transitions": 1,
                "raw_source_adjacent_transitions": 1,
                "retained_adjacent_transitions": 1,
                "dropped_demo_transitions": 0,
            },
        }
        selection = replay.DemoSelection(
            manifest_path=Path("manifest.json"),
            manifest=manifest,
            episode_entry={"episode": "episode", "demo": {"transitions": 1}},
            demo_path=Path("episode_demo.pkl"),
            source_h5=Path("episode.h5"),
        )
        transition = {
            "actions": np.asarray(
                [1.0, -1.0, 1.0, -1.0, 1.0, -1.0, 1.0],
                dtype=np.float32,
            ),
            "infos": {
                "action_contract_version": 8,
                "cartesian_action_frame": "eef_body",
                "cartesian_action_normalization": "cube_to_ball_v1",
                "translation_max_norm_m": 0.03,
                "rotation_max_norm_rad": math.radians(2.0),
                "source_frame": 1,
                "next_source_frame": 2,
                "source_frame_gap": 1,
                "transition_duration_s": period_s,
                "logical_timestamp_s": 0.0,
                "next_logical_timestamp_s": period_s,
            },
        }
        return selection, transition

    def test_v8_accepts_closed_cube_boundary_and_scalar_maxima(self):
        replay = self.replay
        selection, transition = self._v8_selection_and_transition()

        translation_max, rotation_max, frame, normalization = (
            replay._validate_contract(selection, [transition])
        )

        self.assertEqual(translation_max, 0.03)
        self.assertEqual(rotation_max, math.radians(2.0))
        self.assertEqual(frame, "eef_body")
        self.assertEqual(normalization, "cube_to_ball_v1")
        decoded_translation = replay.decode_cartesian_action(
            transition["actions"][:3],
            translation_max,
            normalization,
        )
        decoded_rotation = replay.decode_cartesian_action(
            transition["actions"][3:6],
            rotation_max,
            normalization,
        )
        self.assertLessEqual(np.linalg.norm(decoded_translation), translation_max)
        self.assertLessEqual(np.linalg.norm(decoded_rotation), rotation_max)

    def test_v8_accepts_float32_round_trip_at_arbitrary_ball_boundary(self):
        replay = self.replay
        selection, transition = self._v8_selection_and_transition()
        physical_delta = np.asarray(
            [
                0.010945853020705653,
                0.027721942629806432,
                -0.003417923123595921,
            ],
            dtype=np.float64,
        )
        physical_rotation = np.asarray(
            [
                0.02588341446801348,
                0.01879884068638444,
                -0.01396861208108298,
            ],
            dtype=np.float64,
        )
        rotation_max = math.radians(2.0)
        self.assertLess(float(np.linalg.norm(physical_delta)), 0.03)
        self.assertLess(float(np.linalg.norm(physical_rotation)), rotation_max)
        transition["actions"][:3] = np.asarray(
            replay.encode_cartesian_delta(
                physical_delta,
                0.03,
                "cube_to_ball_v1",
            ),
            dtype=np.float32,
        )
        transition["actions"][3:6] = np.asarray(
            replay.encode_cartesian_delta(
                physical_rotation,
                rotation_max,
                "cube_to_ball_v1",
            ),
            dtype=np.float32,
        )
        decoded = replay.decode_cartesian_action(
            transition["actions"][:3],
            0.03,
            "cube_to_ball_v1",
        )
        decoded_rotation = replay.decode_cartesian_action(
            transition["actions"][3:6],
            rotation_max,
            "cube_to_ball_v1",
        )
        decoded_norm = float(np.linalg.norm(decoded))
        decoded_rotation_norm = float(np.linalg.norm(decoded_rotation))
        self.assertEqual(decoded_norm, np.nextafter(0.03, math.inf))
        self.assertEqual(
            decoded_rotation_norm,
            np.nextafter(rotation_max, math.inf),
        )

        replay._validate_contract(selection, [transition])

    def test_schema_v8_requires_explicit_independent_contract_version(self):
        replay = self.replay
        selection, transition = self._v8_selection_and_transition()
        del selection.manifest["config"]["action_contract_version"]

        with self.assertRaisesRegex(
            replay.ReplayDataError,
            r"schema_version 8.*explicitly declare.*action_contract_version.*independent",
        ):
            replay._validate_contract(selection, [transition])

    def test_manifest_schema_and_action_versions_must_be_exact_integers(self):
        replay = self.replay
        cases = (
            ("schema", True, r"manifest.schema_version.*exact integer"),
            ("schema", 8.9, r"manifest.schema_version.*exact integer"),
            (
                "action",
                True,
                r"config.action_contract_version.*exact integer",
            ),
            (
                "action",
                8.9,
                r"config.action_contract_version.*exact integer",
            ),
        )
        for field, value, message in cases:
            with self.subTest(field=field, value=value):
                selection, transition = self._v8_selection_and_transition()
                if field == "schema":
                    selection.manifest["schema_version"] = value
                else:
                    selection.manifest["config"][
                        "action_contract_version"
                    ] = value
                with self.assertRaisesRegex(
                    replay.ReplayDataError,
                    message,
                ):
                    replay._validate_contract(selection, [transition])

    def _v7_selection_and_transition(self):
        replay = self.replay
        config = {
            **self._base_config(),
            "action_contract_version": 7,
            "cartesian_action_normalization": "signed_rational_v1",
            "ee_delta_scale_m": [0.02, 0.02, 0.02],
            "ee_rotation_delta_scale_rad": math.radians(2.0),
        }
        manifest = {
            "schema": "rokae_rl_derived_dataset",
            "schema_version": 7,
            "config": config,
            "counts": {
                "demo_transitions": 1,
                "selected_endpoint_transitions": 1,
                "raw_source_adjacent_transitions": 1,
                "dropped_demo_transitions": 0,
                "translation_component_clipped_transitions": 0,
                "rotation_clipped_transitions": 0,
            },
        }
        selection = replay.DemoSelection(
            manifest_path=Path("manifest-v7.json"),
            manifest=manifest,
            episode_entry={"episode": "legacy", "demo": {"transitions": 1}},
            demo_path=Path("legacy_demo.pkl"),
            source_h5=Path("legacy.h5"),
        )
        transition = {
            "actions": np.asarray(
                [0.5, -0.25, 0.125, -0.5, 0.25, -0.125, -1.0],
                dtype=np.float32,
            ),
            "infos": {
                "action_contract_version": 7,
                "cartesian_action_frame": "eef_body",
                "cartesian_action_normalization": "signed_rational_v1",
                "source_frame": 1,
                "next_source_frame": 2,
                "source_frame_gap": 1,
                "transition_duration_s": 0.1,
                "translation_component_clipped": False,
                "rotation_delta_clipped": False,
            },
        }
        return selection, transition

    def test_legacy_v7_signed_rational_contract_remains_read_only_compatible(self):
        replay = self.replay
        selection, transition = self._v7_selection_and_transition()

        translation_scale, rotation_scale, frame, normalization = (
            replay._validate_contract(selection, [transition])
        )

        np.testing.assert_array_equal(
            translation_scale,
            np.asarray([0.02, 0.02, 0.02]),
        )
        self.assertEqual(rotation_scale, math.radians(2.0))
        self.assertEqual(frame, "eef_body")
        self.assertEqual(normalization, "signed_rational_v1")

    def test_spatial_base_rejects_contradictory_translation_composition(self):
        replay = self.replay
        selection, transition = self._v7_selection_and_transition()
        selection.manifest["config"].update(
            {
                "cartesian_action_frame": "spatial_base",
                "rotation_composition": (
                    "R_command_next = Exp(drot) @ R_command"
                ),
                "translation_composition": (
                    "p_command_next = p_command + R_command @ dp_eef"
                ),
            }
        )
        transition["infos"]["cartesian_action_frame"] = "spatial_base"

        with self.assertRaisesRegex(
            replay.ReplayDataError,
            r"unsupported spatial-base translation composition",
        ):
            replay._validate_contract(selection, [transition])

    def test_schema8_contract7_signed_rational_reconstructs_read_only(self):
        replay = self.replay
        selection, transition = self._v7_selection_and_transition()
        selection.manifest["schema_version"] = 8
        selection.manifest["config"].update(
            {
                "timing_semantics": replay.V8_TIMING_SEMANTICS,
                "source_timestamps_role": "provenance_only",
                "demo_transition_period_s": 0.1,
            }
        )
        selection.manifest["counts"] = {
            "demo_transitions": 1,
            "raw_source_adjacent_transitions": 1,
            "retained_adjacent_transitions": 1,
            "dropped_demo_transitions": 0,
        }
        transition["actions"][3:6] = 0.0
        transition["infos"].update(
            {
                "logical_timestamp_s": 0.0,
                "next_logical_timestamp_s": 0.1,
            }
        )
        translation_delta = replay.decode_cartesian_action(
            transition["actions"][:3],
            np.asarray([0.02, 0.02, 0.02]),
            "signed_rational_v1",
        )
        start_quaternion = np.asarray(
            [math.cos(math.radians(30.0)), 0.0, 0.0, math.sin(math.radians(30.0))]
        )
        start_rotation = replay._quat_wxyz_to_matrix(start_quaternion)
        start_position = np.asarray([0.41, -0.17, 0.29])
        next_position = start_position + start_rotation @ translation_delta

        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            demo_path = root / "actual_shaped_v7_demo.pkl"
            source_h5 = root / "actual_shaped_v7.h5"
            with demo_path.open("wb") as stream:
                pickle.dump([transition], stream)
            with h5py.File(source_h5, "w") as hf:
                hf.create_dataset(
                    "joints/action/end/position",
                    data=np.asarray([start_position, next_position]),
                )
                hf.create_dataset(
                    "joints/action/end/orientation",
                    data=np.asarray([start_quaternion, start_quaternion]),
                )
                hf.create_dataset(
                    "joints/action/effector/position",
                    data=np.asarray([[0.0], [1.0]]),
                )
                hf.create_dataset(
                    "timestamp", data=np.asarray([0, 100_000_000])
                )
            actual_selection = replay.DemoSelection(
                manifest_path=root / "manifest.json",
                manifest=selection.manifest,
                episode_entry={
                    "episode": "actual-shaped-v7",
                    "demo": {"transitions": 1},
                },
                demo_path=demo_path,
                source_h5=source_h5,
            )
            reconstructed = replay.reconstruct_demo(actual_selection, 10.0)
            audit = replay.audit_reconstruction(reconstructed, 0.5)

        self.assertLess(audit.max_translation_error_mm, 1e-8)
        self.assertLess(audit.max_angular_error_deg, 1e-8)

    def test_schema_v7_signed_rational_cannot_carry_v8_action_contract(self):
        replay = self.replay
        selection, transition = self._v7_selection_and_transition()
        selection.manifest["config"]["action_contract_version"] = 8
        transition["infos"]["action_contract_version"] = 8

        with self.assertRaisesRegex(
            replay.ReplayDataError,
            r"action_contract_version 8 requires .*cube_to_ball_v1.*signed_rational_v1",
        ):
            replay._validate_contract(selection, [transition])

    def test_contract7_cannot_claim_cube_to_ball_normalization(self):
        replay = self.replay
        selection, transition = self._v8_selection_and_transition()
        selection.manifest["config"]["action_contract_version"] = 7
        transition["infos"]["action_contract_version"] = 7

        with self.assertRaisesRegex(
            replay.ReplayDataError,
            r"action_contract_version 7 requires .*signed_rational_v1.*cube_to_ball_v1",
        ):
            replay._validate_contract(selection, [transition])

    def test_unknown_action_contract_is_rejected_by_shared_matrix(self):
        replay = self.replay
        selection, transition = self._v8_selection_and_transition()
        config = selection.manifest["config"]
        config["action_contract_version"] = 9
        config["cartesian_action_normalization"] = "linear_scale_clip_v1"
        config["ee_delta_scale_m"] = [0.02, 0.02, 0.02]
        config["ee_rotation_delta_scale_rad"] = math.radians(2.0)
        transition["infos"]["action_contract_version"] = 9
        transition["infos"]["cartesian_action_normalization"] = (
            "linear_scale_clip_v1"
        )

        with self.assertRaisesRegex(
            replay.ReplayDataError,
            r"unsupported action_contract_version 9.*4, 5, 6, 7, 8",
        ):
            replay._validate_contract(selection, [transition])

    def test_offline_v8_reconstructs_cumulative_body_frame_se3_deltas(self):
        replay = self.replay

        def quaternion_from_rotvec(value):
            vector = np.asarray(value, dtype=np.float64)
            angle = float(np.linalg.norm(vector))
            if angle == 0.0:
                return np.asarray([1.0, 0.0, 0.0, 0.0])
            return np.concatenate(
                ([math.cos(angle / 2.0)], vector / angle * math.sin(angle / 2.0))
            )

        def quaternion_multiply(left, right):
            lw, lx, ly, lz = left
            rw, rx, ry, rz = right
            result = np.asarray(
                [
                    lw * rw - lx * rx - ly * ry - lz * rz,
                    lw * rx + lx * rw + ly * rz - lz * ry,
                    lw * ry - lx * rz + ly * rw + lz * rx,
                    lw * rz + lx * ry - ly * rx + lz * rw,
                ]
            )
            return result / np.linalg.norm(result)

        translation_deltas = (
            np.asarray([0.009, -0.004, 0.002]),
            np.asarray([-0.003, 0.007, 0.004]),
        )
        rotation_deltas = (
            np.radians(np.asarray([0.8, -0.2, 0.3])),
            np.radians(np.asarray([-0.4, 0.6, 0.2])),
        )
        q0 = quaternion_from_rotvec(np.radians([15.0, -10.0, 55.0]))
        quaternions = [q0]
        rotations = [replay._quat_wxyz_to_matrix(q0)]
        positions = [np.asarray([0.42, -0.18, 0.31])]
        for translation_delta, rotation_delta in zip(
            translation_deltas, rotation_deltas
        ):
            positions.append(
                positions[-1] + rotations[-1] @ translation_delta
            )
            quaternions.append(
                quaternion_multiply(
                    quaternions[-1],
                    quaternion_from_rotvec(rotation_delta),
                )
            )
            rotations.append(
                replay._quat_wxyz_to_matrix(quaternions[-1])
            )

        period_s = 0.1
        transitions = []
        for index, (translation_delta, rotation_delta) in enumerate(
            zip(translation_deltas, rotation_deltas)
        ):
            action = np.empty(7, dtype=np.float32)
            action[:3] = replay.encode_cartesian_delta(
                translation_delta, 0.03, "cube_to_ball_v1"
            )
            action[3:6] = replay.encode_cartesian_delta(
                rotation_delta, math.radians(2.0), "cube_to_ball_v1"
            )
            action[6] = -1.0 if index == 0 else 1.0
            transitions.append(
                {
                    "actions": action,
                    "infos": {
                        "action_contract_version": 8,
                        "cartesian_action_frame": "eef_body",
                        "cartesian_action_normalization": "cube_to_ball_v1",
                        "translation_max_norm_m": 0.03,
                        "rotation_max_norm_rad": math.radians(2.0),
                        "source_frame": index + 1,
                        "next_source_frame": index + 2,
                        "source_frame_gap": 1,
                        "transition_duration_s": period_s,
                        "logical_timestamp_s": index * period_s,
                        "next_logical_timestamp_s": (index + 1) * period_s,
                    },
                }
            )

        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            demo_path = root / "cumulative_demo.pkl"
            source_h5 = root / "cumulative.h5"
            with demo_path.open("wb") as stream:
                pickle.dump(transitions, stream)
            with h5py.File(source_h5, "w") as hf:
                hf.create_dataset(
                    "joints/action/end/position", data=np.asarray(positions)
                )
                hf.create_dataset(
                    "joints/action/end/orientation",
                    data=np.asarray(quaternions),
                )
                hf.create_dataset(
                    "joints/action/effector/position",
                    data=np.asarray([[0.0], [1.0], [0.0]]),
                )
                hf.create_dataset(
                    "timestamp",
                    data=np.asarray([0, 100_000_000, 200_000_000]),
                )
            config = {
                **self._base_config(),
                "translation_max_norm_m": 0.03,
                "rotation_max_norm_rad": math.radians(2.0),
                "timing_semantics": replay.V8_TIMING_SEMANTICS,
                "source_timestamps_role": "provenance_only",
                "demo_transition_period_s": period_s,
            }
            selection = replay.DemoSelection(
                manifest_path=root / "manifest.json",
                manifest={
                    "schema": "rokae_rl_derived_dataset",
                    "schema_version": 8,
                    "config": config,
                    "counts": {
                        "demo_transitions": 2,
                        "raw_source_adjacent_transitions": 2,
                        "retained_adjacent_transitions": 2,
                        "dropped_demo_transitions": 0,
                    },
                },
                episode_entry={
                    "episode": "cumulative",
                    "demo": {"transitions": 2},
                },
                demo_path=demo_path,
                source_h5=source_h5,
            )
            reconstructed = replay.reconstruct_demo(selection, 10.0)
            audit = replay.audit_reconstruction(reconstructed, 0.5)

        self.assertFalse(np.allclose(rotations[0], np.eye(3)))
        self.assertGreater(
            np.linalg.norm(
                (positions[-1] - positions[0])
                - sum(translation_deltas, np.zeros(3))
            ),
            1e-3,
        )
        np.testing.assert_allclose(
            reconstructed.cart_mm_deg[:, :3],
            np.asarray(positions) * 1000.0,
            rtol=0.0,
            atol=1e-5,
        )
        self.assertLess(audit.max_translation_error_mm, 1e-5)
        self.assertLess(audit.max_angular_error_deg, 1e-5)
        np.testing.assert_allclose(
            reconstructed.timestamps_s,
            np.asarray([0.0, 0.1, 0.2]),
            rtol=0.0,
            atol=1e-12,
        )

    def _online_v8_transition(self):
        return {
            "actions": np.asarray(
                [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                dtype=np.float32,
            ),
            "infos": {
                "record_schema": "rokae_hilserl_online_trajectory",
                "record_schema_version": 4,
                "source_episode": "online-v8",
                "action_contract_version": 8,
                "cartesian_action_frame": "eef_body",
                "cartesian_action_normalization": "cube_to_ball_v1",
                "translation_max_norm_m": 0.03,
                "rotation_max_norm_rad": math.radians(2.0),
                "learner_replay_eligible": True,
                "control_source": "policy",
                "monotonic_time_ns": 100_000_000,
                "action_trace": {
                    "cartesian_command_before_mm_deg": [0.0] * 6,
                    "cartesian_command_after_mm_deg": [
                        30.0,
                        0.0,
                        0.0,
                        0.0,
                        0.0,
                        0.0,
                    ],
                    "gripper_command_before_raw": 0.0,
                    "gripper_command_after_raw": 0.0,
                },
            },
        }

    def _load_online_transitions(self, transitions):
        replay = self.replay
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        path = Path(temporary.name) / "online_trajectory.pkl"
        with path.open("wb") as stream:
            pickle.dump(transitions, stream)
        return replay.load_online_actor_trajectory(path, 10.0)

    def test_online_v8_trajectory_parses_scalar_maxima_offline(self):
        transition = self._online_v8_transition()
        trajectory = self._load_online_transitions([transition])

        self.assertEqual(float(trajectory.transitions[0]["actions"][6]), 0.0)
        np.testing.assert_array_equal(
            trajectory.gripper_raw,
            np.asarray([0.0, 0.0]),
        )

        self.assertEqual(trajectory.action_contract_version, 8)
        self.assertEqual(
            trajectory.cartesian_action_normalization,
            "cube_to_ball_v1",
        )
        np.testing.assert_allclose(
            trajectory.translation_action_error_mm,
            np.zeros(1),
            rtol=0.0,
            atol=1e-12,
        )

    def test_online_v4_actionless_human_analysis_replays_physical_trace(self):
        transition = self._online_v8_transition()
        transition.pop("actions")
        info = transition["infos"]
        info.update(
            {
                "learner_replay_eligible": False,
                "control_source": "human_intervention",
                "policy_proposal_accepted": False,
                "action_label_valid": False,
                "intervention_action_out_of_contract": True,
                "skip_replay_reason": (
                    "intervention_action_out_of_contract"
                ),
            }
        )
        info["action_trace"]["cartesian_command_after_mm_deg"] = [
            31.0,
            0.0,
            0.0,
            0.0,
            0.0,
            0.0,
        ]

        trajectory = self._load_online_transitions([transition])

        self.assertEqual(trajectory.record_schema_version, 4)
        self.assertEqual(
            trajectory.control_sources, ("human_intervention",)
        )
        self.assertEqual(trajectory.learner_replay_eligible, (False,))
        self.assertNotIn("actions", trajectory.transitions[0])
        np.testing.assert_array_equal(
            trajectory.cart_mm_deg[:, 0], np.asarray([0.0, 31.0])
        )
        self.assertTrue(
            np.isnan(trajectory.translation_action_error_mm[0])
        )
        self.assertTrue(np.isnan(trajectory.angular_action_error_deg[0]))

    def test_online_v4_runtime_rewrite_audits_executed_action(self):
        transition = self._online_v8_transition()
        info = transition["infos"]
        info.update(
            {
                "learner_replay_eligible": False,
                "control_source": "policy",
                "policy_proposal_accepted": True,
                "intervention_action_out_of_contract": False,
                "skip_replay_reason": "runtime_action_rewrite",
                "runtime_action_rewrite_reasons": [
                    "translation_speed_limited"
                ],
            }
        )

        trajectory = self._load_online_transitions([transition])

        self.assertEqual(trajectory.record_schema_version, 4)
        self.assertEqual(trajectory.control_sources, ("policy",))
        self.assertEqual(trajectory.learner_replay_eligible, (False,))
        np.testing.assert_allclose(
            trajectory.translation_action_error_mm,
            np.zeros(1),
            rtol=0.0,
            atol=1e-12,
        )
        np.testing.assert_allclose(
            trajectory.angular_action_error_deg,
            np.zeros(1),
            rtol=0.0,
            atol=1e-12,
        )

    def test_online_v4_analysis_rows_require_exact_provenance(self):
        cases = []

        eligible_actionless = self._online_v8_transition()
        eligible_actionless.pop("actions")
        cases.append((eligible_actionless, r"actions must be finite shape"))

        invalid_human = self._online_v8_transition()
        invalid_human.pop("actions")
        invalid_human["infos"].update(
            {
                "learner_replay_eligible": False,
                "control_source": "human_intervention",
                "action_label_valid": True,
                "intervention_action_out_of_contract": True,
                "skip_replay_reason": (
                    "intervention_action_out_of_contract"
                ),
            }
        )
        cases.append((invalid_human, r"invalid actionless human analysis"))

        invalid_rewrite = self._online_v8_transition()
        invalid_rewrite["infos"].update(
            {
                "learner_replay_eligible": False,
                "control_source": "policy",
                "policy_proposal_accepted": True,
                "skip_replay_reason": "runtime_action_rewrite",
                "runtime_action_rewrite_reasons": [],
            }
        )
        cases.append((invalid_rewrite, r"invalid runtime-rewrite analysis"))

        for transition, message in cases:
            with self.subTest(message=message), self.assertRaisesRegex(
                self.replay.ReplayDataError, message
            ):
                self._load_online_transitions([transition])

    def test_online_v3_eligible_trajectory_remains_compatible(self):
        transition = self._online_v8_transition()
        transition["infos"]["record_schema_version"] = 3

        trajectory = self._load_online_transitions([transition])

        self.assertEqual(trajectory.record_schema_version, 3)
        np.testing.assert_allclose(
            trajectory.translation_action_error_mm,
            np.zeros(1),
            rtol=0.0,
            atol=1e-12,
        )

    def test_online_action_contract_version_must_be_an_exact_integer(self):
        replay = self.replay
        for value in (True, 8.9):
            with self.subTest(value=value):
                transition = self._online_v8_transition()
                transition["infos"]["action_contract_version"] = value
                with self.assertRaisesRegex(
                    replay.ReplayDataError,
                    r"online transition 0 action_contract_version.*exact integer",
                ):
                    self._load_online_transitions([transition])

    def test_online_contracts_fail_through_the_shared_matrix(self):
        replay = self.replay
        cases = (
            (
                7,
                r"action_contract_version 7 requires .*signed_rational_v1"
                r".*linear_scale_clip_v1",
            ),
            (
                9,
                r"unsupported action_contract_version 9.*4, 5, 6, 7, 8",
            ),
        )
        for version, message in cases:
            with self.subTest(version=version):
                transition = self._online_v8_transition()
                info = transition["infos"]
                info["action_contract_version"] = version
                info["cartesian_action_normalization"] = (
                    "linear_scale_clip_v1"
                )
                with self.assertRaisesRegex(
                    replay.ReplayDataError,
                    message,
                ):
                    self._load_online_transitions([transition])


class ReplayAuditOnlyIsolationTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.replay = _load_file_module(
            "_replay_rl_v8_audit_isolation", "replay_rl.py"
        )

    def test_audit_only_returns_before_backend_or_profile_resolution(self):
        replay = self.replay
        demo = mock.Mock()
        audit = mock.Mock()
        with mock.patch.object(
            replay, "resolve_demo_selection", return_value=mock.Mock()
        ), mock.patch.object(
            replay, "reconstruct_demo", return_value=demo
        ), mock.patch.object(
            replay, "audit_reconstruction", return_value=audit
        ), mock.patch.object(
            replay, "print_audit", return_value=None
        ), mock.patch.object(
            replay, "audit_loss_reasons", return_value=[]
        ), mock.patch.object(
            replay,
            "_load_h5_replayer",
            side_effect=AssertionError("backend loaded during audit"),
        ) as backend_loader, mock.patch.object(
            replay,
            "resolve_source_replay_selection",
            side_effect=AssertionError("profile resolved during audit"),
        ) as profile_resolver:
            result = replay.main(["offline-demo"])

        self.assertEqual(result, 0)
        backend_loader.assert_not_called()
        profile_resolver.assert_not_called()


if __name__ == "__main__":
    unittest.main()
