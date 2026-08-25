import contextlib
import importlib.util
import io
import json
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

import h5py
import numpy as np


MODULE_PATH = (
    Path(__file__).resolve().parents[1]
    / "src"
    / "reinforcement_learning"
    / "reward_mark.py"
)


def _load_reward_mark():
    if not MODULE_PATH.is_file():
        return None
    spec = importlib.util.spec_from_file_location("reward_mark", MODULE_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


reward_mark = _load_reward_mark()


def make_source(
    root: Path,
    episode: str = "16_18_59",
    alignment: str = "camera",
    frames: int = 6,
) -> Path:
    episode_dir = root / episode
    episode_dir.mkdir(parents=True)
    suffix = "align_camera" if alignment == "camera" else "align_joint"
    path = episode_dir / f"{episode}_{suffix}.h5"
    timestamps = np.arange(frames, dtype=np.int64) * 33_333_333
    with h5py.File(path, "w") as hf:
        hf.attrs["root_attr"] = "preserve-me"
        hf.create_dataset("timestamp", data=timestamps)
        payload = hf.create_dataset(
            "payload", data=np.arange(frames * 2).reshape(frames, 2)
        )
        payload.attrs["units"] = "test-units"
        hf.create_dataset("reward", data=np.ones(frames, dtype=np.float32))
        hf.create_dataset("is_success", data=np.uint8(1))
        metadata = hf.create_dataset(
            "metadata.json",
            data=json.dumps(
                {
                    "time_align_info": {
                        "mode": suffix,
                        "fps": 30.0 if alignment == "camera" else 50.0,
                        "frame_count": frames,
                    },
                    "notes": {
                        "keep": "yes",
                        "reward_semantics": "old terminal reward",
                        "reward_timeline": "timestamp",
                    },
                }
            ),
        )
        metadata.attrs["format"] = "json"
    return path


def read_metadata(hf: h5py.File) -> dict:
    value = hf["metadata.json"][()]
    if isinstance(value, bytes):
        value = value.decode("utf-8")
    return json.loads(str(value))


class RewardRuleTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(
            reward_mark,
            "standalone src/reinforcement_learning/reward_mark.py is missing",
        )

    def test_later_inclusive_ranges_override_earlier_ranges(self):
        rules = [
            reward_mark.RewardRule(2, 5, 1.0),
            reward_mark.RewardRule(5, 5, 100.0),
        ]

        actual = reward_mark.build_reward_array(6, rules)

        np.testing.assert_array_equal(actual, [0, 1, 1, 1, 100, 0])
        self.assertEqual(actual.dtype, np.dtype(np.float32))

    def test_rule_validation_rejects_invalid_frames_and_nonfinite_values(self):
        invalid = [
            (0, 1, 1),
            (3, 2, 1),
            (1, 7, 1),
            (1.5, 2, 1),
            (True, 2, 1),
            (1, 1, np.nan),
            (1, 1, np.inf),
            (1, 1, "not-a-number"),
        ]
        for start, end, value in invalid:
            with self.subTest(start=start, end=end, value=value):
                with self.assertRaises(reward_mark.RewardMarkError):
                    reward_mark.validate_rule(start, end, value, frame_count=6)

    def test_success_is_a_required_binary_integer(self):
        self.assertEqual(reward_mark.validate_is_success(0), np.uint8(0))
        self.assertEqual(reward_mark.validate_is_success(1), np.uint8(1))
        for value in (None, -1, 2, True, False, 1.0, "1"):
            with self.subTest(value=value):
                with self.assertRaises(reward_mark.RewardMarkError):
                    reward_mark.validate_is_success(value)


class RewardSourceWriterTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(reward_mark)
        for name in (
            "discover_episode_sources",
            "inspect_h5_source",
            "reward_output_path",
            "write_reward_copy",
        ):
            self.assertTrue(hasattr(reward_mark, name), f"missing function: {name}")

    def test_discovers_alignment_sources_and_uses_exact_output_names(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            make_source(root, "16_18_59", "camera")
            make_source(root, "16_19_00", "joint")
            (root / "discard" / "discarded").mkdir(parents=True)
            (root / "rollout" / "camera").mkdir(parents=True)

            camera_sources = reward_mark.discover_episode_sources(root, "camera")
            joint_sources = reward_mark.discover_episode_sources(root, "joint")

            self.assertEqual(
                [source.episode for source in camera_sources], ["16_18_59"]
            )
            self.assertEqual(
                [source.episode for source in joint_sources], ["16_19_00"]
            )
            self.assertEqual(
                reward_mark.reward_output_path(root, camera_sources[0]),
                root.resolve()
                / "rollout"
                / "camera"
                / "16_18_59_camera_reward.h5",
            )
            self.assertEqual(
                reward_mark.reward_output_path(root, joint_sources[0]),
                root.resolve()
                / "rollout"
                / "joint"
                / "16_19_00_joint_reward.h5",
            )

    def test_rejects_ambiguous_sources_and_mismatched_camera_lengths(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            path = make_source(root, "16_18_59", "camera")
            duplicate = path.with_name("duplicate_align_camera.h5")
            duplicate.touch()
            with self.assertRaisesRegex(RuntimeError, "multiple"):
                reward_mark.discover_episode_sources(root, "camera")

        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            path = make_source(root, "16_18_59", "camera")
            with h5py.File(path, "r+") as hf:
                hf.create_dataset(
                    "cameras/head/color/data",
                    data=np.arange(5, dtype=np.uint8),
                )
            source = reward_mark.EpisodeSource(
                "16_18_59", path.parent, path, "camera"
            )
            with self.assertRaisesRegex(
                reward_mark.RewardMarkError, "does not match"
            ):
                reward_mark.inspect_h5_source(source)

    def test_writes_complete_copy_and_replaces_legacy_annotations(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            source_path = make_source(root)
            source = reward_mark.discover_episode_sources(root, "camera")[0]
            source_bytes = source_path.read_bytes()

            output = reward_mark.write_reward_copy(
                source,
                [
                    reward_mark.RewardRule(2, 4, 1),
                    reward_mark.RewardRule(4, 4, 100),
                ],
                is_success=0,
            )

            self.assertEqual(
                output,
                root
                / "rollout"
                / "camera"
                / "16_18_59_camera_reward.h5",
            )
            self.assertEqual(source_path.read_bytes(), source_bytes)
            with h5py.File(source_path, "r") as original:
                np.testing.assert_array_equal(
                    original["reward"][:], np.ones(6, dtype=np.float32)
                )
                self.assertEqual(int(original["is_success"][()]), 1)
            with h5py.File(output, "r") as marked:
                np.testing.assert_array_equal(
                    marked["reward"][:], [0, 1, 1, 100, 0, 0]
                )
                self.assertEqual(marked["reward"].dtype, np.dtype("float32"))
                self.assertEqual(marked["is_success"].shape, ())
                self.assertEqual(marked["is_success"].dtype, np.dtype("uint8"))
                self.assertEqual(int(marked["is_success"][()]), 0)
                np.testing.assert_array_equal(
                    marked["payload"][:], np.arange(12).reshape(6, 2)
                )
                self.assertEqual(marked["payload"].attrs["units"], "test-units")
                self.assertEqual(marked.attrs["root_attr"], "preserve-me")
                self.assertEqual(marked["metadata.json"].attrs["format"], "json")
                metadata = read_metadata(marked)
                self.assertEqual(metadata["notes"]["keep"], "yes")
                self.assertNotEqual(
                    metadata["notes"]["reward_semantics"], "old terminal reward"
                )
                self.assertEqual(
                    metadata["reward_annotation"]["frame_index_base"], 1
                )
                self.assertEqual(metadata["reward_annotation"]["is_success"], 0)
                self.assertEqual(
                    metadata["reward_annotation"]["rules"][1]["value"], 100.0
                )

    def test_existing_output_needs_overwrite_and_invalid_input_is_non_destructive(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            make_source(root)
            source = reward_mark.discover_episode_sources(root, "camera")[0]
            output = reward_mark.write_reward_copy(
                source,
                [reward_mark.RewardRule(1, 1, 1)],
                is_success=1,
            )
            original_output = output.read_bytes()

            with self.assertRaises(FileExistsError):
                reward_mark.write_reward_copy(
                    source,
                    [reward_mark.RewardRule(2, 2, 2)],
                    is_success=0,
                )
            with self.assertRaises(reward_mark.RewardMarkError):
                reward_mark.write_reward_copy(
                    source,
                    [reward_mark.RewardRule(2, 2, 2)],
                    is_success=None,
                    overwrite=True,
                )

            self.assertEqual(output.read_bytes(), original_output)
            self.assertEqual(list(output.parent.glob("*.tmp.h5")), [])


class RewardCliTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(reward_mark)
        for name in ("build_arg_parser", "print_listing", "launch_gui", "main"):
            self.assertTrue(hasattr(reward_mark, name), f"missing function: {name}")

    def test_parser_defaults_to_camera_and_module_is_isolated(self):
        parser = reward_mark.build_arg_parser()
        args = parser.parse_args(["/tmp/record-date"])

        self.assertEqual(args.data_dir, Path("/tmp/record-date"))
        self.assertEqual(args.alignment, "camera")
        self.assertIsNone(args.episode)
        self.assertFalse(args.list_only)
        source = MODULE_PATH.read_text(encoding="utf-8")
        self.assertNotIn("import rl_mark", source)
        self.assertNotIn("from rl_mark", source)

    def test_list_only_prints_discovered_episode_and_output_path(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            make_source(root, "16_18_59", "camera")
            output = io.StringIO()

            with contextlib.redirect_stdout(output):
                result = reward_mark.print_listing(root, "camera")

            self.assertEqual(result, 0)
            listing = output.getvalue()
            self.assertIn("16_18_59", listing)
            self.assertIn("16_18_59_align_camera.h5", listing)
            self.assertIn("16_18_59_camera_reward.h5", listing)

    def test_main_resolves_directory_and_launches_selected_episode(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            make_source(root, "16_18_59", "joint")
            argv = [
                "reward_mark.py",
                str(root),
                "--alignment",
                "joint",
                "--episode",
                "16_18_59",
            ]
            with mock.patch.object(sys, "argv", argv), mock.patch.object(
                reward_mark, "launch_gui"
            ) as launch_gui:
                result = reward_mark.main()

            self.assertEqual(result, 0)
            launch_gui.assert_called_once_with(
                root.resolve(), "joint", "16_18_59"
            )


if __name__ == "__main__":
    unittest.main()
