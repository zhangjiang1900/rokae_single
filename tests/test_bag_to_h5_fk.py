import sys
import types
import unittest
import tempfile
import json
from pathlib import Path

import h5py
import numpy as np


def _install_ros_stubs():
    for name in [
        "rosbag2_py",
        "rclpy",
        "rclpy.serialization",
        "sensor_msgs",
        "sensor_msgs.msg",
        "driver_pvt",
        "driver_pvt.msg",
        "end_pos",
        "end_pos.msg",
    ]:
        sys.modules.setdefault(name, types.ModuleType(name))

    sys.modules["rclpy.serialization"].deserialize_message = lambda *_args, **_kwargs: None
    sensor_msgs = sys.modules["sensor_msgs.msg"]
    sensor_msgs.CameraInfo = type("CameraInfo", (), {})
    sensor_msgs.CompressedImage = type("CompressedImage", (), {})
    sensor_msgs.Image = type("Image", (), {})
    sys.modules["driver_pvt.msg"].DriverPVT = type("DriverPVT", (), {})
    sys.modules["end_pos.msg"].EndPos = type("EndPos", (), {})


_install_ros_stubs()

import bag_to_h5  # noqa: E402


class BagToH5ForwardKinematicsTest(unittest.TestCase):
    def _minimal_streams_without_end_topic(self):
        q0 = np.array([0.0, 0.18, 0.0, 0.84, 0.01, 0.53, 0.02], dtype=np.float32)
        q1 = np.array([0.02, 0.20, -0.01, 0.82, 0.02, 0.54, 0.01], dtype=np.float32)
        q2 = np.array([0.03, 0.21, -0.02, 0.81, 0.03, 0.55, 0.00], dtype=np.float32)
        s_arm = np.stack([q0, q1, q2], axis=0)
        return {
            "params": {
                "head": {},
                "left": {},
                "right": {},
            },
            "cameras": {
                "head/color": (np.array([], dtype=np.int64), []),
                "head/depth": (np.array([], dtype=np.int64), []),
                "left/color": (np.array([], dtype=np.int64), []),
                "left/depth": (np.array([], dtype=np.int64), []),
                "right/color": (np.array([], dtype=np.int64), []),
                "right/depth": (np.array([], dtype=np.int64), []),
            },
            "pvt": {
                "ts": np.array([100, 200, 300], dtype=np.int64),
                "s_arm": s_arm,
                "a_arm": s_arm + np.float32(0.01),
                "s_eff": np.array([[1.0], [1.0], [0.0]], dtype=np.float32),
                "a_eff": np.array([[1.0], [0.0], [0.0]], dtype=np.float32),
                "s_vel": np.zeros((3, 7), dtype=np.float32),
                "s_tau": np.zeros((3, 7), dtype=np.float32),
            },
            "end": {
                "ts": np.array([], dtype=np.int64),
                "s_pos": np.empty((0, 3), dtype=np.float32),
                "s_ori": np.empty((0, 4), dtype=np.float32),
                "a_pos": np.empty((0, 3), dtype=np.float32),
                "a_ori": np.empty((0, 4), dtype=np.float32),
            },
        }

    def test_normalize_writes_fk_end_pose_from_joint_positions_without_end_topic(self):
        streams = self._minimal_streams_without_end_topic()
        with h5py.File("unused", "w", driver="core", backing_store=False) as h:
            n_frames, _ = bag_to_h5.write_normalize(h, streams, Path("/tmp/bag"))

            self.assertEqual(n_frames, 3)
            self.assertIn("joints/state/end/position", h)
            self.assertIn("joints/action/end/position", h)

            state_pos = h["joints/state/end/position"][:]
            state_ori = h["joints/state/end/orientation"][:]
            action_arm = h["joints/action/arm/position"][:]
            action_pos = h["joints/action/end/position"][:]
            action_ori = h["joints/action/end/orientation"][:]

        expected_state_pos, expected_state_ori = bag_to_h5.fk_tool_pose_from_joints(
            streams["pvt"]["s_arm"]
        )
        np.testing.assert_allclose(action_arm, streams["pvt"]["a_arm"])
        expected_action_pos, expected_action_ori = bag_to_h5.fk_tool_pose_from_joints(action_arm)

        np.testing.assert_allclose(state_pos, expected_state_pos, atol=1e-6)
        np.testing.assert_allclose(action_pos, expected_action_pos, atol=1e-6)
        np.testing.assert_allclose(state_ori, expected_state_ori, atol=1e-6)
        np.testing.assert_allclose(action_ori, expected_action_ori, atol=1e-6)
        np.testing.assert_allclose(np.linalg.norm(state_ori, axis=1), 1.0, atol=1e-6)
        np.testing.assert_allclose(np.linalg.norm(action_ori, axis=1), 1.0, atol=1e-6)

    def test_normalize_prefers_measured_end_pose_and_keeps_action_fk(self):
        streams = self._minimal_streams_without_end_topic()
        streams["end"] = {
            "ts": np.array([90, 210, 290], dtype=np.int64),
            "s_pos": np.array(
                [[0.41, 0.11, 0.51], [0.42, 0.12, 0.52], [0.43, 0.13, 0.53]],
                dtype=np.float32,
            ),
            "s_ori": np.array(
                [[1.0, 0.0, 0.0, 0.0], [0.99, 0.01, 0.0, 0.0], [0.98, 0.02, 0.0, 0.0]],
                dtype=np.float32,
            ),
            "a_pos": np.zeros((3, 3), dtype=np.float32),
            "a_ori": np.zeros((3, 4), dtype=np.float32),
        }

        with h5py.File("unused", "w", driver="core", backing_store=False) as h:
            n_frames, algorithm = bag_to_h5.write_normalize(h, streams, Path("/tmp/bag"))
            state_pos = h["joints/state/end/position"][:]
            state_ori = h["joints/state/end/orientation"][:]
            action_arm = h["joints/action/arm/position"][:]
            action_pos = h["joints/action/end/position"][:]

        self.assertEqual(n_frames, 3)
        self.assertEqual(
            algorithm,
            "normalize_state-sampler_end_pos_action-joint_fk_tool_fallback",
        )
        np.testing.assert_allclose(state_pos, streams["end"]["s_pos"])
        np.testing.assert_allclose(state_ori, streams["end"]["s_ori"])

        expected_action_pos, _ = bag_to_h5.fk_tool_pose_from_joints(action_arm)
        np.testing.assert_allclose(action_pos, expected_action_pos, atol=1e-6)
        self.assertFalse(np.allclose(action_pos, streams["end"]["a_pos"]))

    def test_camera_metadata_comes_from_sampler_toml_when_camera_info_is_missing(self):
        with tempfile.TemporaryDirectory() as tmp:
            cfg = Path(tmp) / "config.toml"
            cfg.write_text(
                """
[[cameras]]
name = "right"
manufacturer = "RealSense"
mode = "D435"
sn = "342222071019"
color_fps = 30
width = 640
height = 480
""",
                encoding="utf-8",
            )

            camera_cfgs = bag_to_h5.load_camera_config_metadata(cfg)
            params = bag_to_h5.intrinsics_dict([], camera_cfgs["right"])

        self.assertEqual(params["manufacturer"], "RealSense")
        self.assertEqual(params["mode"], "D435")
        self.assertEqual(params["SN"], "342222071019")
        self.assertEqual(params["fps"], 30)
        self.assertEqual(params["width"], 640)
        self.assertEqual(params["height"], 480)


class BagToH5TimelineAlignmentTest(unittest.TestCase):
    def test_terminal_reward_handles_empty_and_nonempty_timelines(self):
        with h5py.File("unused", "w", driver="core", backing_store=False) as h:
            reward = bag_to_h5._write_terminal_reward(h, 4)
            np.testing.assert_array_equal(reward, [0.0, 0.0, 0.0, 1.0])
            self.assertEqual(reward.dtype, np.dtype(np.float32))

        with h5py.File("unused", "w", driver="core", backing_store=False) as h:
            reward = bag_to_h5._write_terminal_reward(h, 0)
            self.assertEqual(reward.shape, (0,))

    def _streams_with_cameras_and_cartesian_action(self):
        streams = BagToH5ForwardKinematicsTest()._minimal_streams_without_end_topic()
        pvt_ts = np.arange(0, 120, 20, dtype=np.int64) * 1_000_000
        base = np.linspace(0.0, 0.05, len(pvt_ts), dtype=np.float32)[:, None]
        state_arm = np.repeat(base, 7, axis=1)
        action_arm = state_arm + np.float32(0.2)
        streams["pvt"] = {
            "ts": pvt_ts,
            "s_arm": state_arm,
            "a_arm": action_arm,
            "s_eff": np.zeros((len(pvt_ts), 1), dtype=np.float32),
            "a_eff": np.ones((len(pvt_ts), 1), dtype=np.float32),
            "s_vel": np.zeros((len(pvt_ts), 7), dtype=np.float32),
            "s_tau": np.zeros((len(pvt_ts), 7), dtype=np.float32),
        }

        camera_times_ms = {
            "head/color": [5, 38, 71, 104],
            "left/color": [6, 39, 72, 105],
            "right/color": [7, 40, 73, 106],
        }
        for key in streams["cameras"]:
            if key in camera_times_ms:
                ts = np.asarray(camera_times_ms[key], dtype=np.int64) * 1_000_000
                frames = [np.asarray([i], dtype=np.uint8) for i in range(len(ts))]
                streams["cameras"][key] = (ts, frames)

        end_pos = np.column_stack(
            [0.4 + np.arange(len(pvt_ts)) * 0.001,
             np.zeros(len(pvt_ts)),
             np.full(len(pvt_ts), 0.3)]
        ).astype(np.float32)
        end_ori = np.repeat(
            np.asarray([[1.0, 0.0, 0.0, 0.0]], dtype=np.float32),
            len(pvt_ts), axis=0,
        )
        streams["end"] = {
            "ts": pvt_ts.copy(),
            "s_pos": end_pos,
            "s_ori": end_ori,
            "a_pos": end_pos + np.asarray([0.05, 0.0, 0.0], dtype=np.float32),
            "a_ori": end_ori.copy(),
        }
        return streams

    def test_camera_and_joint_alignment_use_real_master_timestamps(self):
        streams = self._streams_with_cameras_and_cartesian_action()

        camera_grid, _, _ = bag_to_h5.build_master_grid(streams, "camera")
        joint_grid, _, _ = bag_to_h5.build_master_grid(streams, "joint")

        np.testing.assert_array_equal(
            camera_grid,
            np.asarray([5, 38, 71, 104], dtype=np.int64) * 1_000_000,
        )
        np.testing.assert_array_equal(
            joint_grid,
            np.asarray([0, 20, 40, 60, 80, 100], dtype=np.int64) * 1_000_000,
        )

    def test_joint_alignment_keeps_true_action_and_repeats_camera_frames(self):
        streams = self._streams_with_cameras_and_cartesian_action()
        with h5py.File("unused", "w", driver="core", backing_store=False) as h:
            n_frames, _, _ = bag_to_h5.write_aligned(h, streams, "joint")
            action_arm = h["joints/action/arm/position"][:]
            action_end = h["joints/action/end/position"][:]
            head_frames = [bytes(x) for x in h["cameras/head/color/data"][:]]
            root_ts = h["timestamp"][:]
            joint_ts = h["joints/timestamp"][:]

        expected_indices = np.asarray([0, 1, 2, 3, 4, 5])
        self.assertEqual(n_frames, 6)
        np.testing.assert_allclose(
            action_arm,
            streams["pvt"]["a_arm"][expected_indices],
        )
        np.testing.assert_allclose(
            action_end,
            streams["end"]["a_pos"][expected_indices],
        )
        np.testing.assert_array_equal(root_ts, joint_ts)
        self.assertLess(len(set(head_frames)), len(head_frames))

    def test_convert_all_uses_explicit_output_names(self):
        from unittest import mock

        streams = self._streams_with_cameras_and_cartesian_action()
        with tempfile.TemporaryDirectory() as tmp:
            rec_dir = Path(tmp) / "demo"
            bag_dir = rec_dir / "bag"
            bag_dir.mkdir(parents=True)
            (bag_dir / "bag_0.db3").touch()
            with mock.patch.object(bag_to_h5, "decode_everything", return_value=streams):
                output = bag_to_h5.convert_all(rec_dir)

            self.assertEqual(
                set(output), {"normalize", "align_camera", "align_joint"}
            )
            self.assertEqual(output["normalize"].name, "demo_normalize.h5")
            self.assertEqual(output["align_camera"].name, "demo_align_camera.h5")
            self.assertEqual(output["align_joint"].name, "demo_align_joint.h5")
            self.assertTrue(all(path.exists() for path in output.values()))
            for mode, h5_path in output.items():
                with h5py.File(h5_path, "r") as h:
                    self.assertNotIn("joints/end_topic_backup", h)
                    metadata = h["metadata.json"][()].decode()
                    self.assertIn('"primary_action_space": "cartesian"', metadata)
                    self.assertNotIn("end_pose_backup", metadata)
                    reward = h["reward"][:]
                    timeline_key = (
                        "joints/timestamp" if mode == "normalize" else "timestamp"
                    )
                    self.assertEqual(reward.dtype, np.dtype(np.float32))
                    self.assertEqual(reward.shape, h[timeline_key].shape)
                    np.testing.assert_array_equal(reward[:-1], 0.0)
                    self.assertEqual(float(reward[-1]), 1.0)
                    self.assertIn(
                        f'"reward_timeline": "{timeline_key}"', metadata
                    )

            with h5py.File(output["normalize"], "r") as h:
                # Native stream offsets are retained against one Bag origin;
                # normalize does not independently force every stream to t=0.
                self.assertEqual(int(h["joints/timestamp"][0]), 0)
                self.assertEqual(
                    int(h["cameras/head/color/timestamp"][0]), 5_000_000
                )

    def test_control_profile_snapshot_is_embedded_and_drives_action_space(self):
        streams = self._streams_with_cameras_and_cartesian_action()
        snapshot = {
            "schema_version": 1,
            "profile": "vr_joint",
            "profiles_match": True,
            "profile_consistent": True,
            "system": {"profile": "vr_joint"},
            "arm": {"profile": "vr_joint"},
            "events": [],
        }
        with tempfile.TemporaryDirectory() as tmp:
            rec_dir = Path(tmp) / "take"
            bag_dir = rec_dir / "bag"
            bag_dir.mkdir(parents=True)
            (rec_dir / "control_profile.json").write_text(
                json.dumps(snapshot), encoding="utf-8"
            )

            with h5py.File("unused", "w", driver="core", backing_store=False) as h:
                bag_to_h5.write_params_meta(
                    h, streams, bag_dir, "normalize", "native", 6, None
                )
                metadata = json.loads(h["metadata.json"][()].decode())

        self.assertEqual(metadata["control_profile"], snapshot)
        self.assertEqual(metadata["notes"]["primary_action_space"], "joint")

    def test_absent_control_profile_keeps_pose_validity_fallback(self):
        streams = self._streams_with_cameras_and_cartesian_action()
        with tempfile.TemporaryDirectory() as tmp:
            bag_dir = Path(tmp) / "take" / "bag"
            bag_dir.mkdir(parents=True)
            with h5py.File("unused", "w", driver="core", backing_store=False) as h:
                bag_to_h5.write_params_meta(
                    h, streams, bag_dir, "normalize", "native", 6, None
                )
                metadata = json.loads(h["metadata.json"][()].decode())

        self.assertNotIn("control_profile", metadata)
        self.assertEqual(metadata["notes"]["primary_action_space"], "cartesian")


if __name__ == "__main__":
    unittest.main()
