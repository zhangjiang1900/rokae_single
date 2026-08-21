import importlib.util
import json
import sys
import tempfile
import unittest
from pathlib import Path
from types import ModuleType, SimpleNamespace
from unittest import mock

import h5py
import numpy as np


def _load_replay_module():
    path = Path(__file__).resolve().parents[1] / "src/vla/openpi-client/replay_h5_rokae.py"
    spec = importlib.util.spec_from_file_location("replay_h5_rokae", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


replay = _load_replay_module()


class FakeShmChannel:
    def __init__(self, data):
        self.data = data

    def read(self):
        return self.data

    def set(self, data):
        self.data = type(data).from_buffer_copy(bytes(data))


class ReplayH5RokaeModesTest(unittest.TestCase):
    def _make_h5(self, path: Path, primary_action_space=None, zero_joint_action=False):
        with h5py.File(path, "w") as h:
            h.create_dataset("timestamp", data=np.array([0, 33_333_333], dtype=np.int64))
            h.create_dataset(
                "joints/action/arm/position",
                data=(
                    np.zeros((2, 7), dtype=np.float64)
                    if zero_joint_action
                    else np.array([[0.0, 0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
                                   [0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7]], dtype=np.float64)
                ),
            )
            h.create_dataset("joints/action/effector/position", data=np.array([[0.0], [1.0]]))
            h.create_dataset(
                "joints/action/end/position",
                data=np.array([[0.4, 0.0, 0.5], [0.41, 0.0, 0.52]], dtype=np.float64),
            )
            h.create_dataset(
                "joints/action/end/orientation",
                data=np.array([[1.0, 0.0, 0.0, 0.0], [1.0, 0.0, 0.0, 0.0]], dtype=np.float64),
            )
            if primary_action_space is not None:
                h.create_dataset(
                    "metadata.json",
                    data=json.dumps({"notes": {"primary_action_space": primary_action_space}}),
                )

    def _write_control_profile(self, recording_dir: Path, profile="vr_cart", **overrides):
        payload = {
            "profile": profile,
            "profiles_match": True,
            "profile_consistent": True,
            "events": [],
            "arm": {"profile": profile},
            "system": {"profile": profile},
        }
        payload.update(overrides)
        (recording_dir / "control_profile.json").write_text(
            json.dumps(payload), encoding="utf-8"
        )
        return payload

    def test_recording_directory_resolves_selected_alignment(self):
        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            camera_h5 = recording_dir / "episode_align_camera.h5"
            joint_h5 = recording_dir / "episode_align_joint.h5"
            camera_h5.touch()
            joint_h5.touch()

            self.assertEqual(
                replay.resolve_replay_h5_path(recording_dir, "camera"),
                camera_h5.resolve(),
            )
            self.assertEqual(
                replay.resolve_replay_h5_path(recording_dir, "joint"),
                joint_h5.resolve(),
            )

    def test_complete_h5_path_is_kept(self):
        with tempfile.TemporaryDirectory() as tmp:
            h5_path = Path(tmp) / "explicit.h5"
            h5_path.touch()

            resolved = replay.resolve_replay_h5_path(h5_path, "camera")

        self.assertEqual(resolved, h5_path.resolve())

    def test_recording_directory_rejects_missing_selected_alignment(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaisesRegex(FileNotFoundError, "align_camera"):
                replay.resolve_replay_h5_path(Path(tmp), "camera")

    def test_recording_directory_rejects_multiple_selected_alignments(self):
        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            (recording_dir / "first_align_camera.h5").touch()
            (recording_dir / "second_align_camera.h5").touch()

            with self.assertRaisesRegex(ValueError, "found 2"):
                replay.resolve_replay_h5_path(recording_dir, "camera")

    def test_control_profile_defaults_to_valid_sidecar(self):
        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            self._write_control_profile(recording_dir)

            profile, source = replay.load_and_resolve_control_profile(
                recording_dir, requested_profile=None
            )

        self.assertEqual(profile, "vr_cart")
        self.assertEqual(source, "control_profile.json")

    def test_explicit_profile_must_match_sidecar(self):
        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            self._write_control_profile(recording_dir)

            matching, source = replay.load_and_resolve_control_profile(
                recording_dir, requested_profile="vr_cart"
            )
            with self.assertRaisesRegex(ValueError, "does not match"):
                replay.load_and_resolve_control_profile(
                    recording_dir, requested_profile="rl_cart"
                )

        self.assertEqual(matching, "vr_cart")
        self.assertEqual(source, "cli+control_profile.json")

    def test_control_profile_rejects_inconsistent_flags(self):
        for field in ("profiles_match", "profile_consistent"):
            with self.subTest(field=field), tempfile.TemporaryDirectory() as tmp:
                recording_dir = Path(tmp)
                self._write_control_profile(recording_dir, **{field: False})

                with self.assertRaisesRegex(ValueError, field):
                    replay.load_and_resolve_control_profile(recording_dir, None)

    def test_control_profile_rejects_arm_system_mismatch(self):
        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            self._write_control_profile(
                recording_dir,
                arm={"profile": "vr_cart"},
                system={"profile": "vla_cart"},
            )

            with self.assertRaisesRegex(ValueError, "top-level, arm, and system"):
                replay.load_and_resolve_control_profile(recording_dir, None)

    def test_control_profile_rejects_profile_change_events(self):
        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            self._write_control_profile(recording_dir, events=[{"profile": "rl_cart"}])

            with self.assertRaisesRegex(ValueError, "events"):
                replay.load_and_resolve_control_profile(recording_dir, None)

    def test_control_profile_rejects_unsupported_profile(self):
        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            self._write_control_profile(recording_dir, profile="unknown_cart")

            with self.assertRaisesRegex(ValueError, "unsupported profile"):
                replay.load_and_resolve_control_profile(recording_dir, None)

    def test_profile_geometry_must_match_h5_action_space(self):
        with tempfile.TemporaryDirectory() as tmp:
            h5_path = Path(tmp) / "episode_align_joint.h5"
            self._make_h5(h5_path, primary_action_space="joint")

            with self.assertRaisesRegex(ValueError, "requires cartesian.*reports joint"):
                replay.resolve_profile_command_space(h5_path, "action", "vr_cart")

    def test_mode_accepts_only_six_exact_profiles(self):
        parser = replay.build_arg_parser()
        for profile in replay.EXACT_PROFILES:
            with self.subTest(profile=profile):
                args = parser.parse_args(["--h5_path", "episode", "--mode", profile])
                self.assertEqual(args.profile, profile)

        for legacy_mode in ("joint", "cartesian"):
            with self.subTest(legacy_mode=legacy_mode), self.assertRaises(SystemExit), \
                    mock.patch("sys.stderr"):
                parser.parse_args(["--h5_path", "episode", "--mode", legacy_mode])

    def test_align_defaults_to_camera_and_accepts_joint(self):
        parser = replay.build_arg_parser()

        default_args = parser.parse_args(["--h5_path", "episode"])
        joint_args = parser.parse_args(["--h5_path", "episode", "--align", "joint"])

        self.assertEqual(default_args.align, "camera")
        self.assertEqual(joint_args.align, "joint")

    def test_command_space_option_is_removed(self):
        parser = replay.build_arg_parser()
        with self.assertRaises(SystemExit), mock.patch("sys.stderr"):
            parser.parse_args(["--h5_path", "episode", "--command-space", "joint"])

    def test_exact_profiles_map_to_exact_arm_services(self):
        expected = {
            "vr_joint": "/arm/switch_servo_vr_joint",
            "vr_cart": "/arm/switch_servo_vr_cart",
            "vla_joint": "/arm/switch_servo_vla_joint",
            "vla_cart": "/arm/switch_servo_vla_cart",
            "rl_joint": "/arm/switch_servo_rl_joint",
            "rl_cart": "/arm/switch_servo_rl_cart",
        }

        for profile, service_name in expected.items():
            with self.subTest(profile=profile):
                self.assertEqual(replay.SERVO_SERVICE_NAMES[profile], service_name)

    def test_selection_defaults_to_sidecar_profile_and_exact_service(self):
        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            camera_h5 = recording_dir / "episode_align_camera.h5"
            self._make_h5(camera_h5, primary_action_space="cartesian")
            self._write_control_profile(recording_dir, profile="vr_cart")
            args = replay.build_arg_parser().parse_args(
                ["--h5_path", str(recording_dir)]
            )

            selection = replay.resolve_replay_selection(args)

        self.assertEqual(selection.h5_path, camera_h5.resolve())
        self.assertEqual(selection.alignment, "camera")
        self.assertEqual(selection.profile, "vr_cart")
        self.assertEqual(selection.profile_source, "control_profile.json")
        self.assertEqual(selection.command_space, "cartesian")
        self.assertEqual(selection.servo_service, "vr_cart")

    def test_selection_keeps_explicit_compatible_servo_override(self):
        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            h5_path = recording_dir / "episode_align_joint.h5"
            self._make_h5(h5_path, primary_action_space="joint")
            self._write_control_profile(recording_dir, profile="vla_joint")
            args = replay.build_arg_parser().parse_args([
                "--h5_path", str(recording_dir),
                "--align", "joint",
                "--mode", "vla_joint",
                "--servo-service", "vr",
            ])

            selection = replay.resolve_replay_selection(args)

        self.assertEqual(selection.profile_source, "cli+control_profile.json")
        self.assertEqual(selection.command_space, "joint")
        self.assertEqual(selection.servo_service, "vr")

    def test_manual_and_none_preparation_do_not_auto_select_service(self):
        for prepare_mode in ("manual", "none"):
            with self.subTest(prepare_mode=prepare_mode), tempfile.TemporaryDirectory() as tmp:
                recording_dir = Path(tmp)
                h5_path = recording_dir / "episode_align_camera.h5"
                self._make_h5(h5_path, primary_action_space="cartesian")
                self._write_control_profile(recording_dir, profile="rl_cart")
                args = replay.build_arg_parser().parse_args([
                    "--h5_path", str(recording_dir),
                    "--prepare-mode", prepare_mode,
                ])

                selection = replay.resolve_replay_selection(args)

                self.assertEqual(selection.servo_service, "manual")

    def test_sidecar_free_recordings_keep_legacy_service_fallback(self):
        for command_space, expected_service in (("joint", "vr"), ("cartesian", "rl")):
            with self.subTest(command_space=command_space), tempfile.TemporaryDirectory() as tmp:
                h5_path = Path(tmp) / f"legacy_{command_space}.h5"
                self._make_h5(h5_path, primary_action_space=command_space)
                args = replay.build_arg_parser().parse_args(
                    ["--h5_path", str(h5_path)]
                )

                selection = replay.resolve_replay_selection(args)

                self.assertIsNone(selection.profile)
                self.assertEqual(selection.profile_source, "legacy-h5")
                self.assertEqual(selection.command_space, command_space)
                self.assertEqual(selection.servo_service, expected_service)

    def test_legacy_cartesian_sidecar_maps_to_legacy_rl_service(self):
        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            h5_path = recording_dir / "episode_align_camera.h5"
            self._make_h5(h5_path, primary_action_space="cartesian")
            self._write_control_profile(recording_dir, profile="cartesian")
            args = replay.build_arg_parser().parse_args(
                ["--h5_path", str(recording_dir)]
            )

            selection = replay.resolve_replay_selection(args)

        self.assertEqual(selection.profile, "cartesian")
        self.assertEqual(selection.command_space, "cartesian")
        self.assertEqual(selection.servo_service, "rl")

    def test_default_profile_is_loaded_later(self):
        parser = replay.build_arg_parser()
        args = parser.parse_args(["--h5_path", "demo.h5"])
        self.assertIsNone(args.profile)
        self.assertFalse(hasattr(args, "command_space"))

    def test_auto_mode_uses_cartesian_metadata(self):
        with tempfile.TemporaryDirectory() as tmp:
            h5_path = Path(tmp) / "cartesian.h5"
            self._make_h5(h5_path, primary_action_space="cartesian")
            mode = replay.resolve_h5_command_space(h5_path, "auto", "action")
            traj = replay.load_trajectory(
                h5_path, source="action", fallback_frame_hz=30.0, command_space="auto"
            )

        self.assertEqual(mode, "cartesian")
        self.assertEqual(traj.command_space, "cartesian")
        self.assertIsNone(traj.arm_rad)

    def test_auto_mode_uses_joint_metadata_even_when_end_pose_exists(self):
        with tempfile.TemporaryDirectory() as tmp:
            h5_path = Path(tmp) / "joint.h5"
            self._make_h5(h5_path, primary_action_space="joint")
            mode = replay.resolve_h5_command_space(h5_path, "auto", "action")

        self.assertEqual(mode, "joint")

    def test_legacy_auto_fallback_recognizes_zero_joint_cartesian_action(self):
        with tempfile.TemporaryDirectory() as tmp:
            h5_path = Path(tmp) / "legacy_cartesian.h5"
            self._make_h5(h5_path, zero_joint_action=True)
            mode = replay.resolve_h5_command_space(h5_path, "auto", "action")

        self.assertEqual(mode, "cartesian")

    def test_cartesian_trajectory_loads_end_pose_as_mm_deg(self):
        with tempfile.TemporaryDirectory() as tmp:
            h5_path = Path(tmp) / "demo_align.h5"
            self._make_h5(h5_path)
            traj = replay.load_trajectory(
                h5_path,
                source="action",
                fallback_frame_hz=30.0,
                command_space="cartesian",
            )

        self.assertEqual(traj.command_space, "cartesian")
        self.assertEqual(traj.steps, 2)
        self.assertIsNone(traj.arm_rad)
        np.testing.assert_allclose(traj.cart_mm_deg[0], [400.0, 0.0, 500.0, 0.0, 0.0, 0.0])
        np.testing.assert_allclose(traj.gripper, [0.0, 1.0])

    def test_normalize_trajectory_uses_native_joint_timestamps(self):
        with tempfile.TemporaryDirectory() as tmp:
            h5_path = Path(tmp) / "demo_normalize.h5"
            self._make_h5(h5_path, primary_action_space="cartesian")
            with h5py.File(h5_path, "a") as h:
                del h["timestamp"]
                h.create_dataset(
                    "joints/timestamp",
                    data=np.array([100_000_000, 120_000_000], dtype=np.int64),
                )
            traj = replay.load_trajectory(
                h5_path,
                source="action",
                fallback_frame_hz=30.0,
                command_space="auto",
            )

        np.testing.assert_allclose(traj.timestamps_s, [0.0, 0.02])

    def test_mode_option_selects_exact_cartesian_profile(self):
        parser = replay.build_arg_parser()
        args = parser.parse_args(["--h5_path", "demo.h5", "--mode", "rl_cart"])
        self.assertEqual(args.profile, "rl_cart")

    def test_exact_joint_replay_keeps_home_defaults(self):
        parser = replay.build_arg_parser()
        args = replay.validate_replay_args(parser.parse_args(
            ["--h5_path", "demo.h5", "--mode", "vr_joint"]
        ))
        self.assertEqual(args.prepare_mode, "home")
        self.assertEqual(args.settle_sec, 3.0)
        self.assertEqual(args.servo_service, "manual")
        self.assertEqual(args.home_joints_deg, [0.0, 22.0, 0.0, 97.0, 0.0, 0.0, 0.0])

    def test_exact_cartesian_replay_keeps_handoff_defaults(self):
        parser = replay.build_arg_parser()
        args = replay.validate_replay_args(parser.parse_args(
            ["--h5_path", "demo.h5", "--mode", "rl_cart"]
        ))
        self.assertEqual(args.prepare_mode, "home")
        self.assertEqual(args.settle_sec, 3.0)
        self.assertEqual(args.servo_engage_sec, 3.0)
        self.assertEqual(args.transition_sec, 3.0)
        self.assertEqual(args.write_period_ms, 20.0)
        self.assertEqual(args.servo_service, "manual")

    def test_home_joint_degrees_can_be_overridden(self):
        parser = replay.build_arg_parser()
        args = replay.validate_replay_args(parser.parse_args([
            "--h5_path", "demo.h5",
            "--home-joints-deg", "1", "2", "3", "4", "5", "6", "7"
        ]))
        self.assertEqual(args.home_joints_deg, [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0])

    def test_manual_prepare_retains_no_auto_servo_behavior(self):
        parser = replay.build_arg_parser()
        args = replay.validate_replay_args(parser.parse_args(
            ["--h5_path", "demo.h5", "--mode", "rl_cart", "--prepare-mode", "manual"]
        ))
        self.assertEqual(args.prepare_mode, "manual")
        self.assertEqual(args.servo_service, "manual")

    def _make_replay_node_without_backend(self, command_space: str):
        node = replay.H5ReplayNode.__new__(replay.H5ReplayNode)
        node.args = SimpleNamespace(gripper_threshold=0.5)
        node.traj = SimpleNamespace(command_space=command_space)

        arm_in = replay.ArmStruct()
        arm_out = replay.ArmStruct()
        gripper_in = replay.GripperStruct()
        gripper_out = replay.GripperStruct()
        for i in range(7):
            arm_in.left_arm_joints[i] = -10.0 - i
            arm_out.left_arm_joints[i] = 0.1 * i
        for i in range(6):
            arm_in.left_arm_cart[i] = 100.0 + i
            arm_out.left_arm_cart[i] = 200.0 + i
        gripper_out.gripper[0] = 0.0

        node.arm_in = FakeShmChannel(arm_in)
        node.arm_out = FakeShmChannel(arm_out)
        node.grip_in = FakeShmChannel(gripper_in)
        node.grip_out = FakeShmChannel(gripper_out)
        return node

    def test_joint_mode_writes_only_left_arm_joints(self):
        node = self._make_replay_node_without_backend("joint")
        target = np.arange(7, dtype=np.float64) * 0.2
        node.write_pose(target, gripper_raw=1.0)

        np.testing.assert_allclose(node.arm_in.data.left_arm_joints[:], target)
        np.testing.assert_allclose(node.arm_in.data.left_arm_cart[:], np.arange(6) + 100.0)
        self.assertEqual(node.grip_in.data.gripper[0], 1.0)

    def test_cartesian_mode_writes_only_left_arm_cart(self):
        node = self._make_replay_node_without_backend("cartesian")
        target = np.array([410.0, -20.0, 530.0, 10.0, 80.0, -15.0])
        node.write_pose(target, gripper_raw=0.0)

        np.testing.assert_allclose(node.arm_in.data.left_arm_cart[:], target)
        np.testing.assert_allclose(node.arm_in.data.left_arm_joints[:], -10.0 - np.arange(7))
        self.assertEqual(node.grip_in.data.gripper[0], 0.0)

    def test_cartesian_hold_copies_feedback_without_zeroing_joint_fields(self):
        node = self._make_replay_node_without_backend("cartesian")
        node.hold_current_in_shm()

        np.testing.assert_allclose(node.arm_in.data.left_arm_cart[:], np.arange(6) + 200.0)
        np.testing.assert_allclose(node.arm_in.data.left_arm_joints[:], -10.0 - np.arange(7))

    def test_se3_transition_uses_short_rotation_across_rpy_wrap(self):
        start = np.array([0.0, 0.0, 0.0, 0.0, 0.0, 179.0])
        target = np.array([100.0, 0.0, 0.0, 0.0, 0.0, -179.0])
        midpoint = replay.interpolate_cartesian_se3(start, target, 0.5)

        self.assertAlmostEqual(midpoint[0], 50.0)
        self.assertGreater(abs(midpoint[5]), 179.0)
        np.testing.assert_allclose(
            replay.rpy_to_matrix(np.radians(midpoint[3:])),
            replay.rpy_to_matrix(np.radians([0.0, 0.0, 180.0])),
            atol=1e-10,
        )

    def test_cartesian_feedback_hold_writes_at_configured_period(self):
        node = replay.H5ReplayNode.__new__(replay.H5ReplayNode)
        node.args = SimpleNamespace(write_period_ms=20.0)
        writes = []
        deadlines = []
        node.hold_current_in_shm = lambda: writes.append("hold")
        node._sleep_until = lambda deadline: deadlines.append(deadline) or True

        count = node.hold_current_feedback(0.05)

        self.assertEqual(count, 3)
        self.assertEqual(len(writes), 3)
        self.assertEqual(len(deadlines), 3)

    def test_set_joint_home_uses_configured_degree_values_without_conversion(self):
        class FakeSetJoints:
            class Request:
                pass

        node = replay.H5ReplayNode.__new__(replay.H5ReplayNode)
        home_joint_deg = np.array([1.0, 12.0, -3.0, 45.0, -5.0, 6.0, -7.0])
        node.args = SimpleNamespace(home_joints_deg=home_joint_deg.tolist())
        node.SetJoints = FakeSetJoints
        node.set_joint_cli = object()
        node.log_info = lambda _msg: None
        requests = []
        node._call = lambda _cli, req, _name, timeout: (
            requests.append((req, timeout))
            or SimpleNamespace(success=True, message="ok")
        )

        self.assertTrue(node.go_home_pose())
        self.assertEqual(len(requests), 1)
        request, timeout = requests[0]
        np.testing.assert_allclose(request.joints_left, home_joint_deg)
        self.assertEqual(request.joints_right, [0.0] * 7)
        self.assertEqual(request.key, 0)
        self.assertTrue(request.start)
        self.assertEqual(request.zone, 0.0)
        self.assertEqual(timeout, 60.0)

    def test_service_call_spins_ros_node_until_async_response_completes(self):
        response = SimpleNamespace(success=True, message="ok")

        class FakeFuture:
            completed = False

            def done(self):
                return self.completed

            def result(self):
                return response

        future = FakeFuture()

        class FakeClient:
            def wait_for_service(self, timeout_sec):
                self.wait_timeout = timeout_sec
                return True

            def call_async(self, req):
                self.request = req
                return future

        client = FakeClient()
        ros_node = object()
        spin_calls = []
        fake_rclpy = ModuleType("rclpy")
        fake_rclpy.ok = lambda: True

        def spin_once(node, timeout_sec):
            spin_calls.append((node, timeout_sec))
            future.completed = True

        fake_rclpy.spin_once = spin_once

        node = replay.H5ReplayNode.__new__(replay.H5ReplayNode)
        node.ros = ros_node
        node.log_info = lambda _msg: None
        request = object()
        with mock.patch.dict(sys.modules, {"rclpy": fake_rclpy}):
            result = node._call(client, request, "/arm/set_joint", timeout=60.0)

        self.assertIs(result, response)
        self.assertIs(client.request, request)
        self.assertEqual(client.wait_timeout, 5.0)
        self.assertEqual(len(spin_calls), 1)
        self.assertIs(spin_calls[0][0], ros_node)
        self.assertGreater(spin_calls[0][1], 0.0)
        self.assertLessEqual(spin_calls[0][1], 0.05)

    def _make_prepare_sequence_node(self, home_success: bool = True):
        node = replay.H5ReplayNode.__new__(replay.H5ReplayNode)
        node.args = SimpleNamespace(
            prepare_mode="home",
            settle_sec=3.0,
            servo_engage_sec=3.0,
            transition_sec=3.0,
            write_period_ms=20.0,
            servo_service="rl",
            home_joints_deg=[0.0, 22.0, 0.0, 97.0, 0.0, 0.0, 0.0],
        )
        node.traj = SimpleNamespace(
            command_space="cartesian",
            arm_rad=np.zeros((1, 7), dtype=np.float64),
            cart_mm_deg=np.array([[410.0, -20.0, 530.0, 10.0, 80.0, -15.0]]),
            gripper=np.array([0.0]),
            timestamps_s=np.array([0.0]),
        )
        events = []
        node.log_info = lambda _msg: None
        node.go_home_pose = lambda: events.append("set_joint") or home_success
        node.hold_current_in_shm = lambda: events.append("hold")
        node.hold_current_feedback = lambda duration: (
            events.append(("feedback_hold", duration)) or 150
        )
        node.transition_cartesian_to = lambda target, _grip, duration: (
            events.append(("transition", np.asarray(target).copy(), duration))
            or (np.zeros(6, dtype=np.float64), 0.0)
        )
        node.switch_servo_on = lambda: events.append("switch_servo") or True
        node.record_step = lambda *_args: events.append("record")
        return node, events

    def test_cartesian_home_holds_feedback_then_transitions_after_servo(self):
        node, events = self._make_prepare_sequence_node(home_success=True)
        with mock.patch.object(
            replay.time,
            "sleep",
            side_effect=lambda seconds: events.append(("sleep", seconds)),
        ):
            node.prepare_robot()

        actions = [event[0] if isinstance(event, tuple) else event for event in events]
        self.assertEqual(
            actions,
            ["set_joint", "sleep", "hold", "switch_servo", "feedback_hold", "transition", "record"],
        )
        self.assertEqual(events[1], ("sleep", 3.0))
        self.assertEqual(events[4], ("feedback_hold", 3.0))
        self.assertEqual(events[5][2], 3.0)

    def test_replay_writes_each_h5_row_once_on_source_intervals(self):
        node = replay.H5ReplayNode.__new__(replay.H5ReplayNode)
        node.args = SimpleNamespace(
            speed=1.0,
            write_period_ms=20.0,
            log_every=0,
            gripper_threshold=0.5,
        )
        node.traj = SimpleNamespace(
            command_space="cartesian",
            h5_path=Path("demo.h5"),
            source="action",
            steps=3,
            duration_s=0.04,
            timestamps_s=np.array([0.0, 0.02, 0.04]),
            cart_mm_deg=np.array(
                [[400.0, 0.0, 500.0, 0.0, 0.0, 0.0],
                 [401.0, 0.0, 500.0, 0.0, 0.0, 0.0],
                 [402.0, 0.0, 500.0, 0.0, 0.0, 0.0]]
            ),
            arm_rad=None,
            gripper=np.zeros(3),
        )
        node.write_step = 0
        node.prepare_robot = lambda: None
        node.log_info = lambda _msg: None
        writes = []
        records = []
        deadlines = []
        node.write_pose = lambda target, _grip: (
            writes.append(np.asarray(target).copy())
            or (np.zeros(6), 0.0)
        )

        def record(*args):
            node.write_step += 1
            records.append(args)

        node.record_step = record
        node._sleep_until = lambda deadline: deadlines.append(deadline) or True
        with mock.patch.object(replay.time, "monotonic", return_value=100.0):
            node.run_replay()

        self.assertEqual(len(writes), 3)
        self.assertEqual(len(records), 3)
        np.testing.assert_allclose(writes, node.traj.cart_mm_deg)
        np.testing.assert_allclose(deadlines, [100.02, 100.04])

    def test_home_failure_aborts_before_sleep_or_downlink(self):
        node, events = self._make_prepare_sequence_node(home_success=False)
        with mock.patch.object(replay.time, "sleep") as sleep_mock:
            with self.assertRaisesRegex(RuntimeError, "failed to move to configured replay Home"):
                node.prepare_robot()

        self.assertEqual(events, ["set_joint"])
        sleep_mock.assert_not_called()

    def test_joint_replay_rejects_rl_cartesian_servo_service(self):
        parser = replay.build_arg_parser()
        args = parser.parse_args([
            "--h5_path", "demo.h5", "--mode", "vr_joint", "--servo-service", "rl"
        ])
        args.command_space = "joint"
        with self.assertRaisesRegex(ValueError, "joint replay.*joint servo service"):
            replay.validate_replay_args(args)

    def test_cartesian_replay_rejects_vla_joint_servo_service(self):
        parser = replay.build_arg_parser()
        args = parser.parse_args([
            "--h5_path", "demo.h5", "--mode", "vr_cart", "--servo-service", "vla"
        ])
        args.command_space = "cartesian"
        with self.assertRaisesRegex(ValueError, "cartesian replay.*Cartesian servo service"):
            replay.validate_replay_args(args)


if __name__ == "__main__":
    unittest.main()
