#!/usr/bin/env python3

import pathlib
import sys

import numpy as np
import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent))

from execute_openpi_rokae_v4 import (  # noqa: E402
    CartesianCommandFilter,
    GRIPPER_OPEN,
    RTCActionClock,
    RTCConfig,
    RTC_PROTOCOL_VERSION,
    RTC_REQUEST_KEY,
    cartesian_mm_deg_from_policy_state,
    cartesian_policy_state_from_mm_deg,
    matrix_to_quat_wxyz,
    home_servo_handoff,
    parse_args,
    runtime_health_error,
    validate_rtc_server_metadata,
)


def test_v4_parser_defaults_to_cartesian_rtc_dry_run():
    args = parse_args(["--action-space", "cartesian", "--servo", "none"])
    assert args.action_space == "cartesian"
    assert args.resolved_servo == "none"
    assert args.rtc_config.execution_horizon == 10
    assert args.rtc_queue_threshold == 30
    assert args.rtc_warmup_timeout_s == 120.0


def test_rtc_metadata_is_checked_before_motion():
    config = RTCConfig(execution_horizon=10, max_guidance_weight=10.0, prefix_attention_schedule="exp")
    metadata = {
        RTC_REQUEST_KEY: {
            "protocol_version": RTC_PROTOCOL_VERSION,
            "execution_horizon": 10,
            "max_guidance_weight": 10.0,
            "prefix_attention_schedule": "exp",
            "action_horizon": 30,
            "model_action_dim": 8,
        }
    }
    assert validate_rtc_server_metadata(metadata, config, 20) == 30
    metadata[RTC_REQUEST_KEY]["protocol_version"] = 0
    with pytest.raises(ValueError, match="protocol"):
        validate_rtc_server_metadata(metadata, config, 20)


def test_action_clock_drops_past_ticks_but_never_reorders_actions():
    clock = RTCActionClock(0.1, start_time=0.0)
    values = [(np.array([index], dtype=np.float32), 4, index) for index in range(6)]

    assert clock.poll(0.0, lambda: values.pop(0)) .index == 0
    selection = clock.poll(0.35, lambda: values.pop(0))
    assert selection is not None
    assert selection.index == 3
    assert selection.skipped_ticks == 2


def test_cartesian_filter_preserves_quaternion_and_limits_translation():
    initial = np.array([0.45, 0.0, 0.30, 1.0, 0.0, 0.0, 0.0, 0.0])
    controller = CartesianCommandFilter(
        initial,
        period=0.008,
        workspace_min_m=np.array([0.39, -0.10, 0.18]),
        workspace_max_m=np.array([0.58, 0.12, 0.51]),
        max_linear_speed_m_s=0.10,
        max_rotation_speed_deg_s=10.0,
        max_feedback_gap_m=0.04,
    )
    command, metrics = controller.update(
        np.array([0.58, 0.0, 0.30, 0.0, 1.0, 0.0, 0.0, 1.0]), initial
    )
    assert command[0] == pytest.approx(0.4508)
    assert np.linalg.norm(command[3:7]) == pytest.approx(1.0)
    assert metrics["safety_limited"] is True


def test_cartesian_state_round_trip_preserves_pose():
    cart = np.array([450.0, -20.0, 300.0, 10.0, -15.0, 30.0])
    state = cartesian_policy_state_from_mm_deg(cart, 1.0)
    recovered = cartesian_mm_deg_from_policy_state(state)
    np.testing.assert_allclose(recovered, cart, atol=1e-10)
    np.testing.assert_allclose(matrix_to_quat_wxyz(np.eye(3)), [1.0, 0.0, 0.0, 0.0])


def test_health_watchdog_catches_stale_camera_and_inference():
    assert "camera" in runtime_health_error(2.0, 0.0, 0.5, 1.9, 1.0, None)
    assert "action" in runtime_health_error(2.0, 0.0, 1.9, 0.5, 1.0, None)
    failure = RuntimeError("server down")
    assert "server down" in runtime_health_error(0.0, 0.0, 0.0, 0.0, 1.0, failure)


def test_v4_has_no_dependency_on_v3_chunk_executor():
    source = pathlib.Path(__file__).with_name("execute_openpi_rokae_v4.py").read_text()
    assert "execute_openpi_rokae_v3" not in source
    assert "ACTIONS_PER_CHUNK" not in source
    assert "chunk_queue" not in source


def test_motion_handoff_opens_gripper_at_home(monkeypatch):
    calls = []

    class _Logger:
        def info(self, _message):
            pass

    class _Rclpy:
        @staticmethod
        def ok():
            return True

    class _Node:
        motion_enabled = True
        servo_name = "rl"
        runtime = type("Runtime", (), {"rclpy": _Rclpy})()

        def get_logger(self):
            return _Logger()

        def disable_all_servos(self, required):
            calls.append(("disable", required))

        def go_home(self):
            calls.append(("home",))
            return True

        def set_gripper(self, value):
            calls.append(("gripper", value))

        def hold_current_in_shm(self):
            calls.append(("hold",))

        def switch_servo(self, name, enabled):
            calls.append(("servo", name, enabled))
            return True

        def build_observation(self):
            return {"fresh": True}

    monkeypatch.setattr("execute_openpi_rokae_v4.time.sleep", lambda _seconds: None)
    home_servo_handoff(_Node(), servos_already_disabled=True)

    assert calls == [
        ("home",),
        ("gripper", GRIPPER_OPEN),
        ("hold",),
        ("servo", "rl", True),
        ("hold",),
    ]
