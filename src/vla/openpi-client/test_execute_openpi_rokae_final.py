#!/usr/bin/env python3

import pathlib
import sys

import numpy as np
import pytest


CLIENT_DIR = pathlib.Path(__file__).resolve().parent
FINAL = CLIENT_DIR / "execute_openpi_rokae_final.py"
WORKSPACE_ROOT = CLIENT_DIR.parents[2]
sys.path.insert(0, str(CLIENT_DIR))

import execute_openpi_rokae_final as final  # noqa: E402


def test_final_entrypoint_exists_and_has_no_versioned_runtime_dependency():
    assert FINAL.exists(), "Final VLA entrypoint is missing"
    source = FINAL.read_text()
    for old in (
        "execute_openpi_rokae_v2",
        "execute_openpi_rokae_v3",
        "execute_openpi_rokae_v4",
        "execute_openpi_rokae_v5",
    ):
        assert old not in source
    assert '"/arm/switch_servo_vla_cart"' in source
    assert '"/arm/switch_servo_vla_joint"' not in source
    assert '"/arm/switch_servo_rl_cart"' not in source


def test_parser_resolves_auto_to_vla_cart(monkeypatch):
    monkeypatch.setenv(final.MOTION_AUTH_ENV, "1")
    args = final.parse_args(["--servo", "auto"])
    assert args.resolved_servo == "vla_cart"


def test_parser_keeps_none_as_hardware_free_dry_run(monkeypatch):
    monkeypatch.delenv(final.MOTION_AUTH_ENV, raising=False)
    args = final.parse_args(["--servo", "none"])
    assert args.resolved_servo == "none"


def test_parser_rejects_motion_without_explicit_authorization(monkeypatch):
    monkeypatch.delenv(final.MOTION_AUTH_ENV, raising=False)
    with pytest.raises(SystemExit):
        final.parse_args(["--servo", "vla_cart"])


def test_home_handoff_engages_only_vla_cart(monkeypatch):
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
        runtime = type("Runtime", (), {"rclpy": _Rclpy})()

        def get_logger(self):
            return _Logger()

        def disable_servo(self, required):
            calls.append(("disable", required))

        def go_home(self):
            calls.append(("home",))
            return True

        def set_gripper(self, value):
            calls.append(("gripper", value))

        def hold_current_in_shm(self):
            calls.append(("hold",))

        def switch_servo(self, enabled):
            calls.append(("servo", enabled))
            return True

        def build_observation(self):
            return {"fresh": True}

    monkeypatch.setattr(final.time, "sleep", lambda _seconds: None)
    final.home_servo_handoff(_Node(), servos_already_disabled=True)

    assert calls == [
        ("home",),
        ("gripper", final.GRIPPER_OPEN),
        ("hold",),
        ("servo", True),
        ("hold",),
    ]


def _action(x=0.0, quaternion=(1.0, 0.0, 0.0, 0.0), gripper=0.0):
    return np.array([x, 0.0, 0.0, *quaternion, gripper], dtype=np.float64)


def test_se3_interpolator_uses_linear_translation_and_normalized_slerp():
    interpolator = final.SE3ActionInterpolator(
        _action(), segment_duration_s=0.1, start_time=1.0
    )
    retargeted = interpolator.set_target(
        _action(x=0.2, quaternion=(0.0, 0.0, 0.0, 1.0), gripper=1.0),
        now=1.0,
        generation=4,
        index=7,
    )
    assert retargeted.action[7] == final.GRIPPER_CLOSE

    midpoint = interpolator.sample(1.05)
    assert midpoint.action[0] == pytest.approx(0.1)
    np.testing.assert_allclose(
        midpoint.action[3:7],
        [np.sqrt(0.5), 0.0, 0.0, np.sqrt(0.5)],
        atol=1e-12,
    )
    assert np.linalg.norm(midpoint.action[3:7]) == pytest.approx(1.0)
    assert midpoint.action[7] == final.GRIPPER_CLOSE
    assert midpoint.alpha == pytest.approx(0.5)
    assert (midpoint.generation, midpoint.index) == (4, 7)


def test_se3_retargeting_is_pose_continuous():
    interpolator = final.SE3ActionInterpolator(
        _action(), segment_duration_s=0.1, start_time=2.0
    )
    interpolator.set_target(_action(x=0.1), now=2.0, generation=1, index=0)
    before = interpolator.sample(2.04)

    after = interpolator.set_target(
        _action(x=-0.2), now=2.04, generation=2, index=3
    )

    np.testing.assert_allclose(after.action, before.action, atol=1e-12)
    assert after.alpha == 0.0
    assert (after.generation, after.index) == (2, 3)
    assert interpolator.sample(2.14).action[0] == pytest.approx(-0.2)


def test_quaternion_antipodes_take_zero_rotation_shortest_path():
    interpolator = final.SE3ActionInterpolator(
        _action(quaternion=(1.0, 0.0, 0.0, 0.0)),
        segment_duration_s=0.1,
        start_time=0.0,
    )
    interpolator.set_target(
        _action(quaternion=(-1.0, 0.0, 0.0, 0.0)),
        now=0.0,
        generation=1,
        index=1,
    )
    np.testing.assert_allclose(
        interpolator.sample(0.05).action[3:7],
        [1.0, 0.0, 0.0, 0.0],
        atol=1e-12,
    )


def test_interpolation_rate_requires_two_or_more_samples_per_action():
    assert final.validate_interpolation_cadence(1 / 30, 1 / 120) == pytest.approx(4.0)
    assert final.validate_interpolation_cadence(0.05, 0.025) == pytest.approx(2.0)
    with pytest.raises(ValueError, match="at least 2 interpolation samples"):
        final.validate_interpolation_cadence(0.05, 0.05)


def test_periodic_deadlines_remain_independent():
    interpolation = final.PeriodicDeadline(0.008, start_time=0.0)
    writer = final.PeriodicDeadline(1.0 / 30.0, start_time=0.0)

    assert interpolation.poll(0.0).due
    assert writer.poll(0.0).due
    assert interpolation.poll(0.008).due
    assert not writer.poll(0.008).due
    assert writer.poll(1.0 / 30.0).due


def test_final_loads_all_owner_specific_vla_cart_periods():
    source = FINAL.read_text()
    for field in (
        "runtime.period_config.vla.inference.action_period_s",
        "runtime.period_config.vla.inference.interpolation_period_s",
        "runtime.period_config.vla.inference.cart_writer_period_s",
        "runtime.period_config.arm.vla_cart.servo_period_s",
        "runtime.period_config.arm.vla_cart.lookahead_s",
        "runtime.period_config.arm.vla_cart.gain",
    ):
        assert field in source


def test_control_loop_uses_independent_interpolation_and_writer_deadlines():
    source = FINAL.read_text()
    assert (
        "interpolation_clock = PeriodicDeadline(node.interpolation_period_s"
        in source
    )
    assert "writer_clock = PeriodicDeadline(node.write_period_s" in source
    assert "if interpolation_poll.due:" in source
    assert "if writer_poll.due:" in source
    assert "period=node.write_period_s" in source


def test_v5_entrypoint_is_removed_and_historical_versions_remain():
    assert not (CLIENT_DIR / "execute_openpi_rokae_v5.py").exists()
    for version in ("v2", "v3", "v4"):
        assert (CLIENT_DIR / f"execute_openpi_rokae_{version}.py").exists()


def test_current_server_and_launcher_references_use_final_only():
    server = (CLIENT_DIR / "serve_openpi_rtc.py").read_text()
    launcher = (WORKSPACE_ROOT / "VLA_execute.sh").read_text()
    assert "use execute_openpi_rokae_final.py" in server
    assert "execute_openpi_rokae_final.py" in launcher
    assert "execute_openpi_rokae_v4.py" not in launcher
    assert "execute_openpi_rokae_v5.py" not in launcher
    assert "--servo vla_cart" in launcher
    assert "--max-command-feedback-gap-m 10.0" not in launcher
