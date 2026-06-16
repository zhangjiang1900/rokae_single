#!/usr/bin/env python3

from __future__ import annotations

import argparse
import configparser
import math
import signal
import sys
import time
from pathlib import Path
from typing import Any


SCRIPT_PATH = Path(__file__).resolve()
REPO_ROOT = SCRIPT_PATH.parents[3]
SHM_TOOLS_PATH = REPO_ROOT / "src" / "wheel_utils" / "tools"
if SHM_TOOLS_PATH.exists():
    sys.path.insert(0, str(SHM_TOOLS_PATH))

try:
    from shm_py_tools.layouts import (  # noqa: E402
        DriverConfig,
        SharedMemoryBinding,
        build_supported_specs,
        load_driver_config,
    )
except ImportError as exc:
    raise SystemExit(
        "Cannot import shm_py_tools. Run after sourcing the workspace, or run "
        "this script from the wheelloong source tree."
    ) from exc


ARM_NAMES = ("left", "right")
DEFAULT_ARM_INDEX = 1
DEFAULT_AMPLITUDE_RAD = math.radians(15.0)
DEFAULT_RATE_HZ = 100.0
DEFAULT_CYCLE_PERIOD_SEC = 50.0


def _load_driver_config() -> DriverConfig:
    try:
        return load_driver_config()
    except Exception:
        config_path = REPO_ROOT / "src" / "wheel_utils" / "config" / "driver.ini"
        if not config_path.exists():
            raise

        parser = configparser.ConfigParser(inline_comment_prefixes=(";", "#"))
        parser.read_string("[default]\n" + config_path.read_text(encoding="utf-8"))
        section = parser["default"]
        return DriverConfig(
            arm_dof=section.getint("armDof"),
            effector_dof=section.getint("effectorDof"),
            neck_dof=section.getint("neckDof"),
            lumbar_dof=section.getint("lumbarDof"),
        )


def _as_list(value: Any, length: int, fallback: float = 0.0) -> list[float]:
    if not isinstance(value, list):
        return [fallback] * length
    result = [fallback] * length
    for index, item in enumerate(value[:length]):
        try:
            result[index] = float(item)
        except (TypeError, ValueError):
            result[index] = fallback
    return result


def _select_arm_bank(value: Any, arm_index: int, joint_count: int) -> list[float]:
    if not isinstance(value, list):
        return [0.0] * joint_count
    if arm_index >= len(value):
        return [0.0] * joint_count
    return _as_list(value[arm_index], joint_count)


def _build_joint_target(
    start_joints: list[float],
    elapsed: float,
    amplitude_rad: float,
    cycle_period_sec: float,
) -> list[float]:
    phase = 2.0 * math.pi * elapsed / cycle_period_sec
    # Phase-shift the cosine so the first command stays at the current joint value.
    offset = amplitude_rad * math.cos(phase - math.pi / 2.0)
    target = start_joints[:]
    for joint_index in range(len(target)):
        target[joint_index] = start_joints[joint_index] + offset
    return target


def _read_required(binding: SharedMemoryBinding, name: str) -> dict[str, Any]:
    value = binding.read(enforce=True).value
    if value is None:
        raise RuntimeError(f"failed to read {name} from shared memory")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Simulate motion-side armCtrl output. The script latches dc.armSens "
            "as the start joint pose, then writes a small smooth joint trajectory "
            "into dc.armCtrl while keeping driverCtrl in enable + CSP."
        )
    )
    parser.add_argument("--arm", choices=ARM_NAMES, default="left")
    parser.add_argument("--rate", type=float, default=DEFAULT_RATE_HZ)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--amplitude-rad", type=float, default=DEFAULT_AMPLITUDE_RAD)
    cycle_group = parser.add_mutually_exclusive_group()
    cycle_group.add_argument(
        "--cycle-period-sec",
        "--period-sec",
        dest="cycle_period_sec",
        type=float,
        default=None,
    )
    cycle_group.add_argument(
        "--frequency-hz",
        dest="cycle_frequency_hz",
        type=float,
        default=None,
        help="Deprecated alias for cycle period control; 1 / frequency = period.",
    )
    parser.add_argument("--base-mark", type=int, default=2178)
    parser.add_argument("--token-path", default="/home")
    parser.add_argument("--keep-enable", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--keep-csp", action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument("--restore-on-exit", action=argparse.BooleanOptionalAction, default=True)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.rate <= 0.0:
        raise SystemExit("--rate must be positive")
    if args.cycle_period_sec is None:
        if args.cycle_frequency_hz is None:
            args.cycle_period_sec = DEFAULT_CYCLE_PERIOD_SEC
        else:
            if args.cycle_frequency_hz <= 0.0:
                raise SystemExit("--frequency-hz must be positive")
            args.cycle_period_sec = 1.0 / args.cycle_frequency_hz
    if args.cycle_period_sec <= 0.0:
        raise SystemExit("--cycle-period-sec must be positive")

    arm_index = ARM_NAMES.index(args.arm)
    config = _load_driver_config()
    specs = build_supported_specs(config, base_mark=args.base_mark)
    bindings: list[SharedMemoryBinding] = []

    stop_requested = False

    def _request_stop(signum: int, frame: Any) -> None:
        del signum, frame
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    try:
        arm_ctrl_binding = SharedMemoryBinding(
            specs["armCtrl"],
            token_path=args.token_path,
            zero_on_create=False,
        )
        arm_sens_binding = SharedMemoryBinding(
            specs["armSens"],
            token_path=args.token_path,
            zero_on_create=False,
        )
        driver_ctrl_binding = SharedMemoryBinding(
            specs["driverCtrl"],
            token_path=args.token_path,
            zero_on_create=False,
        )
        bindings.extend([arm_ctrl_binding, arm_sens_binding, driver_ctrl_binding])

        original_arm_ctrl = _read_required(arm_ctrl_binding, "armCtrl")
        original_driver_ctrl = _read_required(driver_ctrl_binding, "driverCtrl")
        arm_sens = _read_required(arm_sens_binding, "armSens")

        current_joint = _select_arm_bank(arm_sens.get("j"), arm_index, config.arm_dof)
        start_joint = current_joint[:]
        arm_ctrl = dict(original_arm_ctrl)
        arm_ctrl["j"] = [list(row) for row in original_arm_ctrl["j"]]
        arm_ctrl["w"] = [list(row) for row in original_arm_ctrl["w"]]
        arm_ctrl["t"] = [list(row) for row in original_arm_ctrl["t"]]
        arm_ctrl["kp"] = [list(row) for row in original_arm_ctrl["kp"]]
        arm_ctrl["kd"] = [list(row) for row in original_arm_ctrl["kd"]]
        arm_ctrl["maxTorFwd"] = [list(row) for row in original_arm_ctrl["maxTorFwd"]]

        driver_ctrl = dict(original_driver_ctrl)
        driver_ctrl["arm_enable"] = [list(row) for row in original_driver_ctrl["arm_enable"]]
        driver_ctrl["arm_mode"] = [list(row) for row in original_driver_ctrl["arm_mode"]]

        if args.keep_enable:
            for joint_index in range(config.arm_dof):
                driver_ctrl["arm_enable"][arm_index][joint_index] = 1
        if args.keep_csp:
            for joint_index in range(config.arm_dof):
                driver_ctrl["arm_mode"][arm_index][joint_index] = 1

        sample_period = 1.0 / args.rate
        start_time = time.monotonic()
        next_time = start_time
        print(
            f"simulating motion armCtrl output for {args.arm} arm: "
            f"start_joint={start_joint}, rate={args.rate:.3f}Hz, "
            f"cycle_period={args.cycle_period_sec:.2f}s"
        )
        print("stop with Ctrl+C")
        while not stop_requested:
            now = time.monotonic()
            if args.duration > 0.0 and now - start_time >= args.duration:
                break
            if now < next_time:
                time.sleep(min(next_time - now, sample_period * 0.5))
                continue

            elapsed = now - start_time
            target_joint = _build_joint_target(
                start_joint,
                elapsed,
                args.amplitude_rad,
                args.cycle_period_sec,
            )
            for joint_index, value in enumerate(target_joint):
                arm_ctrl["j"][arm_index][joint_index] = value

            if args.keep_enable or args.keep_csp:
                driver_ctrl_binding.write(driver_ctrl)
            arm_ctrl_binding.write(arm_ctrl)

            next_time += sample_period
            if next_time < now - sample_period:
                next_time = now + sample_period
    finally:
        if bindings:
            try:
                if args.restore_on_exit and "original_arm_ctrl" in locals():
                    arm_ctrl_binding.write(original_arm_ctrl)
                    driver_ctrl_binding.write(original_driver_ctrl)
                    print("restored original armCtrl and driverCtrl")
            finally:
                for binding in reversed(bindings):
                    binding.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
