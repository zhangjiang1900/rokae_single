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
DEFAULT_RATE_HZ = 100.0
DEFAULT_AMPLITUDE_MM = 15.0
DEFAULT_Z_AMPLITUDE_MM = 8.0
DEFAULT_FREQUENCY_HZ = 0.08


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


def _string_or_default(value: Any, default: str) -> str:
    if isinstance(value, str) and value:
        return value
    return default


def _normalize_pose_quat(pose: list[float]) -> list[float]:
    result = pose[:7]
    norm = math.sqrt(sum(value * value for value in result[3:7]))
    if norm <= 1e-9 or not math.isfinite(norm):
        result[3:7] = [1.0, 0.0, 0.0, 0.0]
        return result
    result[3:7] = [value / norm for value in result[3:7]]
    if result[3] < 0.0:
        result[3:7] = [-value for value in result[3:7]]
    return result


def _hold_arm_joint_command(
    mani_ctrl: dict[str, Any],
    arm_sens: dict[str, Any],
    arm_index: int,
    arm_dof: int,
) -> None:
    sens_j = arm_sens.get("j")
    if not isinstance(sens_j, list) or arm_index >= len(sens_j):
        return
    for joint_index in range(min(7, arm_dof, len(sens_j[arm_index]))):
        mani_ctrl["armCmd"][arm_index][joint_index] = float(sens_j[arm_index][joint_index])


def _make_pose_target(
    start_pose: list[float],
    elapsed: float,
    amplitude_xy_mm: float,
    amplitude_z_mm: float,
    frequency_hz: float,
) -> list[float]:
    phase = 2.0 * math.pi * frequency_hz * elapsed
    # A slow Lissajous path gives x/y/z changes without a sharp corner at cycle boundaries.
    target = start_pose[:]
    target[0] = start_pose[0] + amplitude_xy_mm * math.sin(phase)
    target[1] = start_pose[1] + amplitude_xy_mm * math.sin(0.5 * phase + math.pi / 2.0)
    target[2] = start_pose[2] + amplitude_z_mm * math.sin(phase + math.pi / 3.0)
    return _normalize_pose_quat(target)


def _read_required(binding: SharedMemoryBinding, name: str) -> dict[str, Any]:
    value = binding.read(enforce=True).value
    if value is None:
        raise RuntimeError(f"failed to read {name} from shared memory")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Simulate remote-mode Cartesian arm commands. The script latches "
            "dc.maniInfo.realEffector as the start pose, then writes a small "
            "Cartesian trajectory into dc.maniCtrl.armCmd with armMode=2."
        )
    )
    parser.add_argument("--arm", choices=ARM_NAMES, default="right")
    parser.add_argument("--rate", type=float, default=DEFAULT_RATE_HZ)
    parser.add_argument("--duration", type=float, default=0.0)
    parser.add_argument("--amplitude-mm", type=float, default=DEFAULT_AMPLITUDE_MM)
    parser.add_argument("--z-amplitude-mm", type=float, default=DEFAULT_Z_AMPLITUDE_MM)
    parser.add_argument("--frequency-hz", type=float, default=DEFAULT_FREQUENCY_HZ)
    parser.add_argument("--base-mark", type=int, default=2178)
    parser.add_argument("--token-path", default="/home")
    parser.add_argument("--arm-base-pos-used", default="body")
    parser.add_argument("--arm-base-pos-display", default="body")
    parser.add_argument("--tool-local-pos-used", default="zhixing")
    parser.add_argument("--tool-local-pos-display", default="zhixing")
    parser.add_argument(
        "--restore-on-exit",
        action=argparse.BooleanOptionalAction,
        default=True,
        help="Restore the original shmManiCtrl payload when the script exits.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.rate <= 0.0:
        raise SystemExit("--rate must be positive")
    if args.frequency_hz <= 0.0:
        raise SystemExit("--frequency-hz must be positive")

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
        mani_ctrl_binding = SharedMemoryBinding(
            specs["shmManiCtrl"],
            token_path=args.token_path,
            zero_on_create=False,
        )
        mani_info_binding = SharedMemoryBinding(
            specs["shmManiInfo"],
            token_path=args.token_path,
            zero_on_create=False,
        )
        arm_sens_binding = SharedMemoryBinding(
            specs["armSens"],
            token_path=args.token_path,
            zero_on_create=False,
        )
        bindings.extend([mani_ctrl_binding, mani_info_binding, arm_sens_binding])

        original_mani_ctrl = _read_required(mani_ctrl_binding, "shmManiCtrl")
        mani_ctrl = dict(original_mani_ctrl)
        mani_ctrl["armCmd"] = [list(row) for row in original_mani_ctrl["armCmd"]]
        mani_ctrl["armFM"] = [list(row) for row in original_mani_ctrl["armFM"]]
        mani_ctrl["armMode"] = list(original_mani_ctrl["armMode"])
        mani_ctrl["neckCmd"] = list(original_mani_ctrl["neckCmd"])
        mani_ctrl["lumbarCmd"] = list(original_mani_ctrl["lumbarCmd"])
        mani_ctrl["effectorCmd"] = list(original_mani_ctrl["effectorCmd"])
        mani_ctrl["armAngleCmd"] = list(original_mani_ctrl["armAngleCmd"])
        mani_ctrl["chassisCmd"] = list(original_mani_ctrl["chassisCmd"])

        mani_info = _read_required(mani_info_binding, "shmManiInfo")
        arm_sens = _read_required(arm_sens_binding, "armSens")
        real_effector = mani_info.get("realEffector")
        if not isinstance(real_effector, list) or arm_index >= len(real_effector):
            raise RuntimeError("dc.maniInfo.realEffector is not available")
        start_pose = _normalize_pose_quat(_as_list(real_effector[arm_index], 7))

        mani_ctrl["useCoordinate"] = 1
        mani_ctrl["armBasePosUsed"] = _string_or_default(
            mani_ctrl.get("armBasePosUsed"),
            args.arm_base_pos_used,
        )
        mani_ctrl["armBasePosDisplay"] = _string_or_default(
            mani_ctrl.get("armBasePosDisplay"),
            args.arm_base_pos_display,
        )
        mani_ctrl["toolLocalPosUsed"] = _string_or_default(
            mani_ctrl.get("toolLocalPosUsed"),
            args.tool_local_pos_used,
        )
        mani_ctrl["toolLocalPosDisplay"] = _string_or_default(
            mani_ctrl.get("toolLocalPosDisplay"),
            args.tool_local_pos_display,
        )
        mani_ctrl["armMode"][arm_index] = 2
        other_arm = 1 - arm_index
        if 0 <= other_arm < len(mani_ctrl["armMode"]):
            mani_ctrl["armMode"][other_arm] = 3
            _hold_arm_joint_command(mani_ctrl, arm_sens, other_arm, config.arm_dof)

        sample_period = 1.0 / args.rate
        start_time = time.monotonic()
        next_time = start_time
        print(
            f"simulating remote Cartesian output for {args.arm} arm: "
            f"start_pose={start_pose}, rate={args.rate:.1f}Hz"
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
            target = _make_pose_target(
                start_pose,
                elapsed,
                args.amplitude_mm,
                args.z_amplitude_mm,
                args.frequency_hz,
            )
            for index, value in enumerate(target):
                mani_ctrl["armCmd"][arm_index][index] = value
            mani_ctrl_binding.write(mani_ctrl)

            next_time += sample_period
            if next_time < now - sample_period:
                next_time = now + sample_period
    finally:
        if bindings:
            try:
                if args.restore_on_exit and "original_mani_ctrl" in locals():
                    bindings[0].write(original_mani_ctrl)
                    print("restored original shmManiCtrl")
            finally:
                for binding in reversed(bindings):
                    binding.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
