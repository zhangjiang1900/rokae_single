#!/usr/bin/env python3

from __future__ import annotations

import argparse
import configparser
import csv
import signal
import sys
import time
from datetime import datetime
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


def _timestamp() -> str:
    return datetime.now().strftime("%Y%m%d_%H%M%S_%f")[:-3]


def _default_output_dir() -> Path:
    return Path.cwd() / "log" / "motion" / "right_arm_trace"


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


def _as_sequence(value: Any, expected_len: int) -> list[Any]:
    if not isinstance(value, list):
        return [None] * expected_len
    if len(value) < expected_len:
        return value + [None] * (expected_len - len(value))
    return value[:expected_len]


def _select_arm_bank(value: Any, arm_index: int, joint_count: int) -> list[Any]:
    if not isinstance(value, list):
        return [None] * joint_count
    if value and isinstance(value[0], list):
        if arm_index >= len(value):
            return [None] * joint_count
        return _as_sequence(value[arm_index], joint_count)
    return _as_sequence(value, joint_count)


def _select_scalar_bank(value: Any, arm_index: int) -> Any:
    if isinstance(value, list):
        if arm_index < len(value):
            return value[arm_index]
        return None
    return value


def _flatten_right_arm_sample(
    *,
    sample_index: int,
    start_time: float,
    now: float,
    wall_time: float,
    arm_index: int,
    command_joint_count: int,
    arm_dof: int,
    mani_ctrl: dict[str, Any],
    arm_ctrl: dict[str, Any],
    arm_sens: dict[str, Any],
) -> dict[str, Any]:
    row: dict[str, Any] = {
        "sample_index": sample_index,
        "time_s": now - start_time,
        "unix_time_s": wall_time,
        "use_coordinate": mani_ctrl.get("useCoordinate"),
        "arm_mode": _select_scalar_bank(mani_ctrl.get("armMode"), arm_index),
        "neck_mode": mani_ctrl.get("neckMode"),
        "lumbar_mode": mani_ctrl.get("lumbarMode"),
        "chassis_mode": mani_ctrl.get("chassisMode"),
        "filt_level": mani_ctrl.get("filtLevel"),
        "arm_base_pos_used": mani_ctrl.get("armBasePosUsed"),
        "tool_local_pos_used": mani_ctrl.get("toolLocalPosUsed"),
    }

    mani_arm_cmd = _select_arm_bank(
        mani_ctrl.get("armCmd"),
        arm_index,
        command_joint_count,
    )
    mani_arm_fm = _select_arm_bank(mani_ctrl.get("armFM"), arm_index, 6)
    ctrl_j = _select_arm_bank(arm_ctrl.get("j"), arm_index, arm_dof)
    sens_j = _select_arm_bank(arm_sens.get("j"), arm_index, arm_dof)
    ctrl_w = _select_arm_bank(arm_ctrl.get("w"), arm_index, arm_dof)
    sens_w = _select_arm_bank(arm_sens.get("w"), arm_index, arm_dof)
    ctrl_t = _select_arm_bank(arm_ctrl.get("t"), arm_index, arm_dof)
    sens_t = _select_arm_bank(arm_sens.get("t"), arm_index, arm_dof)
    sens_enable = _select_arm_bank(arm_sens.get("enable"), arm_index, arm_dof)
    sens_state = _select_arm_bank(arm_sens.get("state"), arm_index, arm_dof)
    sens_err_code = _select_arm_bank(arm_sens.get("errCode"), arm_index, arm_dof)

    for joint_index in range(command_joint_count):
        row[f"mani_arm_cmd_j{joint_index}"] = mani_arm_cmd[joint_index]

    for joint_index in range(arm_dof):
        row[f"arm_ctrl_j{joint_index}"] = ctrl_j[joint_index]
        row[f"arm_sens_j{joint_index}"] = sens_j[joint_index]
        row[f"arm_ctrl_w{joint_index}"] = ctrl_w[joint_index]
        row[f"arm_sens_w{joint_index}"] = sens_w[joint_index]
        row[f"arm_ctrl_t{joint_index}"] = ctrl_t[joint_index]
        row[f"arm_sens_t{joint_index}"] = sens_t[joint_index]
        row[f"arm_sens_enable{joint_index}"] = sens_enable[joint_index]
        row[f"arm_sens_state{joint_index}"] = sens_state[joint_index]
        row[f"arm_sens_err_code{joint_index}"] = sens_err_code[joint_index]

    for index in range(6):
        row[f"mani_arm_fm_{index}"] = mani_arm_fm[index]

    return row


def _make_fieldnames(command_joint_count: int, arm_dof: int) -> list[str]:
    base_fields = [
        "sample_index",
        "time_s",
        "unix_time_s",
        "use_coordinate",
        "arm_mode",
        "neck_mode",
        "lumbar_mode",
        "chassis_mode",
        "filt_level",
        "arm_base_pos_used",
        "tool_local_pos_used",
    ]
    command_fields = [
        f"mani_arm_cmd_j{joint_index}"
        for joint_index in range(command_joint_count)
    ]
    arm_fields = []
    for joint_index in range(arm_dof):
        arm_fields.extend(
            [
                f"arm_ctrl_j{joint_index}",
                f"arm_sens_j{joint_index}",
                f"arm_ctrl_w{joint_index}",
                f"arm_sens_w{joint_index}",
                f"arm_ctrl_t{joint_index}",
                f"arm_sens_t{joint_index}",
                f"arm_sens_enable{joint_index}",
                f"arm_sens_state{joint_index}",
                f"arm_sens_err_code{joint_index}",
            ]
        )
    return base_fields + command_fields + arm_fields + [
        f"mani_arm_fm_{index}"
        for index in range(6)
    ]


def _open_bindings(
    token_path: str,
    base_mark: int,
    config: DriverConfig,
) -> dict[str, SharedMemoryBinding]:
    specs = build_supported_specs(config, base_mark=base_mark)
    names = ("shmManiCtrl", "armCtrl", "armSens")
    return {
        name: SharedMemoryBinding(
            specs[name],
            token_path=token_path,
            zero_on_create=False,
        )
        for name in names
    }


def _plot_trace(csv_path: Path, png_path: Path, joint_count: int) -> bool:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib is not installed; skip plotting.", file=sys.stderr)
        return False

    times: list[float] = []
    arm_modes: list[int | None] = []
    cmd_values = [[] for _ in range(joint_count)]
    ctrl_values = [[] for _ in range(joint_count)]
    sens_values = [[] for _ in range(joint_count)]

    with csv_path.open("r", newline="", encoding="utf-8") as file_obj:
        reader = csv.DictReader(file_obj)
        for row in reader:
            try:
                times.append(float(row["time_s"]))
                arm_modes.append(_maybe_int(row.get("arm_mode")))
                for joint_index in range(joint_count):
                    cmd_values[joint_index].append(
                        float(row[f"mani_arm_cmd_j{joint_index}"])
                    )
                    ctrl_values[joint_index].append(
                        float(row[f"arm_ctrl_j{joint_index}"])
                    )
                    sens_values[joint_index].append(
                        float(row[f"arm_sens_j{joint_index}"])
                    )
            except (KeyError, TypeError, ValueError):
                continue

    if not times:
        return False

    rows = 4
    cols = 2
    fig, axes = plt.subplots(rows, cols, figsize=(14, 11), sharex=True)
    axes_flat = list(axes.flat)
    for joint_index in range(joint_count):
        axis = axes_flat[joint_index]
        joint_cmd = [
            value if arm_mode == 3 else float("nan")
            for value, arm_mode in zip(cmd_values[joint_index], arm_modes)
        ]
        if any(not _is_nan(value) for value in joint_cmd):
            axis.plot(times, joint_cmd, label="maniCtrl.armCmd (joint mode)")
        axis.plot(times, ctrl_values[joint_index], label="armCtrl.j")
        axis.plot(times, sens_values[joint_index], label="armSens.j")
        axis.set_title(f"right arm joint {joint_index}")
        axis.grid(True, alpha=0.3)
        axis.set_ylabel("rad")

    for axis in axes_flat[joint_count:]:
        axis.axis("off")

    axes_flat[0].legend(loc="best")
    for axis in axes_flat[-cols:]:
        axis.set_xlabel("time (s)")

    fig.tight_layout()
    png_path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(png_path, dpi=150)
    plt.close(fig)
    _plot_pose_trace(times, arm_modes, cmd_values, png_path)
    return True


def _is_nan(value: float) -> bool:
    return value != value


def _maybe_int(value: Any) -> int | None:
    try:
        return int(value)
    except (TypeError, ValueError):
        return None


def _plot_pose_trace(
    times: list[float],
    arm_modes: list[int | None],
    cmd_values: list[list[float]],
    png_path: Path,
) -> None:
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return

    if len(cmd_values) < 7 or not any(arm_mode == 2 for arm_mode in arm_modes):
        return

    pose_path = png_path.with_name(f"{png_path.stem}_pose{png_path.suffix}")
    pose_labels = ("x", "y", "z", "qw", "qx", "qy", "qz")
    pose_units = ("mm", "mm", "mm", "", "", "", "")
    rows = 4
    cols = 2
    fig, axes = plt.subplots(rows, cols, figsize=(14, 11), sharex=True)
    axes_flat = list(axes.flat)
    for index, label in enumerate(pose_labels):
        values = [
            value if arm_mode == 2 else float("nan")
            for value, arm_mode in zip(cmd_values[index], arm_modes)
        ]
        axis = axes_flat[index]
        axis.plot(times, values, label=f"maniCtrl.armCmd {label}")
        ylabel = pose_units[index]
        if ylabel:
            axis.set_ylabel(ylabel)
        axis.set_title(f"right arm end target {label}")
        axis.grid(True, alpha=0.3)

    for axis in axes_flat[len(pose_labels):]:
        axis.axis("off")

    axes_flat[0].legend(loc="best")
    for axis in axes_flat[-cols:]:
        axis.set_xlabel("time (s)")

    fig.tight_layout()
    fig.savefig(pose_path, dpi=150)
    plt.close(fig)


def _positive_float(text: str) -> float:
    value = float(text)
    if value <= 0:
        raise argparse.ArgumentTypeError("value must be positive")
    return value


def _positive_int(text: str) -> int:
    value = int(text)
    if value <= 0:
        raise argparse.ArgumentTypeError("value must be positive")
    return value


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Capture dc.maniCtrl.armCmd, dc.armCtrl, and dc.armSens from "
            "SysV shared memory for right-arm teleoperation analysis."
        )
    )
    parser.add_argument(
        "--arm",
        choices=ARM_NAMES,
        default="right",
        help="Arm bank to capture. Default: right.",
    )
    parser.add_argument(
        "--rate",
        type=_positive_float,
        default=DEFAULT_RATE_HZ,
        help="Sampling rate in Hz. Default: 100.",
    )
    parser.add_argument(
        "--duration",
        type=_positive_float,
        default=0.0,
        help="Capture duration in seconds. Use 0 to run until Ctrl-C. Default: 0.",
    )
    parser.add_argument(
        "--stride",
        type=_positive_int,
        default=1,
        help="Write one sample every N polling cycles. Default: 1.",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=_default_output_dir(),
        help="Directory for generated CSV and PNG.",
    )
    parser.add_argument(
        "--csv",
        type=Path,
        default=None,
        help="Explicit CSV path. Overrides --output-dir for the CSV file.",
    )
    parser.add_argument(
        "--png",
        type=Path,
        default=None,
        help="Explicit PNG path. Overrides --output-dir for the plot file.",
    )
    parser.add_argument(
        "--no-plot",
        action="store_true",
        help="Do not generate a PNG plot after capture.",
    )
    parser.add_argument(
        "--base-mark",
        type=int,
        default=2178,
        help="First ftok project id used by dataCenterClass. Default: 2178.",
    )
    parser.add_argument(
        "--token-path",
        default="/home",
        help="ftok token path used by the C++ shared memory code. Default: /home.",
    )
    parser.add_argument(
        "--joint-count",
        type=_positive_int,
        default=7,
        help="Number of maniCtrl.armCmd elements to write and plot. Default: 7.",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    arm_index = ARM_NAMES.index(args.arm)
    output_dir = args.output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    trace_name = f"{args.arm}_arm_teleop_trace_{_timestamp()}"
    csv_path = (args.csv.expanduser().resolve() if args.csv else output_dir / f"{trace_name}.csv")
    png_path = (args.png.expanduser().resolve() if args.png else output_dir / f"{trace_name}.png")
    csv_path.parent.mkdir(parents=True, exist_ok=True)

    stop_requested = False

    def _request_stop(signum: int, frame: Any) -> None:
        del signum, frame
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _request_stop)
    signal.signal(signal.SIGTERM, _request_stop)

    driver_config = _load_driver_config()
    bindings = _open_bindings(args.token_path, args.base_mark, driver_config)
    sample_period = 1.0 / args.rate
    fieldnames = _make_fieldnames(args.joint_count, driver_config.arm_dof)
    start_time = time.monotonic()
    next_sample_time = start_time
    sample_index = 0
    rows_written = 0

    print(f"capturing {args.arm} arm shared memory to {csv_path}")
    if args.duration > 0:
        print(f"duration: {args.duration:.3f}s, rate: {args.rate:.3f}Hz")
    else:
        print(f"rate: {args.rate:.3f}Hz, press Ctrl-C to stop")

    try:
        with csv_path.open("w", newline="", encoding="utf-8") as file_obj:
            writer = csv.DictWriter(file_obj, fieldnames=fieldnames)
            writer.writeheader()

            while not stop_requested:
                now = time.monotonic()
                if args.duration > 0 and (now - start_time) >= args.duration:
                    break

                if now < next_sample_time:
                    time.sleep(min(next_sample_time - now, sample_period * 0.5))
                    continue

                mani_ctrl = bindings["shmManiCtrl"].read(enforce=True).value
                arm_ctrl = bindings["armCtrl"].read(enforce=True).value
                arm_sens = bindings["armSens"].read(enforce=True).value
                if mani_ctrl is None or arm_ctrl is None or arm_sens is None:
                    next_sample_time += sample_period
                    continue

                if (sample_index % args.stride) == 0:
                    row = _flatten_right_arm_sample(
                        sample_index=sample_index,
                        start_time=start_time,
                        now=now,
                        wall_time=time.time(),
                        arm_index=arm_index,
                        command_joint_count=args.joint_count,
                        arm_dof=driver_config.arm_dof,
                        mani_ctrl=mani_ctrl,
                        arm_ctrl=arm_ctrl,
                        arm_sens=arm_sens,
                    )
                    writer.writerow(row)
                    rows_written += 1
                    if (rows_written % 200) == 0:
                        file_obj.flush()

                sample_index += 1
                next_sample_time += sample_period
                if next_sample_time < now - sample_period:
                    next_sample_time = now + sample_period
    finally:
        for binding in reversed(bindings.values()):
            binding.close()

    print(f"wrote {rows_written} rows to {csv_path}")
    if rows_written > 0 and not args.no_plot:
        if _plot_trace(csv_path, png_path, args.joint_count):
            print(f"wrote plot to {png_path}")
        else:
            print("no plot generated; CSV has no plottable rows", file=sys.stderr)

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
