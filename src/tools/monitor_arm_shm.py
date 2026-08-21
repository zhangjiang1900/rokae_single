#!/usr/bin/env python3

import argparse
import ctypes
import datetime
import math
import signal
import sys
import time
from dataclasses import dataclass
import os
from pathlib import Path

REPO_ROOT = Path(os.environ.get("ROKAE_HOME", str(Path.home() / "rokae")))
FTOK_PATH = b"/home"
BASE_MARK = 2178
# wheelloong-style wheel_utils layout consumes the first 14 marks, and the
# legacy fixed-size arm compatibility blocks are appended after that.
COMPAT_OFFSET = 14
ARM_IN_MARK = BASE_MARK + COMPAT_OFFSET
ARM_OUT_MARK = BASE_MARK + COMPAT_OFFSET + 1
DEFAULT_OUTPUT_STEM = "arm_shm_monitor_latest"
LOG_PATH = str(REPO_ROOT / f"logs/{DEFAULT_OUTPUT_STEM}.txt")
CSV_PATH = str(REPO_ROOT / f"logs/{DEFAULT_OUTPUT_STEM}.csv")
PNG_PATH = str(REPO_ROOT / f"logs/{DEFAULT_OUTPUT_STEM}.png")
SUMMARY_PATH = str(REPO_ROOT / f"logs/{DEFAULT_OUTPUT_STEM}_summary.txt")
ROW_LABEL_WIDTH = 20
JOINT_CELL_WIDTH = 10


libc = ctypes.CDLL("libc.so.6", use_errno=True)
libc.ftok.argtypes = [ctypes.c_char_p, ctypes.c_int]
libc.ftok.restype = ctypes.c_int
libc.shmget.argtypes = [ctypes.c_int, ctypes.c_size_t, ctypes.c_int]
libc.shmget.restype = ctypes.c_int
libc.shmat.argtypes = [ctypes.c_int, ctypes.c_void_p, ctypes.c_int]
libc.shmat.restype = ctypes.c_void_p
libc.shmdt.argtypes = [ctypes.c_void_p]
libc.shmdt.restype = ctypes.c_int


class ArmStruct(ctypes.Structure):
    _fields_ = [
        ("left_arm_joints", ctypes.c_double * 7),
        ("right_arm_joints", ctypes.c_double * 7),
        ("left_arm_cart", ctypes.c_double * 6),
        ("right_arm_cart", ctypes.c_double * 6),
        ("elbow_left", ctypes.c_double),
        ("elbow_right", ctypes.c_double),
        ("elbow_left_enabled", ctypes.c_bool),
        ("elbow_right_enabled", ctypes.c_bool),
    ]


@dataclass
class ShmSnapshot:
    heartbeat: int
    slot: int
    arm: ArmStruct


class ShareMemReader:
    def __init__(self, proj_id: int, data_cls):
        self.data_cls = data_cls
        self.data_size = ctypes.sizeof(data_cls)
        self.shm_size = 8 + self.data_size * 3

        key = libc.ftok(FTOK_PATH, proj_id)
        if key == -1:
            err = ctypes.get_errno()
            raise OSError(err, f"ftok failed for proj_id={proj_id}")

        shmid = libc.shmget(key, self.shm_size, 0o666)
        if shmid == -1:
            err = ctypes.get_errno()
            raise OSError(err, f"shmget failed for proj_id={proj_id}, key={key}")

        addr = libc.shmat(shmid, None, 0)
        if addr is None or addr == ctypes.c_void_p(-1).value:
            err = ctypes.get_errno()
            raise OSError(err, f"shmat failed for proj_id={proj_id}, shmid={shmid}")

        self.proj_id = proj_id
        self.key = key
        self.shmid = shmid
        self.addr = int(addr)

    def close(self):
        if getattr(self, "addr", None):
            libc.shmdt(ctypes.c_void_p(self.addr))
            self.addr = None

    def read(self) -> ShmSnapshot:
        base = self.addr
        slot = ctypes.c_int.from_address(base).value
        heartbeat = ctypes.c_int.from_address(base + 4).value
        slot_addr = base + 8 + self.data_size * slot
        raw = ctypes.string_at(slot_addr, self.data_size)
        arm = self.data_cls.from_buffer_copy(raw)
        return ShmSnapshot(heartbeat=heartbeat, slot=slot, arm=arm)


def rad_list(values):
    return [float(v) for v in values]


def deg_list(values):
    return [math.degrees(float(v)) for v in values]


def fmt(values, precision=4):
    return "[" + ", ".join(f"{float(v): .{precision}f}" for v in values) + "]"


def fmt_deg(values, precision=2):
    return "[" + ", ".join(f"{math.degrees(float(v)): .{precision}f}" for v in values) + "]"


def fmt_joint_table(values, precision=3):
    return "| " + " | ".join(
        f"{math.degrees(float(v)):<{JOINT_CELL_WIDTH}.{precision}f}" for v in values
    ) + " |"


def joint_header():
    return "| " + " | ".join(
        f"{f'joint{i}':<{JOINT_CELL_WIDTH}}" for i in range(1, 8)
    ) + " |"


def table_row(label, values=None, precision=3):
    row = joint_header() if values is None else fmt_joint_table(values, precision)
    return f"{label:<{ROW_LABEL_WIDTH}} {row}"


def wall_timestamp():
    return datetime.datetime.now().strftime("%F %T.%f")


def max_abs_diff(a, b):
    return max(abs(float(x) - float(y)) for x, y in zip(a, b))


def joint_series(arm_in: ShmSnapshot, arm_out: ShmSnapshot):
    values = {}
    for prefix, arm in (("in", arm_in.arm), ("out", arm_out.arm)):
        for side, joints in (("left", arm.left_arm_joints), ("right", arm.right_arm_joints)):
            for idx, value in enumerate(joints, start=1):
                values[f"{prefix}_{side}_j{idx}"] = float(value)
    return values


def max_joint_change_deg(
    arm_in: ShmSnapshot,
    arm_out: ShmSnapshot,
    last_arm_in: ShmSnapshot,
    last_arm_out: ShmSnapshot,
):
    current = joint_series(arm_in, arm_out)
    previous = joint_series(last_arm_in, last_arm_out)
    max_name = ""
    max_delta_rad = 0.0
    for name, value in current.items():
        delta_rad = abs(value - previous[name])
        if delta_rad > max_delta_rad:
            max_delta_rad = delta_rad
            max_name = name
    return math.degrees(max_delta_rad), max_name


def snapshot_lines(arm_in: ShmSnapshot, arm_out: ShmSnapshot):
    in_left = rad_list(arm_in.arm.left_arm_joints)
    out_left = rad_list(arm_out.arm.left_arm_joints)
    in_right = rad_list(arm_in.arm.right_arm_joints)
    out_right = rad_list(arm_out.arm.right_arm_joints)

    diff_left = [o - i for i, o in zip(in_left, out_left)]

    lines = []
    lines.append("ARM Shared Memory Monitor")
    lines.append(f"time: {time.strftime('%F %T')}")
    lines.append(
        "layout: armStruct = left_arm_joints[7] + right_arm_joints[7] "
        "+ left_arm_cart[6] + right_arm_cart[6] + elbow[2] + enabled[2]"
    )
    lines.append("note: current VR/q_wheel path mainly writes shmArmIn.left_arm_joints[7]")
    lines.append("")
    lines.append(
        f"shmArmIn : mark={ARM_IN_MARK} key={arm_in_reader.key} shmid={arm_in_reader.shmid} "
        f"heartbeat={arm_in.heartbeat} slot={arm_in.slot}"
    )
    lines.append(
        f"shmArmOut: mark={ARM_OUT_MARK} key={arm_out_reader.key} shmid={arm_out_reader.shmid} "
        f"heartbeat={arm_out.heartbeat} slot={arm_out.slot}"
    )
    lines.append("")
    lines.append(table_row("joint", None))
    #lines.append(f"left_joint_in_rad  : {fmt(in_left, 6)}")
    lines.append(table_row("in_deg(target)", in_left, 2))
    #lines.append(f"left_joint_out_rad : {fmt(out_left, 6)}")
    lines.append(table_row("out_deg(actual)", out_left, 2))
    lines.append(table_row("out-in_deg", diff_left, 2))
    lines.append(f"left |out-in| max  : {math.degrees(max_abs_diff(in_left, out_left)):0.4f} deg")
    lines.append("")
    #lines.append(f"right_joint_in_rad : {fmt(in_right, 6)}")
    #lines.append(f"right_joint_out_rad: {fmt(out_right, 6)}")
    lines.append("")
    #lines.append(f"left_cart_in(m,rad): {fmt(arm_in.arm.left_arm_cart, 6)}")
    #lines.append(f"left_cart_out(m,rad): {fmt(arm_out.arm.left_arm_cart, 6)}")
    lines.append("")
    lines.append("Use this to judge:")
    lines.append("1. shmArmIn.left_arm_joints 是否在偷偷变化")
    lines.append("2. shmArmOut.left_arm_joints 是否在跟着变化")
    lines.append("3. 如果手柄没动，但 shmArmIn 还在变，问题就在上游写共享内存")
    return lines


def derive_series(times_s, values):
    count = len(times_s)
    if count == 0:
        return []
    joint_count = len(values[0]) if values else 0
    derived = [[0.0] * joint_count for _ in range(count)]
    if count == 1 or joint_count == 0:
        return derived

    for i in range(1, count):
        dt = times_s[i] - times_s[i - 1]
        if dt <= 1e-9:
            derived[i] = derived[i - 1][:]
            continue
        derived[i] = [
            (values[i][j] - values[i - 1][j]) / dt
            for j in range(joint_count)
        ]
    derived[0] = derived[1][:]
    return derived


def build_event_series(times_s, values, heartbeats):
    count = len(times_s)
    if count == 0:
        return [], [], []
    joint_count = len(values[0]) if values else 0
    if joint_count == 0:
        return [], [], []

    event_times = [times_s[0]]
    event_values = [list(values[0])]
    event_dt = [0.0]

    last_hb = heartbeats[0]
    last_event_time = times_s[0]
    for i in range(1, count):
        hb = heartbeats[i]
        if hb == last_hb:
            continue
        event_times.append(times_s[i])
        event_values.append(list(values[i]))
        event_dt.append(times_s[i] - last_event_time)
        last_event_time = times_s[i]
        last_hb = hb

    return event_times, event_values, event_dt


def expand_event_series(raw_times_s, event_times_s, event_values):
    if not raw_times_s or not event_times_s or not event_values:
        return []
    joint_count = len(event_values[0]) if event_values else 0
    expanded = []
    event_idx = 0
    current = list(event_values[0]) if joint_count else []
    for t in raw_times_s:
        while event_idx + 1 < len(event_times_s) and event_times_s[event_idx + 1] <= t:
            event_idx += 1
            current = list(event_values[event_idx])
        expanded.append(list(current))
    return expanded


def max_abs_per_joint(values):
    if not values:
        return [0.0] * 7
    joint_count = len(values[0])
    result = [0.0] * joint_count
    for row in values:
        for j, value in enumerate(row):
            result[j] = max(result[j], abs(float(value)))
    return result


def format_deg_list(values, precision=3):
    return "[" + ", ".join(f"{float(v):7.{precision}f}" for v in values) + "]"


def safe_stats(values):
    if not values:
        return 0.0, 0.0, 0.0
    values = [float(v) for v in values]
    return min(values), sum(values) / len(values), max(values)


def write_samples_csv(samples, csv_path):
    if len(samples) < 2:
        return

    import csv

    csv_path = Path(csv_path)
    csv_path.parent.mkdir(parents=True, exist_ok=True)

    t0 = samples[0]["t_s"]
    time_s = [sample["t_s"] - t0 for sample in samples]
    target_rad = [sample["in_left"] for sample in samples]
    actual_rad = [sample["out_left"] for sample in samples]
    error_rad = [
        [out - inp for inp, out in zip(target, actual)]
        for target, actual in zip(target_rad, actual_rad)
    ]

    target_vel = derive_series(time_s, target_rad)
    actual_vel = derive_series(time_s, actual_rad)
    target_acc = derive_series(time_s, target_vel)
    actual_acc = derive_series(time_s, actual_vel)

    in_hb = [int(sample["in_hb"]) for sample in samples]
    out_hb = [int(sample["out_hb"]) for sample in samples]

    in_event_time_s, in_event_rad, in_event_dt_s = build_event_series(time_s, target_rad, in_hb)
    out_event_time_s, out_event_rad, out_event_dt_s = build_event_series(time_s, actual_rad, out_hb)

    in_event_vel = derive_series(in_event_time_s, in_event_rad)
    out_event_vel = derive_series(out_event_time_s, out_event_rad)
    in_event_acc = derive_series(in_event_time_s, in_event_vel)
    out_event_acc = derive_series(out_event_time_s, out_event_vel)

    in_event_vel_expanded = expand_event_series(time_s, in_event_time_s, in_event_vel)
    out_event_vel_expanded = expand_event_series(time_s, out_event_time_s, out_event_vel)
    in_event_acc_expanded = expand_event_series(time_s, in_event_time_s, in_event_acc)
    out_event_acc_expanded = expand_event_series(time_s, out_event_time_s, out_event_acc)

    with csv_path.open("w", encoding="utf-8", newline="") as fp:
        writer = csv.writer(fp)
        header = ["sample", "t_s", "in_hb", "out_hb"]
        header += [f"in_j{i}" for i in range(1, 8)]
        header += [f"out_j{i}" for i in range(1, 8)]
        header += [f"err_j{i}" for i in range(1, 8)]
        header += [f"in_vel_j{i}" for i in range(1, 8)]
        header += [f"out_vel_j{i}" for i in range(1, 8)]
        header += [f"in_acc_j{i}" for i in range(1, 8)]
        header += [f"out_acc_j{i}" for i in range(1, 8)]
        header += [f"in_evt_vel_j{i}" for i in range(1, 8)]
        header += [f"out_evt_vel_j{i}" for i in range(1, 8)]
        header += [f"in_evt_acc_j{i}" for i in range(1, 8)]
        header += [f"out_evt_acc_j{i}" for i in range(1, 8)]
        writer.writerow(header)
        for idx, sample in enumerate(samples):
            row = [idx, time_s[idx], sample["in_hb"], sample["out_hb"]]
            row += target_rad[idx]
            row += actual_rad[idx]
            row += error_rad[idx]
            row += target_vel[idx]
            row += actual_vel[idx]
            row += target_acc[idx]
            row += actual_acc[idx]
            row += in_event_vel_expanded[idx]
            row += out_event_vel_expanded[idx]
            row += in_event_acc_expanded[idx]
            row += out_event_acc_expanded[idx]
            writer.writerow(row)

def load_plot_csv(csv_path):
    import csv

    csv_path = Path(csv_path)
    if not csv_path.exists():
        return None

    time_s = []
    in_hb = []
    out_hb = []
    target_rad = []
    actual_rad = []

    with csv_path.open("r", encoding="utf-8", newline="") as fp:
        reader = csv.DictReader(fp)
        for row in reader:
            time_s.append(float(row["t_s"]))
            in_hb.append(int(row["in_hb"]))
            out_hb.append(int(row["out_hb"]))
            target_rad.append([float(row[f"in_j{i}"]) for i in range(1, 8)])
            actual_rad.append([float(row[f"out_j{i}"]) for i in range(1, 8)])

    if len(time_s) < 2:
        return None

    return {
        "time_s": time_s,
        "in_hb": in_hb,
        "out_hb": out_hb,
        "target_rad": target_rad,
        "actual_rad": actual_rad,
    }


def write_plot_artifacts_from_csv(csv_path, png_path, summary_path, plot_joint=0):
    plot_data = load_plot_csv(csv_path)
    if not plot_data:
        return

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    csv_path = Path(csv_path)
    png_path = Path(png_path)
    summary_path = Path(summary_path)
    png_path.parent.mkdir(parents=True, exist_ok=True)
    summary_path.parent.mkdir(parents=True, exist_ok=True)

    time_s = plot_data["time_s"]
    in_hb = plot_data["in_hb"]
    out_hb = plot_data["out_hb"]
    target_rad = plot_data["target_rad"]
    actual_rad = plot_data["actual_rad"]
    error_rad = [
        [out - inp for inp, out in zip(target, actual)]
        for target, actual in zip(target_rad, actual_rad)
    ]

    target_vel = derive_series(time_s, target_rad)
    actual_vel = derive_series(time_s, actual_rad)
    target_acc = derive_series(time_s, target_vel)
    actual_acc = derive_series(time_s, actual_vel)

    in_event_time_s, in_event_rad, in_event_dt_s = build_event_series(time_s, target_rad, in_hb)
    out_event_time_s, out_event_rad, out_event_dt_s = build_event_series(time_s, actual_rad, out_hb)

    in_event_vel = derive_series(in_event_time_s, in_event_rad)
    out_event_vel = derive_series(out_event_time_s, out_event_rad)
    in_event_acc = derive_series(in_event_time_s, in_event_vel)
    out_event_acc = derive_series(out_event_time_s, out_event_vel)

    time_np = np.asarray(time_s, dtype=float)
    target_deg = np.degrees(np.asarray(target_rad, dtype=float))
    actual_deg = np.degrees(np.asarray(actual_rad, dtype=float))
    error_deg = np.degrees(np.asarray(error_rad, dtype=float))
    target_vel_deg = np.degrees(np.asarray(target_vel, dtype=float))
    actual_vel_deg = np.degrees(np.asarray(actual_vel, dtype=float))
    target_acc_deg = np.degrees(np.asarray(target_acc, dtype=float))
    actual_acc_deg = np.degrees(np.asarray(actual_acc, dtype=float))
    in_event_time_np = np.asarray(in_event_time_s, dtype=float)
    out_event_time_np = np.asarray(out_event_time_s, dtype=float)
    in_event_deg = np.degrees(np.asarray(in_event_rad, dtype=float)) if in_event_rad else np.zeros((0, 7))
    out_event_deg = np.degrees(np.asarray(out_event_rad, dtype=float)) if out_event_rad else np.zeros((0, 7))
    in_event_vel_deg = np.degrees(np.asarray(in_event_vel, dtype=float)) if in_event_vel else np.zeros((0, 7))
    out_event_vel_deg = np.degrees(np.asarray(out_event_vel, dtype=float)) if out_event_vel else np.zeros((0, 7))
    in_event_acc_deg = np.degrees(np.asarray(in_event_acc, dtype=float)) if in_event_acc else np.zeros((0, 7))
    out_event_acc_deg = np.degrees(np.asarray(out_event_acc, dtype=float)) if out_event_acc else np.zeros((0, 7))
    in_event_dt_ms = np.asarray(in_event_dt_s, dtype=float) * 1000.0
    out_event_dt_ms = np.asarray(out_event_dt_s, dtype=float) * 1000.0

    max_plot_points = 20000
    stride = max(1, int(math.ceil(len(time_np) / max_plot_points)))
    if stride > 1:
        idx = np.arange(0, len(time_np), stride)
        time_np = time_np[idx]
        target_deg = target_deg[idx]
        actual_deg = actual_deg[idx]
        error_deg = error_deg[idx]
        target_vel_deg = target_vel_deg[idx]
        actual_vel_deg = actual_vel_deg[idx]
        target_acc_deg = target_acc_deg[idx]
        actual_acc_deg = actual_acc_deg[idx]

    selected_joint = None
    if 1 <= int(plot_joint) <= 7:
        selected_joint = int(plot_joint) - 1

    joint_indices = [selected_joint] if selected_joint is not None else list(range(7))
    joint_label = f"joint{selected_joint + 1}" if selected_joint is not None else "all joints"
    colors = plt.cm.tab10(np.linspace(0, 1, 7))
    fig, axes = plt.subplots(6, 1, figsize=(15, 23), sharex=False)
    raw_marker_size = 8
    raw_marker_linewidth = 0.6
    target_marker_size = 18
    target_marker_linewidth = 1.0
    event_marker_size = 10
    event_target_marker_size = 18
    event_marker_linewidth = 0.8

    for j in joint_indices:
        label_actual = f"j{j + 1} actual(shmArmOut)"
        label_target = f"j{j + 1} target(shmArmIn)"
        if len(out_event_time_np) > 1:
            axes[0].plot(
                out_event_time_np,
                out_event_deg[:, j],
                color=colors[j],
                linewidth=0.7,
                alpha=0.55,
                zorder=1,
            )
        if len(in_event_time_np) > 1:
            axes[0].plot(
                in_event_time_np,
                in_event_deg[:, j],
                color=colors[j],
                linewidth=0.6,
                linestyle="--",
                alpha=0.45,
                zorder=1,
            )
        axes[0].scatter(
            out_event_time_np,
            out_event_deg[:, j],
            facecolors="none",
            edgecolors=[colors[j]],
            linewidths=raw_marker_linewidth,
            s=raw_marker_size,
            alpha=0.90,
            label=label_actual,
            zorder=2,
        )
        axes[0].scatter(
            in_event_time_np,
            in_event_deg[:, j],
            color=colors[j],
            s=target_marker_size,
            alpha=0.95,
            marker="x",
            linewidths=target_marker_linewidth,
            label=label_target,
            zorder=4,
        )
        axes[1].scatter(
            time_np,
            actual_vel_deg[:, j],
            facecolors="none",
            edgecolors=[colors[j]],
            linewidths=raw_marker_linewidth,
            s=raw_marker_size,
            alpha=0.70,
            zorder=2,
        )
        axes[1].scatter(
            time_np,
            target_vel_deg[:, j],
            color=colors[j],
            s=target_marker_size,
            alpha=0.90,
            marker="x",
            linewidths=target_marker_linewidth,
            zorder=4,
        )
        axes[2].scatter(
            time_np,
            actual_acc_deg[:, j],
            facecolors="none",
            edgecolors=[colors[j]],
            linewidths=raw_marker_linewidth,
            s=raw_marker_size,
            alpha=0.70,
            zorder=2,
        )
        axes[2].scatter(
            time_np,
            target_acc_deg[:, j],
            color=colors[j],
            s=target_marker_size,
            alpha=0.90,
            marker="x",
            linewidths=target_marker_linewidth,
            zorder=4,
        )
        if len(out_event_time_np) > 0:
            axes[3].scatter(
                out_event_time_np,
                out_event_vel_deg[:, j],
                facecolors="none",
                edgecolors=[colors[j]],
                linewidths=event_marker_linewidth,
                s=event_marker_size,
                alpha=0.85,
                zorder=2,
            )
        if len(in_event_time_np) > 0:
            axes[3].scatter(
                in_event_time_np,
                in_event_vel_deg[:, j],
                color=colors[j],
                s=event_target_marker_size,
                alpha=0.95,
                marker="x",
                linewidths=target_marker_linewidth,
                zorder=4,
            )
        if len(out_event_time_np) > 0:
            axes[4].scatter(
                out_event_time_np,
                out_event_acc_deg[:, j],
                facecolors="none",
                edgecolors=[colors[j]],
                linewidths=event_marker_linewidth,
                s=event_marker_size,
                alpha=0.85,
                zorder=2,
            )
        if len(in_event_time_np) > 0:
            axes[4].scatter(
                in_event_time_np,
                in_event_acc_deg[:, j],
                color=colors[j],
                s=event_target_marker_size,
                alpha=0.95,
                marker="x",
                linewidths=target_marker_linewidth,
                zorder=4,
            )
        out_event_error_deg = out_event_deg[:, j] - np.interp(
            out_event_time_np,
            time_np,
            target_deg[:, j],
        ) if len(out_event_time_np) > 0 else np.zeros((0,))

        if len(out_event_time_np) > 1 and len(out_event_error_deg) > 1:
            axes[5].plot(
                out_event_time_np,
                out_event_error_deg,
                color=colors[j],
                linewidth=0.7,
                alpha=0.50,
                zorder=1,
            )
        axes[5].scatter(
            out_event_time_np,
            out_event_error_deg,
            color=colors[j],
            s=raw_marker_size,
            alpha=0.80,
            label=f"j{j + 1}",
            zorder=3,
        )

    axes[0].set_title(f"Position points ({joint_label}) on shared-memory update events")
    axes[1].set_title(f"Velocity points ({joint_label}) from raw monitor samples")
    axes[2].set_title(f"Acceleration points ({joint_label}) from raw monitor samples")
    axes[3].set_title(f"Velocity points ({joint_label}) on heartbeat-change events")
    axes[4].set_title(f"Acceleration points ({joint_label}) on heartbeat-change events")
    axes[5].set_title(f"Tracking error points ({joint_label}) on shared-memory update events")

    axes[0].set_ylabel("deg")
    axes[1].set_ylabel("deg/s")
    axes[2].set_ylabel("deg/s^2")
    axes[3].set_ylabel("deg/s")
    axes[4].set_ylabel("deg/s^2")
    axes[5].set_ylabel("deg")
    axes[5].set_xlabel("time (s)")

    for ax in axes:
        ax.grid(True, alpha=0.3)

    axes[0].legend(loc="upper left", ncol=4, fontsize=8)
    axes[5].legend(loc="upper left", ncol=4, fontsize=8)

    if len(in_event_dt_ms) > 0 or len(out_event_dt_ms) > 0:
        inset = axes[4].inset_axes([0.72, 0.52, 0.25, 0.38])
        if len(out_event_dt_ms) > 0:
            inset.scatter(out_event_time_np, out_event_dt_ms, color="tab:red", s=event_marker_size, alpha=0.80, label="out dt")
        if len(in_event_dt_ms) > 0:
            inset.scatter(
                in_event_time_np,
                in_event_dt_ms,
                color="tab:blue",
                s=event_marker_size,
                alpha=0.65,
                marker="x",
                label="in dt",
            )
        inset.set_title("HB dt (ms)", fontsize=8)
        inset.grid(True, alpha=0.3)
        inset.tick_params(labelsize=7)
        inset.legend(fontsize=7, loc="upper right")

    fig.text(
        0.5,
        0.01,
        (
            f"raw samples: {len(time_s)}   plotted raw points: {len(time_np)}   "
            f"in_events: {len(in_event_time_s)}   out_events: {len(out_event_time_s)}"
        ),
        ha="center",
        va="bottom",
        family="monospace",
        fontsize=10,
    )
    fig.tight_layout()
    fig.savefig(png_path, dpi=160, bbox_inches="tight")
    plt.close(fig)

    max_err_deg = max_abs_per_joint(error_deg.tolist())
    max_out_vel_deg = max_abs_per_joint(actual_vel_deg.tolist())
    max_out_acc_deg = max_abs_per_joint(actual_acc_deg.tolist())
    max_in_vel_deg = max_abs_per_joint(target_vel_deg.tolist())
    max_in_acc_deg = max_abs_per_joint(target_acc_deg.tolist())
    max_in_evt_vel_deg = max_abs_per_joint(in_event_vel_deg.tolist()) if len(in_event_vel_deg) else [0.0] * 7
    max_out_evt_vel_deg = max_abs_per_joint(out_event_vel_deg.tolist()) if len(out_event_vel_deg) else [0.0] * 7
    max_in_evt_acc_deg = max_abs_per_joint(in_event_acc_deg.tolist()) if len(in_event_acc_deg) else [0.0] * 7
    max_out_evt_acc_deg = max_abs_per_joint(out_event_acc_deg.tolist()) if len(out_event_acc_deg) else [0.0] * 7
    in_dt_min_ms, in_dt_mean_ms, in_dt_max_ms = safe_stats(in_event_dt_ms.tolist()[1:] if len(in_event_dt_ms) > 1 else [])
    out_dt_min_ms, out_dt_mean_ms, out_dt_max_ms = safe_stats(out_event_dt_ms.tolist()[1:] if len(out_event_dt_ms) > 1 else [])

    summary_lines = [
        f"samples={len(time_s)}",
        f"duration_s={time_s[-1]:.6f}",
        f"plot_joint={joint_label}",
        f"csv_path={csv_path}",
        f"png_path={png_path}",
        f"in_event_count={len(in_event_time_s)}",
        f"out_event_count={len(out_event_time_s)}",
        f"in_event_dt_ms=min:{in_dt_min_ms:.3f},mean:{in_dt_mean_ms:.3f},max:{in_dt_max_ms:.3f}",
        f"out_event_dt_ms=min:{out_dt_min_ms:.3f},mean:{out_dt_mean_ms:.3f},max:{out_dt_max_ms:.3f}",
        f"max_abs_tracking_error_deg={format_deg_list(max_err_deg, 3)}",
        f"max_abs_target_velocity_deg_s={format_deg_list(max_in_vel_deg, 3)}",
        f"max_abs_actual_velocity_deg_s={format_deg_list(max_out_vel_deg, 3)}",
        f"max_abs_target_acceleration_deg_s2={format_deg_list(max_in_acc_deg, 3)}",
        f"max_abs_actual_acceleration_deg_s2={format_deg_list(max_out_acc_deg, 3)}",
        f"max_abs_target_event_velocity_deg_s={format_deg_list(max_in_evt_vel_deg, 3)}",
        f"max_abs_actual_event_velocity_deg_s={format_deg_list(max_out_evt_vel_deg, 3)}",
        f"max_abs_target_event_acceleration_deg_s2={format_deg_list(max_in_evt_acc_deg, 3)}",
        f"max_abs_actual_event_acceleration_deg_s2={format_deg_list(max_out_evt_acc_deg, 3)}",
    ]
    summary_path.write_text("\n".join(summary_lines) + "\n", encoding="utf-8")


def render_snapshot(arm_in: ShmSnapshot, arm_out: ShmSnapshot):
    print("\n".join(snapshot_lines(arm_in, arm_out)))


def log_snapshot(
    fp,
    arm_in: ShmSnapshot,
    arm_out: ShmSnapshot,
    event_id: int,
    reason: str,
    changed_name: str = "",
    change_deg: float = 0.0,
    timestamp: str = "",
    read_span_us: float = 0.0,
):
    in_left = rad_list(arm_in.arm.left_arm_joints)
    out_left = rad_list(arm_out.arm.left_arm_joints)
    diff_left = [o - i for i, o in zip(in_left, out_left)]
    fp.write(
        f"[{timestamp or wall_timestamp()}] event={event_id} "
        f"reason={reason} changed={changed_name or '-'} "
        f"change_deg={change_deg:0.6f} "
        f"read_span_us={read_span_us:0.1f} "
        f"in_hb={arm_in.heartbeat} out_hb={arm_out.heartbeat} "
        f"left_out_in_max_deg={math.degrees(max_abs_diff(in_left, out_left)):0.4f}\n"
    )
    fp.write(f"    {table_row('joint', None)}\n")
    fp.write(f"    {table_row('in_deg(target)', in_left, 3)}\n")
    fp.write(f"    {table_row('out_deg(actual)', out_left, 3)}\n")
    fp.write(f"    {table_row('out-in_deg', diff_left, 3)}\n")


def parse_args():
    parser = argparse.ArgumentParser(
        description="Monitor shmArmIn/shmArmOut armStruct in another terminal."
    )
    parser.add_argument(
        "--interval",
        type=float,
        default=0.001,
        help="shared-memory polling interval in seconds, default 0.001",
    )
    parser.add_argument(
        "--screen-interval",
        type=float,
        default=0.1,
        help="terminal refresh interval in seconds, default 0.1",
    )
    parser.add_argument(
        "--change-threshold-deg",
        type=float,
        default=0.001,
        help="log when any joint changes by at least this many degrees, default 0.001",
    )
    parser.add_argument(
        "--once",
        action="store_true",
        help="read once and exit",
    )
    parser.add_argument(
        "--output-stem",
        type=str,
        default=DEFAULT_OUTPUT_STEM,
        help="output file stem under logs/, default arm_shm_monitor_latest",
    )
    parser.add_argument(
        "--plot-joint",
        type=int,
        default=0,
        help="plot only one joint: 1..7, default 0 means all joints",
    )
    return parser.parse_args()


running = True


def handle_signal(signum, frame):
    del signum, frame
    global running
    running = False


if __name__ == "__main__":
    args = parse_args()
    signal.signal(signal.SIGINT, handle_signal)
    signal.signal(signal.SIGTERM, handle_signal)

    try:
        arm_in_reader = ShareMemReader(ARM_IN_MARK, ArmStruct)
        arm_out_reader = ShareMemReader(ARM_OUT_MARK, ArmStruct)
    except OSError as exc:
        print(f"failed to attach shared memory: {exc}", file=sys.stderr)
        sys.exit(1)

    output_stem = args.output_stem.strip() or DEFAULT_OUTPUT_STEM
    log_path = str(REPO_ROOT / f"logs/{output_stem}.txt")
    csv_path = str(REPO_ROOT / f"logs/{output_stem}.csv")
    png_path = str(REPO_ROOT / f"logs/{output_stem}.png")
    summary_path = str(REPO_ROOT / f"logs/{output_stem}_summary.txt")

    try:
        log_fp = open(log_path, "w", encoding="utf-8", buffering=1)
        log_fp.write(f"ARM shm monitor session start: {wall_timestamp()}\n")
        log_fp.write(
            "layout=armStruct: left_arm_joints[7], right_arm_joints[7], "
            "left_arm_cart[6], right_arm_cart[6], elbow[2], enabled[2]\n"
        )
        log_fp.write("unit: joint rad in memory, deg shown in log\n")
        log_fp.write(
            f"mode: poll_interval={args.interval}s, "
            f"screen_interval={args.screen_interval}s, "
            f"log_on_joint_change>={args.change_threshold_deg}deg\n"
        )
        log_fp.write("plot_source=csv_reload_on_exit\n")
        log_fp.write(
            "note: armIn and armOut are read sequentially in one monitor loop; "
            "read_span_us shows the local time between the two reads, not a controller-synchronized timestamp.\n\n"
        )
        event_id = 0
        last_logged_in = None
        last_logged_out = None
        last_screen_time = 0.0
        samples = []
        while running:
            read_start_ns = time.perf_counter_ns()
            arm_in = arm_in_reader.read()
            read_mid_ns = time.perf_counter_ns()
            arm_out = arm_out_reader.read()
            read_end_ns = time.perf_counter_ns()
            sample_timestamp = wall_timestamp()
            read_span_us = (read_end_ns - read_start_ns) / 1000.0
            in_to_out_us = (read_end_ns - read_mid_ns) / 1000.0

            samples.append(
                {
                    "t_s": time.time(),
                    "in_hb": arm_in.heartbeat,
                    "out_hb": arm_out.heartbeat,
                    "in_left": [float(v) for v in arm_in.arm.left_arm_joints],
                    "out_left": [float(v) for v in arm_out.arm.left_arm_joints],
                }
            )
            should_log = False
            reason = ""
            changed_name = ""
            change_deg = 0.0

            if last_logged_in is None or last_logged_out is None:
                should_log = True
                reason = "initial"
            else:
                change_deg, changed_name = max_joint_change_deg(
                    arm_in, arm_out, last_logged_in, last_logged_out
                )
                if change_deg >= args.change_threshold_deg:
                    should_log = True
                    reason = "joint_change"

            if should_log:
                event_id += 1
                log_snapshot(
                    log_fp,
                    arm_in,
                    arm_out,
                    event_id,
                    reason,
                    changed_name,
                    change_deg,
                    sample_timestamp,
                    read_span_us,
                )
                log_fp.write(f"    in_to_out_read_us={in_to_out_us:0.1f}\n")
                last_logged_in = arm_in
                last_logged_out = arm_out

            now = time.monotonic()
            if args.once or now - last_screen_time >= args.screen_interval:
                print("\033[2J\033[H", end="")
                render_snapshot(arm_in, arm_out)
                print()
                print(f"log_path: {log_path}")
                print(
                    "log mode: any joint change >= "
                    f"{args.change_threshold_deg} deg, poll={args.interval}s"
                )
                last_screen_time = now

            if args.once:
                break
            time.sleep(max(0.0001, args.interval))
    finally:
        try:
            if "samples" in locals() and len(samples) >= 2:
                write_samples_csv(samples, csv_path)
                write_plot_artifacts_from_csv(csv_path, png_path, summary_path, args.plot_joint)
        except Exception as exc:
            print(f"monitor_arm_shm plot export failed: {exc}", file=sys.stderr)
            if "log_fp" in locals() and not log_fp.closed:
                log_fp.write(f"\nplot_export_failed={exc}\n")
        finally:
            if "log_fp" in locals() and not log_fp.closed:
                log_fp.write(f"\nARM shm monitor session end: {wall_timestamp()}\n")
                log_fp.close()
        arm_in_reader.close()
        arm_out_reader.close()
