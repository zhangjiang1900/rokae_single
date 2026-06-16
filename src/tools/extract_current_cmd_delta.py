#!/usr/bin/env python3
import argparse
import re
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt


CURRENT_CMD_RE = re.compile(r"current_cmd=\[([^\]]+)\]")
TICK_RE = re.compile(r"V2_DEBUG tick=(\d+)")
PERIOD_RE = re.compile(r"period_ms=(\d+)")


def parse_joint_list(text: str):
    return [float(x.strip()) for x in text.split(",")]


def load_current_cmds(log_path: Path):
    cmds = []
    current_tick = None
    period_s = 0.008
    for line_no, line in enumerate(log_path.read_text(errors="ignore").splitlines(), 1):
        period_match = PERIOD_RE.search(line)
        if period_match:
            period_s = int(period_match.group(1)) / 1000.0
        tick_match = TICK_RE.search(line)
        if tick_match:
            current_tick = int(tick_match.group(1))
        m = CURRENT_CMD_RE.search(line)
        if not m:
            continue
        values = parse_joint_list(m.group(1))
        if len(values) != 7:
            continue
        cmds.append((line_no, current_tick, values, line.strip()))
    return cmds, period_s


def fmt(values):
    return "[" + ", ".join(f"{v:.3f}" for v in values) + "]"


def diff(a, b):
    return [b[i] - a[i] for i in range(7)]


def max_abs_diff(a, b):
    return max(abs(a[i] - b[i]) for i in range(7))


def compute_joint1_dynamics(cmds, period_s):
    ticks = [tick if tick is not None else idx for idx, (_, tick, _, _) in enumerate(cmds)]
    j1_pos = [values[0] for _, _, values, _ in cmds]

    vel = [0.0]
    acc = [0.0]
    jerk = [0.0]

    for i in range(1, len(cmds)):
        tick_prev = ticks[i - 1]
        tick_now = ticks[i]
        dt = period_s
        if tick_now is not None and tick_prev is not None:
            tick_diff = tick_now - tick_prev
            if tick_diff > 0:
                dt = tick_diff * period_s

        v_now = (j1_pos[i] - j1_pos[i - 1]) / dt
        vel.append(v_now)

        a_now = (vel[i] - vel[i - 1]) / dt
        acc.append(a_now)

        j_now = (acc[i] - acc[i - 1]) / dt
        jerk.append(j_now)

    return ticks, j1_pos, vel, acc, jerk


def plot_current_cmds(cmds, png_path: Path, period_s: float, marker_tick=None, marker_label=None):
    ticks = [tick if tick is not None else idx for idx, (_, tick, _, _) in enumerate(cmds)]
    joints = list(zip(*[values for _, _, values, _ in cmds]))
    _, j1_pos, j1_vel, j1_acc, j1_jerk = compute_joint1_dynamics(cmds, period_s)

    fig, axes = plt.subplots(10, 1, figsize=(14, 22), sharex=True)
    for i in range(7):
        axes[i].plot(ticks, joints[i], linewidth=1.0)
        axes[i].set_ylabel(f"J{i + 1}\n(deg)")
        axes[i].grid(True, alpha=0.3)

    axes[7].plot(ticks, j1_vel, linewidth=1.0, color="tab:orange")
    axes[7].set_ylabel("J1 vel\n(deg/s)")
    axes[7].grid(True, alpha=0.3)

    axes[8].plot(ticks, j1_acc, linewidth=1.0, color="tab:green")
    axes[8].set_ylabel("J1 acc\n(deg/s^2)")
    axes[8].grid(True, alpha=0.3)

    axes[9].plot(ticks, j1_jerk, linewidth=1.0, color="tab:red")
    axes[9].set_ylabel("J1 jerk\n(deg/s^3)")
    axes[9].grid(True, alpha=0.3)

    if marker_tick is not None:
        for ax in axes:
            ax.axvline(marker_tick, color="tab:purple", linestyle="--", linewidth=0.8)
        if marker_label:
            axes[0].set_title(marker_label)

    axes[-1].set_xlabel("tick")
    fig.suptitle(
        "current_cmd Joint Curves + J1 Dynamics\n"
        "J1 vel/acc/jerk are reverse-estimated from ArmVelPlanner output sequence"
    )
    fig.tight_layout()
    fig.savefig(png_path, dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--log",
        default="/home/zj/rokae/logs/arm_node_vr_teleop_latest.txt",
        help="Path to arm_node_vr_teleop_latest.txt",
    )
    parser.add_argument(
        "--target",
        default="5.492,36.458,0.002,43.969,-1.538,22.116,23.306",
        help="Target current_cmd to search, 7 comma-separated deg values",
    )
    parser.add_argument(
        "--png",
        default="/home/zj/rokae/logs/current_cmd_curve_latest.png",
        help="Path to save current_cmd joint plot",
    )
    args = parser.parse_args()

    log_path = Path(args.log)
    png_path = Path(args.png)
    cmds, period_s = load_current_cmds(log_path)
    if not cmds:
        raise SystemExit("No current_cmd lines found.")

    target = parse_joint_list(args.target)
    if len(target) != 7:
        raise SystemExit("target must contain 7 comma-separated values")

    first_line_no, first_tick, first_cmd, _ = cmds[0]
    last_line_no, last_tick, last_cmd, _ = cmds[-1]

    matches = [
        (line_no, tick, values)
        for line_no, tick, values, _ in cmds
        if all(abs(values[i] - target[i]) < 1e-6 for i in range(7))
    ]
    nearest_line_no, nearest_tick, nearest_cmd, _ = min(
        cmds, key=lambda item: max_abs_diff(item[2], target))

    plot_marker_tick = None
    plot_marker_label = None
    if matches:
        plot_marker_tick = matches[0][1]
        plot_marker_label = "Target current_cmd marker"
    else:
        plot_marker_tick = nearest_tick
        plot_marker_label = "Nearest current_cmd marker"

    png_path.parent.mkdir(parents=True, exist_ok=True)
    plot_current_cmds(cmds, png_path, period_s, plot_marker_tick, plot_marker_label)

    ticks, j1_pos, j1_vel, j1_acc, j1_jerk = compute_joint1_dynamics(cmds, period_s)
    last_j1_idx = len(cmds) - 1

    print(f"log: {log_path}")
    print(f"png: {png_path}")
    print(f"period_s: {period_s:.6f}")
    print(f"total_current_cmd_count: {len(cmds)}")
    print("")
    print(f"first line {first_line_no}, tick {first_tick}: {fmt(first_cmd)}")
    print(f"last  line {last_line_no}, tick {last_tick}: {fmt(last_cmd)}")
    print(f"total delta first->last: {fmt(diff(first_cmd, last_cmd))}")
    print(
        f"last J1 inferred dynamics: pos={j1_pos[last_j1_idx]:.3f} deg, "
        f"vel={j1_vel[last_j1_idx]:.3f} deg/s, "
        f"acc={j1_acc[last_j1_idx]:.3f} deg/s^2, "
        f"jerk={j1_jerk[last_j1_idx]:.3f} deg/s^3"
    )
    print("")

    if matches:
        start_line_no, start_tick, start_cmd = matches[0]
        end_line_no, end_tick, end_cmd = matches[-1]
        match_idx = next(i for i, (line_no, tick, values, _) in enumerate(cmds)
                         if line_no == start_line_no and tick == start_tick and values == start_cmd)
        print(f"target current_cmd found {len(matches)} times")
        print(f"target first line {start_line_no}, tick {start_tick}: {fmt(start_cmd)}")
        print(f"target last  line {end_line_no}, tick {end_tick}: {fmt(end_cmd)}")
        print(
            f"target J1 inferred dynamics: pos={j1_pos[match_idx]:.3f} deg, "
            f"vel={j1_vel[match_idx]:.3f} deg/s, "
            f"acc={j1_acc[match_idx]:.3f} deg/s^2, "
            f"jerk={j1_jerk[match_idx]:.3f} deg/s^3"
        )
        print("")
        print("per-joint delta from log start to target:")
        for i, v in enumerate(diff(first_cmd, start_cmd), 1):
            print(f"joint{i}: {v:.3f} deg")
        print("")
        print("per-joint delta from target to log end:")
        for i, v in enumerate(diff(start_cmd, last_cmd), 1):
            print(f"joint{i}: {v:.3f} deg")
    else:
        nearest_idx = next(i for i, (line_no, tick, values, _) in enumerate(cmds)
                           if line_no == nearest_line_no and tick == nearest_tick and values == nearest_cmd)
        print("target current_cmd not found")
        print(f"nearest line {nearest_line_no}, tick {nearest_tick}: {fmt(nearest_cmd)}")
        print(f"nearest max_abs_diff: {max_abs_diff(nearest_cmd, target):.6f} deg")
        print(
            f"nearest J1 inferred dynamics: pos={j1_pos[nearest_idx]:.3f} deg, "
            f"vel={j1_vel[nearest_idx]:.3f} deg/s, "
            f"acc={j1_acc[nearest_idx]:.3f} deg/s^2, "
            f"jerk={j1_jerk[nearest_idx]:.3f} deg/s^3"
        )


if __name__ == "__main__":
    main()
