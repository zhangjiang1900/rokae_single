#!/usr/bin/env python3
import argparse
import csv
import re
from pathlib import Path


CURRENT_CMD_RE = re.compile(r"current_cmd=\[([^\]]+)\]")
TICK_RE = re.compile(r"V2_DEBUG tick=(\d+)")
PERIOD_RE = re.compile(r"period_ms=(\d+)")


def parse_joint_list(text: str):
    values = [float(x.strip()) for x in text.split(",")]
    if len(values) != 7:
        raise ValueError(f"expected 7 joints, got {len(values)}")
    return values


def load_current_cmds(log_path: Path):
    rows = []
    current_tick = None
    period_s = 0.008
    text = log_path.read_text(errors="ignore")
    for line_no, line in enumerate(text.splitlines(), 1):
        period_match = PERIOD_RE.search(line)
        if period_match:
            period_s = int(period_match.group(1)) / 1000.0

        tick_match = TICK_RE.search(line)
        if tick_match:
            current_tick = int(tick_match.group(1))

        cmd_match = CURRENT_CMD_RE.search(line)
        if not cmd_match:
            continue

        try:
            joints = parse_joint_list(cmd_match.group(1))
        except ValueError:
            continue

        rows.append(
            {
                "index": len(rows),
                "line_no": line_no,
                "tick": current_tick,
                "joints_deg": joints,
            }
        )
    return rows, period_s


def write_csv(rows, period_s: float, csv_path: Path):
    csv_path.parent.mkdir(parents=True, exist_ok=True)
    with csv_path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(
            [
                "index",
                "line_no",
                "tick",
                "time_s",
                "j1_deg",
                "j2_deg",
                "j3_deg",
                "j4_deg",
                "j5_deg",
                "j6_deg",
                "j7_deg",
            ]
        )
        for row in rows:
            tick = row["tick"]
            time_s = row["index"] * period_s if tick is None else tick * period_s
            writer.writerow(
                [
                    row["index"],
                    row["line_no"],
                    "" if tick is None else tick,
                    f"{time_s:.6f}",
                    *[f"{v:.6f}" for v in row["joints_deg"]],
                ]
            )


def print_rows(rows, period_s: float, head: int | None = None):
    print("index,line_no,tick,time_s,j1_deg,j2_deg,j3_deg,j4_deg,j5_deg,j6_deg,j7_deg")
    view = rows if head is None else rows[:head]
    for row in view:
        tick = row["tick"]
        time_s = row["index"] * period_s if tick is None else tick * period_s
        values = ",".join(f"{v:.6f}" for v in row["joints_deg"])
        tick_text = "" if tick is None else str(tick)
        print(f"{row['index']},{row['line_no']},{tick_text},{time_s:.6f},{values}")


def main():
    parser = argparse.ArgumentParser(
        description="Print all current_cmd trajectory samples from arm teleop log."
    )
    parser.add_argument(
        "--log",
        default="/home/zj/rokae/logs/arm_node_vr_teleop_latest.txt",
        help="Path to log file",
    )
    parser.add_argument(
        "--csv",
        default="/home/zj/rokae/logs/current_cmd_trajectory_latest.csv",
        help="Where to save extracted CSV trajectory",
    )
    parser.add_argument(
        "--head",
        type=int,
        default=None,
        help="Only print the first N rows to stdout",
    )
    args = parser.parse_args()

    log_path = Path(args.log)
    csv_path = Path(args.csv)
    rows, period_s = load_current_cmds(log_path)
    if not rows:
        raise SystemExit(f"No current_cmd found in {log_path}")

    write_csv(rows, period_s, csv_path)
    print_rows(rows, period_s, args.head)
    print("")
    print(f"total_current_cmd_count={len(rows)}")
    print(f"period_s={period_s:.6f}")
    print(f"csv_saved={csv_path}")


if __name__ == "__main__":
    main()
