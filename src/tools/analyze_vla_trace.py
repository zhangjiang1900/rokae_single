#!/usr/bin/env python3
"""Summarize VLA command/actual traces written by execute_openpi_rokae.py."""

from __future__ import annotations

import argparse
import csv
import shutil
import pathlib
from collections import defaultdict

import numpy as np


REPO_ROOT = pathlib.Path(__file__).resolve().parents[2]
LOG_DIR = REPO_ROOT / "logs"
ARM_DOF = 7


def latest_steps_csv() -> pathlib.Path:
    files = sorted(LOG_DIR.glob("vla_*_steps.csv"), key=lambda p: p.stat().st_mtime)
    if not files:
        raise FileNotFoundError(f"no vla_*_steps.csv under {LOG_DIR}")
    return files[-1]


def matching_chunks_csv(steps: pathlib.Path) -> pathlib.Path:
    chunks = steps.with_name(steps.name.replace("_steps.csv", "_chunks.csv"))
    if not chunks.exists():
        raise FileNotFoundError(f"matching chunk csv not found: {chunks}")
    return chunks


def read_csv(path: pathlib.Path) -> list[dict[str, str]]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def f(row: dict[str, str], key: str, default=np.nan) -> float:
    value = row.get(key, "")
    if value == "":
        return default
    try:
        return float(value)
    except ValueError:
        return default


def joint_matrix(rows: list[dict[str, str]], prefix: str) -> np.ndarray:
    return np.asarray(
        [[f(r, f"{prefix}_j{i}_deg") for i in range(1, ARM_DOF + 1)] for r in rows],
        dtype=np.float64,
    )


def int_or_nan(row: dict[str, str], key: str) -> float:
    value = row.get(key, "")
    try:
        return float(int(value))
    except ValueError:
        return np.nan


def finite_stats(values: np.ndarray) -> tuple[float, float, float]:
    values = np.asarray(values, dtype=np.float64)
    values = values[np.isfinite(values)]
    if values.size == 0:
        return np.nan, np.nan, np.nan
    return float(np.nanmedian(values)), float(np.nanpercentile(values, 95)), float(np.nanmax(values))


def parse_joint_selection(value: str | None) -> list[int] | None:
    if not value:
        return None
    joints = []
    for part in value.split(","):
        part = part.strip().lower().removeprefix("j")
        if not part:
            continue
        idx = int(part) - 1
        if idx < 0 or idx >= ARM_DOF:
            raise ValueError(f"joint index out of range: {idx + 1}")
        joints.append(idx)
    return sorted(set(joints))


def default_plot_joints(rows: list[dict[str, str]], explicit: list[int] | None) -> list[int]:
    if explicit:
        return explicit
    return list(range(ARM_DOF))


def chunk_boundaries(rows: list[dict[str, str]]) -> list[float]:
    seen = set()
    boundaries = []
    for row in rows:
        value = row.get("chunk_t0", "")
        if value == "" or value in seen:
            continue
        try:
            boundaries.append(float(value))
            seen.add(value)
        except ValueError:
            continue
    return boundaries


def write_trace_plots(
    steps_path: pathlib.Path,
    step_rows: list[dict[str, str]],
    chunk_rows: list[dict[str, str]],
    joints: list[int],
) -> tuple[pathlib.Path, pathlib.Path] | None:
    if not step_rows:
        return None
    import cv2

    steps = np.asarray([f(row, "step") for row in step_rows], dtype=np.float64)
    mono = np.asarray([f(row, "mono_time") for row in step_rows], dtype=np.float64)
    cmd = joint_matrix(step_rows, "cmd")
    actual = joint_matrix(step_rows, "actual")
    has_raw_targets = bool(step_rows and f"raw_target_j1_deg" in step_rows[0])
    raw_step_target = joint_matrix(step_rows, "raw_target") if has_raw_targets else None
    gap = cmd - actual
    row_dt_ms = np.concatenate([[np.nan], np.diff(mono) * 1000.0])
    boundaries = chunk_boundaries(step_rows)

    chunk_x = np.asarray(
        [f(row, "obs_step") + f(row, "k") for row in chunk_rows],
        dtype=np.float64,
    ) if chunk_rows else np.asarray([])
    chunk_targets = joint_matrix(chunk_rows, "target") if chunk_rows else np.empty((0, ARM_DOF))
    chunk_obs_steps = np.asarray([f(row, "obs_step") for row in chunk_rows], dtype=np.float64) if chunk_rows else np.asarray([])
    chunk_infer_ms = np.asarray([f(row, "infer_ms") for row in chunk_rows], dtype=np.float64) if chunk_rows else np.asarray([])
    first_action_mask = np.asarray([f(row, "k") == 0 for row in chunk_rows], dtype=bool) if chunk_rows else np.asarray([])

    width = 1800
    title_h = 86
    panel_h = 230
    left = 96
    right = 34
    top_pad = 42
    bottom_pad = 34
    height = title_h + panel_h * (len(joints) + 1)
    img = np.full((height, width, 3), 255, dtype=np.uint8)

    colors = {
        "cmd": (180, 95, 20),
        "actual": (20, 20, 20),
        "raw": (0, 130, 255),
        "chunk": (0, 165, 255),
        "gap": (35, 35, 210),
        "target_hz": (50, 150, 45),
        "infer": (170, 75, 150),
        "grid": (220, 220, 220),
        "boundary": (190, 190, 190),
        "text": (30, 30, 30),
    }

    x_min = float(np.nanmin(steps))
    x_max = float(np.nanmax(steps))
    if not np.isfinite(x_min) or not np.isfinite(x_max) or x_max <= x_min:
        x_min, x_max = 0.0, 1.0

    def map_x(xs: np.ndarray | float) -> np.ndarray:
        xs_arr = np.asarray(xs, dtype=np.float64)
        span = max(x_max - x_min, 1e-9)
        return left + (xs_arr - x_min) / span * (width - left - right)

    def panel_rect(panel_idx: int) -> tuple[int, int, int, int]:
        y0 = title_h + panel_idx * panel_h
        return left, y0 + top_pad, width - right, y0 + panel_h - bottom_pad

    def map_y(values: np.ndarray | float, y_min: float, y_max: float, y_top: int, y_bottom: int) -> np.ndarray:
        values_arr = np.asarray(values, dtype=np.float64)
        span = max(y_max - y_min, 1e-9)
        return y_bottom - (values_arr - y_min) / span * (y_bottom - y_top)

    def draw_polyline(xs: np.ndarray, ys: np.ndarray, y_min: float, y_max: float,
                      y_top: int, y_bottom: int, color: tuple[int, int, int], thickness: int = 2) -> None:
        finite = np.isfinite(xs) & np.isfinite(ys)
        if finite.sum() < 2:
            return
        pts = np.column_stack((map_x(xs[finite]), map_y(ys[finite], y_min, y_max, y_top, y_bottom)))
        pts = np.rint(pts).astype(np.int32).reshape((-1, 1, 2))
        cv2.polylines(img, [pts], False, color, thickness, lineType=cv2.LINE_AA)

    def draw_grid(y_top: int, y_bottom: int, y_min: float, y_max: float) -> None:
        cv2.rectangle(img, (left, y_top), (width - right, y_bottom), (210, 210, 210), 1)
        for frac in (0.25, 0.5, 0.75):
            y = int(round(y_top + frac * (y_bottom - y_top)))
            cv2.line(img, (left, y), (width - right, y), colors["grid"], 1)
        for boundary in boundaries:
            if x_min <= boundary <= x_max:
                x = int(round(float(map_x(boundary))))
                cv2.line(img, (x, y_top), (x, y_bottom), colors["boundary"], 1)
        for val in (y_min, (y_min + y_max) / 2.0, y_max):
            y = int(round(float(map_y(val, y_min, y_max, y_top, y_bottom))))
            cv2.putText(img, f"{val:.1f}", (8, y + 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45, colors["text"], 1, cv2.LINE_AA)

    def finite_range(values: np.ndarray, pad_ratio: float = 0.08) -> tuple[float, float]:
        values = np.asarray(values, dtype=np.float64)
        values = values[np.isfinite(values)]
        if values.size == 0:
            return -1.0, 1.0
        lo = float(np.nanmin(values))
        hi = float(np.nanmax(values))
        if hi <= lo:
            hi = lo + 1.0
        pad = max((hi - lo) * pad_ratio, 0.5)
        return lo - pad, hi + pad

    title = steps_path.name.replace("_steps.csv", "")
    cv2.putText(img, title, (24, 32), cv2.FONT_HERSHEY_SIMPLEX, 0.85, colors["text"], 2, cv2.LINE_AA)
    cv2.putText(
        img,
        "blue=filtered written command  black=actual joint  orange=raw VLA target  pale dots=chunk targets  gray=target/chunk boundary",
        (24, 64),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        colors["text"],
        1,
        cv2.LINE_AA,
    )

    for panel_idx, joint_idx in enumerate(joints):
        _, y_top, _, y_bottom = panel_rect(panel_idx)
        raw_values = [cmd[:, joint_idx], actual[:, joint_idx]]
        if raw_step_target is not None:
            raw_values.append(raw_step_target[:, joint_idx])
        if len(chunk_rows):
            raw_values.append(chunk_targets[:, joint_idx])
        y_min, y_max = finite_range(np.concatenate(raw_values))
        draw_grid(y_top, y_bottom, y_min, y_max)

        draw_polyline(steps, cmd[:, joint_idx], y_min, y_max, y_top, y_bottom, colors["cmd"], 2)
        draw_polyline(steps, actual[:, joint_idx], y_min, y_max, y_top, y_bottom, colors["actual"], 2)
        if raw_step_target is not None:
            draw_polyline(steps, raw_step_target[:, joint_idx], y_min, y_max, y_top, y_bottom, colors["raw"], 1)
        if len(chunk_rows):
            cx = map_x(chunk_x)
            cy = map_y(chunk_targets[:, joint_idx], y_min, y_max, y_top, y_bottom)
            for x, y in zip(cx, cy):
                if np.isfinite(x) and np.isfinite(y):
                    cv2.circle(img, (int(round(x)), int(round(y))), 2, colors["chunk"], -1, lineType=cv2.LINE_AA)

        gap_p95 = float(np.nanpercentile(np.abs(gap[:, joint_idx]), 95))
        panel_title = f"j{joint_idx + 1} deg: command vs actual, gap_p95={gap_p95:.2f}"
        cv2.putText(img, panel_title, (left, y_top - 12), cv2.FONT_HERSHEY_SIMPLEX, 0.58, colors["text"], 1, cv2.LINE_AA)

    timing_idx = len(joints)
    _, y_top, _, y_bottom = panel_rect(timing_idx)
    timing_values = [row_dt_ms]
    if len(chunk_rows):
        timing_values.append(chunk_infer_ms[first_action_mask])
    t_min, t_max = finite_range(np.concatenate(timing_values), pad_ratio=0.12)
    t_min = min(0.0, t_min)
    draw_grid(y_top, y_bottom, t_min, t_max)
    draw_polyline(steps, row_dt_ms, t_min, t_max, y_top, y_bottom, colors["gap"], 2)
    for target_ms, label in ((8.0, "8ms"), (33.333, "33ms")):
        if t_min <= target_ms <= t_max:
            target_y = int(round(float(map_y(target_ms, t_min, t_max, y_top, y_bottom))))
            cv2.line(img, (left, target_y), (width - right, target_y), colors["target_hz"], 2, cv2.LINE_AA)
            cv2.putText(img, label, (width - right - 58, target_y - 4), cv2.FONT_HERSHEY_SIMPLEX,
                        0.45, colors["target_hz"], 1, cv2.LINE_AA)
    if len(chunk_rows):
        ix = map_x(chunk_obs_steps[first_action_mask])
        iy = map_y(chunk_infer_ms[first_action_mask], t_min, t_max, y_top, y_bottom)
        for x, y in zip(ix, iy):
            if np.isfinite(x) and np.isfinite(y):
                cv2.circle(img, (int(round(x)), int(round(y))), 3, colors["infer"], -1, lineType=cv2.LINE_AA)
    cv2.putText(
        img,
        "timing ms: red=control/write dt, green=8ms/33ms refs, purple=OpenPI infer latency",
        (left, y_top - 12),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.58,
        colors["text"],
        1,
        cv2.LINE_AA,
    )
    cv2.putText(img, "control step", (width // 2 - 60, height - 8), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colors["text"], 1, cv2.LINE_AA)

    trace_png = steps_path.with_name(steps_path.name.replace("_steps.csv", "_trace.png"))
    latest_png = LOG_DIR / "vla_latest_trace.png"
    cv2.imwrite(str(trace_png), img)
    shutil.copyfile(trace_png, latest_png)
    return trace_png, latest_png


def summarize_steps(rows: list[dict[str, str]]) -> dict[str, float]:
    if not rows:
        return {
            "steps": 0.0,
            "duration_s": 0.0,
            "cmd_step_med": np.nan,
            "cmd_step_p95": np.nan,
            "actual_step_med": np.nan,
            "actual_step_p95": np.nan,
            "row_dt_med_ms": np.nan,
            "row_dt_p95_ms": np.nan,
            "row_dt_max_ms": np.nan,
            "gap_med": np.nan,
            "gap_p95": np.nan,
            "gap_max": np.nan,
            "cmd_range_max": np.nan,
            "actual_range_max": np.nan,
            "depth_med": np.nan,
            "depth_p95": np.nan,
        }
    cmd = joint_matrix(rows, "cmd")
    actual = joint_matrix(rows, "actual")
    gap = joint_matrix(rows, "gap")
    mono = np.asarray([f(r, "mono_time") for r in rows], dtype=np.float64)
    max_gap = np.nanmax(np.abs(gap), axis=1)
    cmd_step = np.nanmax(np.abs(np.diff(cmd, axis=0)), axis=1) if len(rows) > 1 else np.asarray([])
    actual_step = np.nanmax(np.abs(np.diff(actual, axis=0)), axis=1) if len(rows) > 1 else np.asarray([])
    row_dt_ms = np.diff(mono) * 1000.0 if len(rows) > 1 else np.asarray([])
    cmd_range = np.nanmax(cmd, axis=0) - np.nanmin(cmd, axis=0)
    actual_range = np.nanmax(actual, axis=0) - np.nanmin(actual, axis=0)
    depth = np.asarray([f(r, "ensemble_depth") for r in rows], dtype=np.float64)

    return {
        "steps": float(len(rows)),
        "duration_s": float(np.nanmax(mono) - np.nanmin(mono)) if len(rows) else 0.0,
        "cmd_step_med": finite_stats(cmd_step)[0],
        "cmd_step_p95": finite_stats(cmd_step)[1],
        "actual_step_med": finite_stats(actual_step)[0],
        "actual_step_p95": finite_stats(actual_step)[1],
        "row_dt_med_ms": finite_stats(row_dt_ms)[0],
        "row_dt_p95_ms": finite_stats(row_dt_ms)[1],
        "row_dt_max_ms": finite_stats(row_dt_ms)[2],
        "gap_med": finite_stats(max_gap)[0],
        "gap_p95": finite_stats(max_gap)[1],
        "gap_max": finite_stats(max_gap)[2],
        "cmd_range_max": float(np.nanmax(cmd_range)) if len(rows) else np.nan,
        "actual_range_max": float(np.nanmax(actual_range)) if len(rows) else np.nan,
        "depth_med": finite_stats(depth)[0],
        "depth_p95": finite_stats(depth)[1],
    }


def summarize_chunks(rows: list[dict[str, str]]) -> dict[str, float]:
    if not rows:
        return {
            "chunks": 0.0,
            "a0_delta_med": np.nan,
            "a0_delta_p95": np.nan,
            "span_med": np.nan,
            "span_p95": np.nan,
            "target_from_obs_med": np.nan,
            "target_from_obs_p95": np.nan,
            "infer_ms_med": np.nan,
            "infer_ms_p95": np.nan,
        }
    by_chunk: dict[str, list[dict[str, str]]] = defaultdict(list)
    for row in rows:
        by_chunk[row["chunk_id"]].append(row)

    a0_delta = []
    spans = []
    target_from_obs = []
    infer_ms = []
    for chunk_rows in by_chunk.values():
        chunk_rows = sorted(chunk_rows, key=lambda r: f(r, "k"))
        targets = joint_matrix(chunk_rows, "target")
        deltas = joint_matrix(chunk_rows, "delta_from_obs")
        if len(chunk_rows):
            a0_delta.append(float(np.nanmax(np.abs(deltas[0]))))
            target_from_obs.append(float(np.nanmax(np.abs(deltas))))
            infer_ms.append(f(chunk_rows[0], "infer_ms"))
        if len(chunk_rows) > 1:
            spans.append(float(np.nanmax(np.abs(targets[-1] - targets[0]))))

    return {
        "chunks": float(len(by_chunk)),
        "a0_delta_med": finite_stats(np.asarray(a0_delta))[0],
        "a0_delta_p95": finite_stats(np.asarray(a0_delta))[1],
        "span_med": finite_stats(np.asarray(spans))[0],
        "span_p95": finite_stats(np.asarray(spans))[1],
        "target_from_obs_med": finite_stats(np.asarray(target_from_obs))[0],
        "target_from_obs_p95": finite_stats(np.asarray(target_from_obs))[1],
        "infer_ms_med": finite_stats(np.asarray(infer_ms))[0],
        "infer_ms_p95": finite_stats(np.asarray(infer_ms))[1],
    }


def summarize_transitions(rows: list[dict[str, str]]) -> dict[str, object]:
    boundary = []
    internal = []
    starts = []
    prev = None
    seen_chunk = set()
    gap = joint_matrix(rows, "gap") if rows else np.empty((0, ARM_DOF))

    for row in rows:
        chunk_key = row.get("chunk_t0", "")
        action_index = row.get("action_index", "")
        if chunk_key and chunk_key not in seen_chunk:
            seen_chunk.add(chunk_key)
            try:
                starts.append(int(action_index))
            except ValueError:
                pass
        if prev is not None:
            prev_cmd = np.asarray([f(prev, f"cmd_j{i}_deg") for i in range(1, ARM_DOF + 1)])
            cur_cmd = np.asarray([f(row, f"cmd_j{i}_deg") for i in range(1, ARM_DOF + 1)])
            step = float(np.nanmax(np.abs(cur_cmd - prev_cmd)))
            if row.get("chunk_t0", "") != prev.get("chunk_t0", ""):
                boundary.append(step)
            else:
                internal.append(step)
        prev = row

    start_counts = {int(v): int(starts.count(v)) for v in sorted(set(starts))}
    return {
        "boundary_step_med": finite_stats(np.asarray(boundary))[0],
        "boundary_step_p95": finite_stats(np.asarray(boundary))[1],
        "boundary_step_max": finite_stats(np.asarray(boundary))[2],
        "internal_step_med": finite_stats(np.asarray(internal))[0],
        "internal_step_p95": finite_stats(np.asarray(internal))[1],
        "internal_step_max": finite_stats(np.asarray(internal))[2],
        "gap_p95_by_joint": np.nanpercentile(np.abs(gap), 95, axis=0).tolist() if len(rows) else [],
        "chunk_start_counts": start_counts,
    }


def print_summary(name: str, stats: dict[str, float]) -> None:
    print(f"\n[{name}]")
    for key, value in stats.items():
        if key in {"steps", "chunks"}:
            print(f"{key:22s}: {int(value)}")
        else:
            print(f"{key:22s}: {value:.3f}")


def print_transition_summary(stats: dict[str, object]) -> None:
    print("\n[transitions]")
    for key in (
        "boundary_step_med",
        "boundary_step_p95",
        "boundary_step_max",
        "internal_step_med",
        "internal_step_p95",
        "internal_step_max",
    ):
        print(f"{key:22s}: {float(stats[key]):.3f}")
    gap = stats["gap_p95_by_joint"]
    if gap:
        print("gap_p95_by_joint     : " + ", ".join(f"j{i + 1}={v:.2f}" for i, v in enumerate(gap)))
    starts = stats["chunk_start_counts"]
    if starts:
        print("chunk_start_counts   : " + ", ".join(f"{k}:{v}" for k, v in starts.items()))


def print_diagnosis(step_stats: dict[str, float], chunk_stats: dict[str, float]) -> None:
    print("\n[diagnosis hints]")
    tracking_lag = step_stats["gap_p95"] > 5.0
    command_much_larger = step_stats["cmd_range_max"] > 2.0 * max(step_stats["actual_range_max"], 1e-6)
    command_jump = step_stats["cmd_step_p95"] > 3.0
    big_policy_target = chunk_stats["target_from_obs_p95"] > 10.0

    if tracking_lag and command_much_larger:
        print("- Verdict: likely tracking lag / servo cannot follow the commanded absolute joints at this cadence.")
    elif big_policy_target and step_stats["actual_range_max"] < 2.0:
        print("- Verdict: policy target/action scale is suspicious; commands move far from obs but actual arm stays near home.")
    elif command_jump:
        print("- Verdict: command discontinuity is significant; inspect chunk boundary vs internal step below.")
    else:
        print("- Verdict: no single dominant failure from aggregate stats; inspect per-joint gap and chunk transitions.")

    if chunk_stats["span_p95"] < 1.0 and chunk_stats["target_from_obs_p95"] < 2.0:
        print("- Policy chunks are near-static. Check prompt, cameras, checkpoint/config, and home pose distribution.")
    if step_stats["actual_range_max"] < 2.0 and chunk_stats["target_from_obs_p95"] < 2.0:
        print("- Actual arm stays near home because commanded targets also stay near current/home.")
    if big_policy_target:
        print("- Policy outputs targets far from the observed joints. Check radians/degrees, joint order, normalization stats, and home pose.")
    if step_stats["cmd_step_p95"] < 0.2 and chunk_stats["span_p95"] > 3.0:
        print("- Ensemble is likely over-smoothing or opposing chunks are cancelling. Try larger --ensemble-m or no ensemble.")
    if tracking_lag:
        print("- Servo tracking lag is large. Compare VLA hz with driver servo period and check arm driver logs.")
    if step_stats["row_dt_p95_ms"] > 80.0:
        print("- Command timing has gaps. Check inference latency, stale chunks, and 'no chunk covers step' warnings.")
    if command_much_larger:
        print("- Commands move much more than the arm. This points to tracking/servo/limit issues, not model output alone.")
    if command_jump:
        print("- Command jumps are large. If this happens at new chunk boundaries, chunk switching is the cause.")


def main() -> None:
    ap = argparse.ArgumentParser(description="Analyze latest or specified Rokae VLA trace CSVs.")
    ap.add_argument("--steps", type=pathlib.Path, help="path to vla_*_steps.csv")
    ap.add_argument("--chunks", type=pathlib.Path, help="path to vla_*_chunks.csv")
    ap.add_argument("--latest", action="store_true", help="use latest vla_*_steps.csv under logs/")
    ap.add_argument("--no-plot", action="store_true", help="do not write trace PNG plots")
    ap.add_argument(
        "--plot-joints",
        help="comma-separated joints to plot, e.g. '4,6,7' or 'j4,j6,j7'; default plots all joints",
    )
    args = ap.parse_args()

    steps = latest_steps_csv() if args.latest or args.steps is None else args.steps
    chunks = args.chunks if args.chunks else matching_chunks_csv(steps)

    step_rows = read_csv(steps)
    chunk_rows = read_csv(chunks)
    print(f"steps_csv:  {steps}")
    print(f"chunks_csv: {chunks}")

    step_stats = summarize_steps(step_rows)
    chunk_stats = summarize_chunks(chunk_rows)
    transition_stats = summarize_transitions(step_rows)
    print_summary("steps", step_stats)
    print_summary("chunks", chunk_stats)
    print_transition_summary(transition_stats)
    print_diagnosis(step_stats, chunk_stats)
    if not args.no_plot:
        joints = default_plot_joints(step_rows, parse_joint_selection(args.plot_joints))
        plot_paths = write_trace_plots(steps, step_rows, chunk_rows, joints)
        if plot_paths:
            trace_png, latest_png = plot_paths
            print("\n[plots]")
            print(f"trace_png             : {trace_png}")
            print(f"latest_png            : {latest_png}")


if __name__ == "__main__":
    main()
