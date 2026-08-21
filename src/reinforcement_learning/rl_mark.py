#!/usr/bin/env python3
"""Interactively mark configurable stable-stage ranges in recorded ROKAE H5 episodes.

The tool is fully offline: it reads existing H5 files, writes one
``rl_annotation.json`` beside each episode, and writes one date-level
``rl_crop.json`` shared by all episodes.  Source bags and H5 files are never
modified.

Example:
    python rl_mark.py /home/zj/rokae_single/record_data/2026-07-20
    python rl_mark.py /path/to/date --alignment align_joint
    python rl_mark.py /path/to/date --list-only

    python src/reinforcement_learning/rl_mark.py /home/zj/rokae_single/record_data/2026-08-07

Frame numbers shown and stored in JSON are 1-based and inclusive.  A marked
range means that every frame in the range is a clear, stable positive example
for that stage.  Do not include approach/contact/release boundary frames.
"""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import tempfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import h5py
import numpy as np


ALIGNMENTS = ("align_camera", "align_joint")
CAMERAS = ("head", "left", "right")
ANNOTATION_FILENAME = "rl_annotation.json"
CROP_CONFIG_FILENAME = "rl_crop.json"
SCHEMA_NAME = "rokae_rl_stage_annotation"
SCHEMA_VERSION = 1
CROP_SCHEMA_NAME = "rokae_rl_crop_config"
CROP_SCHEMA_VERSION = 1
CROP_OUTPUT_SIZE = (128, 128)  # width, height
# Add or remove definitions freely. Their order is the required timeline order.
STAGES = (
    ("grasp", "action1", "grasp object"),
    # ("place", "action2", "place object"),
)
STAGE_COLORS = (
    "#4ec9b0",
    "#569cd6",
    "#dcdcaa",
    "#ce9178",
    "#c586c0",
    "#9cdcfe",
    "#b5cea8",
    "#d7ba7d",
)


class AnnotationError(ValueError):
    """Raised when an annotation does not match its source H5."""


def configured_stages() -> tuple[tuple[str, str, str], ...]:
    """Return validated stage definitions in their configured timeline order."""
    stages = tuple(STAGES)
    if not stages:
        raise AnnotationError("STAGES must contain at least one stage")

    stage_names: set[str] = set()
    action_ids: set[str] = set()
    normalized: list[tuple[str, str, str]] = []
    for index, definition in enumerate(stages):
        if not isinstance(definition, (tuple, list)) or len(definition) != 3:
            raise AnnotationError(
                f"STAGES[{index}] must be (stage, action_id, display_name)"
            )
        stage, action_id, display_name = definition
        if not all(
            isinstance(value, str) and value.strip()
            for value in (stage, action_id, display_name)
        ):
            raise AnnotationError(
                f"STAGES[{index}] values must be non-empty strings"
            )
        if stage in stage_names:
            raise AnnotationError(f"duplicate configured stage: {stage!r}")
        if action_id in action_ids:
            raise AnnotationError(
                f"duplicate configured action id: {action_id!r}"
            )
        stage_names.add(stage)
        action_ids.add(action_id)
        normalized.append((stage, action_id, display_name))
    return tuple(normalized)


def stage_color_map(
    stages: tuple[tuple[str, str, str], ...],
) -> dict[str, str]:
    """Assign every configured stage a deterministic GUI color."""
    return {
        stage: STAGE_COLORS[index % len(STAGE_COLORS)]
        for index, (stage, _action_id, _display_name) in enumerate(stages)
    }


@dataclass(frozen=True)
class EpisodeSource:
    episode: str
    episode_dir: Path
    h5_path: Path
    alignment: str


@dataclass(frozen=True)
class H5Summary:
    frame_count: int
    first_timestamp_ns: int
    last_timestamp_ns: int
    fps: float
    cameras: tuple[str, ...]


@dataclass(frozen=True)
class CameraCrop:
    top: int
    left: int
    height: int
    width: int
    source_height: int
    source_width: int
    mode: str

    @property
    def rectangle(self) -> tuple[int, int, int, int]:
        return self.top, self.left, self.height, self.width


def alignment_from_filename(path: Path) -> str | None:
    for alignment in ALIGNMENTS:
        if path.name.endswith(f"_{alignment}.h5"):
            return alignment
    return None


def discover_episode_sources(data_dir: Path | str, alignment: str) -> list[EpisodeSource]:
    """Discover one H5 of the selected alignment in every immediate episode dir."""
    root = Path(data_dir).expanduser().resolve()
    if alignment not in ALIGNMENTS:
        raise ValueError(f"alignment must be one of {ALIGNMENTS}, got {alignment!r}")
    if not root.is_dir():
        raise FileNotFoundError(f"recording directory not found: {root}")

    sources: list[EpisodeSource] = []
    for episode_dir in sorted(p for p in root.iterdir() if p.is_dir() and p.name != "discard"):
        expected = episode_dir / f"{episode_dir.name}_{alignment}.h5"
        if expected.is_file():
            candidates = [expected]
        else:
            candidates = sorted(episode_dir.glob(f"*_{alignment}.h5"))
        if len(candidates) > 1:
            raise RuntimeError(
                f"multiple {alignment} files in {episode_dir}: "
                + ", ".join(path.name for path in candidates)
            )
        if candidates:
            sources.append(
                EpisodeSource(
                    episode=episode_dir.name,
                    episode_dir=episode_dir,
                    h5_path=candidates[0],
                    alignment=alignment,
                )
            )
    return sources


def _read_json_dataset(hf: h5py.File, name: str) -> dict[str, Any]:
    if name not in hf:
        return {}
    value = hf[name][()]
    if isinstance(value, bytes):
        value = value.decode("utf-8")
    try:
        return json.loads(str(value))
    except (TypeError, ValueError, json.JSONDecodeError):
        return {}


def inspect_h5_source(source: EpisodeSource) -> H5Summary:
    """Validate the datasets needed by replay/annotation and return a compact summary."""
    actual_alignment = alignment_from_filename(source.h5_path)
    if actual_alignment != source.alignment:
        raise ValueError(
            f"alignment mismatch for {source.h5_path}: filename={actual_alignment}, "
            f"selected={source.alignment}"
        )
    with h5py.File(source.h5_path, "r") as hf:
        if "timestamp" not in hf:
            raise ValueError(f"aligned H5 has no root timestamp: {source.h5_path}")
        timestamps = np.asarray(hf["timestamp"][:], dtype=np.int64)
        if timestamps.ndim != 1 or len(timestamps) < 2:
            raise ValueError(f"H5 needs at least 2 timestamped frames: {source.h5_path}")
        if np.any(np.diff(timestamps) < 0):
            raise ValueError(f"timestamps are not monotonic: {source.h5_path}")
        frame_count = len(timestamps)
        cameras = []
        for camera in CAMERAS:
            dataset = f"cameras/{camera}/color/data"
            if dataset in hf:
                if len(hf[dataset]) != frame_count:
                    raise ValueError(
                        f"{dataset} length {len(hf[dataset])} != timestamp length {frame_count}"
                    )
                cameras.append(camera)
        if not cameras:
            raise ValueError(f"no aligned color camera datasets in {source.h5_path}")

        metadata = _read_json_dataset(hf, "metadata.json")
        fps_value = metadata.get("time_align_info", {}).get("fps")
        try:
            fps = float(fps_value)
        except (TypeError, ValueError):
            duration_s = float(timestamps[-1] - timestamps[0]) / 1e9
            fps = (frame_count - 1) / duration_s if duration_s > 0 else 0.0
        if not np.isfinite(fps) or fps <= 0:
            fps = 30.0 if source.alignment == "align_camera" else 50.0
        return H5Summary(
            frame_count=frame_count,
            first_timestamp_ns=int(timestamps[0]),
            last_timestamp_ns=int(timestamps[-1]),
            fps=fps,
            cameras=tuple(cameras),
        )


def annotation_path(source: EpisodeSource, filename: str = ANNOTATION_FILENAME) -> Path:
    return source.episode_dir / filename


def crop_config_path(
    data_dir: Path | str, filename: str = CROP_CONFIG_FILENAME
) -> Path:
    return Path(data_dir).expanduser().resolve() / filename


def load_annotation(path: Path | str) -> dict[str, Any]:
    with Path(path).open("r", encoding="utf-8") as stream:
        value = json.load(stream)
    if not isinstance(value, dict):
        raise AnnotationError(f"annotation root must be an object: {path}")
    return value


def load_crop_config(path: Path | str) -> dict[str, Any]:
    with Path(path).open("r", encoding="utf-8") as stream:
        value = json.load(stream)
    if not isinstance(value, dict):
        raise AnnotationError(f"crop config root must be an object: {path}")
    return value


def validate_crop_config(
    config: dict[str, Any],
) -> tuple[dict[str, CameraCrop], str]:
    """Validate a date-level crop config and return normalized camera crops."""
    if config.get("schema") != CROP_SCHEMA_NAME:
        raise AnnotationError(f"unsupported crop schema: {config.get('schema')!r}")
    if config.get("schema_version") != CROP_SCHEMA_VERSION:
        raise AnnotationError(
            f"unsupported crop schema_version: {config.get('schema_version')!r}"
        )
    if config.get("frame_index_base") != 1:
        raise AnnotationError("crop frame_index_base must be 1")

    source = config.get("source")
    if not isinstance(source, dict):
        raise AnnotationError("crop source must be an object")
    episode = source.get("episode")
    if not isinstance(episode, str) or not episode or Path(episode).name != episode:
        raise AnnotationError("crop source.episode must be a directory basename")
    if source.get("alignment") not in ALIGNMENTS:
        raise AnnotationError(f"crop source.alignment must be one of {ALIGNMENTS}")
    h5_file = source.get("h5_file")
    if not isinstance(h5_file, str) or not h5_file or Path(h5_file).name != h5_file:
        raise AnnotationError("crop source.h5_file must be a basename")
    frame = source.get("frame")
    frame_count = source.get("frame_count")
    if isinstance(frame, bool) or not isinstance(frame, int):
        raise AnnotationError("crop source.frame must be an integer")
    if isinstance(frame_count, bool) or not isinstance(frame_count, int):
        raise AnnotationError("crop source.frame_count must be an integer")
    if not (1 <= frame <= frame_count):
        raise AnnotationError(
            f"crop source.frame must be within 1..{frame_count}, got {frame}"
        )

    output = config.get("output")
    if not isinstance(output, dict):
        raise AnnotationError("crop output must be an object")
    expected_width, expected_height = CROP_OUTPUT_SIZE
    if output.get("width") != expected_width or output.get("height") != expected_height:
        raise AnnotationError(
            f"crop output must be {expected_width}x{expected_height}"
        )
    if output.get("color_order") != "BGR":
        raise AnnotationError("crop output.color_order must be BGR")

    classifier_camera = config.get("classifier_camera")
    if classifier_camera not in CAMERAS:
        raise AnnotationError(
            f"classifier_camera must be one of {CAMERAS}, got {classifier_camera!r}"
        )
    cameras = config.get("cameras")
    if not isinstance(cameras, dict):
        raise AnnotationError("crop cameras must be an object")

    result: dict[str, CameraCrop] = {}
    integer_fields = ("top", "left", "height", "width", "source_height", "source_width")
    for camera in CAMERAS:
        value = cameras.get(camera)
        if not isinstance(value, dict):
            raise AnnotationError(f"missing crop for camera: {camera}")
        parsed: dict[str, int] = {}
        for field in integer_fields:
            item = value.get(field)
            if isinstance(item, bool) or not isinstance(item, int):
                raise AnnotationError(f"crop {camera}.{field} must be an integer")
            parsed[field] = item
        mode = value.get("mode")
        if mode not in ("full_frame", "roi"):
            raise AnnotationError(f"crop {camera}.mode must be full_frame or roi")
        top = parsed["top"]
        left = parsed["left"]
        height = parsed["height"]
        width = parsed["width"]
        source_height = parsed["source_height"]
        source_width = parsed["source_width"]
        if source_height <= 0 or source_width <= 0 or height <= 0 or width <= 0:
            raise AnnotationError(f"crop {camera} dimensions must be positive")
        if top < 0 or left < 0:
            raise AnnotationError(f"crop {camera} top/left must be non-negative")
        if top + height > source_height or left + width > source_width:
            raise AnnotationError(
                f"crop {camera} rectangle exceeds {source_width}x{source_height} source"
            )
        is_full = (
            top == 0
            and left == 0
            and height == source_height
            and width == source_width
        )
        if (mode == "full_frame") != is_full:
            raise AnnotationError(
                f"crop {camera}.mode does not match its rectangle"
            )
        result[camera] = CameraCrop(
            top=top,
            left=left,
            height=height,
            width=width,
            source_height=source_height,
            source_width=source_width,
            mode=mode,
        )
    return result, str(classifier_camera)


def build_crop_config(
    source: EpisodeSource,
    summary: H5Summary,
    frame_number: int,
    image_shapes: dict[str, tuple[int, int]],
    rectangles: dict[str, tuple[int, int, int, int]],
    classifier_camera: str,
) -> dict[str, Any]:
    """Build a versioned date-level crop config from raw-image coordinates."""
    cameras: dict[str, dict[str, Any]] = {}
    for camera in CAMERAS:
        if camera not in image_shapes:
            raise AnnotationError(f"missing image shape for camera: {camera}")
        source_height, source_width = image_shapes[camera]
        top, left, height, width = rectangles.get(
            camera, (0, 0, source_height, source_width)
        )
        is_full = (
            top == 0
            and left == 0
            and height == source_height
            and width == source_width
        )
        cameras[camera] = {
            "mode": "full_frame" if is_full else "roi",
            "top": int(top),
            "left": int(left),
            "height": int(height),
            "width": int(width),
            "source_height": int(source_height),
            "source_width": int(source_width),
        }
    value = {
        "schema": CROP_SCHEMA_NAME,
        "schema_version": CROP_SCHEMA_VERSION,
        "frame_index_base": 1,
        "source": {
            "episode": source.episode,
            "alignment": source.alignment,
            "h5_file": source.h5_path.name,
            "frame": int(frame_number),
            "frame_count": summary.frame_count,
        },
        "output": {
            "width": CROP_OUTPUT_SIZE[0],
            "height": CROP_OUTPUT_SIZE[1],
            "color_order": "BGR",
        },
        "classifier_camera": classifier_camera,
        "cameras": cameras,
        "updated_at": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
    }
    validate_crop_config(value)
    return value


def _action_map(annotation: dict[str, Any]) -> dict[str, dict[str, Any]]:
    actions = annotation.get("actions")
    if not isinstance(actions, list):
        raise AnnotationError("annotation.actions must be a list")
    result: dict[str, dict[str, Any]] = {}
    for action in actions:
        if not isinstance(action, dict):
            raise AnnotationError("each annotation action must be an object")
        stage = action.get("stage")
        if stage in result:
            raise AnnotationError(f"duplicate stage in annotation: {stage!r}")
        result[str(stage)] = action
    return result


def validate_annotation(
    annotation: dict[str, Any], source: EpisodeSource, summary: H5Summary
) -> dict[str, tuple[int, int]]:
    """Validate an annotation and return 1-based inclusive ranges by stage."""
    if annotation.get("schema") != SCHEMA_NAME:
        raise AnnotationError(f"unsupported schema: {annotation.get('schema')!r}")
    if annotation.get("schema_version") != SCHEMA_VERSION:
        raise AnnotationError(
            f"unsupported schema_version: {annotation.get('schema_version')!r}"
        )
    if annotation.get("frame_index_base") != 1:
        raise AnnotationError("frame_index_base must be 1")
    if annotation.get("range_semantics") != "stable_stage_positive_window":
        raise AnnotationError("range_semantics must be stable_stage_positive_window")

    src = annotation.get("source")
    if not isinstance(src, dict):
        raise AnnotationError("annotation.source must be an object")
    expected = {
        "episode": source.episode,
        "alignment": source.alignment,
        "h5_file": source.h5_path.name,
        "frame_count": summary.frame_count,
    }
    for key, value in expected.items():
        if src.get(key) != value:
            raise AnnotationError(
                f"source.{key} mismatch: annotation={src.get(key)!r}, expected={value!r}"
            )

    actions = _action_map(annotation)
    ranges: dict[str, tuple[int, int]] = {}
    stages = configured_stages()
    for stage, action_id, name in stages:
        if stage not in actions:
            raise AnnotationError(f"missing stage: {stage}")
        action = actions[stage]
        if action.get("id") != action_id or action.get("name") != name:
            raise AnnotationError(
                f"stage {stage} must have id={action_id!r}, name={name!r}"
            )
        start = action.get("start_frame")
        end = action.get("end_frame")
        if isinstance(start, bool) or not isinstance(start, int):
            raise AnnotationError(f"{stage}.start_frame must be an integer")
        if isinstance(end, bool) or not isinstance(end, int):
            raise AnnotationError(f"{stage}.end_frame must be an integer")
        if not (1 <= start <= end <= summary.frame_count):
            raise AnnotationError(
                f"invalid {stage} range [{start}, {end}] for 1..{summary.frame_count}"
            )
        ranges[stage] = (start, end)
    for previous, current in zip(stages, stages[1:]):
        previous_stage = previous[0]
        current_stage = current[0]
        if ranges[previous_stage][1] >= ranges[current_stage][0]:
            raise AnnotationError(
                f"stable {previous_stage} window must end before stable "
                f"{current_stage} window starts"
            )
    return ranges


def build_annotation(
    source: EpisodeSource,
    summary: H5Summary,
    ranges: dict[str, tuple[int, int]],
    timestamps: np.ndarray,
) -> dict[str, Any]:
    """Build a versioned JSON value from 1-based inclusive stage ranges."""
    actions = []
    for stage, action_id, name in configured_stages():
        start, end = ranges[stage]
        actions.append(
            {
                "id": action_id,
                "stage": stage,
                "name": name,
                "start_frame": int(start),
                "end_frame": int(end),
                "start_timestamp_ns": int(timestamps[start - 1]),
                "end_timestamp_ns": int(timestamps[end - 1]),
            }
        )
    return {
        "schema": SCHEMA_NAME,
        "schema_version": SCHEMA_VERSION,
        "frame_index_base": 1,
        "range_end_inclusive": True,
        "range_semantics": "stable_stage_positive_window",
        "source": {
            "episode": source.episode,
            "alignment": source.alignment,
            "h5_file": source.h5_path.name,
            "frame_count": summary.frame_count,
            "first_timestamp_ns": summary.first_timestamp_ns,
            "last_timestamp_ns": summary.last_timestamp_ns,
            "nominal_fps": summary.fps,
        },
        "actions": actions,
        "updated_at": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
    }


def atomic_write_json(path: Path, value: dict[str, Any]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(value, stream, indent=2, ensure_ascii=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temp_name, path)
    except Exception:
        try:
            os.unlink(temp_name)
        except FileNotFoundError:
            pass
        raise


def annotation_status(source: EpisodeSource, summary: H5Summary, filename: str) -> str:
    path = annotation_path(source, filename)
    if not path.exists():
        return "unmarked"
    try:
        validate_annotation(load_annotation(path), source, summary)
        return "marked"
    except Exception as exc:  # noqa: BLE001 - status must remain usable for malformed files
        try:
            alignment = load_annotation(path).get("source", {}).get("alignment")
        except Exception:  # noqa: BLE001
            alignment = None
        return f"other:{alignment}" if alignment in ALIGNMENTS else f"invalid:{exc}"


def print_listing(data_dir: Path, alignment: str, annotation_name: str) -> int:
    sources = discover_episode_sources(data_dir, alignment)
    print(f"data_dir: {data_dir.resolve()}")
    print(f"alignment: {alignment}")
    print(f"episodes: {len(sources)}")
    crop_path = crop_config_path(data_dir)
    if crop_path.is_file():
        try:
            crops, classifier_camera = validate_crop_config(load_crop_config(crop_path))
            crop_text = ", ".join(
                f"{camera}={crop.mode}:{crop.left},{crop.top},{crop.width}x{crop.height}"
                for camera, crop in crops.items()
            )
            print(
                f"crop_config: valid classifier={classifier_camera} {crop_text} "
                f"path={crop_path}"
            )
        except Exception as exc:  # noqa: BLE001
            print(f"crop_config: INVALID {exc} path={crop_path}")
    else:
        print(f"crop_config: missing path={crop_path}")
    bad = 0
    for source in sources:
        try:
            summary = inspect_h5_source(source)
            status = annotation_status(source, summary, annotation_name)
            print(
                f"{source.episode}: frames={summary.frame_count} fps={summary.fps:.2f} "
                f"cameras={','.join(summary.cameras)} annotation={status} "
                f"h5={source.h5_path.name}"
            )
        except Exception as exc:  # noqa: BLE001
            bad += 1
            print(f"{source.episode}: ERROR {exc}")
    return 1 if bad else 0


def launch_gui(data_dir: Path, alignment: str, annotation_name: str, episode: str | None) -> None:
    try:
        import tkinter as tk
        from tkinter import messagebox, ttk
        from PIL import Image, ImageTk
    except ImportError as exc:
        raise SystemExit(f"GUI dependencies unavailable: {exc}") from exc

    preview_w, preview_h = 320, 240
    bg = "#1e1e1e"
    panel_bg = "#252526"
    stages = configured_stages()
    stage_colors = stage_color_map(stages)
    timeline_row_height = 20
    timeline_row_gap = 10
    timeline_top = 8
    timeline_x0 = max(95, 16 + max(len(stage) for stage, _, _ in stages) * 8)
    timeline_height = (
        timeline_top
        + len(stages) * timeline_row_height
        + max(0, len(stages) - 1) * timeline_row_gap
        + 10
    )

    class AnnotationApp:
        def __init__(self, root):
            self.root = root
            self.root.title("ROKAE RL Stage Annotation")
            self.root.configure(bg=bg)
            self.data_dir = data_dir.resolve()
            self.annotation_name = annotation_name
            self.alignment_var = tk.StringVar(value=alignment)
            self.sources: list[EpisodeSource] = []
            self.source: EpisodeSource | None = None
            self.summary: H5Summary | None = None
            self.hf: h5py.File | None = None
            self.timestamps = np.empty((0,), dtype=np.int64)
            self.index = 0
            self.ranges = {stage: [None, None] for stage, _, _ in stages}
            self.dirty = False
            self.crop_rectangles: dict[str, tuple[int, int, int, int]] = {}
            self.crop_shapes: dict[str, tuple[int, int]] = {}
            self.crop_dirty = False
            self.crop_config_exists = False
            self.crop_load_error: str | None = None
            self.classifier_camera_var = tk.StringVar(value="head")
            self.playing = False
            self.play_job = None
            self.render_job = None
            self.photos = {}
            self._ignore_list_event = False
            self._ignore_scale_event = False

            outer = tk.Frame(root, bg=bg)
            outer.pack(fill="both", expand=True)
            sidebar = tk.Frame(outer, bg=panel_bg, width=235)
            sidebar.pack(side="left", fill="y")
            main = tk.Frame(outer, bg=bg)
            main.pack(side="left", fill="both", expand=True)

            tk.Label(
                sidebar, text="EPISODES", fg="#569cd6", bg=panel_bg,
                font=("Monospace", 12, "bold"),
            ).pack(anchor="w", padx=10, pady=(10, 4))
            self.listbox = tk.Listbox(
                sidebar, width=28, height=34, exportselection=False,
                bg="#1f1f1f", fg="#d4d4d4", selectbackground="#264f78",
                font=("Monospace", 10),
            )
            self.listbox.pack(fill="both", expand=True, padx=8, pady=(0, 8))
            self.listbox.bind("<<ListboxSelect>>", self._on_episode_selected)
            self.progress_label = tk.Label(
                sidebar, text="", fg="#4ec9b0", bg=panel_bg, font=("Monospace", 10)
            )
            self.progress_label.pack(anchor="w", padx=10, pady=(0, 10))

            top = tk.Frame(main, bg=bg)
            top.pack(fill="x", padx=10, pady=(8, 2))
            tk.Label(top, text="alignment:", fg="#d4d4d4", bg=bg).pack(side="left")
            mode = ttk.Combobox(
                top, textvariable=self.alignment_var, values=ALIGNMENTS,
                state="readonly", width=15,
            )
            mode.pack(side="left", padx=(4, 12))
            mode.bind("<<ComboboxSelected>>", self._on_alignment_changed)
            self.episode_label = tk.Label(
                top, text="", fg="#4ec9b0", bg=bg, font=("Monospace", 13, "bold")
            )
            self.episode_label.pack(side="left")
            tk.Label(
                top,
                text="Ranges are stable positive windows; frame numbers are 1-based",
                fg="#dcdcaa", bg=bg, font=("Monospace", 9),
            ).pack(side="right")

            grid = tk.Frame(main, bg=bg)
            grid.pack(padx=8, pady=4)
            grid.columnconfigure(0, weight=1)
            grid.columnconfigure(1, weight=1)
            positions = {"head": (0, 0, 2), "left": (1, 0, 1), "right": (1, 1, 1)}
            self.camera_labels = {}
            blank_photo = tk.PhotoImage(width=preview_w, height=preview_h)
            self.photos["_blank"] = blank_photo
            for camera in CAMERAS:
                row, column, span = positions[camera]
                box = tk.LabelFrame(
                    grid, text=camera, fg="#9cdcfe", bg=bg,
                    font=("Monospace", 10, "bold"),
                )
                box.grid(row=row, column=column, columnspan=span, padx=4, pady=3)
                label = tk.Label(
                    box, bg="black", image=blank_photo,
                    width=preview_w, height=preview_h,
                )
                label.pack()
                self.camera_labels[camera] = label

            seek = tk.Frame(main, bg=bg)
            seek.pack(fill="x", padx=12, pady=(2, 0))
            self.play_button = tk.Button(
                seek, text="▶ Play", command=self.toggle_play, width=9,
                bg="#3a5d8c", fg="white",
            )
            self.play_button.pack(side="left", padx=(0, 6))
            tk.Button(seek, text="◀", command=lambda: self.seek_relative(-1), width=3).pack(side="left")
            tk.Button(seek, text="▶", command=lambda: self.seek_relative(1), width=3).pack(side="left")
            self.frame_label = tk.Label(
                seek, text="Frame —", fg="#d4d4d4", bg=bg,
                font=("Monospace", 11), width=28,
            )
            self.frame_label.pack(side="left", padx=8)
            self.telemetry_label = tk.Label(
                seek, text="", fg="#808080", bg=bg, font=("Monospace", 9)
            )
            self.telemetry_label.pack(side="left")

            self.timeline = tk.Canvas(
                main,
                height=timeline_height,
                bg="#181818",
                highlightthickness=0,
            )
            self.timeline.pack(fill="x", padx=12, pady=(4, 0))
            self.timeline.bind("<Button-1>", self._timeline_seek)
            self.timeline.bind("<B1-Motion>", self._timeline_seek)
            self.timeline.bind("<Configure>", lambda _event: self._draw_timeline())

            self.scale_var = tk.DoubleVar(value=1)
            self.scale = ttk.Scale(
                main, from_=1, to=2, variable=self.scale_var,
                command=self._on_scale, orient="horizontal",
            )
            self.scale.pack(fill="x", padx=12, pady=(0, 5))

            marks = tk.Frame(main, bg=bg)
            marks.pack(fill="x", padx=12, pady=2)
            self.range_labels = {}
            for row, (stage, _action_id, name) in enumerate(stages):
                tk.Label(
                    marks, text=f"{name}（成功区间）", width=24, anchor="w",
                    fg=stage_colors[stage], bg=bg, font=("Monospace", 10, "bold"),
                ).grid(row=row, column=0, sticky="w", pady=2)
                tk.Button(
                    marks, text="Set Start", command=lambda s=stage: self.set_marker(s, 0)
                ).grid(row=row, column=1, padx=3)
                tk.Button(
                    marks, text="Set End", command=lambda s=stage: self.set_marker(s, 1)
                ).grid(row=row, column=2, padx=3)
                tk.Button(
                    marks, text="Clear", command=lambda s=stage: self.clear_range(s)
                ).grid(row=row, column=3, padx=3)
                label = tk.Label(
                    marks, text="start=—  end=—", width=28, anchor="w",
                    fg="#d4d4d4", bg=bg, font=("Monospace", 10),
                )
                label.grid(row=row, column=4, padx=8)
                self.range_labels[stage] = label

            crop_panel = tk.LabelFrame(
                main, text="DATE-LEVEL CAMERA CROP", fg="#ce9178", bg=bg,
                font=("Monospace", 10, "bold"),
            )
            crop_panel.pack(fill="x", padx=12, pady=(4, 2))
            crop_controls = tk.Frame(crop_panel, bg=bg)
            crop_controls.pack(fill="x", padx=6, pady=(4, 2))
            tk.Label(
                crop_controls, text="reward classifier camera:",
                fg="#d4d4d4", bg=bg,
            ).pack(side="left")
            classifier_camera = ttk.Combobox(
                crop_controls,
                textvariable=self.classifier_camera_var,
                values=CAMERAS,
                state="readonly",
                width=7,
            )
            classifier_camera.pack(side="left", padx=(4, 12))
            classifier_camera.bind(
                "<<ComboboxSelected>>", self._on_classifier_camera_changed
            )
            for camera in CAMERAS:
                tk.Button(
                    crop_controls,
                    text=f"Edit {camera} ROI",
                    command=lambda c=camera: self.edit_crop(c),
                    width=14,
                ).pack(side="left", padx=3)
            tk.Button(
                crop_controls,
                text="Save Crop JSON",
                command=self.save_crop_config,
                bg="#7a4d2a",
                fg="white",
                width=16,
            ).pack(side="left", padx=(12, 3))
            self.crop_status_label = tk.Label(
                crop_panel,
                text="",
                fg="#dcdcaa",
                bg=bg,
                font=("Monospace", 9),
                anchor="w",
                justify="left",
            )
            self.crop_status_label.pack(fill="x", padx=7, pady=(0, 4))

            bottom = tk.Frame(main, bg=bg)
            bottom.pack(fill="x", padx=12, pady=(5, 8))
            tk.Button(
                bottom, text="Save JSON", command=self.save_annotation,
                bg="#2d7d2d", fg="white", width=14,
            ).pack(side="left", padx=(0, 6))
            tk.Button(
                bottom, text="Save & Next", command=self.save_and_next,
                bg="#3a5d8c", fg="white", width=14,
            ).pack(side="left")
            tk.Button(
                bottom, text="Next Unmarked", command=self.next_unmarked, width=14
            ).pack(side="left", padx=6)
            self.status_label = tk.Label(
                bottom, text="", fg="#dcdcaa", bg=bg,
                font=("Monospace", 9), anchor="w",
            )
            self.status_label.pack(side="left", padx=10, fill="x", expand=True)

            root.bind("<space>", lambda _event: self.toggle_play())
            root.bind("<Left>", lambda _event: self.seek_relative(-1))
            root.bind("<Right>", lambda _event: self.seek_relative(1))
            root.bind("<Shift-Left>", lambda _event: self.seek_relative(-10))
            root.bind("<Shift-Right>", lambda _event: self.seek_relative(10))
            root.bind("<Control-s>", lambda _event: self.save_annotation())
            root.protocol("WM_DELETE_WINDOW", self.close)

            self._load_crop_state()
            self.refresh_sources(preferred_episode=episode)

        def _set_status(self, text, error=False):
            self.status_label.config(text=text, fg="#f14c4c" if error else "#dcdcaa")

        def _load_crop_state(self):
            path = crop_config_path(self.data_dir)
            if not path.is_file():
                self.crop_config_exists = False
                self.crop_load_error = None
                self.crop_dirty = False
                self._update_crop_status()
                return
            try:
                crops, classifier_camera = validate_crop_config(load_crop_config(path))
            except Exception as exc:  # noqa: BLE001
                self.crop_config_exists = False
                self.crop_load_error = str(exc)
                self._update_crop_status()
                return
            self.crop_rectangles = {
                camera: crop.rectangle for camera, crop in crops.items()
            }
            self.crop_shapes = {
                camera: (crop.source_height, crop.source_width)
                for camera, crop in crops.items()
            }
            self.classifier_camera_var.set(classifier_camera)
            self.crop_config_exists = True
            self.crop_load_error = None
            self.crop_dirty = False
            self._update_crop_status()

        def _update_crop_status(self, error=None):
            path = crop_config_path(self.data_dir)
            if error is not None:
                self.crop_status_label.config(text=str(error), fg="#f14c4c")
                return
            parts = []
            for camera in CAMERAS:
                rectangle = self.crop_rectangles.get(camera)
                shape = self.crop_shapes.get(camera)
                if rectangle is None or shape is None:
                    parts.append(f"{camera}=not initialized")
                    continue
                top, left, height, width = rectangle
                source_height, source_width = shape
                mode = (
                    "full"
                    if rectangle == (0, 0, source_height, source_width)
                    else "roi"
                )
                parts.append(f"{camera}={mode} x{left} y{top} {width}x{height}")
            if self.crop_load_error is not None and not self.crop_config_exists:
                state = f"INVALID existing JSON; replacement not saved ({self.crop_load_error})"
            elif self.crop_config_exists and not self.crop_dirty:
                state = "saved"
            elif self.crop_config_exists:
                state = "modified (not saved)"
            else:
                state = "missing (defaults not saved)"
            self.crop_status_label.config(
                text=(
                    f"{state}: {path} | classifier="
                    f"{self.classifier_camera_var.get()} | " + " | ".join(parts)
                ),
                fg=(
                    "#f14c4c"
                    if self.crop_load_error is not None
                    else "#dcdcaa" if self.crop_config_exists else "#ce9178"
                ),
            )

        def _on_classifier_camera_changed(self, _event=None):
            self.crop_dirty = True
            self._update_crop_status()

        def _annotation_marker(self, source):
            path = annotation_path(source, self.annotation_name)
            if not path.exists():
                return "○"
            try:
                summary = inspect_h5_source(source)
                status = annotation_status(source, summary, self.annotation_name)
            except Exception:
                return "!"
            return "✓" if status == "marked" else "◇" if status.startswith("other:") else "!"

        def refresh_sources(self, preferred_episode=None):
            self.pause()
            self._close_h5()
            self.sources = discover_episode_sources(self.data_dir, self.alignment_var.get())
            self.listbox.delete(0, "end")
            for source in self.sources:
                self.listbox.insert("end", f"{self._annotation_marker(source)} {source.episode}")
            if not self.sources:
                self._set_status(f"No *_{self.alignment_var.get()}.h5 files found", error=True)
                return
            target = 0
            if preferred_episode:
                target = next(
                    (i for i, source in enumerate(self.sources) if source.episode == preferred_episode),
                    0,
                )
            self._select_list_index(target)
            self.load_source(target)
            self._update_progress()

        def _select_list_index(self, index):
            self._ignore_list_event = True
            self.listbox.selection_clear(0, "end")
            self.listbox.selection_set(index)
            self.listbox.see(index)
            self._ignore_list_event = False

        def _on_alignment_changed(self, _event=None):
            preferred = self.source.episode if self.source else None
            if self.dirty and not messagebox.askyesno(
                "Unsaved ranges", "Discard unsaved ranges and change alignment?"
            ):
                self.alignment_var.set(self.source.alignment if self.source else alignment)
                return
            self.dirty = False
            self.refresh_sources(preferred_episode=preferred)

        def _on_episode_selected(self, _event=None):
            if self._ignore_list_event:
                return
            selected = self.listbox.curselection()
            if not selected:
                return
            target = int(selected[0])
            current = self.sources.index(self.source) if self.source in self.sources else None
            if current == target:
                return
            if self.dirty and not messagebox.askyesno(
                "Unsaved ranges", "Discard unsaved ranges and open another episode?"
            ):
                if current is not None:
                    self._select_list_index(current)
                return
            self.dirty = False
            self.load_source(target)

        def _close_h5(self):
            if self.hf is not None:
                self.hf.close()
                self.hf = None

        def load_source(self, index):
            self.pause()
            self._close_h5()
            source = self.sources[index]
            try:
                summary = inspect_h5_source(source)
                hf = h5py.File(source.h5_path, "r")
                timestamps = np.asarray(hf["timestamp"][:], dtype=np.int64)
            except Exception as exc:  # noqa: BLE001
                self._set_status(f"Open failed: {exc}", error=True)
                return
            self.source = source
            self.summary = summary
            self.hf = hf
            self.timestamps = timestamps
            self.index = 0
            self.ranges = {stage: [None, None] for stage, _, _ in stages}
            self.dirty = False

            path = annotation_path(source, self.annotation_name)
            if path.exists():
                try:
                    loaded = load_annotation(path)
                    ranges = validate_annotation(loaded, source, summary)
                    self.ranges = {stage: [start, end] for stage, (start, end) in ranges.items()}
                    self._set_status(f"Loaded {path.name}")
                except Exception as exc:  # noqa: BLE001
                    existing_mode = None
                    try:
                        existing_mode = load_annotation(path).get("source", {}).get("alignment")
                    except Exception:  # noqa: BLE001
                        pass
                    if existing_mode in ALIGNMENTS and existing_mode != source.alignment:
                        self._set_status(
                            f"Existing JSON uses {existing_mode}; saving will ask before replacement"
                        )
                    else:
                        self._set_status(f"Invalid existing JSON: {exc}", error=True)
            else:
                self._set_status("Unmarked episode")

            self.episode_label.config(
                text=f"{source.episode}  ({summary.frame_count} frames, {summary.fps:.1f} Hz)"
            )
            self.scale.configure(from_=1, to=summary.frame_count)
            self._ignore_scale_event = True
            self.scale_var.set(1)
            self._ignore_scale_event = False
            self._update_range_labels()
            self._request_render()

        def _on_scale(self, value):
            if self._ignore_scale_event or self.summary is None:
                return
            target = int(round(float(value))) - 1
            self.seek_index(target)

        def _timeline_seek(self, event):
            if self.summary is None:
                return
            width = max(1, self.timeline.winfo_width() - 110)
            fraction = np.clip((event.x - 95) / width, 0.0, 1.0)
            self.seek_index(int(round(fraction * (self.summary.frame_count - 1))))

        def seek_index(self, target):
            if self.summary is None:
                return
            target = int(np.clip(target, 0, self.summary.frame_count - 1))
            if target == self.index and self.photos:
                return
            self.index = target
            self._ignore_scale_event = True
            self.scale_var.set(target + 1)
            self._ignore_scale_event = False
            self._request_render()

        def seek_relative(self, delta):
            self.pause()
            self.seek_index(self.index + delta)

        def _request_render(self):
            if self.render_job is not None:
                self.root.after_cancel(self.render_job)
            self.render_job = self.root.after_idle(self._render)

        def _placeholder(self, camera):
            image = np.zeros((preview_h, preview_w, 3), dtype=np.uint8)
            cv2.putText(
                image, f"{camera}: no frame", (35, preview_h // 2),
                cv2.FONT_HERSHEY_SIMPLEX, 0.65, (128, 128, 128), 1, cv2.LINE_AA,
            )
            return image

        def _decode_camera_image(self, camera):
            if self.hf is None:
                return None
            dataset = f"cameras/{camera}/color/data"
            if dataset not in self.hf:
                return None
            encoded = np.asarray(self.hf[dataset][self.index], dtype=np.uint8)
            return cv2.imdecode(encoded, cv2.IMREAD_COLOR)

        def _render(self):
            self.render_job = None
            if self.hf is None or self.summary is None:
                return
            for camera in CAMERAS:
                image = self._decode_camera_image(camera)
                if image is None:
                    image = self._placeholder(camera)
                else:
                    source_height, source_width = image.shape[:2]
                    shape = (source_height, source_width)
                    if camera not in self.crop_shapes:
                        self.crop_shapes[camera] = shape
                        self.crop_rectangles[camera] = (
                            0, 0, source_height, source_width
                        )
                        self.crop_dirty = True
                    rectangle = self.crop_rectangles.get(camera)
                    if self.crop_shapes.get(camera) == shape and rectangle is not None:
                        top, left, height, width = rectangle
                        overlay = image.copy()
                        cv2.rectangle(
                            overlay,
                            (left, top),
                            (left + width - 1, top + height - 1),
                            (0, 255, 255),
                            2,
                        )
                        cv2.putText(
                            overlay,
                            "FULL" if rectangle == (0, 0, *shape) else "ROI",
                            (max(3, left + 4), max(18, top + 18)),
                            cv2.FONT_HERSHEY_SIMPLEX,
                            0.55,
                            (0, 255, 255),
                            2,
                            cv2.LINE_AA,
                        )
                        image = overlay
                image = cv2.resize(image, (preview_w, preview_h), interpolation=cv2.INTER_AREA)
                rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
                photo = ImageTk.PhotoImage(Image.fromarray(rgb))
                label = self.camera_labels[camera]
                label.configure(image=photo, width=preview_w, height=preview_h)
                label.image = photo
                self.photos[camera] = photo

            self._update_crop_status()

            timestamp_s = float(self.timestamps[self.index] - self.timestamps[0]) / 1e9
            self.frame_label.config(
                text=f"Frame {self.index + 1} / {self.summary.frame_count}   t={timestamp_s:.3f}s"
            )
            telemetry = []
            for dataset, label in (
                ("joints/state/effector/position", "grip"),
                ("joints/state/end/position", "tcp"),
            ):
                if dataset in self.hf and self.index < len(self.hf[dataset]):
                    value = np.asarray(self.hf[dataset][self.index]).reshape(-1)
                    telemetry.append(
                        f"{label}=" + ",".join(f"{float(x):.3f}" for x in value[:3])
                    )
            self.telemetry_label.config(text="  ".join(telemetry))
            self._draw_timeline()

        def edit_crop(self, camera):
            self.pause()
            image = self._decode_camera_image(camera)
            if image is None:
                messagebox.showerror(
                    "ROI unavailable",
                    f"No decodable {camera} frame at frame {self.index + 1}",
                )
                return
            source_height, source_width = image.shape[:2]
            max_width, max_height = 960, 650
            scale = min(1.0, max_width / source_width, max_height / source_height)
            display_width = max(1, int(round(source_width * scale)))
            display_height = max(1, int(round(source_height * scale)))
            display = cv2.resize(
                image,
                (display_width, display_height),
                interpolation=cv2.INTER_AREA,
            )
            rgb = cv2.cvtColor(display, cv2.COLOR_BGR2RGB)

            window = tk.Toplevel(self.root)
            window.title(
                f"{camera} ROI — {self.source.episode} frame {self.index + 1}"
            )
            window.configure(bg=bg)
            window.transient(self.root)
            canvas = tk.Canvas(
                window,
                width=display_width,
                height=display_height,
                bg="black",
                highlightthickness=0,
                cursor="crosshair",
            )
            canvas.pack(padx=8, pady=8)
            photo = ImageTk.PhotoImage(Image.fromarray(rgb))
            canvas.create_image(0, 0, image=photo, anchor="nw")
            canvas.image = photo

            selection = {"start": None, "rect": None, "coords": None}
            current_rectangle = self.crop_rectangles.get(camera)
            if self.crop_shapes.get(camera) == (source_height, source_width):
                if current_rectangle is not None:
                    top, left, height, width = current_rectangle
                    selection["coords"] = (
                        left * scale,
                        top * scale,
                        (left + width) * scale,
                        (top + height) * scale,
                    )

            def draw_selection():
                if selection["rect"] is not None:
                    canvas.delete(selection["rect"])
                    selection["rect"] = None
                coords = selection["coords"]
                if coords is not None:
                    selection["rect"] = canvas.create_rectangle(
                        *coords, outline="#ffff00", width=3
                    )

            def clamp_point(event):
                return (
                    float(np.clip(event.x, 0, display_width)),
                    float(np.clip(event.y, 0, display_height)),
                )

            def on_press(event):
                point = clamp_point(event)
                selection["start"] = point
                selection["coords"] = (*point, *point)
                draw_selection()

            def on_drag(event):
                if selection["start"] is None:
                    return
                x, y = clamp_point(event)
                start_x, start_y = selection["start"]
                selection["coords"] = (start_x, start_y, x, y)
                draw_selection()

            def on_release(event):
                on_drag(event)
                selection["start"] = None

            def set_full_frame():
                self.crop_shapes[camera] = (source_height, source_width)
                self.crop_rectangles[camera] = (
                    0, 0, source_height, source_width
                )
                self.crop_dirty = True
                self._update_crop_status()
                self._request_render()
                window.destroy()

            def use_selection():
                coords = selection["coords"]
                if coords is None:
                    messagebox.showerror(
                        "Invalid ROI", "Drag a rectangle on the image first.",
                        parent=window,
                    )
                    return
                x0, y0, x1, y1 = coords
                left = int(np.floor(min(x0, x1) / scale))
                top = int(np.floor(min(y0, y1) / scale))
                right = int(np.ceil(max(x0, x1) / scale))
                bottom = int(np.ceil(max(y0, y1) / scale))
                left = int(np.clip(left, 0, source_width - 1))
                top = int(np.clip(top, 0, source_height - 1))
                right = int(np.clip(right, left + 1, source_width))
                bottom = int(np.clip(bottom, top + 1, source_height))
                if right - left < 2 or bottom - top < 2:
                    messagebox.showerror(
                        "Invalid ROI", "ROI must be at least 2x2 source pixels.",
                        parent=window,
                    )
                    return
                self.crop_shapes[camera] = (source_height, source_width)
                self.crop_rectangles[camera] = (
                    top, left, bottom - top, right - left
                )
                self.crop_dirty = True
                self._update_crop_status()
                self._request_render()
                window.destroy()

            draw_selection()
            canvas.bind("<Button-1>", on_press)
            canvas.bind("<B1-Motion>", on_drag)
            canvas.bind("<ButtonRelease-1>", on_release)
            controls = tk.Frame(window, bg=bg)
            controls.pack(fill="x", padx=8, pady=(0, 8))
            tk.Label(
                controls,
                text="Drag with the left mouse button; coordinates are saved in the raw frame.",
                fg="#d4d4d4",
                bg=bg,
            ).pack(side="left")
            tk.Button(
                controls, text="Use Selection", command=use_selection,
                bg="#2d7d2d", fg="white",
            ).pack(side="right", padx=3)
            tk.Button(
                controls, text="Full Frame", command=set_full_frame
            ).pack(side="right", padx=3)
            tk.Button(
                controls, text="Cancel", command=window.destroy
            ).pack(side="right", padx=3)
            window.grab_set()

        def save_crop_config(self):
            if self.source is None or self.summary is None:
                return False
            try:
                missing = [camera for camera in CAMERAS if camera not in self.crop_shapes]
                if missing:
                    raise AnnotationError(
                        "cannot save crop; missing camera frames: " + ", ".join(missing)
                    )
                for camera in CAMERAS:
                    image = self._decode_camera_image(camera)
                    if image is None:
                        raise AnnotationError(
                            f"cannot verify {camera} crop on frame {self.index + 1}"
                        )
                    actual_shape = tuple(int(value) for value in image.shape[:2])
                    if actual_shape != self.crop_shapes[camera]:
                        raise AnnotationError(
                            f"{camera} current frame is {actual_shape[1]}x{actual_shape[0]}, "
                            f"but crop expects {self.crop_shapes[camera][1]}x"
                            f"{self.crop_shapes[camera][0]}; edit this ROI again"
                        )
                value = build_crop_config(
                    self.source,
                    self.summary,
                    self.index + 1,
                    self.crop_shapes,
                    self.crop_rectangles,
                    self.classifier_camera_var.get(),
                )
                validate_crop_config(value)
                path = crop_config_path(self.data_dir)
                atomic_write_json(path, value)
            except Exception as exc:  # noqa: BLE001
                messagebox.showerror("Save crop failed", str(exc))
                self._update_crop_status(error=exc)
                return False
            self.crop_config_exists = True
            self.crop_load_error = None
            self.crop_dirty = False
            self._update_crop_status()
            self._set_status(f"Saved shared crop config: {path}")
            return True

        def _draw_timeline(self):
            canvas = self.timeline
            canvas.delete("all")
            width = max(timeline_x0 + 35, canvas.winfo_width())
            x0, x1 = timeline_x0, width - 15
            for row, (stage, _action_id, _name) in enumerate(stages):
                y0 = timeline_top + row * (
                    timeline_row_height + timeline_row_gap
                )
                y1 = y0 + timeline_row_height
                color = stage_colors[stage]
                canvas.create_text(
                    8,
                    (y0 + y1) / 2,
                    text=stage,
                    fill="#d4d4d4",
                    anchor="w",
                )
                canvas.create_rectangle(
                    x0, y0, x1, y1, outline="#555555", fill="#222222"
                )
                start, end = self.ranges[stage]
                if self.summary is not None and start is not None and end is not None:
                    denom = max(1, self.summary.frame_count - 1)
                    rx0 = x0 + (start - 1) / denom * (x1 - x0)
                    rx1 = x0 + (end - 1) / denom * (x1 - x0)
                    canvas.create_rectangle(
                        rx0,
                        y0 + 1,
                        max(rx0 + 2, rx1),
                        y1 - 1,
                        fill=color,
                        outline="",
                    )
            if self.summary is not None:
                denom = max(1, self.summary.frame_count - 1)
                cursor = x0 + self.index / denom * (x1 - x0)
                canvas.create_line(
                    cursor,
                    3,
                    cursor,
                    timeline_height - 5,
                    fill="#f14c4c",
                    width=2,
                )

        def set_marker(self, stage, which):
            if self.summary is None:
                return
            self.ranges[stage][which] = self.index + 1
            self.dirty = True
            self._update_range_labels()
            self._draw_timeline()

        def clear_range(self, stage):
            self.ranges[stage] = [None, None]
            self.dirty = True
            self._update_range_labels()
            self._draw_timeline()

        def _update_range_labels(self):
            for stage, _, _ in stages:
                start, end = self.ranges[stage]
                self.range_labels[stage].config(
                    text=f"start={start if start is not None else '—'}  "
                    f"end={end if end is not None else '—'}"
                )

        def toggle_play(self):
            if self.playing:
                self.pause()
            else:
                self.playing = True
                self.play_button.config(text="⏸ Pause")
                self._play_tick()

        def pause(self):
            self.playing = False
            self.play_button.config(text="▶ Play")
            if self.play_job is not None:
                self.root.after_cancel(self.play_job)
                self.play_job = None

        def _play_tick(self):
            self.play_job = None
            if not self.playing or self.summary is None:
                return
            if self.index >= self.summary.frame_count - 1:
                self.pause()
                return
            delay_ms = max(1, int(round(1000.0 / self.summary.fps)))
            self.seek_index(self.index + 1)
            self.play_job = self.root.after(delay_ms, self._play_tick)

        def _current_complete_ranges(self):
            result = {}
            for stage, _, _ in stages:
                start, end = self.ranges[stage]
                if start is None or end is None:
                    raise AnnotationError(f"{stage}: set both Start and End")
                result[stage] = (int(start), int(end))
            return result

        def save_annotation(self):
            if self.source is None or self.summary is None:
                return False
            try:
                ranges = self._current_complete_ranges()
                value = build_annotation(
                    self.source, self.summary, ranges, self.timestamps
                )
                validate_annotation(value, self.source, self.summary)
            except Exception as exc:  # noqa: BLE001
                messagebox.showerror("Invalid ranges", str(exc))
                return False

            path = annotation_path(self.source, self.annotation_name)
            if path.exists():
                try:
                    old_mode = load_annotation(path).get("source", {}).get("alignment")
                except Exception:  # noqa: BLE001
                    old_mode = None
                if old_mode != self.source.alignment and not messagebox.askyesno(
                    "Replace annotation?",
                    f"Existing JSON uses {old_mode!r}. Replace it with {self.source.alignment}?",
                ):
                    return False
            try:
                atomic_write_json(path, value)
            except Exception as exc:  # noqa: BLE001
                messagebox.showerror("Save failed", str(exc))
                return False
            self.dirty = False
            self._set_status(f"Saved {path}")
            current = self.sources.index(self.source)
            self.listbox.delete(current)
            self.listbox.insert(current, f"✓ {self.source.episode}")
            self._select_list_index(current)
            self._update_progress()
            return True

        def save_and_next(self):
            if not self.save_annotation():
                return
            current = self.sources.index(self.source)
            if current + 1 < len(self.sources):
                self._select_list_index(current + 1)
                self.load_source(current + 1)

        def next_unmarked(self):
            if not self.sources:
                return
            current = self.sources.index(self.source) if self.source in self.sources else -1
            for offset in range(1, len(self.sources) + 1):
                index = (current + offset) % len(self.sources)
                source = self.sources[index]
                try:
                    status = annotation_status(
                        source, inspect_h5_source(source), self.annotation_name
                    )
                except Exception:
                    status = "invalid"
                if status != "marked":
                    if self.dirty and not messagebox.askyesno(
                        "Unsaved ranges", "Discard unsaved ranges and continue?"
                    ):
                        return
                    self.dirty = False
                    self._select_list_index(index)
                    self.load_source(index)
                    return
            self._set_status("All episodes are marked")

        def _update_progress(self):
            marked = 0
            for source in self.sources:
                try:
                    if annotation_status(
                        source, inspect_h5_source(source), self.annotation_name
                    ) == "marked":
                        marked += 1
                except Exception:
                    pass
            self.progress_label.config(text=f"{marked} / {len(self.sources)} marked")

        def close(self):
            if self.dirty and not messagebox.askyesno(
                "Unsaved ranges", "Close and discard unsaved ranges?"
            ):
                return
            if self.crop_dirty and not messagebox.askyesno(
                "Unsaved crop", "Close and discard unsaved date-level crop changes?"
            ):
                return
            self.pause()
            self._close_h5()
            self.root.destroy()

    root = tk.Tk()
    AnnotationApp(root)
    root.mainloop()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data_dir", type=Path, help="date directory containing episode folders")
    parser.add_argument(
        "--alignment", choices=ALIGNMENTS, default="align_camera",
        help="H5 timeline to label (default: align_camera)",
    )
    parser.add_argument(
        "--annotation-name", default=ANNOTATION_FILENAME,
        help=f"JSON filename written inside each episode (default: {ANNOTATION_FILENAME})",
    )
    parser.add_argument("--episode", help="episode folder name to open first")
    parser.add_argument(
        "--list-only", action="store_true",
        help="print discovered episodes/annotation status without opening the GUI",
    )
    return parser


def main() -> int:
    args = build_arg_parser().parse_args()
    data_dir = args.data_dir.expanduser().resolve()
    if args.list_only:
        return print_listing(data_dir, args.alignment, args.annotation_name)
    launch_gui(data_dir, args.alignment, args.annotation_name, args.episode)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
