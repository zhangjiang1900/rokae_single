#!/usr/bin/env python3
"""Create reward-annotated H5 copies without modifying source recordings."""

from __future__ import annotations

import argparse
import datetime as dt
import json
import os
import shutil
import tempfile
from dataclasses import asdict, dataclass
from pathlib import Path

import h5py
import numpy as np


ALIGNMENTS = ("camera", "joint")
CAMERAS = ("head", "left", "right")
ALIGNMENT_SUFFIX = {"camera": "align_camera", "joint": "align_joint"}


class RewardMarkError(ValueError):
    """Raised when a reward annotation or source H5 is invalid."""


@dataclass(frozen=True)
class EpisodeSource:
    episode: str
    episode_dir: Path
    h5_path: Path
    alignment: str


@dataclass(frozen=True)
class RewardRule:
    start_frame: int
    end_frame: int
    value: float


@dataclass(frozen=True)
class H5Summary:
    frame_count: int
    first_timestamp_ns: int
    last_timestamp_ns: int
    fps: float
    cameras: tuple[str, ...]


def validate_rule(
    start_frame: int,
    end_frame: int,
    value: float,
    frame_count: int,
) -> RewardRule:
    """Validate and normalize one 1-based inclusive reward rule."""
    if any(isinstance(item, bool) for item in (start_frame, end_frame)):
        raise RewardMarkError("frame numbers must be integers")
    if not isinstance(start_frame, int) or not isinstance(end_frame, int):
        raise RewardMarkError("frame numbers must be integers")
    try:
        parsed_value = float(value)
    except (TypeError, ValueError) as exc:
        raise RewardMarkError("reward must be numeric") from exc
    if not np.isfinite(parsed_value):
        raise RewardMarkError("reward must be finite")
    if not 1 <= start_frame <= end_frame <= frame_count:
        raise RewardMarkError(
            f"range must satisfy 1 <= start <= end <= {frame_count}"
        )
    return RewardRule(start_frame, end_frame, parsed_value)


def build_reward_array(
    frame_count: int,
    rules: list[RewardRule] | tuple[RewardRule, ...],
) -> np.ndarray:
    """Resolve ordered rules into a float32 array; later rules win overlaps."""
    if (
        isinstance(frame_count, bool)
        or not isinstance(frame_count, int)
        or frame_count < 1
    ):
        raise RewardMarkError("frame_count must be a positive integer")
    rewards = np.zeros(frame_count, dtype=np.float32)
    for candidate in rules:
        rule = validate_rule(
            candidate.start_frame,
            candidate.end_frame,
            candidate.value,
            frame_count,
        )
        rewards[rule.start_frame - 1 : rule.end_frame] = np.float32(rule.value)
    return rewards


def validate_is_success(value: int) -> np.uint8:
    """Return a scalar uint8 success value, accepting only integer 0 or 1."""
    if isinstance(value, bool) or not isinstance(value, (int, np.integer)):
        raise RewardMarkError("is_success must be integer 0 or 1")
    if int(value) not in (0, 1):
        raise RewardMarkError("is_success must be integer 0 or 1")
    return np.uint8(value)


def discover_episode_sources(
    data_dir: Path | str,
    alignment: str,
) -> list[EpisodeSource]:
    """Discover one camera- or joint-aligned H5 in each episode directory."""
    root = Path(data_dir).expanduser().resolve()
    if alignment not in ALIGNMENTS:
        raise RewardMarkError(f"alignment must be one of {ALIGNMENTS}")
    if not root.is_dir():
        raise FileNotFoundError(f"recording directory not found: {root}")

    suffix = ALIGNMENT_SUFFIX[alignment]
    sources: list[EpisodeSource] = []
    episode_dirs = sorted(
        path
        for path in root.iterdir()
        if path.is_dir() and path.name not in {"discard", "rollout"}
    )
    for episode_dir in episode_dirs:
        candidates = sorted(episode_dir.glob(f"*_{suffix}.h5"))
        if len(candidates) > 1:
            names = ", ".join(path.name for path in candidates)
            raise RuntimeError(f"multiple {suffix} files in {episode_dir}: {names}")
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


def _read_metadata(hf: h5py.File) -> dict:
    if "metadata.json" not in hf:
        return {}
    value = hf["metadata.json"][()]
    if isinstance(value, bytes):
        value = value.decode("utf-8")
    try:
        parsed = json.loads(str(value))
    except (TypeError, ValueError, json.JSONDecodeError) as exc:
        raise RewardMarkError("metadata.json is not valid JSON") from exc
    if not isinstance(parsed, dict):
        raise RewardMarkError("metadata.json root must be an object")
    return parsed


def inspect_h5_source(source: EpisodeSource) -> H5Summary:
    """Validate an aligned source and return its primary timeline summary."""
    expected_suffix = ALIGNMENT_SUFFIX.get(source.alignment)
    if expected_suffix is None:
        raise RewardMarkError(f"alignment must be one of {ALIGNMENTS}")
    if not source.h5_path.name.endswith(f"_{expected_suffix}.h5"):
        raise RewardMarkError(
            f"source filename does not match {source.alignment} alignment: "
            f"{source.h5_path.name}"
        )
    with h5py.File(source.h5_path, "r") as hf:
        if "timestamp" not in hf:
            raise RewardMarkError(f"H5 has no root timestamp: {source.h5_path}")
        timestamps = np.asarray(hf["timestamp"][:], dtype=np.int64)
        if timestamps.ndim != 1 or len(timestamps) < 1:
            raise RewardMarkError("timestamp must be a non-empty 1D dataset")
        if np.any(np.diff(timestamps) < 0):
            raise RewardMarkError("timestamps are not monotonic")

        cameras = []
        for camera in CAMERAS:
            dataset = f"cameras/{camera}/color/data"
            if dataset not in hf:
                continue
            if len(hf[dataset]) != len(timestamps):
                raise RewardMarkError(
                    f"{dataset} length {len(hf[dataset])} does not match "
                    f"timestamp length {len(timestamps)}"
                )
            cameras.append(camera)

        metadata = _read_metadata(hf)
        fps_value = metadata.get("time_align_info", {}).get("fps")
        try:
            fps = float(fps_value)
        except (TypeError, ValueError):
            duration_s = float(timestamps[-1] - timestamps[0]) / 1e9
            fps = (len(timestamps) - 1) / duration_s if duration_s > 0 else 0.0
        if not np.isfinite(fps) or fps <= 0:
            fps = 30.0 if source.alignment == "camera" else 50.0

        return H5Summary(
            frame_count=len(timestamps),
            first_timestamp_ns=int(timestamps[0]),
            last_timestamp_ns=int(timestamps[-1]),
            fps=fps,
            cameras=tuple(cameras),
        )


def reward_output_path(
    data_dir: Path | str,
    source: EpisodeSource,
) -> Path:
    """Return the approved rollout path for a source episode."""
    if source.alignment not in ALIGNMENTS:
        raise RewardMarkError(f"alignment must be one of {ALIGNMENTS}")
    root = Path(data_dir).expanduser().resolve()
    destination = (
        root
        / "rollout"
        / source.alignment
        / f"{source.episode}_{source.alignment}_reward.h5"
    )
    if destination.resolve() == source.h5_path.resolve():
        raise RewardMarkError("output path must differ from source path")
    return destination


def _replace_metadata_dataset(
    hf: h5py.File,
    metadata: dict,
) -> None:
    attributes = {}
    if "metadata.json" in hf:
        attributes = dict(hf["metadata.json"].attrs.items())
        del hf["metadata.json"]
    dataset = hf.create_dataset(
        "metadata.json",
        data=json.dumps(metadata, ensure_ascii=False, indent=2),
    )
    for name, value in attributes.items():
        dataset.attrs[name] = value


def _update_reward_metadata(
    hf: h5py.File,
    source: EpisodeSource,
    rules: list[RewardRule],
    is_success: int,
) -> None:
    metadata = _read_metadata(hf)
    notes = metadata.setdefault("notes", {})
    if not isinstance(notes, dict):
        raise RewardMarkError("metadata.json notes must be an object")
    notes["reward_semantics"] = (
        "frame-indexed float32 reward assigned by reward_mark.py; "
        "unmarked frames=0; later rules override earlier overlaps"
    )
    notes["reward_timeline"] = "timestamp"
    metadata["reward_annotation"] = {
        "schema": "rokae_h5_frame_reward",
        "schema_version": 1,
        "created_by": "reward_mark.py",
        "created_at": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "source_h5": source.h5_path.name,
        "alignment": source.alignment,
        "frame_index_base": 1,
        "overlap_policy": "later_rule_wins",
        "default_reward": 0.0,
        "is_success": is_success,
        "rules": [asdict(rule) for rule in rules],
    }
    _replace_metadata_dataset(hf, metadata)


def _validate_reward_output(
    path: Path,
    frame_count: int,
    is_success: int,
) -> None:
    with h5py.File(path, "r") as hf:
        if "timestamp" not in hf or len(hf["timestamp"]) != frame_count:
            raise RewardMarkError("output timestamp timeline changed during copy")
        if "reward" not in hf or hf["reward"].shape != (frame_count,):
            raise RewardMarkError("output reward shape does not match timestamp")
        if hf["reward"].dtype != np.dtype(np.float32):
            raise RewardMarkError("output reward dtype must be float32")
        if not np.all(np.isfinite(hf["reward"][:])):
            raise RewardMarkError("output reward contains non-finite values")
        if "is_success" not in hf or hf["is_success"].shape != ():
            raise RewardMarkError("output is_success must be a scalar")
        if hf["is_success"].dtype != np.dtype(np.uint8):
            raise RewardMarkError("output is_success dtype must be uint8")
        if int(hf["is_success"][()]) != is_success:
            raise RewardMarkError("output is_success value changed during write")


def write_reward_copy(
    source: EpisodeSource,
    rules: list[RewardRule] | tuple[RewardRule, ...],
    is_success: int,
    output_path: Path | str | None = None,
    overwrite: bool = False,
) -> Path:
    """Atomically create a complete H5 copy with rebuilt reward annotations."""
    summary = inspect_h5_source(source)
    normalized_rules = [
        validate_rule(
            rule.start_frame,
            rule.end_frame,
            rule.value,
            summary.frame_count,
        )
        for rule in rules
    ]
    rewards = build_reward_array(summary.frame_count, normalized_rules)
    success_value = validate_is_success(is_success)
    destination = (
        Path(output_path).expanduser().resolve()
        if output_path is not None
        else reward_output_path(source.episode_dir.parent, source)
    )
    if destination.resolve() == source.h5_path.resolve():
        raise RewardMarkError("output path must differ from source path")
    if destination.exists() and not overwrite:
        raise FileExistsError(destination)

    destination.parent.mkdir(parents=True, exist_ok=True)
    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{destination.stem}.",
        suffix=".tmp.h5",
        dir=destination.parent,
    )
    os.close(descriptor)
    temporary = Path(temporary_name)
    try:
        shutil.copy2(source.h5_path, temporary)
        with h5py.File(temporary, "r+") as hf:
            if "reward" in hf:
                del hf["reward"]
            hf.create_dataset("reward", data=rewards, dtype=np.float32)
            if "is_success" in hf:
                del hf["is_success"]
            hf.create_dataset("is_success", data=success_value, dtype=np.uint8)
            _update_reward_metadata(
                hf,
                source,
                normalized_rules,
                int(success_value),
            )
            hf.flush()
        _validate_reward_output(
            temporary,
            summary.frame_count,
            int(success_value),
        )
        os.replace(temporary, destination)
    except Exception:
        temporary.unlink(missing_ok=True)
        raise
    return destination


def print_listing(data_dir: Path | str, alignment: str) -> int:
    """Print discoverable sources and their destination paths without a GUI."""
    root = Path(data_dir).expanduser().resolve()
    sources = discover_episode_sources(root, alignment)
    if not sources:
        print(f"No *_{ALIGNMENT_SUFFIX[alignment]}.h5 files found in {root}")
        return 0
    for source in sources:
        summary = inspect_h5_source(source)
        destination = reward_output_path(root, source)
        state = "exists" if destination.exists() else "new"
        print(
            f"{source.episode}: {source.h5_path.name} "
            f"({summary.frame_count} frames, {summary.fps:.1f} Hz) "
            f"-> {destination} [{state}]"
        )
    return 0


def launch_gui(
    data_dir: Path,
    alignment: str = "camera",
    episode: str | None = None,
) -> None:
    """Launch the standalone reward marker GUI."""
    try:
        import cv2
        import tkinter as tk
        from tkinter import messagebox, ttk

        from PIL import Image, ImageTk
    except ImportError as exc:
        raise SystemExit(f"GUI dependencies unavailable: {exc}") from exc

    preview_w, preview_h = 320, 240
    bg = "#1e1e1e"
    panel_bg = "#252526"
    text_fg = "#d4d4d4"
    accent = "#4ec9b0"
    rule_colors = (
        "#4ec9b0",
        "#569cd6",
        "#dcdcaa",
        "#ce9178",
        "#c586c0",
        "#9cdcfe",
    )

    class RewardMarkApp:
        def __init__(self, root: tk.Tk) -> None:
            self.root = root
            self.root.title("ROKAE H5 Reward Marker")
            self.root.configure(bg=bg)
            self.data_dir = data_dir.expanduser().resolve()
            self.alignment_var = tk.StringVar(value=alignment)
            self.sources: list[EpisodeSource] = []
            self.source: EpisodeSource | None = None
            self.summary: H5Summary | None = None
            self.hf: h5py.File | None = None
            self.timestamps = np.empty((0,), dtype=np.int64)
            self.index = 0
            self.rules: list[RewardRule] = []
            self.rewards = np.empty((0,), dtype=np.float32)
            self.success_var = tk.IntVar(value=-1)
            self.dirty = False
            self.playing = False
            self.play_job = None
            self.render_job = None
            self.photos: dict[str, object] = {}
            self._ignore_list_event = False
            self._ignore_scale_event = False

            outer = tk.Frame(root, bg=bg)
            outer.pack(fill="both", expand=True)
            sidebar = tk.Frame(outer, bg=panel_bg, width=230)
            sidebar.pack(side="left", fill="y")
            sidebar.pack_propagate(False)
            main = tk.Frame(outer, bg=bg)
            main.pack(side="left", fill="both", expand=True)

            tk.Label(
                sidebar,
                text="EPISODES",
                fg="#569cd6",
                bg=panel_bg,
                font=("Monospace", 12, "bold"),
            ).pack(anchor="w", padx=10, pady=(10, 4))
            self.listbox = tk.Listbox(
                sidebar,
                width=27,
                height=40,
                exportselection=False,
                bg="#1f1f1f",
                fg=text_fg,
                selectbackground="#264f78",
                font=("Monospace", 10),
            )
            self.listbox.pack(fill="both", expand=True, padx=8, pady=(0, 8))
            self.listbox.bind("<<ListboxSelect>>", self._on_episode_selected)
            self.progress_label = tk.Label(
                sidebar,
                text="",
                fg=accent,
                bg=panel_bg,
                justify="left",
                font=("Monospace", 9),
            )
            self.progress_label.pack(anchor="w", padx=10, pady=(0, 10))

            top = tk.Frame(main, bg=bg)
            top.pack(fill="x", padx=10, pady=(8, 2))
            tk.Label(top, text="alignment:", fg=text_fg, bg=bg).pack(side="left")
            selector = ttk.Combobox(
                top,
                textvariable=self.alignment_var,
                values=ALIGNMENTS,
                state="readonly",
                width=10,
            )
            selector.pack(side="left", padx=(4, 12))
            selector.bind("<<ComboboxSelected>>", self._on_alignment_changed)
            self.episode_label = tk.Label(
                top,
                text="",
                fg=accent,
                bg=bg,
                font=("Monospace", 12, "bold"),
            )
            self.episode_label.pack(side="left")
            tk.Label(
                top,
                text="Frame numbers are 1-based; range endpoints are inclusive",
                fg="#dcdcaa",
                bg=bg,
                font=("Monospace", 9),
            ).pack(side="right")

            grid = tk.Frame(main, bg=bg)
            grid.pack(padx=8, pady=3)
            positions = {"head": (0, 0, 2), "left": (1, 0, 1), "right": (1, 1, 1)}
            self.camera_labels: dict[str, tk.Label] = {}
            blank = tk.PhotoImage(width=preview_w, height=preview_h)
            self.photos["_blank"] = blank
            for camera in CAMERAS:
                row, column, span = positions[camera]
                box = tk.LabelFrame(
                    grid,
                    text=camera,
                    fg="#9cdcfe",
                    bg=bg,
                    font=("Monospace", 10, "bold"),
                )
                box.grid(
                    row=row,
                    column=column,
                    columnspan=span,
                    padx=4,
                    pady=2,
                )
                label = tk.Label(
                    box,
                    bg="black",
                    image=blank,
                    width=preview_w,
                    height=preview_h,
                )
                label.pack()
                self.camera_labels[camera] = label

            seek = tk.Frame(main, bg=bg)
            seek.pack(fill="x", padx=12, pady=(2, 0))
            self.play_button = tk.Button(
                seek,
                text="▶ Play",
                command=self.toggle_play,
                width=9,
                bg="#3a5d8c",
                fg="white",
            )
            self.play_button.pack(side="left", padx=(0, 6))
            tk.Button(
                seek,
                text="◀",
                width=3,
                command=lambda: self.seek_relative(-1),
            ).pack(side="left")
            tk.Button(
                seek,
                text="▶",
                width=3,
                command=lambda: self.seek_relative(1),
            ).pack(side="left")
            self.frame_label = tk.Label(
                seek,
                text="Frame —",
                fg=text_fg,
                bg=bg,
                width=31,
                font=("Monospace", 10),
            )
            self.frame_label.pack(side="left", padx=8)
            self.current_reward_label = tk.Label(
                seek,
                text="reward=—",
                fg="#dcdcaa",
                bg=bg,
                font=("Monospace", 11, "bold"),
            )
            self.current_reward_label.pack(side="left")

            self.timeline = tk.Canvas(
                main,
                height=34,
                bg="#181818",
                highlightthickness=0,
            )
            self.timeline.pack(fill="x", padx=12, pady=(4, 0))
            self.timeline.bind("<Button-1>", self._timeline_seek)
            self.timeline.bind("<B1-Motion>", self._timeline_seek)
            self.timeline.bind("<Configure>", lambda _event: self._draw_timeline())
            self.scale_var = tk.DoubleVar(value=1)
            self.scale = ttk.Scale(
                main,
                from_=1,
                to=2,
                variable=self.scale_var,
                command=self._on_scale,
                orient="horizontal",
            )
            self.scale.pack(fill="x", padx=12, pady=(0, 4))

            editor = tk.LabelFrame(
                main,
                text="REWARD RULES (later rows override earlier rows)",
                fg="#ce9178",
                bg=bg,
                font=("Monospace", 10, "bold"),
            )
            editor.pack(fill="x", padx=12, pady=2)
            fields = tk.Frame(editor, bg=bg)
            fields.pack(fill="x", padx=6, pady=4)
            self.start_var = tk.StringVar(value="1")
            self.end_var = tk.StringVar(value="1")
            self.reward_var = tk.StringVar(value="1")
            for column, (label, variable, width) in enumerate(
                (
                    ("start", self.start_var, 8),
                    ("end", self.end_var, 8),
                    ("reward", self.reward_var, 12),
                )
            ):
                tk.Label(fields, text=label, fg=text_fg, bg=bg).grid(
                    row=0, column=column * 2, padx=(2, 3)
                )
                tk.Entry(fields, textvariable=variable, width=width).grid(
                    row=0, column=column * 2 + 1, padx=(0, 8)
                )
            tk.Button(
                fields, text="Start=Current", command=self.set_start_current
            ).grid(row=0, column=6, padx=2)
            tk.Button(
                fields, text="End=Current", command=self.set_end_current
            ).grid(row=0, column=7, padx=2)
            tk.Button(fields, text="Last Frame", command=self.set_last_frame).grid(
                row=0, column=8, padx=2
            )
            tk.Button(
                fields,
                text="Add Rule",
                command=self.add_rule,
                bg="#2d7d2d",
                fg="white",
            ).grid(row=0, column=9, padx=(8, 2))

            table_row = tk.Frame(editor, bg=bg)
            table_row.pack(fill="x", padx=6, pady=(0, 5))
            self.rule_tree = ttk.Treeview(
                table_row,
                columns=("start", "end", "reward"),
                show="headings",
                height=4,
                selectmode="browse",
            )
            for column, label, width in (
                ("start", "Start", 90),
                ("end", "End", 90),
                ("reward", "Reward", 130),
            ):
                self.rule_tree.heading(column, text=label)
                self.rule_tree.column(column, width=width, anchor="center")
            self.rule_tree.pack(side="left", fill="x", expand=True)
            self.rule_tree.bind("<<TreeviewSelect>>", self._on_rule_selected)
            rule_buttons = tk.Frame(table_row, bg=bg)
            rule_buttons.pack(side="left", padx=(6, 0))
            for label, command in (
                ("Update", self.update_rule),
                ("Delete", self.delete_rule),
                ("Move Up", lambda: self.move_rule(-1)),
                ("Move Down", lambda: self.move_rule(1)),
                ("Clear All", self.clear_rules),
            ):
                tk.Button(rule_buttons, text=label, width=10, command=command).pack(
                    side="left", padx=2
                )

            result = tk.Frame(main, bg=bg)
            result.pack(fill="x", padx=12, pady=(5, 2))
            tk.Label(
                result,
                text="Episode result (required):",
                fg=text_fg,
                bg=bg,
                font=("Monospace", 10, "bold"),
            ).pack(side="left")
            tk.Radiobutton(
                result,
                text="Success (1)",
                variable=self.success_var,
                value=1,
                command=self._on_success_changed,
                fg=accent,
                bg=bg,
                selectcolor=panel_bg,
                activebackground=bg,
                activeforeground=accent,
            ).pack(side="left", padx=(8, 4))
            tk.Radiobutton(
                result,
                text="Failure (0)",
                variable=self.success_var,
                value=0,
                command=self._on_success_changed,
                fg="#f14c4c",
                bg=bg,
                selectcolor=panel_bg,
                activebackground=bg,
                activeforeground="#f14c4c",
            ).pack(side="left", padx=4)

            bottom = tk.Frame(main, bg=bg)
            bottom.pack(fill="x", padx=12, pady=(3, 8))
            tk.Button(
                bottom,
                text="Generate Reward H5",
                command=self.generate,
                bg="#2d7d2d",
                fg="white",
                width=21,
            ).pack(side="left", padx=(0, 6))
            tk.Button(
                bottom,
                text="Generate & Next",
                command=self.generate_and_next,
                bg="#3a5d8c",
                fg="white",
                width=18,
            ).pack(side="left")
            self.status_label = tk.Label(
                bottom,
                text="",
                fg="#dcdcaa",
                bg=bg,
                anchor="w",
                justify="left",
                font=("Monospace", 9),
            )
            self.status_label.pack(side="left", padx=10, fill="x", expand=True)

            root.bind("<space>", lambda _event: self.toggle_play())
            root.bind("<Left>", lambda _event: self.seek_relative(-1))
            root.bind("<Right>", lambda _event: self.seek_relative(1))
            root.bind("<Shift-Left>", lambda _event: self.seek_relative(-10))
            root.bind("<Shift-Right>", lambda _event: self.seek_relative(10))
            root.bind("<Control-s>", lambda _event: self.generate())
            root.protocol("WM_DELETE_WINDOW", self.close)

            self.refresh_sources(preferred_episode=episode)

        def _set_status(self, text: str, error: bool = False) -> None:
            self.status_label.config(
                text=text,
                fg="#f14c4c" if error else "#dcdcaa",
            )

        def _source_label(self, source: EpisodeSource) -> str:
            marker = "✓" if reward_output_path(self.data_dir, source).exists() else "○"
            return f"{marker} {source.episode}"

        def _update_progress(self) -> None:
            generated = sum(
                reward_output_path(self.data_dir, source).exists()
                for source in self.sources
            )
            self.progress_label.config(
                text=f"{generated} / {len(self.sources)} generated\n✓ output exists"
            )

        def _select_list_index(self, index: int) -> None:
            self._ignore_list_event = True
            self.listbox.selection_clear(0, "end")
            self.listbox.selection_set(index)
            self.listbox.see(index)
            self._ignore_list_event = False

        def refresh_sources(self, preferred_episode: str | None = None) -> None:
            self.pause()
            self._close_h5()
            try:
                self.sources = discover_episode_sources(
                    self.data_dir, self.alignment_var.get()
                )
            except Exception as exc:
                self._set_status(f"Discovery failed: {exc}", error=True)
                self.sources = []
            self.listbox.delete(0, "end")
            for source in self.sources:
                self.listbox.insert("end", self._source_label(source))
            self._update_progress()
            if not self.sources:
                self.source = None
                self.summary = None
                self.episode_label.config(text="No matching H5 files")
                return
            target = 0
            if preferred_episode:
                target = next(
                    (
                        index
                        for index, source in enumerate(self.sources)
                        if source.episode == preferred_episode
                    ),
                    0,
                )
            self._select_list_index(target)
            self.load_source(target)

        def _confirm_discard(self, action: str) -> bool:
            if not self.dirty:
                return True
            return messagebox.askyesno(
                "Unsaved reward annotation",
                f"Discard unsaved reward rules/result and {action}?",
            )

        def _on_alignment_changed(self, _event=None) -> None:
            previous = self.source.alignment if self.source is not None else None
            preferred = self.source.episode if self.source is not None else None
            if not self._confirm_discard("change alignment"):
                if previous is not None:
                    self.alignment_var.set(previous)
                return
            self.dirty = False
            self.refresh_sources(preferred_episode=preferred)

        def _on_episode_selected(self, _event=None) -> None:
            if self._ignore_list_event:
                return
            selected = self.listbox.curselection()
            if not selected:
                return
            target = int(selected[0])
            current = (
                self.sources.index(self.source)
                if self.source in self.sources
                else None
            )
            if current == target:
                return
            if not self._confirm_discard("open another episode"):
                if current is not None:
                    self._select_list_index(current)
                return
            self.dirty = False
            self.load_source(target)

        def _close_h5(self) -> None:
            if self.hf is not None:
                self.hf.close()
                self.hf = None

        def load_source(self, index: int) -> None:
            self.pause()
            self._close_h5()
            source = self.sources[index]
            try:
                summary = inspect_h5_source(source)
                hf = h5py.File(source.h5_path, "r")
                timestamps = np.asarray(hf["timestamp"][:], dtype=np.int64)
            except Exception as exc:
                self._set_status(f"Open failed: {exc}", error=True)
                return
            self.source = source
            self.summary = summary
            self.hf = hf
            self.timestamps = timestamps
            self.index = 0
            self.rules = []
            self.rewards = np.zeros(summary.frame_count, dtype=np.float32)
            self.success_var.set(-1)
            self.dirty = False
            self.start_var.set("1")
            self.end_var.set("1")
            self.reward_var.set("1")
            self.episode_label.config(
                text=(
                    f"{source.episode}  "
                    f"({summary.frame_count} frames, {summary.fps:.1f} Hz)"
                )
            )
            self.scale.configure(from_=1, to=max(1, summary.frame_count))
            self._ignore_scale_event = True
            self.scale_var.set(1)
            self._ignore_scale_event = False
            self._refresh_rule_tree()
            self._set_status(f"Source opened read-only: {source.h5_path.name}")
            self._request_render()

        def _on_scale(self, value: str) -> None:
            if self._ignore_scale_event or self.summary is None:
                return
            self.seek_index(int(round(float(value))) - 1)

        def seek_index(self, target: int) -> None:
            if self.summary is None:
                return
            target = int(np.clip(target, 0, self.summary.frame_count - 1))
            self.index = target
            self._ignore_scale_event = True
            self.scale_var.set(target + 1)
            self._ignore_scale_event = False
            self._request_render()

        def seek_relative(self, delta: int) -> None:
            self.pause()
            self.seek_index(self.index + delta)

        def _timeline_seek(self, event) -> None:
            if self.summary is None:
                return
            width = max(1, self.timeline.winfo_width() - 20)
            fraction = float(np.clip((event.x - 10) / width, 0.0, 1.0))
            target = min(
                self.summary.frame_count - 1,
                int(fraction * self.summary.frame_count),
            )
            self.pause()
            self.seek_index(target)

        def _request_render(self) -> None:
            if self.render_job is not None:
                self.root.after_cancel(self.render_job)
            self.render_job = self.root.after_idle(self._render)

        def _decode_camera(self, camera: str):
            if self.hf is None:
                return None
            dataset = f"cameras/{camera}/color/data"
            if dataset not in self.hf or self.index >= len(self.hf[dataset]):
                return None
            encoded = np.asarray(self.hf[dataset][self.index], dtype=np.uint8)
            return cv2.imdecode(encoded, cv2.IMREAD_COLOR)

        def _placeholder(self, camera: str):
            image = np.zeros((preview_h, preview_w, 3), dtype=np.uint8)
            cv2.putText(
                image,
                f"{camera}: no frame",
                (40, preview_h // 2),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.65,
                (128, 128, 128),
                1,
                cv2.LINE_AA,
            )
            return image

        def _render(self) -> None:
            self.render_job = None
            if self.hf is None or self.summary is None:
                return
            for camera in CAMERAS:
                image = self._decode_camera(camera)
                if image is None:
                    image = self._placeholder(camera)
                else:
                    image = cv2.resize(
                        image,
                        (preview_w, preview_h),
                        interpolation=cv2.INTER_AREA,
                    )
                rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
                photo = ImageTk.PhotoImage(Image.fromarray(rgb))
                label = self.camera_labels[camera]
                label.configure(image=photo)
                label.image = photo
                self.photos[camera] = photo

            elapsed = float(self.timestamps[self.index] - self.timestamps[0]) / 1e9
            self.frame_label.config(
                text=(
                    f"Frame {self.index + 1} / {self.summary.frame_count}  "
                    f"t={elapsed:.3f}s"
                )
            )
            reward = float(self.rewards[self.index]) if len(self.rewards) else 0.0
            self.current_reward_label.config(text=f"reward={reward:g}")
            self._draw_timeline()

        def _draw_timeline(self) -> None:
            self.timeline.delete("all")
            if self.summary is None:
                return
            width = max(1, self.timeline.winfo_width() - 20)
            x0 = 10
            y0, y1 = 8, 26
            self.timeline.create_rectangle(
                x0, y0, x0 + width, y1, fill="#333333", outline="#666666"
            )
            count = self.summary.frame_count
            for index, rule in enumerate(self.rules):
                start_x = x0 + (rule.start_frame - 1) / count * width
                end_x = x0 + rule.end_frame / count * width
                self.timeline.create_rectangle(
                    start_x,
                    y0,
                    end_x,
                    y1,
                    fill=rule_colors[index % len(rule_colors)],
                    outline="",
                )
            cursor_x = x0 + (self.index + 0.5) / count * width
            self.timeline.create_line(cursor_x, 3, cursor_x, 31, fill="white", width=2)

        def toggle_play(self) -> None:
            if self.playing:
                self.pause()
                return
            if self.summary is None:
                return
            self.playing = True
            self.play_button.config(text="⏸ Pause")
            self._play_tick()

        def _play_tick(self) -> None:
            if not self.playing or self.summary is None:
                return
            if self.index >= self.summary.frame_count - 1:
                self.pause()
                return
            self.seek_index(self.index + 1)
            delay_ms = max(1, int(round(1000.0 / self.summary.fps)))
            self.play_job = self.root.after(delay_ms, self._play_tick)

        def pause(self) -> None:
            self.playing = False
            if hasattr(self, "play_button"):
                self.play_button.config(text="▶ Play")
            if self.play_job is not None:
                self.root.after_cancel(self.play_job)
                self.play_job = None

        def set_start_current(self) -> None:
            self.start_var.set(str(self.index + 1))

        def set_end_current(self) -> None:
            self.end_var.set(str(self.index + 1))

        def set_last_frame(self) -> None:
            if self.summary is not None:
                value = str(self.summary.frame_count)
                self.start_var.set(value)
                self.end_var.set(value)

        def _rule_from_fields(self) -> RewardRule:
            if self.summary is None:
                raise RewardMarkError("no source is open")
            try:
                start = int(self.start_var.get().strip())
                end = int(self.end_var.get().strip())
            except ValueError as exc:
                raise RewardMarkError("start and end must be integers") from exc
            return validate_rule(
                start,
                end,
                self.reward_var.get().strip(),
                self.summary.frame_count,
            )

        def _selected_rule_index(self) -> int | None:
            selection = self.rule_tree.selection()
            return int(selection[0]) if selection else None

        def _apply_rules(self, selected_index: int | None = None) -> None:
            if self.summary is None:
                return
            self.rewards = build_reward_array(self.summary.frame_count, self.rules)
            self.dirty = True
            self._refresh_rule_tree(selected_index)
            self._request_render()

        def add_rule(self) -> None:
            try:
                rule = self._rule_from_fields()
            except RewardMarkError as exc:
                messagebox.showerror("Invalid reward rule", str(exc))
                return
            self.rules.append(rule)
            self._apply_rules(len(self.rules) - 1)

        def update_rule(self) -> None:
            index = self._selected_rule_index()
            if index is None:
                messagebox.showerror("No rule selected", "Select a rule to update")
                return
            try:
                self.rules[index] = self._rule_from_fields()
            except RewardMarkError as exc:
                messagebox.showerror("Invalid reward rule", str(exc))
                return
            self._apply_rules(index)

        def delete_rule(self) -> None:
            index = self._selected_rule_index()
            if index is None:
                return
            del self.rules[index]
            selected = min(index, len(self.rules) - 1) if self.rules else None
            self._apply_rules(selected)

        def move_rule(self, delta: int) -> None:
            index = self._selected_rule_index()
            if index is None:
                return
            target = index + delta
            if not 0 <= target < len(self.rules):
                return
            self.rules[index], self.rules[target] = self.rules[target], self.rules[index]
            self._apply_rules(target)

        def clear_rules(self) -> None:
            if not self.rules:
                return
            if not messagebox.askyesno("Clear rules", "Delete all reward rules?"):
                return
            self.rules = []
            self._apply_rules()

        def _refresh_rule_tree(self, selected_index: int | None = None) -> None:
            self.rule_tree.delete(*self.rule_tree.get_children())
            for index, rule in enumerate(self.rules):
                self.rule_tree.insert(
                    "",
                    "end",
                    iid=str(index),
                    values=(rule.start_frame, rule.end_frame, f"{rule.value:g}"),
                )
            if selected_index is not None and 0 <= selected_index < len(self.rules):
                self.rule_tree.selection_set(str(selected_index))
                self.rule_tree.focus(str(selected_index))

        def _on_rule_selected(self, _event=None) -> None:
            index = self._selected_rule_index()
            if index is None:
                return
            rule = self.rules[index]
            self.start_var.set(str(rule.start_frame))
            self.end_var.set(str(rule.end_frame))
            self.reward_var.set(f"{rule.value:g}")

        def _on_success_changed(self) -> None:
            self.dirty = True

        def _update_current_source_label(self) -> None:
            if self.source not in self.sources:
                return
            index = self.sources.index(self.source)
            self.listbox.delete(index)
            self.listbox.insert(index, self._source_label(self.source))
            self._select_list_index(index)
            self._update_progress()

        def generate(self) -> bool:
            if self.source is None:
                messagebox.showerror("No source", "Open an episode first")
                return False
            try:
                success = int(validate_is_success(self.success_var.get()))
            except RewardMarkError:
                messagebox.showerror(
                    "Episode result required",
                    "Select Success (1) or Failure (0) before generating.",
                )
                return False
            destination = reward_output_path(self.data_dir, self.source)
            overwrite = False
            if destination.exists():
                overwrite = messagebox.askyesno(
                    "Replace reward H5?",
                    f"Output already exists:\n{destination}\n\nReplace it?",
                )
                if not overwrite:
                    return False
            try:
                output = write_reward_copy(
                    self.source,
                    self.rules,
                    is_success=success,
                    overwrite=overwrite,
                )
            except Exception as exc:
                self._set_status(f"Generate failed: {exc}", error=True)
                messagebox.showerror("Generate failed", str(exc))
                return False
            self.dirty = False
            self._update_current_source_label()
            self._set_status(f"Saved: {output}")
            messagebox.showinfo(
                "Reward H5 generated",
                f"Saved complete copy:\n{output}\n\nis_success={success}",
            )
            return True

        def generate_and_next(self) -> None:
            if not self.generate() or self.source not in self.sources:
                return
            current = self.sources.index(self.source)
            if current + 1 < len(self.sources):
                self._select_list_index(current + 1)
                self.load_source(current + 1)

        def close(self) -> None:
            if not self._confirm_discard("close"):
                return
            self.pause()
            if self.render_job is not None:
                self.root.after_cancel(self.render_job)
                self.render_job = None
            self._close_h5()
            self.root.destroy()

    root = tk.Tk()
    RewardMarkApp(root)
    root.mainloop()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "data_dir",
        type=Path,
        help="date directory containing immediate episode folders",
    )
    parser.add_argument(
        "--alignment",
        choices=ALIGNMENTS,
        default="camera",
        help="source/output timeline (default: camera)",
    )
    parser.add_argument(
        "--episode",
        help="episode folder name to open first",
    )
    parser.add_argument(
        "--list-only",
        action="store_true",
        help="print discovered source and output paths without opening the GUI",
    )
    return parser


def main() -> int:
    args = build_arg_parser().parse_args()
    data_dir = args.data_dir.expanduser().resolve()
    if args.list_only:
        return print_listing(data_dir, args.alignment)
    if not data_dir.is_dir():
        raise FileNotFoundError(f"recording directory not found: {data_dir}")
    launch_gui(data_dir, args.alignment, args.episode)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
