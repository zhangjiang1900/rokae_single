#!/usr/bin/env python3
"""Create reward-annotated H5 copies without modifying source recordings."""

from __future__ import annotations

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
