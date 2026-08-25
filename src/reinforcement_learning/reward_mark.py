#!/usr/bin/env python3
"""Create reward-annotated H5 copies without modifying source recordings."""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path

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
