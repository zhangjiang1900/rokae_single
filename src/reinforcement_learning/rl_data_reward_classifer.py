#!/usr/bin/env python3
"""Convert annotated ROKAE H5 episodes into HIL-SERL demos and reward data.

The script scans ``rl_annotation.json`` files under a recording date directory.
Each annotation names its exact ``align_camera`` or ``align_joint`` H5 source.
One validated date-level ``rl_crop.json`` is required so offline images exactly
match the crop used by the online environment.
Derived files are written to a new timestamped directory; bags, H5 files and
annotations are never modified.

Outputs:
    <output>/demo/<episode>_demo.pkl
    <output>/reward_classifier/<selected-stage>/{success,failure}/*.pkl
    <output>/manifest.json

Demo observations/actions match the current ``rokae_grasp`` contract:
    state: [gripper, armOut_x_m, armOut_y_m, armOut_z_m,
            armOut_rx_rad, armOut_ry_rad, armOut_rz_rad], shape (1, 7), float32
    images: head/left/right BGR, shape (1, 128, 128, 3), uint8
    action: normalized [dx, dy, dz, drot_x, drot_y, drot_z, gripper],
            shape (7,), float32. Every adjacent source command is retained
            through the selected terminal frame. Demo Hz changes only the
            logical time assigned to those transitions. Each Cartesian delta
            is formed directly between adjacent trusted absolute ``dc.armIn``
            commands in the transition-start EEF frame, satisfying
            T_command_next = T_command @ T_delta_eef.

Example:
    python rl_data_reward_classifer.py record_data/2026-07-20 --reward-action action2
    python rl_data_reward_classifer.py record_data/2026-07-27 --reward-action action1
    python rl_data_reward_classifer.py record_data/2026-07-20 --validate-only
"""

from __future__ import annotations

import argparse
import ctypes
import datetime as dt
import errno
import hashlib
import importlib.util
import json
import math
import os
import pickle
import random
import shutil
import sys
import tempfile
from collections import defaultdict
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Iterable

import cv2
import h5py
import numpy as np

_HIL_SERL_EXAMPLES = (
    Path(__file__).resolve().parent
    / "hil-serl/examples"
)
_ROKAE_NORMALIZATION_PATH = (
    Path(__file__).resolve().parent
    / "hil-serl/serl_robot_infra"
    / "rokae_env/rokae_action_normalization.py"
)
_BOTTLE_ACTION_CONTRACT_PATH = (
    _HIL_SERL_EXAMPLES / "experiments/bottle_insertion/action_contract.py"
)
if str(_HIL_SERL_EXAMPLES) not in sys.path:
    sys.path.insert(0, str(_HIL_SERL_EXAMPLES))
from experiments.bottle_insertion.action_contract import (  # noqa: E402
    ACTION_CONTRACT_VERSION as BOTTLE_ACTION_CONTRACT_VERSION,
    CARTESIAN_ACTION_NORMALIZATION as BOTTLE_ACTION_NORMALIZATION,
    CARTESIAN_ACTION_FRAME as BOTTLE_CARTESIAN_ACTION_FRAME,
    CLASSIFIER_SAMPLE_PERIOD_S as BOTTLE_CLASSIFIER_SAMPLE_PERIOD_S,
    DEMO_TRANSITION_PERIOD_S as BOTTLE_DEMO_TRANSITION_PERIOD_S,
    EE_ROTATION_MAX_NORM_RAD as BOTTLE_EE_ROTATION_MAX_NORM_RAD,
    EE_TRANSLATION_MAX_NORM_M as BOTTLE_EE_TRANSLATION_MAX_NORM_M,
    ROTATION_COMPOSITION as BOTTLE_ROTATION_COMPOSITION,
    TRANSLATION_COMPOSITION as BOTTLE_TRANSLATION_COMPOSITION,
)

_normalization_spec = importlib.util.spec_from_file_location(
    "_rokae_action_normalization_contract",
    _ROKAE_NORMALIZATION_PATH,
)
if _normalization_spec is None or _normalization_spec.loader is None:
    raise ImportError(
        f"cannot load ROKAE action normalization: {_ROKAE_NORMALIZATION_PATH}"
    )
_normalization_module = importlib.util.module_from_spec(_normalization_spec)
_normalization_spec.loader.exec_module(_normalization_module)
decode_cartesian_action = _normalization_module.decode_action
encode_cartesian_delta = _normalization_module.encode_delta

from rl_mark import (  # noqa: E402
    ALIGNMENTS,
    ANNOTATION_FILENAME,
    CAMERAS,
    CROP_CONFIG_FILENAME,
    CROP_OUTPUT_SIZE,
    CameraCrop,
    EpisodeSource,
    H5Summary,
    crop_config_path,
    inspect_h5_source,
    load_annotation,
    load_crop_config,
    validate_annotation,
    validate_crop_config,
)


IMAGE_SIZE = CROP_OUTPUT_SIZE  # width, height
DEMO_HZ = 1.0 / float(BOTTLE_DEMO_TRANSITION_PERIOD_S)
CLASSIFIER_HZ = 1.0 / float(BOTTLE_CLASSIFIER_SAMPLE_PERIOD_S)
EE_TRANSLATION_MAX_NORM_M = float(BOTTLE_EE_TRANSLATION_MAX_NORM_M)
EE_ROTATION_MAX_NORM_RAD = float(BOTTLE_EE_ROTATION_MAX_NORM_RAD)
CARTESIAN_ACTION_NORMALIZATION = BOTTLE_ACTION_NORMALIZATION
FEEDBACK_JUMP_THRESHOLD_M = 0.002
FEEDBACK_QUIET_STEP_THRESHOLD_M = 0.0005
FEEDBACK_QUIET_WINDOW_FRAMES = 5
GRIPPER_CLOSE_THRESHOLD = 0.5
ACTION_DIM = 7
MANIFEST_SCHEMA = "rokae_rl_derived_dataset"
ACTION_CONTRACT_VERSION = int(BOTTLE_ACTION_CONTRACT_VERSION)
MANIFEST_VERSION = 8
GENERATOR_ACTION_CONTRACT_VERSION = 8
GENERATOR_ACTION_NORMALIZATION = "cube_to_ball_v1"
TIMING_SEMANTICS = "all_adjacent_source_transitions_retimed"
FEEDBACK_REPAIR_MODES = ("interpolate_sparse", "none")
DEFAULT_FEEDBACK_REPAIR = "none"
DEFAULT_REWARD_ACTION = None

class ConversionError(ValueError):
    """Raised for invalid or incompatible annotated recordings."""


def _validate_generator_contract() -> None:
    if ACTION_CONTRACT_VERSION != GENERATOR_ACTION_CONTRACT_VERSION:
        raise ConversionError(
            "this generator requires action_contract_version "
            f"{GENERATOR_ACTION_CONTRACT_VERSION}, got "
            f"{ACTION_CONTRACT_VERSION}; manifest schema and action-contract "
            "versions are independent"
        )
    if CARTESIAN_ACTION_NORMALIZATION != GENERATOR_ACTION_NORMALIZATION:
        raise ConversionError(
            "this generator requires cube_to_ball_v1 normalization, got "
            f"{CARTESIAN_ACTION_NORMALIZATION!r}"
        )


@dataclass(frozen=True)
class AnnotatedEpisode:
    source: EpisodeSource
    summary: H5Summary
    annotation: dict[str, Any]
    ranges: dict[str, tuple[int, int]]  # 1-based inclusive


@dataclass(frozen=True)
class SampleRef:
    episode: str
    stage: str
    label: str
    frame_index: int  # zero-based H5 index


def episode_action_definitions(
    episode: AnnotatedEpisode,
) -> tuple[tuple[str, str, str], ...]:
    """Return ``(action_id, stage, name)`` in this annotation's stage order."""
    actions = episode.annotation.get("actions")
    if not isinstance(actions, list):
        raise ConversionError(
            f"{episode.source.episode}: annotation.actions must be a list"
        )
    by_stage: dict[str, dict[str, Any]] = {}
    for action in actions:
        if not isinstance(action, dict):
            raise ConversionError(
                f"{episode.source.episode}: annotation action must be an object"
            )
        stage = action.get("stage")
        if stage in episode.ranges:
            by_stage[str(stage)] = action

    definitions: list[tuple[str, str, str]] = []
    for stage in episode.ranges:
        action = by_stage.get(stage)
        if action is None:
            raise ConversionError(
                f"{episode.source.episode}: missing action definition for "
                f"configured stage {stage!r}"
            )
        action_id = action.get("id")
        name = action.get("name")
        if not isinstance(action_id, str) or not action_id:
            raise ConversionError(
                f"{episode.source.episode}: stage {stage!r} has invalid action id"
            )
        if not isinstance(name, str) or not name:
            raise ConversionError(
                f"{episode.source.episode}: stage {stage!r} has invalid name"
            )
        definitions.append((action_id, stage, name))
    return tuple(definitions)


def common_action_definitions(
    episodes: Iterable[AnnotatedEpisode],
) -> tuple[tuple[str, str, str], ...]:
    """Require one consistent dynamic stage/action contract for the dataset."""
    episode_list = tuple(episodes)
    if not episode_list:
        raise ConversionError("at least one annotated episode is required")
    expected = episode_action_definitions(episode_list[0])
    for episode in episode_list[1:]:
        actual = episode_action_definitions(episode)
        if actual != expected:
            raise ConversionError(
                f"{episode.source.episode}: action definitions {actual!r} do "
                f"not match {episode_list[0].source.episode}: {expected!r}"
            )
    return expected


def resolve_reward_action(
    episodes: Iterable[AnnotatedEpisode],
    reward_action: str | None,
) -> tuple[str, str]:
    """Resolve a requested action id to its stage; default to the last stage."""
    definitions = common_action_definitions(episodes)
    action_to_stage = {
        action_id: stage for action_id, stage, _name in definitions
    }
    selected_action = reward_action or definitions[-1][0]
    try:
        return selected_action, action_to_stage[selected_action]
    except KeyError as exc:
        choices = ", ".join(
            f"{action_id}={stage}"
            for action_id, stage, _name in definitions
        )
        raise ConversionError(
            f"reward action must be one of {choices}, got {selected_action!r}"
        ) from exc


def _episode_dirs_with_aligned_h5(data_dir: Path) -> list[Path]:
    result = []
    for path in sorted(p for p in data_dir.iterdir() if p.is_dir()):
        if path.name in ("discard", "rl_derived"):
            continue
        if any(path.glob("*_align_camera.h5")) or any(path.glob("*_align_joint.h5")):
            result.append(path)
    return result


def discover_annotated_episodes(
    data_dir: Path | str,
    annotation_name: str = ANNOTATION_FILENAME,
    *,
    require_all: bool = True,
) -> tuple[list[AnnotatedEpisode], list[str]]:
    """Read and validate annotations, selecting each JSON's exact H5 source."""
    root = Path(data_dir).expanduser().resolve()
    if not root.is_dir():
        raise FileNotFoundError(f"recording directory not found: {root}")

    episodes: list[AnnotatedEpisode] = []
    issues: list[str] = []
    episode_dirs = _episode_dirs_with_aligned_h5(root)
    for episode_dir in episode_dirs:
        path = episode_dir / annotation_name
        if not path.is_file():
            issues.append(f"{episode_dir.name}: missing {annotation_name}")
            continue
        try:
            annotation = load_annotation(path)
            src = annotation.get("source")
            if not isinstance(src, dict):
                raise ConversionError("annotation.source must be an object")
            alignment = src.get("alignment")
            if alignment not in ALIGNMENTS:
                raise ConversionError(f"invalid source alignment: {alignment!r}")
            h5_name = src.get("h5_file")
            if not isinstance(h5_name, str) or Path(h5_name).name != h5_name:
                raise ConversionError(f"source.h5_file must be a basename, got {h5_name!r}")
            source = EpisodeSource(
                episode=episode_dir.name,
                episode_dir=episode_dir,
                h5_path=episode_dir / h5_name,
                alignment=alignment,
            )
            if not source.h5_path.is_file():
                raise ConversionError(f"source H5 not found: {source.h5_path}")
            summary = inspect_h5_source(source)
            ranges = validate_annotation(annotation, source, summary)
            episodes.append(AnnotatedEpisode(source, summary, annotation, ranges))
        except Exception as exc:  # noqa: BLE001 - collect all validation failures
            issues.append(f"{episode_dir.name}: {exc}")

    if require_all and issues:
        raise ConversionError(
            f"{len(issues)} episode annotation issue(s):\n  - " + "\n  - ".join(issues)
        )
    if not episodes:
        raise ConversionError(f"no valid {annotation_name} files found under {root}")
    return episodes, issues


def validate_required_h5_datasets(hf: h5py.File, episode: AnnotatedEpisode) -> None:
    required = [
        "timestamp",
        "joints/state/effector/position",
        "joints/action/effector/position",
        "joints/state/end/position",
        "joints/state/end/orientation",
        "joints/action/end/position",
        "joints/action/end/orientation",
    ] + [f"cameras/{camera}/color/data" for camera in CAMERAS]
    missing = [name for name in required if name not in hf]
    if missing:
        raise ConversionError(
            f"{episode.source.episode}: missing H5 datasets: {', '.join(missing)}"
        )
    n = episode.summary.frame_count
    for name in required:
        if len(hf[name]) != n:
            raise ConversionError(
                f"{episode.source.episode}: {name} length {len(hf[name])} != {n}"
            )
    for role in ("state", "action"):
        gripper_key = f"joints/{role}/effector/position"
        gripper = np.asarray(hf[gripper_key][:], dtype=np.float64)
        invalid_rows = np.flatnonzero(
            ~np.all(np.isfinite(gripper.reshape(n, -1)), axis=1)
        )
        if len(invalid_rows):
            raise ConversionError(
                f"{episode.source.episode}: non-finite {role} gripper "
                f"value at frame {int(invalid_rows[0]) + 1}"
            )
    for role in ("state", "action"):
        position_key = f"joints/{role}/end/position"
        orientation_key = f"joints/{role}/end/orientation"
        if hf[position_key].shape[1:] != (3,):
            raise ConversionError(
                f"{episode.source.episode}: expected {role} TCP position shape "
                f"(N,3), got {hf[position_key].shape}"
            )
        if hf[orientation_key].shape[1:] != (4,):
            raise ConversionError(
                f"{episode.source.episode}: expected {role} TCP orientation shape "
                f"(N,4) wxyz, got {hf[orientation_key].shape}"
            )
        position = np.asarray(hf[position_key][:], dtype=np.float64)
        orientation = np.asarray(hf[orientation_key][:], dtype=np.float64)
        orientation_norm = np.linalg.norm(orientation, axis=1)
        invalid = (
            ~np.all(np.isfinite(position), axis=1)
            | ~np.all(np.isfinite(orientation), axis=1)
            | (orientation_norm < 0.5)
        )
        if np.any(invalid):
            first = int(np.flatnonzero(invalid)[0]) + 1
            raise ConversionError(
                f"{episode.source.episode}: invalid {role} TCP pose at frame {first}"
            )


def normalize_quaternion_wxyz(value: np.ndarray) -> np.ndarray:
    """Return one finite unit wxyz quaternion without changing its rotation."""
    quaternion = np.asarray(value, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(quaternion))
    if not np.all(np.isfinite(quaternion)) or norm < 1e-12:
        raise ConversionError(f"invalid wxyz quaternion: {quaternion.tolist()}")
    return quaternion / norm


def quaternion_multiply_wxyz(left: np.ndarray, right: np.ndarray) -> np.ndarray:
    """Hamilton product for wxyz quaternions."""
    lw, lx, ly, lz = normalize_quaternion_wxyz(left)
    rw, rx, ry, rz = normalize_quaternion_wxyz(right)
    return normalize_quaternion_wxyz(
        np.asarray(
            [
                lw * rw - lx * rx - ly * ry - lz * rz,
                lw * rx + lx * rw + ly * rz - lz * ry,
                lw * ry - lx * rz + ly * rw + lz * rx,
                lw * rz + lx * ry - ly * rx + lz * rw,
            ],
            dtype=np.float64,
        )
    )


def quaternion_wxyz_to_matrix(value: np.ndarray) -> np.ndarray:
    """Convert one unit wxyz quaternion to its rotation matrix."""
    w, x, y, z = normalize_quaternion_wxyz(value)
    return np.asarray(
        [
            [
                1.0 - 2.0 * (y * y + z * z),
                2.0 * (x * y - z * w),
                2.0 * (x * z + y * w),
            ],
            [
                2.0 * (x * y + z * w),
                1.0 - 2.0 * (x * x + z * z),
                2.0 * (y * z - x * w),
            ],
            [
                2.0 * (x * z - y * w),
                2.0 * (y * z + x * w),
                1.0 - 2.0 * (x * x + y * y),
            ],
        ],
        dtype=np.float64,
    )


def quaternion_wxyz_to_rpy(value: np.ndarray) -> np.ndarray:
    """Convert H5 wxyz orientation to the SDK's static XYZ RPY radians."""
    w, x, y, z = normalize_quaternion_wxyz(value)
    r00 = 1.0 - 2.0 * (y * y + z * z)
    r10 = 2.0 * (x * y + z * w)
    r20 = 2.0 * (x * z - y * w)
    r01 = 2.0 * (x * y - z * w)
    r11 = 1.0 - 2.0 * (x * x + z * z)
    r21 = 2.0 * (y * z + x * w)
    r22 = 1.0 - 2.0 * (x * x + y * y)
    pitch = math.atan2(-r20, math.sqrt(r00 * r00 + r10 * r10))
    if abs(pitch) > (math.pi / 2.0 - 1e-12):
        yaw = math.atan2(-r01, r11)
        roll = 0.0
    else:
        roll = math.atan2(r21, r22)
        yaw = math.atan2(r10, r00)
    return np.asarray([roll, pitch, yaw], dtype=np.float64)


def relative_rotation_vector_wxyz(
    current_wxyz: np.ndarray,
    next_wxyz: np.ndarray,
) -> np.ndarray:
    """Spatial rotvec satisfying ``R_next = Exp(rotvec) @ R_current``.

    H5 stores wxyz, while SciPy in the official Franka environment uses xyzw.
    The direct Hamilton product matches Franka's left-multiplication convention
    without adding SciPy as a dependency of this standalone data tool.
    """
    current = normalize_quaternion_wxyz(current_wxyz)
    following = normalize_quaternion_wxyz(next_wxyz)
    current_inverse = current.copy()
    current_inverse[1:] *= -1.0
    delta = quaternion_multiply_wxyz(following, current_inverse)
    if delta[0] < 0.0:
        delta *= -1.0
    vector_norm = float(np.linalg.norm(delta[1:]))
    if vector_norm < 1e-12:
        return np.zeros(3, dtype=np.float64)
    angle = 2.0 * math.atan2(vector_norm, float(np.clip(delta[0], 0.0, 1.0)))
    return delta[1:] * (angle / vector_norm)


def eef_relative_rotation_vector_wxyz(
    current_wxyz: np.ndarray,
    next_wxyz: np.ndarray,
) -> np.ndarray:
    """EEF/body rotvec satisfying ``R_next = R_current @ Exp(rotvec)``."""
    current = normalize_quaternion_wxyz(current_wxyz)
    following = normalize_quaternion_wxyz(next_wxyz)
    current_inverse = current.copy()
    current_inverse[1:] *= -1.0
    delta = quaternion_multiply_wxyz(current_inverse, following)
    if delta[0] < 0.0:
        delta *= -1.0
    vector_norm = float(np.linalg.norm(delta[1:]))
    if vector_norm < 1e-12:
        return np.zeros(3, dtype=np.float64)
    angle = 2.0 * math.atan2(
        vector_norm, float(np.clip(delta[0], 0.0, 1.0))
    )
    return delta[1:] * (angle / vector_norm)


def quaternion_slerp_wxyz(
    start_wxyz: np.ndarray,
    end_wxyz: np.ndarray,
    fractions: np.ndarray,
) -> np.ndarray:
    """Shortest-arc unit-quaternion interpolation for a vector of fractions."""
    start = normalize_quaternion_wxyz(start_wxyz)
    end = normalize_quaternion_wxyz(end_wxyz)
    dot = float(np.dot(start, end))
    if dot < 0.0:
        end = -end
        dot = -dot
    dot = float(np.clip(dot, -1.0, 1.0))
    fractions = np.asarray(fractions, dtype=np.float64).reshape(-1)
    if dot > 0.9995:
        result = (1.0 - fractions[:, None]) * start + fractions[:, None] * end
        result /= np.linalg.norm(result, axis=1, keepdims=True)
        return result
    angle = math.acos(dot)
    sin_angle = math.sin(angle)
    left = np.sin((1.0 - fractions) * angle) / sin_angle
    right = np.sin(fractions * angle) / sin_angle
    return left[:, None] * start + right[:, None] * end


def _step_summary(values: np.ndarray, *, scale: float = 1.0) -> dict[str, float]:
    values = np.asarray(values, dtype=np.float64).reshape(-1) * float(scale)
    if len(values) == 0:
        return {key: 0.0 for key in ("min", "median", "p95", "p99", "max")}
    quantiles = np.percentile(values, [0.0, 50.0, 95.0, 99.0, 100.0])
    return {
        key: float(value)
        for key, value in zip(("min", "median", "p95", "p99", "max"), quantiles)
    }


def _rotation_step_norms(orientations_wxyz: np.ndarray) -> np.ndarray:
    orientations = np.asarray(orientations_wxyz, dtype=np.float64)
    return np.asarray(
        [
            np.linalg.norm(
                relative_rotation_vector_wxyz(orientations[i], orientations[i + 1])
            )
            for i in range(max(0, len(orientations) - 1))
        ],
        dtype=np.float64,
    )


def repair_sparse_feedback(
    joints: np.ndarray,
    end_position: np.ndarray,
    end_orientation: np.ndarray,
    *,
    mode: str = DEFAULT_FEEDBACK_REPAIR,
    jump_threshold_m: float = FEEDBACK_JUMP_THRESHOLD_M,
    quiet_step_threshold_m: float = FEEDBACK_QUIET_STEP_THRESHOLD_M,
    quiet_window_frames: int = FEEDBACK_QUIET_WINDOW_FRAMES,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, dict[str, Any]]:
    """Interpolate periodic sparse ``armOut`` refreshes without touching H5.

    A refresh is a TCP step over ``jump_threshold_m`` preceded by a quiet
    window.  The post-refresh samples are treated as measured anchors.  Joint
    and TCP position use linear interpolation; wxyz TCP orientation uses
    shortest-arc SLERP.  Smooth high-speed streams are left unchanged because
    their large steps are not preceded by a quiet/stale window.
    """
    if mode not in FEEDBACK_REPAIR_MODES:
        raise ConversionError(
            f"feedback repair must be one of {FEEDBACK_REPAIR_MODES}, got {mode!r}"
        )
    joints = np.asarray(joints, dtype=np.float64)
    position = np.asarray(end_position, dtype=np.float64)
    orientation = np.asarray(end_orientation, dtype=np.float64)
    if joints.ndim != 2 or joints.shape[1] != 7:
        raise ConversionError(f"feedback joints must have shape (N,7), got {joints.shape}")
    if position.shape != (len(joints), 3):
        raise ConversionError(
            f"feedback TCP position must have shape ({len(joints)},3), got {position.shape}"
        )
    if orientation.shape != (len(joints), 4):
        raise ConversionError(
            f"feedback TCP orientation must have shape ({len(joints)},4), got {orientation.shape}"
        )
    if len(joints) < 2 or not all(
        np.all(np.isfinite(value)) for value in (joints, position, orientation)
    ):
        raise ConversionError("feedback arrays must contain at least two finite rows")
    if jump_threshold_m <= 0.0 or quiet_step_threshold_m < 0.0:
        raise ConversionError("feedback repair thresholds are invalid")
    if quiet_window_frames < 1:
        raise ConversionError("feedback quiet window must be at least one frame")

    raw_translation_steps = np.linalg.norm(np.diff(position, axis=0), axis=1)
    refresh_frames: list[int] = []
    if mode == "interpolate_sparse":
        for next_frame, step_norm in enumerate(raw_translation_steps, start=1):
            if step_norm <= jump_threshold_m:
                continue
            window_start = max(0, next_frame - quiet_window_frames)
            preceding = raw_translation_steps[window_start:next_frame]
            preceding = preceding[:-1]
            if len(preceding) < min(2, quiet_window_frames):
                continue
            if float(np.median(preceding)) <= quiet_step_threshold_m:
                refresh_frames.append(next_frame)

    anchors = np.unique(
        np.asarray([0, *refresh_frames, len(joints) - 1], dtype=np.int64)
    )
    repaired_joints = joints.copy()
    repaired_position = position.copy()
    repaired_orientation = np.asarray(
        [normalize_quaternion_wxyz(value) for value in orientation],
        dtype=np.float64,
    )
    if mode == "interpolate_sparse" and refresh_frames:
        for start, end in zip(anchors[:-1], anchors[1:]):
            if end <= start:
                continue
            fractions = np.linspace(0.0, 1.0, end - start + 1)
            repaired_joints[start : end + 1] = (
                (1.0 - fractions[:, None]) * joints[start]
                + fractions[:, None] * joints[end]
            )
            repaired_position[start : end + 1] = (
                (1.0 - fractions[:, None]) * position[start]
                + fractions[:, None] * position[end]
            )
            repaired_orientation[start : end + 1] = quaternion_slerp_wxyz(
                orientation[start], orientation[end], fractions
            )

    repaired_translation_steps = np.linalg.norm(
        np.diff(repaired_position, axis=0), axis=1
    )
    raw_rotation_steps = _rotation_step_norms(orientation)
    repaired_rotation_steps = _rotation_step_norms(repaired_orientation)
    stats = {
        "mode": mode,
        "algorithm": (
            "quiet-window refresh anchors; linear joint/TCP position; "
            "shortest-arc quaternion SLERP"
            if mode == "interpolate_sparse"
            else "none"
        ),
        "jump_threshold_m": float(jump_threshold_m),
        "quiet_step_threshold_m": float(quiet_step_threshold_m),
        "quiet_window_frames": int(quiet_window_frames),
        "refresh_count": len(refresh_frames),
        "refresh_frames": [int(index + 1) for index in refresh_frames],
        "anchor_count": int(len(anchors)),
        "translation_step_mm": {
            "raw": _step_summary(raw_translation_steps, scale=1000.0),
            "repaired": _step_summary(repaired_translation_steps, scale=1000.0),
        },
        "rotation_step_deg": {
            "raw": _step_summary(raw_rotation_steps, scale=180.0 / math.pi),
            "repaired": _step_summary(
                repaired_rotation_steps, scale=180.0 / math.pi
            ),
        },
    }
    return repaired_joints, repaired_position, repaired_orientation, stats


def _encode_bounded_cartesian_delta(
    value: np.ndarray,
    maximum_norm: float,
    *,
    quantity: str,
    context: str,
) -> np.ndarray:
    """Validate one physical EEF delta before lossless v8 encoding."""
    try:
        vector = np.asarray(value, dtype=np.float64).reshape(3)
    except (TypeError, ValueError) as exc:
        raise ConversionError(
            f"{context}: EEF {quantity} delta must have shape (3,)"
        ) from exc
    if not np.all(np.isfinite(vector)):
        raise ConversionError(
            f"{context}: EEF {quantity} delta contains non-finite values"
        )
    physical_norm = float(np.linalg.norm(vector))
    if physical_norm > maximum_norm:
        raise ConversionError(
            f"{context}: EEF {quantity} delta norm {physical_norm:.17g} "
            f"exceeds maximum {maximum_norm:.17g}; trusted rows are not "
            "clipped or projected"
        )
    try:
        action = encode_cartesian_delta(
            vector,
            maximum_norm,
            CARTESIAN_ACTION_NORMALIZATION,
        )
    except ValueError as exc:
        raise ConversionError(
            f"{context}: cannot encode EEF {quantity} delta: {exc}"
        ) from exc
    action = np.asarray(action, dtype=np.float64)
    if action.shape != (3,):
        raise ConversionError(
            f"{context}: normalized {quantity} action must have exact "
            f"shape (3,), got {action.shape}"
        )
    if not np.all(np.isfinite(action)):
        raise ConversionError(
            f"{context}: normalized {quantity} action contains non-finite "
            "values"
        )
    if np.any(np.abs(action) > 1.0):
        raise ConversionError(
            f"{context}: EEF {quantity} delta did not map inside closed "
            "normalized cube [-1,1]"
        )
    return np.asarray(action, dtype=np.float32)


def rotation_vector_to_policy_action(
    rotation_vector_rad: np.ndarray,
    *,
    context: str = "rotation conversion",
) -> np.ndarray:
    """Normalize an in-contract EEF rotvec without clipping trusted data."""
    action = _encode_bounded_cartesian_delta(
        rotation_vector_rad,
        EE_ROTATION_MAX_NORM_RAD,
        quantity="rotation",
        context=context,
    )
    return action.astype(np.float32)


def decode_policy_image(
    encoded: Any, camera: str, camera_crop: CameraCrop
) -> np.ndarray:
    """Decode one H5 JPEG and apply a validated raw-frame crop/resize in BGR."""
    buffer = np.asarray(encoded, dtype=np.uint8)
    image = cv2.imdecode(buffer, cv2.IMREAD_COLOR)
    if image is None:
        raise ConversionError(f"failed to decode {camera} JPEG")
    actual_height, actual_width = image.shape[:2]
    expected_shape = (camera_crop.source_height, camera_crop.source_width)
    if (actual_height, actual_width) != expected_shape:
        raise ConversionError(
            f"{camera} image is {actual_width}x{actual_height}, but crop config expects "
            f"{camera_crop.source_width}x{camera_crop.source_height}"
        )
    top, left, height, width = camera_crop.rectangle
    crop = image[top : top + height, left : left + width]
    if crop.size == 0:
        raise ConversionError(
            f"{camera} crop {(top, left, height, width)} is empty for image {image.shape}"
        )
    return cv2.resize(crop, IMAGE_SIZE, interpolation=cv2.INTER_AREA).astype(np.uint8)


def validate_crop_provenance(
    data_dir: Path,
    crop_config: dict[str, Any],
    camera_crops: dict[str, CameraCrop],
) -> EpisodeSource:
    """Require the crop's reference frame to belong to this recording directory."""
    value = crop_config["source"]
    source = EpisodeSource(
        episode=value["episode"],
        episode_dir=data_dir / value["episode"],
        h5_path=data_dir / value["episode"] / value["h5_file"],
        alignment=value["alignment"],
    )
    if not source.h5_path.is_file():
        raise ConversionError(f"crop source H5 not found: {source.h5_path}")
    summary = inspect_h5_source(source)
    if summary.frame_count != value["frame_count"]:
        raise ConversionError(
            f"crop source.frame_count is {value['frame_count']}, but "
            f"{source.h5_path.name} has {summary.frame_count} frames"
        )
    missing_cameras = [camera for camera in CAMERAS if camera not in summary.cameras]
    if missing_cameras:
        raise ConversionError(
            f"crop source is missing cameras: {', '.join(missing_cameras)}"
        )
    frame_index = value["frame"] - 1
    with h5py.File(source.h5_path, "r") as hf:
        for camera in CAMERAS:
            decode_policy_image(
                hf[f"cameras/{camera}/color/data"][frame_index],
                camera,
                camera_crops[camera],
            )
    return source


def observation_from_h5(
    hf: h5py.File,
    frame_index: int,
    camera_crops: dict[str, CameraCrop],
    *,
    episode: str = "H5 episode",
) -> dict[str, np.ndarray]:
    """Build one observation directly from the recorded ``dc.armOut`` pose."""
    tcp_position_m = np.asarray(
        hf["joints/state/end/position"][frame_index], dtype=np.float64
    ).reshape(3)
    tcp_rpy_rad = quaternion_wxyz_to_rpy(
        np.asarray(hf["joints/state/end/orientation"][frame_index], dtype=np.float64)
    )
    gripper = float(
        np.asarray(hf["joints/state/effector/position"][frame_index]).reshape(-1)[0]
    )
    if not math.isfinite(gripper):
        raise ConversionError(
            f"{episode}: non-finite state gripper value at frame "
            f"{frame_index + 1}"
        )
    state = np.concatenate(
        (
            np.asarray([gripper], dtype=np.float64),
            tcp_position_m,
            tcp_rpy_rad,
        )
    ).astype(np.float32)[None, :]
    observation: dict[str, np.ndarray] = {"state": state}
    for camera in CAMERAS:
        dataset = f"cameras/{camera}/color/data"
        observation[camera] = decode_policy_image(
            hf[dataset][frame_index], camera, camera_crops[camera]
        )[None, ...]
    return observation


def gripper_command_to_policy_action(value: float) -> float:
    """H5/SHM uses 0=open, 1=close; policy uses +1=open, -1=close."""
    command = float(value)
    if not math.isfinite(command):
        raise ConversionError("gripper command contains a non-finite value")
    return 1.0 if command < GRIPPER_CLOSE_THRESHOLD else -1.0


def resample_indices(
    timestamps_ns: np.ndarray,
    hz: float,
    end_index: int,
) -> list[int]:
    """Select nearest absolute-period endpoints and retain exact terminal."""
    timestamps = np.asarray(timestamps_ns, dtype=np.int64).reshape(-1)
    if not (0 < end_index < len(timestamps)):
        raise ConversionError(
            f"terminal frame index must be in 1..{len(timestamps)-1}, got {end_index}"
        )
    if hz <= 0:
        raise ConversionError(f"demo Hz must be positive, got {hz}")
    start_ns = int(timestamps[0])
    end_ns = int(timestamps[end_index])
    period_ns = 1e9 / float(hz)
    target_count = int(math.floor((end_ns - start_ns) / period_ns)) + 1
    targets = [
        start_ns + sample_number * period_ns
        for sample_number in range(target_count)
    ]
    result: list[int] = []
    for target in targets:
        right = int(np.searchsorted(timestamps[: end_index + 1], target))
        right = min(right, end_index)
        left = max(0, right - 1)
        index = (
            left
            if abs(int(timestamps[left]) - target)
            <= abs(int(timestamps[right]) - target)
            else right
        )
        if not result or result[-1] != index:
            result.append(index)
    if not result or result[0] != 0:
        result.insert(0, 0)
    if result[-1] != end_index:
        result.append(end_index)
    return result


def aligned_row_indices(
    timestamps_ns: np.ndarray,
    hz: float,
    end_index: int,
) -> tuple[list[int], dict[str, Any]]:
    """Select timestamp-nearest RL endpoints from a faster aligned H5."""
    timestamps = np.asarray(timestamps_ns, dtype=np.int64).reshape(-1)
    if not (0 < end_index < len(timestamps)):
        raise ConversionError(
            f"terminal frame index must be in 1..{len(timestamps)-1}, got {end_index}"
        )
    if hz <= 0.0:
        raise ConversionError(f"demo Hz must be positive, got {hz}")
    delta_s = np.diff(timestamps[: end_index + 1]).astype(np.float64) * 1e-9
    if len(delta_s) == 0 or not np.all(np.isfinite(delta_s)) or np.any(delta_s <= 0.0):
        raise ConversionError("demo timestamps must be finite and strictly increasing")
    source_median_hz = 1.0 / float(np.median(delta_s))
    if float(hz) > source_median_hz * 1.05:
        raise ConversionError(
            f"requested Demo cadence {hz:.3f} Hz exceeds source cadence "
            f"{source_median_hz:.3f} Hz; timestamp endpoint selection does "
            "not synthesize observations"
        )
    indices = resample_indices(timestamps, hz, end_index)
    selected_timestamps = timestamps[indices]
    selected_delta_s = (
        np.diff(selected_timestamps).astype(np.float64) * 1e-9
    )
    source_frame_gaps = np.diff(np.asarray(indices, dtype=np.int64))
    if (
        len(indices) < 2
        or len(selected_delta_s) != len(indices) - 1
        or np.any(selected_delta_s <= 0.0)
        or np.any(source_frame_gaps <= 0)
    ):
        raise ConversionError(
            "timestamp endpoint selection did not produce strictly increasing "
            "RL transitions"
        )
    selected_duration_ms = selected_delta_s * 1000.0
    return indices, {
        "requested_hz": float(hz),
        "target_period_ms": float(1000.0 / hz),
        "source_median_hz": source_median_hz,
        "source_median_period_ms": float(np.median(delta_s) * 1000.0),
        "source_min_period_ms": float(np.min(delta_s) * 1000.0),
        "source_max_period_ms": float(np.max(delta_s) * 1000.0),
        "raw_source_rows_through_terminal": int(end_index + 1),
        "raw_source_adjacent_transitions": int(end_index),
        "selected_rows": int(len(indices)),
        "selected_endpoint_transitions": int(len(indices) - 1),
        "selected_source_frame_gap": {
            "min": int(np.min(source_frame_gaps)),
            "median": float(np.median(source_frame_gaps)),
            "max": int(np.max(source_frame_gaps)),
        },
        "selected_transition_duration_ms": {
            "min": float(np.min(selected_duration_ms)),
            "median": float(np.median(selected_duration_ms)),
            "max": float(np.max(selected_duration_ms)),
        },
        "terminal_source_frame": int(end_index + 1),
        "terminal_exactly_retained": bool(indices[-1] == end_index),
        "row_selection": (
            "nearest H5 timestamp to absolute RL-period targets; exact "
            "terminal stage-start frame appended when needed"
        ),
    }


def adjacent_retimed_indices(
    timestamps_ns: np.ndarray,
    hz: float,
    end_index: int,
) -> tuple[list[int], dict[str, Any]]:
    """Retain all source rows through terminal and assign a logical cadence."""
    timestamps = np.asarray(timestamps_ns, dtype=np.int64).reshape(-1)
    if not (0 < end_index < len(timestamps)):
        raise ConversionError(
            f"terminal frame index must be in 1..{len(timestamps)-1}, got {end_index}"
        )
    if not math.isfinite(hz) or hz <= 0.0:
        raise ConversionError(f"demo Hz must be positive and finite, got {hz}")
    source_delta_s = (
        np.diff(timestamps[: end_index + 1]).astype(np.float64) * 1e-9
    )
    if (
        len(source_delta_s) == 0
        or not np.all(np.isfinite(source_delta_s))
        or np.any(source_delta_s <= 0.0)
    ):
        raise ConversionError("demo timestamps must be finite and strictly increasing")

    indices = list(range(end_index + 1))
    period_s = 1.0 / float(hz)
    return indices, {
        "requested_hz": float(hz),
        "transition_period_s": period_s,
        "target_period_ms": period_s * 1000.0,
        "timing_semantics": TIMING_SEMANTICS,
        "source_timestamps_role": "provenance_only",
        "source_median_hz": 1.0 / float(np.median(source_delta_s)),
        "source_median_period_ms": float(np.median(source_delta_s) * 1000.0),
        "source_min_period_ms": float(np.min(source_delta_s) * 1000.0),
        "source_max_period_ms": float(np.max(source_delta_s) * 1000.0),
        "raw_source_rows_through_terminal": int(end_index + 1),
        "raw_source_adjacent_transitions": int(end_index),
        "retained_adjacent_transitions": int(end_index),
        "terminal_source_frame": int(end_index + 1),
        "terminal_exactly_retained": True,
        "row_selection": "all adjacent source rows through the exact terminal frame",
    }


def build_demo_transitions(
    hf: h5py.File,
    episode: AnnotatedEpisode,
    camera_crops: dict[str, CameraCrop],
    *,
    hz: float,
    terminal_stage: str,
) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """Build one EEF episode from adjacent absolute ``dc.armIn`` commands."""
    _validate_generator_contract()
    validate_required_h5_datasets(hf, episode)
    if terminal_stage not in episode.ranges:
        raise ConversionError(
            f"{episode.source.episode}: terminal stage {terminal_stage!r} "
            f"is not present; available={tuple(episode.ranges)}"
        )
    timestamps = np.asarray(hf["timestamp"][:], dtype=np.int64)
    terminal_index = episode.ranges[terminal_stage][0] - 1
    indices, timing_stats = adjacent_retimed_indices(
        timestamps, hz, terminal_index
    )
    transition_period_s = 1.0 / float(hz)
    command_position = np.asarray(
        hf["joints/action/end/position"][: terminal_index + 1], dtype=np.float64
    )
    command_orientation = np.asarray(
        hf["joints/action/end/orientation"][: terminal_index + 1], dtype=np.float64
    )
    observations = [
        observation_from_h5(
            hf,
            index,
            camera_crops,
            episode=episode.source.episode,
        )
        for index in indices
    ]
    gripper_command = np.asarray(
        hf["joints/action/effector/position"][:, 0], dtype=np.float64
    )
    stage_start_indices = {
        stage: stage_range[0] - 1
        for stage, stage_range in episode.ranges.items()
    }

    transitions: list[dict[str, Any]] = []
    for step in range(len(indices) - 1):
        current_index = indices[step]
        next_index = indices[step + 1]
        action = np.zeros((ACTION_DIM,), dtype=np.float32)
        translation_delta_base = (
            command_position[next_index] - command_position[current_index]
        )
        current_command_rotation = quaternion_wxyz_to_matrix(
            command_orientation[current_index]
        )
        translation_delta_eef = (
            current_command_rotation.T @ translation_delta_base
        )
        source_context = (
            f"{episode.source.episode} source frames "
            f"{current_index + 1}->{next_index + 1}"
        )
        normalized_translation = _encode_bounded_cartesian_delta(
            translation_delta_eef,
            EE_TRANSLATION_MAX_NORM_M,
            quantity="translation",
            context=source_context,
        )
        action[:3] = normalized_translation.astype(np.float32)
        rotation_delta_eef = eef_relative_rotation_vector_wxyz(
            command_orientation[current_index], command_orientation[next_index]
        )
        action[3:6] = rotation_vector_to_policy_action(
            rotation_delta_eef,
            context=source_context,
        )
        action[6] = gripper_command_to_policy_action(gripper_command[next_index])
        final = step == len(indices) - 2
        stage_events = [
            stage
            for stage, start_index in stage_start_indices.items()
            if current_index < start_index <= next_index
        ]
        transitions.append(
            {
                "observations": observations[step],
                "actions": action,
                "next_observations": observations[step + 1],
                "rewards": float(1.0 if final else 0.0),
                "masks": float(0.0 if final else 1.0),
                "dones": bool(final),
                "grasp_penalty": 0.0,
                "infos": {
                    "succeed": bool(final),
                    "source_episode": episode.source.episode,
                    "source_alignment": episode.source.alignment,
                    "source_frame": int(current_index + 1),
                    "next_source_frame": int(next_index + 1),
                    "source_timestamp_ns": int(timestamps[current_index]),
                    "next_source_timestamp_ns": int(
                        timestamps[next_index]
                    ),
                    "transition_duration_s": transition_period_s,
                    "logical_timestamp_s": step * transition_period_s,
                    "next_logical_timestamp_s": (
                        (step + 1) * transition_period_s
                    ),
                    "source_frame_gap": int(next_index - current_index),
                    "conversion_hz": float(hz),
                    "action_mode": "cartesian_armIn_command_eef_delta_rotvec",
                    "action_contract_version": ACTION_CONTRACT_VERSION,
                    "cartesian_action_frame": BOTTLE_CARTESIAN_ACTION_FRAME,
                    "cartesian_action_normalization": (
                        CARTESIAN_ACTION_NORMALIZATION
                    ),
                    "action_reference": (
                        "EEF/body transform between adjacent absolute "
                        "joints/action/end dc.armIn commands"
                    ),
                    "translation_max_norm_m": float(
                        EE_TRANSLATION_MAX_NORM_M
                    ),
                    "translation_delta_eef_m": translation_delta_eef.astype(
                        np.float32
                    ),
                    "translation_delta_base_m": translation_delta_base.astype(
                        np.float32
                    ),
                    "translation_delta_norm_m": float(
                        np.linalg.norm(translation_delta_eef)
                    ),
                    "rotation_max_norm_rad": float(
                        EE_ROTATION_MAX_NORM_RAD
                    ),
                    "rotation_delta_eef_rotvec_rad": (
                        rotation_delta_eef.astype(np.float32)
                    ),
                    "rotation_delta_norm_rad": float(
                        np.linalg.norm(rotation_delta_eef)
                    ),
                    "rotation_frame": BOTTLE_CARTESIAN_ACTION_FRAME,
                    "observation_source": "raw joints/state/end recorded dc.armOut",
                    "stage_events": stage_events,
                },
            }
        )
    converted_translation_steps = np.asarray(
        [
            np.linalg.norm(
                decode_cartesian_action(
                    row["actions"][:3],
                    EE_TRANSLATION_MAX_NORM_M,
                    CARTESIAN_ACTION_NORMALIZATION,
                )
            )
            for row in transitions
        ],
        dtype=np.float64,
    )
    raw_translation_steps = np.linalg.norm(np.diff(command_position, axis=0), axis=1)
    command_stats = {
        "timing": timing_stats,
        "source_adjacent_transitions": int(terminal_index),
        "raw_source_adjacent_transitions": int(terminal_index),
        "retained_adjacent_transitions": int(len(indices) - 1),
        "dropped_transitions": 0,
        "observation_source": "raw dc.armOut Cartesian pose; no interpolation",
        "action_source": (
            "EEF/body transforms between adjacent absolute dc.armIn commands"
        ),
        "cartesian_action_frame": BOTTLE_CARTESIAN_ACTION_FRAME,
        "cartesian_action_normalization": CARTESIAN_ACTION_NORMALIZATION,
        "terminal_stage": terminal_stage,
        "terminal_source_frame": int(terminal_index + 1),
        "translation_max_norm_m": float(
            EE_TRANSLATION_MAX_NORM_M
        ),
        "rotation_max_norm_rad": float(
            EE_ROTATION_MAX_NORM_RAD
        ),
        "raw_command_translation_step_mm": _step_summary(
            raw_translation_steps, scale=1000.0
        ),
        "converted_translation_step_mm": _step_summary(
        converted_translation_steps, scale=1000.0
        ),
    }
    return transitions, command_stats


def _sample_inclusive_range(start_1: int, end_1: int, stride: int) -> list[int]:
    start = start_1 - 1
    end = end_1 - 1
    result = list(range(start, end + 1, max(1, stride)))
    if not result or result[-1] != end:
        result.append(end)
    return result


def collect_classifier_refs(
    episodes: Iterable[AnnotatedEpisode],
    *,
    stages: Iterable[str],
    classifier_hz: float,
    boundary_gap_seconds: float,
    negative_ratio: float,
    seed: int,
) -> tuple[list[SampleRef], dict[str, dict[str, int]]]:
    """Select positive windows and unambiguous pre-stage negative frames."""
    stage_names = tuple(dict.fromkeys(stages))
    if not stage_names:
        raise ConversionError("at least one classifier stage is required")
    if classifier_hz <= 0:
        raise ConversionError("classifier_hz must be positive")
    if boundary_gap_seconds < 0:
        raise ConversionError("boundary_gap_seconds must be non-negative")
    if negative_ratio < 0:
        raise ConversionError("negative_ratio must be non-negative")

    positives: dict[str, list[SampleRef]] = {stage: [] for stage in stage_names}
    negatives: dict[str, list[SampleRef]] = {stage: [] for stage in stage_names}
    for episode in episodes:
        missing_stages = [
            stage for stage in stage_names if stage not in episode.ranges
        ]
        if missing_stages:
            raise ConversionError(
                f"{episode.source.episode}: classifier stages "
                f"{missing_stages!r} are missing; "
                f"available={tuple(episode.ranges)}"
            )
        stride = max(1, int(round(episode.summary.fps / classifier_hz)))
        gap = int(math.ceil(episode.summary.fps * boundary_gap_seconds))
        for stage in stage_names:
            start, end = episode.ranges[stage]
            positives[stage].extend(
                SampleRef(episode.source.episode, stage, "success", index)
                for index in _sample_inclusive_range(start, end, stride)
            )
            # start is 1-based.  Frames immediately before it are ignored as an
            # ambiguous boundary; earlier frames are clear stage negatives.
            failure_stop_exclusive = max(0, (start - 1) - gap)
            negatives[stage].extend(
                SampleRef(episode.source.episode, stage, "failure", index)
                for index in range(0, failure_stop_exclusive, stride)
            )

    rng = random.Random(seed)
    selected: list[SampleRef] = []
    counts: dict[str, dict[str, int]] = {}
    for stage in stage_names:
        stage_positive = positives[stage]
        stage_negative = negatives[stage]
        rng.shuffle(stage_negative)
        max_negative = int(math.ceil(len(stage_positive) * negative_ratio))
        if negative_ratio == 0:
            stage_negative = []
        elif len(stage_negative) > max_negative:
            stage_negative = stage_negative[:max_negative]
        selected.extend(stage_positive)
        selected.extend(stage_negative)
        counts[stage] = {
            "success": len(stage_positive),
            "failure": len(stage_negative),
        }
    selected.sort(key=lambda ref: (ref.episode, ref.stage, ref.label, ref.frame_index))
    return selected, counts


def classifier_transition(
    observation: dict[str, np.ndarray], ref: SampleRef, episode: AnnotatedEpisode
) -> dict[str, Any]:
    label = ref.label == "success"
    return {
        "observations": observation,
        "actions": np.zeros((ACTION_DIM,), dtype=np.float32),
        "next_observations": observation,
        "rewards": float(label),
        "masks": float(0.0 if label else 1.0),
        "dones": bool(label),
        "grasp_penalty": 0.0,
        "infos": {
            "human_classifier_label": ref.label,
            "classifier_stage": ref.stage,
            "source_episode": ref.episode,
            "source_alignment": episode.source.alignment,
            "source_h5": episode.source.h5_path.name,
            "source_frame": int(ref.frame_index + 1),
            "frame_index_base": 1,
            "offline_annotation": True,
        },
    }


def dump_pickle(path: Path, value: Any) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("wb") as stream:
        pickle.dump(value, stream, protocol=pickle.HIGHEST_PROTOCOL)


def _file_sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _convert_dataset_in_place(
    episodes: list[AnnotatedEpisode],
    output_dir: Path,
    *,
    crop_config: dict[str, Any],
    crop_config_file: Path | None = None,
    demo_hz: float = DEMO_HZ,
    classifier_hz: float = CLASSIFIER_HZ,
    boundary_gap_seconds: float = 0.25,
    negative_ratio: float = 3.0,
    seed: int = 0,
    reward_action: str | None = DEFAULT_REWARD_ACTION,
    feedback_repair: str = DEFAULT_FEEDBACK_REPAIR,
    write_demo: bool = True,
    write_classifier: bool = True,
    _published_output_dir: Path | None = None,
) -> dict[str, Any]:
    """Write a complete conversion into one private staging directory."""
    camera_crops, classifier_camera = validate_crop_config(crop_config)
    resolved_reward_action, reward_stage = resolve_reward_action(
        episodes, reward_action
    )
    action_definitions = common_action_definitions(episodes)
    if feedback_repair not in FEEDBACK_REPAIR_MODES:
        raise ConversionError(
            f"feedback repair must be one of {FEEDBACK_REPAIR_MODES}, "
            f"got {feedback_repair!r}"
        )
    if feedback_repair != "none":
        raise ConversionError(
            "EEF command-increment demos require raw dc.armOut observations; "
            "--demo-feedback-repair must be none"
        )
    if output_dir.exists() and any(output_dir.iterdir()):
        raise FileExistsError(f"output directory is not empty: {output_dir}")
    output_dir.mkdir(parents=True, exist_ok=True)

    refs: list[SampleRef] = []
    classifier_counts = {reward_stage: {"success": 0, "failure": 0}}
    if write_classifier:
        refs, classifier_counts = collect_classifier_refs(
            episodes,
            stages=(reward_stage,),
            classifier_hz=classifier_hz,
            boundary_gap_seconds=boundary_gap_seconds,
            negative_ratio=negative_ratio,
            seed=seed,
        )
    refs_by_episode: dict[str, list[SampleRef]] = defaultdict(list)
    for ref in refs:
        refs_by_episode[ref.episode].append(ref)

    manifest_episodes = []
    demo_transitions_total = 0
    source_adjacent_transitions_total = 0
    retained_adjacent_transitions_total = 0
    dropped_demo_transitions_total = 0
    for number, episode in enumerate(episodes, start=1):
        name = episode.source.episode
        print(f"[{number}/{len(episodes)}] {name} ({episode.source.alignment})")
        episode_row: dict[str, Any] = {
            "episode": name,
            "source_h5": str(episode.source.h5_path),
            "source_alignment": episode.source.alignment,
            "source_frames": episode.summary.frame_count,
            "ranges": {
                stage: {"start_frame": value[0], "end_frame": value[1]}
                for stage, value in episode.ranges.items()
            },
        }
        with h5py.File(episode.source.h5_path, "r") as hf:
            validate_required_h5_datasets(hf, episode)
            if write_demo:
                transitions, command_stats = build_demo_transitions(
                    hf,
                    episode,
                    camera_crops,
                    hz=demo_hz,
                    terminal_stage=reward_stage,
                )
                demo_path = output_dir / "demo" / f"{name}_demo.pkl"
                dump_pickle(demo_path, transitions)
                demo_transitions_total += len(transitions)
                source_adjacent_transitions_total += command_stats[
                    "source_adjacent_transitions"
                ]
                retained_adjacent_transitions_total += command_stats[
                    "retained_adjacent_transitions"
                ]
                dropped_demo_transitions_total += command_stats[
                    "dropped_transitions"
                ]
                episode_row["demo"] = {
                    "path": str(demo_path.relative_to(output_dir)),
                    "transitions": len(transitions),
                    "terminal_action": resolved_reward_action,
                    "terminal_stage": reward_stage,
                    "terminal_source_frame": episode.ranges[reward_stage][0],
                    "command_delta_stats": command_stats,
                }
                print(f"  demo: {len(transitions)} transitions -> {demo_path.name}")

            if write_classifier:
                cache: dict[int, dict[str, np.ndarray]] = {}
                grouped: dict[tuple[str, str], list[dict[str, Any]]] = defaultdict(list)
                for ref in refs_by_episode.get(name, []):
                    if ref.frame_index not in cache:
                        cache[ref.frame_index] = observation_from_h5(
                            hf,
                            ref.frame_index,
                            camera_crops,
                            episode=episode.source.episode,
                        )
                    grouped[(ref.stage, ref.label)].append(
                        classifier_transition(cache[ref.frame_index], ref, episode)
                    )
                classifier_rows = {}
                for (stage, label), transitions in sorted(grouped.items()):
                    path = (
                        output_dir / "reward_classifier" / stage / label
                        / f"{name}_{stage}_{label}.pkl"
                    )
                    dump_pickle(path, transitions)
                    classifier_rows[f"{stage}_{label}"] = {
                        "path": str(path.relative_to(output_dir)),
                        "samples": len(transitions),
                    }
                episode_row["classifier"] = classifier_rows
                if grouped:
                    print(
                        "  classifier: "
                        + ", ".join(
                            f"{stage}/{label}={len(values)}"
                            for (stage, label), values in sorted(grouped.items())
                        )
                    )
        manifest_episodes.append(episode_row)

    manifest = {
        "schema": MANIFEST_SCHEMA,
        "schema_version": MANIFEST_VERSION,
        "generated_at": dt.datetime.now().astimezone().isoformat(timespec="seconds"),
        "output_dir": str(_published_output_dir or output_dir),
        "config": {
            "action_contract_source": str(_BOTTLE_ACTION_CONTRACT_PATH),
            "action_contract_version": ACTION_CONTRACT_VERSION,
            "cartesian_action_frame": BOTTLE_CARTESIAN_ACTION_FRAME,
            "cartesian_action_normalization": (
                CARTESIAN_ACTION_NORMALIZATION
            ),
            "demo_hz": float(demo_hz),
            "demo_transition_period_s": 1.0 / float(demo_hz),
            "timing_semantics": TIMING_SEMANTICS,
            "source_timestamps_role": "provenance_only",
            "classifier_hz": float(classifier_hz),
            "boundary_gap_seconds": float(boundary_gap_seconds),
            "negative_ratio": float(negative_ratio),
            "seed": int(seed),
            "reward_action": resolved_reward_action,
            "reward_stage": reward_stage,
            "available_actions": [
                {
                    "id": action_id,
                    "stage": stage,
                    "name": name,
                }
                for action_id, stage, name in action_definitions
            ],
            "classifier_camera": classifier_camera,
            "classifier_keys": [classifier_camera],
            "image_size": list(IMAGE_SIZE),
            "image_color_order": "BGR",
            "state_order": [
                "gripper_pose",
                "armOut_x_m",
                "armOut_y_m",
                "armOut_z_m",
                "armOut_rx_rad",
                "armOut_ry_rad",
                "armOut_rz_rad",
            ],
            "action_order": [
                "normalized_dx",
                "normalized_dy",
                "normalized_dz",
                "normalized_drot_x",
                "normalized_drot_y",
                "normalized_drot_z",
                "gripper",
            ],
            "translation_max_norm_m": float(
                EE_TRANSLATION_MAX_NORM_M
            ),
            "translation_normalization": (
                f"{CARTESIAN_ACTION_NORMALIZATION} maps the closed "
                "normalized cube to a "
                "closed Euclidean translation ball"
            ),
            "translation_composition": BOTTLE_TRANSLATION_COMPOSITION,
            "rotation_max_norm_rad": float(EE_ROTATION_MAX_NORM_RAD),
            "physical_delta_validation": (
                "translation and rotation-vector norms are validated before "
                "encoding; over-limit trusted rows fail conversion without "
                "clipping or projection"
            ),
            "observation_source": {
                "cartesian": "joints/state/end recorded dc.armOut",
                "position_units": "m",
                "orientation_input": "wxyz quaternion",
                "orientation_output": "static XYZ RPY radians",
                "interpolation": "none",
            },
            "action_source": {
                "cartesian": "joints/action/end recorded dc.armIn",
                "delta": (
                    "T_delta_eef = inverse(absolute_command[t]) @ "
                    "absolute_command[t+1]"
                ),
                "row_pairing": (
                    "all adjacent source command rows through the exact "
                    "terminal stage-start frame"
                ),
                "gripper": "joints/action/effector/position[t+1]",
            },
            "rotation_representation": "EEF/body rotation vector",
            "rotation_composition": BOTTLE_ROTATION_COMPOSITION,
            "rotation_normalization": (
                f"{CARTESIAN_ACTION_NORMALIZATION} maps the closed "
                "normalized cube to a "
                "closed Euclidean rotation-vector ball"
            ),
            "timing": (
                "all adjacent source transitions are retained; Demo logical "
                f"time advances at {float(demo_hz):g} Hz; source timestamps "
                "are provenance only"
            ),
            "gripper_convention": "H5 0=open/1=close; policy +1=open/-1=close",
            "demo_reward": (
                f"final {reward_stage} success selected by "
                f"{resolved_reward_action}; configured stage starts are "
                "recorded in infos.stage_events"
            ),
        },
        "crop": {
            "source_path": (
                str(crop_config_file.expanduser().resolve())
                if crop_config_file is not None
                else None
            ),
            "classifier_camera": classifier_camera,
            "config": crop_config,
        },
        "counts": {
            "episodes": len(episodes),
            "demo_transitions": demo_transitions_total,
            "source_adjacent_transitions": (
                source_adjacent_transitions_total
            ),
            "raw_source_adjacent_transitions": (
                source_adjacent_transitions_total
            ),
            "retained_adjacent_transitions": (
                retained_adjacent_transitions_total
            ),
            "dropped_demo_transitions": dropped_demo_transitions_total,
            "classifier": classifier_counts,
        },
        "episodes": manifest_episodes,
    }
    manifest_path = output_dir / "manifest.json"
    with manifest_path.open("w", encoding="utf-8") as stream:
        json.dump(manifest, stream, indent=2, ensure_ascii=False)
        stream.write("\n")

    # A small integrity file protects the manifest handed to later training steps.
    checksum_path = output_dir / "manifest.sha256"
    checksum_path.write_text(
        f"{_file_sha256(manifest_path)}  {manifest_path.name}\n", encoding="utf-8"
    )
    return manifest


def _publish_directory_noreplace(source: Path, destination: Path) -> None:
    """Atomically publish one directory without replacing any destination."""
    libc = ctypes.CDLL(None, use_errno=True)
    try:
        renameat2 = libc.renameat2
    except AttributeError as exc:
        raise OSError(
            errno.ENOSYS,
            "atomic no-replace publication requires Linux renameat2",
            str(destination),
        ) from exc
    renameat2.argtypes = (
        ctypes.c_int,
        ctypes.c_char_p,
        ctypes.c_int,
        ctypes.c_char_p,
        ctypes.c_uint,
    )
    renameat2.restype = ctypes.c_int
    at_fdcwd = -100
    rename_noreplace = 1
    result = renameat2(
        at_fdcwd,
        os.fsencode(source),
        at_fdcwd,
        os.fsencode(destination),
        rename_noreplace,
    )
    if result == 0:
        return
    error_number = ctypes.get_errno()
    if error_number in (errno.EEXIST, errno.ENOTEMPTY):
        raise FileExistsError(
            error_number,
            "output path already exists",
            str(destination),
        )
    raise OSError(
        error_number,
        os.strerror(error_number),
        str(destination),
    )


def _cleanup_private_staging(
    staging_dir: Path,
    expected_identity: tuple[int, int],
) -> None:
    """Best-effort cleanup without following or deleting a replacement path."""
    try:
        current_stat = os.lstat(staging_dir)
    except FileNotFoundError:
        return
    if (current_stat.st_dev, current_stat.st_ino) != expected_identity:
        return
    try:
        shutil.rmtree(staging_dir)
    except Exception:  # noqa: BLE001 - cleanup must not mask the original error
        return


def convert_dataset(
    episodes: list[AnnotatedEpisode],
    output_dir: Path,
    *,
    crop_config: dict[str, Any],
    crop_config_file: Path | None = None,
    demo_hz: float = DEMO_HZ,
    classifier_hz: float = CLASSIFIER_HZ,
    boundary_gap_seconds: float = 0.25,
    negative_ratio: float = 3.0,
    seed: int = 0,
    reward_action: str | None = DEFAULT_REWARD_ACTION,
    feedback_repair: str = DEFAULT_FEEDBACK_REPAIR,
    write_demo: bool = True,
    write_classifier: bool = True,
) -> dict[str, Any]:
    """Convert into private staging, then atomically publish the result."""
    _validate_generator_contract()
    output_dir = Path(output_dir)
    if output_dir.exists():
        raise FileExistsError(f"output path already exists: {output_dir}")
    output_dir.parent.mkdir(parents=True, exist_ok=True)
    staging_dir = Path(
        tempfile.mkdtemp(
            prefix=f".{output_dir.name}.staging-",
            dir=output_dir.parent,
        )
    )
    staging_stat = os.lstat(staging_dir)
    staging_identity = (staging_stat.st_dev, staging_stat.st_ino)
    try:
        manifest = _convert_dataset_in_place(
            episodes,
            staging_dir,
            crop_config=crop_config,
            crop_config_file=crop_config_file,
            demo_hz=demo_hz,
            classifier_hz=classifier_hz,
            boundary_gap_seconds=boundary_gap_seconds,
            negative_ratio=negative_ratio,
            seed=seed,
            reward_action=reward_action,
            feedback_repair=feedback_repair,
            write_demo=write_demo,
            write_classifier=write_classifier,
            _published_output_dir=output_dir,
        )
        _publish_directory_noreplace(staging_dir, output_dir)
    except BaseException:
        try:
            _cleanup_private_staging(staging_dir, staging_identity)
        except BaseException:
            pass
        raise
    return manifest


def default_output_dir(data_dir: Path) -> Path:
    stamp = dt.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
    return data_dir / "rl_derived" / stamp


def print_validation(
    data_dir: Path,
    episodes: list[AnnotatedEpisode],
    issues: list[str],
    annotation_name: str,
    crop_path: Path,
    camera_crops: dict[str, CameraCrop],
    classifier_camera: str,
    reward_action: str,
    reward_stage: str,
) -> None:
    expected = _episode_dirs_with_aligned_h5(data_dir)
    print(f"data_dir: {data_dir}")
    print(f"annotation: {annotation_name}")
    crop_text = ", ".join(
        f"{camera}={crop.mode}:{crop.left},{crop.top},{crop.width}x{crop.height}"
        for camera, crop in camera_crops.items()
    )
    print(f"crop_config: {crop_path}")
    print(f"classifier_camera: {classifier_camera}")
    print(f"camera_crops: {crop_text}")
    print(f"episode folders with aligned H5: {len(expected)}")
    print(f"valid annotations: {len(episodes)}")
    definitions = common_action_definitions(episodes)
    print(
        "actions: "
        + ", ".join(
            f"{action_id}={stage} ({name})"
            for action_id, stage, name in definitions
        )
    )
    print(f"reward_action: {reward_action} -> stage={reward_stage}")
    modes: dict[str, int] = defaultdict(int)
    frames = 0
    for episode in episodes:
        modes[episode.source.alignment] += 1
        frames += episode.summary.frame_count
        ranges_text = " ".join(
            f"{stage}={stage_range[0]}-{stage_range[1]}"
            for stage, stage_range in episode.ranges.items()
        )
        print(
            f"  {episode.source.episode}: {episode.source.alignment} "
            f"frames={episode.summary.frame_count} {ranges_text}"
        )
    print(f"source frames: {frames}")
    print("alignment counts: " + ", ".join(f"{k}={v}" for k, v in sorted(modes.items())))
    if issues:
        print(f"issues: {len(issues)}")
        for issue in issues:
            print(f"  - {issue}")


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("data_dir", type=Path, help="date directory containing episode folders")
    parser.add_argument(
        "--annotation-name", default=ANNOTATION_FILENAME,
        help=f"annotation JSON filename (default: {ANNOTATION_FILENAME})",
    )
    parser.add_argument(
        "--crop-config",
        type=Path,
        help=f"shared crop JSON (default: <data_dir>/{CROP_CONFIG_FILENAME})",
    )
    parser.add_argument("--output-dir", type=Path, help="new/empty derived output directory")
    parser.add_argument("--demo-hz", type=float, default=DEMO_HZ)
    parser.add_argument(
        "--demo-feedback-repair",
        choices=FEEDBACK_REPAIR_MODES,
        default=DEFAULT_FEEDBACK_REPAIR,
        help="EEF command-increment demos require raw dc.armOut; use none (default)",
    )
    parser.add_argument(
        "--classifier-hz", type=float, default=CLASSIFIER_HZ,
        help="sample rate within labeled success/failure ranges",
    )
    parser.add_argument(
        "--boundary-gap-seconds", type=float, default=0.25,
        help="ignore this much time immediately before each positive window",
    )
    parser.add_argument(
        "--negative-ratio", type=float, default=3.0,
        help="cap failure samples at this multiple of positive samples per stage",
    )
    parser.add_argument(
        "--reward-action",
        default=DEFAULT_REWARD_ACTION,
        help=(
            "annotation action id used for reward/classifier data and Demo "
            "terminal success; defaults to the last configured annotation action"
        ),
    )
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--validate-only", action="store_true")
    parser.add_argument(
        "--allow-missing-annotations", action="store_true",
        help="convert only valid annotated episodes instead of requiring every episode",
    )
    parser.add_argument("--skip-demo", action="store_true")
    parser.add_argument("--skip-reward-classifier", action="store_true")
    return parser


def main() -> int:
    args = build_arg_parser().parse_args()
    data_dir = args.data_dir.expanduser().resolve()
    try:
        selected_crop_path = (
            args.crop_config.expanduser().resolve()
            if args.crop_config is not None
            else crop_config_path(data_dir)
        )
        if not selected_crop_path.is_file():
            raise ConversionError(
                f"required crop config not found: {selected_crop_path}; "
                f"create it with rl_mark.py first"
            )
        selected_crop_config = load_crop_config(selected_crop_path)
        camera_crops, classifier_camera = validate_crop_config(
            selected_crop_config
        )
        validate_crop_provenance(data_dir, selected_crop_config, camera_crops)
        episodes, issues = discover_annotated_episodes(
            data_dir,
            args.annotation_name,
            require_all=not args.allow_missing_annotations,
        )
        resolved_reward_action, reward_stage = resolve_reward_action(
            episodes, args.reward_action
        )
        for episode in episodes:
            with h5py.File(episode.source.h5_path, "r") as hf:
                validate_required_h5_datasets(hf, episode)
                for camera in CAMERAS:
                    decode_policy_image(
                        hf[f"cameras/{camera}/color/data"][0],
                        camera,
                        camera_crops[camera],
                    )
        print_validation(
            data_dir,
            episodes,
            issues,
            args.annotation_name,
            selected_crop_path,
            camera_crops,
            classifier_camera,
            resolved_reward_action,
            reward_stage,
        )
        if args.validate_only:
            return 0
        if args.skip_demo and args.skip_reward_classifier:
            raise ConversionError("both outputs are disabled")
        output_dir = (
            args.output_dir.expanduser().resolve()
            if args.output_dir is not None
            else default_output_dir(data_dir)
        )
        manifest = convert_dataset(
            episodes,
            output_dir,
            crop_config=selected_crop_config,
            crop_config_file=selected_crop_path,
            demo_hz=args.demo_hz,
            classifier_hz=args.classifier_hz,
            boundary_gap_seconds=args.boundary_gap_seconds,
            negative_ratio=args.negative_ratio,
            seed=args.seed,
            reward_action=resolved_reward_action,
            feedback_repair=args.demo_feedback_repair,
            write_demo=not args.skip_demo,
            write_classifier=not args.skip_reward_classifier,
        )
    except (OSError, ValueError, ConversionError) as exc:
        print(f"ERROR: {exc}")
        return 2
    print("\nConversion complete")
    print(f"output: {manifest['output_dir']}")
    print(f"episodes: {manifest['counts']['episodes']}")
    print(f"demo transitions: {manifest['counts']['demo_transitions']}")
    for stage, counts in manifest["counts"]["classifier"].items():
        print(f"{stage}: success={counts['success']} failure={counts['failure']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
