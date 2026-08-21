#!/usr/bin/env python3
"""Audit and optionally replay one offline demo or online Actor trajectory.

The demo PKL stores normalized command increments, not absolute Cartesian
targets.  This tool reads one absolute ``dc.armIn`` command from the source H5
as an anchor, accumulates every demo action, and compares the reconstructed
trajectory with the original H5 command stream before motion is possible.

Offline audit (the default; no ROS or shared-memory access):

    python replay_rl.py /path/to/rl_derived/<run>/demo --episode 10_58_47

Real replay is deliberately fail-closed and requires both motion flags.  A
demo containing clipped deltas additionally requires ``--allow-lossy``:

    python replay_rl.py /path/to/.../10_58_47_demo.pkl \
        --execute --confirm-motion --allow-lossy

Hardware preparation, ServoL switching, smooth SE(3) handoff, shared-memory
writes, logging, and timestamp scheduling are delegated to the existing
``src/vla/openpi-client/replay_h5_rokae.py`` implementation.

An online ``*_trajectory.pkl`` needs no manifest or H5. It is replayed from
the sampled absolute ``dc.armIn`` commands stored by the Actor. Held-LB VR can
write between 30 Hz Actor samples, so this reproduces the Actor-visible command
sequence, not every higher-rate C++ teleoperation write.


python3 /home/zj/rokae_single/src/reinforcement_learning/replay_rl.py \
 /home/zj/rokae_single/record_data/2026-08-17/rl_derived/2026-08-17_16-39-20/demo/16_18_59_demo.pkl \
  --execute \
  --confirm-motion


"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import pathlib
import pickle
import sys
import threading
from dataclasses import dataclass
from types import ModuleType
from typing import Any, Sequence

import h5py
import numpy as np


ROOT = pathlib.Path(__file__).resolve().parents[2]
H5_REPLAYER_PATH = ROOT / "src/vla/openpi-client/replay_h5_rokae.py"
ROKAE_NORMALIZATION_PATH = (
    ROOT
    / "src/reinforcement_learning/hil-serl/serl_robot_infra"
    / "rokae_env/rokae_action_normalization.py"
)
BOTTLE_ACTION_CONTRACT_PATH = (
    ROOT
    / "src/reinforcement_learning/hil-serl/examples"
    / "experiments/bottle_insertion/action_contract.py"
)
_normalization_spec = importlib.util.spec_from_file_location(
    "_rokae_action_normalization_replay",
    ROKAE_NORMALIZATION_PATH,
)
if _normalization_spec is None or _normalization_spec.loader is None:
    raise ImportError(
        f"cannot load ROKAE action normalization: {ROKAE_NORMALIZATION_PATH}"
    )
_normalization_module = importlib.util.module_from_spec(_normalization_spec)
_normalization_spec.loader.exec_module(_normalization_module)
LINEAR_SCALE_CLIP_V1 = _normalization_module.LINEAR_SCALE_CLIP_V1
SIGNED_RATIONAL_V1 = _normalization_module.SIGNED_RATIONAL_V1
CUBE_TO_BALL_V1 = _normalization_module.CUBE_TO_BALL_V1
SUPPORTED_NORMALIZATIONS = _normalization_module.SUPPORTED_NORMALIZATIONS
decode_cartesian_action = _normalization_module.decode_action
encode_cartesian_delta = _normalization_module.encode_delta
_action_contract_spec = importlib.util.spec_from_file_location(
    "_bottle_action_contract_replay",
    BOTTLE_ACTION_CONTRACT_PATH,
)
if _action_contract_spec is None or _action_contract_spec.loader is None:
    raise ImportError(
        f"cannot load bottle action contract: {BOTTLE_ACTION_CONTRACT_PATH}"
    )
_action_contract_module = importlib.util.module_from_spec(
    _action_contract_spec
)
_action_contract_spec.loader.exec_module(_action_contract_module)
CURRENT_BOTTLE_ACTION_CONTRACT_VERSION = int(
    _action_contract_module.ACTION_CONTRACT_VERSION
)
V8_ACTION_CONTRACT_VERSION = 8
ACTION_CONTRACT_NORMALIZATIONS = {
    4: LINEAR_SCALE_CLIP_V1,
    5: LINEAR_SCALE_CLIP_V1,
    6: SIGNED_RATIONAL_V1,
    7: SIGNED_RATIONAL_V1,
    V8_ACTION_CONTRACT_VERSION: CUBE_TO_BALL_V1,
}
MANIFEST_VERSION = 8
SUPPORTED_MANIFEST_VERSIONS = frozenset((4, 5, 6, 7, MANIFEST_VERSION))
EXPECTED_ACTION_ORDER = [
    "normalized_dx",
    "normalized_dy",
    "normalized_dz",
    "normalized_drot_x",
    "normalized_drot_y",
    "normalized_drot_z",
    "gripper",
]
DEFAULT_HOME_JOINTS_DEG = [0.0, 22.0, 0.0, 97.0, 0.0, 0.0, 0.0]
EXACT_TRANSLATION_TOLERANCE_MM = 0.01
EXACT_ANGULAR_TOLERANCE_DEG = 0.001
V8_TIMING_SEMANTICS = "all_adjacent_source_transitions_retimed"
ONLINE_RECORD_SCHEMA = "rokae_hilserl_online_trajectory"
CURRENT_ONLINE_RECORD_SCHEMA_VERSION = 4
SUPPORTED_ONLINE_RECORD_SCHEMA_VERSIONS = frozenset((3, 4))


class ReplayDataError(RuntimeError):
    """Raised when a demo cannot be reconstructed safely."""


def _parse_exact_integer(value: Any, *, field: str) -> int:
    """Parse a version integer without accepting bools or truncating fractions."""
    if isinstance(value, (bool, np.bool_)):
        raise ReplayDataError(f"{field} must be an exact integer, got {value!r}")
    if isinstance(value, (int, np.integer)):
        return int(value)
    if isinstance(value, (float, np.floating)):
        numeric = float(value)
        if math.isfinite(numeric) and numeric.is_integer():
            return int(numeric)
        raise ReplayDataError(f"{field} must be an exact integer, got {value!r}")
    if isinstance(value, str):
        text = value.strip()
        if text and text.lstrip("+-").isdigit():
            return int(text)
    raise ReplayDataError(f"{field} must be an exact integer, got {value!r}")


def _require_contract_normalization(
    contract_version: int,
    normalization: str,
    *,
    context: str,
) -> str:
    try:
        expected = ACTION_CONTRACT_NORMALIZATIONS[contract_version]
    except KeyError as exc:
        supported = ", ".join(
            str(value) for value in sorted(ACTION_CONTRACT_NORMALIZATIONS)
        )
        raise ReplayDataError(
            f"{context}: unsupported action_contract_version "
            f"{contract_version}; supported versions are {supported}"
        ) from exc
    if normalization != expected:
        raise ReplayDataError(
            f"{context}: action_contract_version {contract_version} requires "
            f"{expected!r}, got {normalization!r}"
        )
    return expected


@dataclass(frozen=True)
class DemoSelection:
    manifest_path: pathlib.Path
    manifest: dict[str, Any]
    episode_entry: dict[str, Any]
    demo_path: pathlib.Path
    source_h5: pathlib.Path

    @property
    def episode(self) -> str:
        return str(self.episode_entry["episode"])


@dataclass(frozen=True)
class ReconstructedDemo:
    selection: DemoSelection
    transitions: list[dict[str, Any]]
    source_indices: np.ndarray
    timestamps_s: np.ndarray
    cart_mm_deg: np.ndarray
    gripper_raw: np.ndarray
    original_cart_mm_deg: np.ndarray
    original_rotations: np.ndarray
    reconstructed_rotations: np.ndarray
    original_gripper_raw: np.ndarray
    translation_clipped_rows: tuple[int, ...]
    rotation_clipped_rows: tuple[int, ...]

    @property
    def steps(self) -> int:
        return int(self.cart_mm_deg.shape[0])

    @property
    def duration_s(self) -> float:
        if self.steps < 2:
            return 0.0
        return float(self.timestamps_s[-1] - self.timestamps_s[0])


@dataclass(frozen=True)
class AuditResult:
    translation_error_mm: np.ndarray
    angular_error_deg: np.ndarray
    gripper_mismatch_rows: tuple[int, ...]

    @property
    def max_translation_error_mm(self) -> float:
        return float(np.max(self.translation_error_mm))

    @property
    def final_translation_error_mm(self) -> float:
        return float(self.translation_error_mm[-1])

    @property
    def max_angular_error_deg(self) -> float:
        return float(np.max(self.angular_error_deg))

    @property
    def final_angular_error_deg(self) -> float:
        return float(self.angular_error_deg[-1])


@dataclass(frozen=True)
class OnlineTrajectory:
    path: pathlib.Path
    episode: str
    record_schema_version: int
    action_contract_version: int
    cartesian_action_frame: str
    cartesian_action_normalization: str
    transitions: list[dict[str, Any]]
    timestamps_s: np.ndarray
    cart_mm_deg: np.ndarray
    gripper_raw: np.ndarray
    control_sources: tuple[str, ...]
    learner_replay_eligible: tuple[bool, ...]
    translation_action_error_mm: np.ndarray
    angular_action_error_deg: np.ndarray
    command_translation_discontinuity_mm: np.ndarray
    command_angular_discontinuity_deg: np.ndarray

    @property
    def steps(self) -> int:
        return int(self.cart_mm_deg.shape[0])

    @property
    def duration_s(self) -> float:
        if self.steps < 2:
            return 0.0
        return float(self.timestamps_s[-1] - self.timestamps_s[0])


def _normalize_quaternion_wxyz(value: np.ndarray) -> np.ndarray:
    quat = np.asarray(value, dtype=np.float64).reshape(4)
    norm = float(np.linalg.norm(quat))
    if not math.isfinite(norm) or norm <= 1e-12:
        raise ReplayDataError(f"invalid H5 quaternion: {quat}")
    return quat / norm


def _quat_wxyz_to_matrix(value: np.ndarray) -> np.ndarray:
    w, x, y, z = _normalize_quaternion_wxyz(value)
    return np.asarray(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
            [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
            [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def _matrix_to_rpy(matrix: np.ndarray) -> np.ndarray:
    """Return static XYZ RPY, matching the ROKAE SDK/replay convention."""
    rotation = np.asarray(matrix, dtype=np.float64).reshape(3, 3)
    r00, r10, r20 = rotation[0, 0], rotation[1, 0], rotation[2, 0]
    r01, r11 = rotation[0, 1], rotation[1, 1]
    r21, r22 = rotation[2, 1], rotation[2, 2]
    pitch = math.atan2(-r20, math.sqrt(r00 * r00 + r10 * r10))
    if abs(pitch) > (math.pi / 2.0 - 1e-12):
        yaw = math.atan2(-r01, r11)
        roll = 0.0
    else:
        roll = math.atan2(r21, r22)
        yaw = math.atan2(r10, r00)
    return np.asarray([roll, pitch, yaw], dtype=np.float64)


def _rpy_deg_to_matrix(value: np.ndarray) -> np.ndarray:
    """Static XYZ RPY degrees to a rotation matrix (Rz @ Ry @ Rx)."""
    roll, pitch, yaw = np.radians(
        np.asarray(value, dtype=np.float64).reshape(3)
    )
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    return np.asarray(
        [
            [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr],
        ],
        dtype=np.float64,
    )


def _rotation_vector_to_matrix(rotation_vector: np.ndarray) -> np.ndarray:
    """Rodrigues exponential map for a spatial/base-frame rotation vector."""
    vector = np.asarray(rotation_vector, dtype=np.float64).reshape(3)
    angle = float(np.linalg.norm(vector))
    if angle < 1e-12:
        # First-order form avoids an unstable normalized axis near zero.
        x, y, z = vector
        skew = np.asarray([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
        return np.eye(3, dtype=np.float64) + skew
    axis = vector / angle
    x, y, z = axis
    skew = np.asarray([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])
    return np.eye(3, dtype=np.float64) + math.sin(angle) * skew + (1.0 - math.cos(angle)) * (skew @ skew)


def _angular_distance_deg(left: np.ndarray, right: np.ndarray) -> float:
    relative = np.asarray(left, dtype=np.float64) @ np.asarray(right, dtype=np.float64).T
    cosine = float(np.clip((np.trace(relative) - 1.0) * 0.5, -1.0, 1.0))
    return math.degrees(math.acos(cosine))


def _find_manifest(input_path: pathlib.Path) -> pathlib.Path:
    start = input_path.parent if input_path.is_file() else input_path
    for directory in (start, start.parent, start.parent.parent):
        candidate = directory / "manifest.json"
        if candidate.is_file():
            return candidate.resolve()
    raise ReplayDataError(
        f"manifest.json not found beside or above demo input: {input_path}"
    )


def _resolve_manifest_path(root: pathlib.Path, value: str) -> pathlib.Path:
    path = pathlib.Path(value).expanduser()
    if not path.is_absolute():
        path = root / path
    return path.resolve()


def resolve_demo_selection(input_value: str, episode: str | None) -> DemoSelection:
    input_path = pathlib.Path(input_value).expanduser().resolve()
    if not input_path.exists():
        raise ReplayDataError(f"demo input does not exist: {input_path}")
    if input_path.is_file() and input_path.suffix != ".pkl":
        raise ReplayDataError(f"expected a *_demo.pkl file, got: {input_path}")

    manifest_path = _find_manifest(input_path)
    with manifest_path.open("r", encoding="utf-8") as handle:
        manifest = json.load(handle)
    if manifest.get("schema") != "rokae_rl_derived_dataset":
        raise ReplayDataError(f"unsupported manifest schema: {manifest.get('schema')!r}")
    schema_version = _parse_exact_integer(
        manifest.get("schema_version", -1),
        field="manifest.schema_version",
    )
    if schema_version not in SUPPORTED_MANIFEST_VERSIONS:
        raise ReplayDataError(
            "replay_rl.py requires manifest schema_version 4 (legacy "
            "base/spatial), 5 (linear EEF/body), or 6 "
            "(signed-rational EEF/body at source cadence), or 7 "
            "(timestamp-selected signed-rational EEF/body), or 8 "
            "(cube-to-ball EEF/body with all adjacent actions and manifest "
            "logical timing), got "
            f"{manifest.get('schema_version')!r}"
        )

    entries = [row for row in manifest.get("episodes", []) if "demo" in row]
    if not entries:
        raise ReplayDataError(f"manifest has no demo episodes: {manifest_path}")
    manifest_root = manifest_path.parent

    selected: dict[str, Any] | None = None
    if input_path.is_file():
        for row in entries:
            candidate = _resolve_manifest_path(manifest_root, row["demo"]["path"])
            if candidate == input_path:
                selected = row
                break
        if selected is None:
            raise ReplayDataError(
                f"demo PKL is not registered in {manifest_path}: {input_path}"
            )
        if episode is not None and str(selected["episode"]) != episode:
            raise ReplayDataError(
                f"--episode={episode} does not match PKL episode {selected['episode']}"
            )
    else:
        if episode is None:
            names = ", ".join(str(row["episode"]) for row in entries[:10])
            suffix = " ..." if len(entries) > 10 else ""
            raise ReplayDataError(
                "a directory contains multiple demos; pass --episode. "
                f"Available: {names}{suffix}"
            )
        normalized_episode = episode
        if normalized_episode.endswith("_demo.pkl"):
            normalized_episode = normalized_episode[: -len("_demo.pkl")]
        selected = next(
            (row for row in entries if str(row["episode"]) == normalized_episode),
            None,
        )
        if selected is None:
            raise ReplayDataError(f"episode {episode!r} is not present in {manifest_path}")

    demo_path = _resolve_manifest_path(manifest_root, selected["demo"]["path"])
    source_h5 = _resolve_manifest_path(manifest_root, selected["source_h5"])
    if not demo_path.is_file():
        raise ReplayDataError(f"demo PKL not found: {demo_path}")
    if not source_h5.is_file():
        raise ReplayDataError(f"source H5 not found: {source_h5}")
    return DemoSelection(
        manifest_path=manifest_path,
        manifest=manifest,
        episode_entry=selected,
        demo_path=demo_path,
        source_h5=source_h5,
    )


def load_demo_transitions(path: pathlib.Path) -> list[dict[str, Any]]:
    """Load both list-in-one-pickle and legacy streamed-dict PKL layouts."""
    objects: list[Any] = []
    with path.open("rb") as handle:
        while True:
            try:
                objects.append(pickle.load(handle))
            except EOFError:
                break
    if not objects:
        raise ReplayDataError(f"empty demo PKL: {path}")
    if len(objects) == 1 and isinstance(objects[0], list):
        transitions = objects[0]
    elif all(isinstance(value, dict) for value in objects):
        transitions = objects
    else:
        raise ReplayDataError(f"unsupported pickle layout in {path}")
    if not transitions or not all(isinstance(value, dict) for value in transitions):
        raise ReplayDataError(f"demo must contain a non-empty list of transitions: {path}")
    return transitions


def is_online_actor_trajectory(transitions: Sequence[dict[str, Any]]) -> bool:
    if not transitions:
        return False
    info = transitions[0].get("infos", {})
    return (
        isinstance(info, dict)
        and info.get("record_schema") == ONLINE_RECORD_SCHEMA
    )


def _finite_vector(value: Any, size: int, *, field: str, row: int) -> np.ndarray:
    vector = np.asarray(value, dtype=np.float64)
    if vector.shape != (size,) or not np.all(np.isfinite(vector)):
        raise ReplayDataError(
            f"online transition {row} {field} must be finite shape ({size},), "
            f"got {vector.shape}"
        )
    return vector


def _online_record_schema_version(info: dict[str, Any], *, row: int) -> int:
    version = _parse_exact_integer(
        info.get("record_schema_version", 3),
        field=f"online transition {row} record_schema_version",
    )
    if version not in SUPPORTED_ONLINE_RECORD_SCHEMA_VERSIONS:
        supported = ", ".join(
            str(value)
            for value in sorted(SUPPORTED_ONLINE_RECORD_SCHEMA_VERSIONS)
        )
        raise ReplayDataError(
            f"online transition {row} has unsupported record_schema_version "
            f"{version}; supported versions are {supported}"
        )
    return version


def _bounded_online_action(
    value: Any, *, field: str, row: int
) -> np.ndarray:
    action = _finite_vector(value, 7, field=field, row=row)
    if np.any(np.abs(action) > 1.0):
        raise ReplayDataError(
            f"online transition {row} {field} exceeds normalized [-1,1]"
        )
    return action


def _online_audit_action(
    row_data: dict[str, Any],
    info: dict[str, Any],
    *,
    row: int,
    record_schema_version: int,
) -> tuple[np.ndarray | None, bool]:
    """Resolve an audit action without inventing an analysis-only label."""
    eligible_value = info.get("learner_replay_eligible", True)
    if record_schema_version >= 4 and not isinstance(
        eligible_value, (bool, np.bool_)
    ):
        raise ReplayDataError(
            f"online transition {row} learner_replay_eligible must be boolean"
        )
    replay_eligible = bool(eligible_value)
    if replay_eligible:
        return (
            _bounded_online_action(
                row_data.get("actions"), field="actions", row=row
            ),
            True,
        )

    if record_schema_version < 4:
        _bounded_online_action(
            row_data.get("actions"), field="actions", row=row
        )
        if not bool(
            info.get("intervention_action_out_of_contract", False)
        ):
            raise ReplayDataError(
                f"online transition {row} is replay-ineligible without "
                "out-of-contract intervention provenance"
            )
        return (
            _finite_vector(
                info.get("intervention_action_unclipped"),
                7,
                field="infos.intervention_action_unclipped",
                row=row,
            ),
            False,
        )

    skip_reason = info.get("skip_replay_reason")
    control_source = info.get("control_source")
    if skip_reason == "intervention_action_out_of_contract":
        if (
            control_source != "human_intervention"
            or info.get("action_label_valid") is not False
            or info.get("intervention_action_out_of_contract") is not True
            or "actions" in row_data
        ):
            raise ReplayDataError(
                f"online transition {row} has invalid actionless human "
                "analysis provenance"
            )
        return None, False

    if skip_reason == "runtime_action_rewrite":
        reasons = info.get("runtime_action_rewrite_reasons")
        if (
            control_source != "policy"
            or info.get("policy_proposal_accepted") is not True
            or not isinstance(reasons, (list, tuple))
            or not reasons
            or not all(
                isinstance(reason, str) and bool(reason) for reason in reasons
            )
        ):
            raise ReplayDataError(
                f"online transition {row} has invalid runtime-rewrite "
                "analysis provenance"
            )
        return (
            _bounded_online_action(
                row_data.get("actions"), field="actions", row=row
            ),
            False,
        )

    raise ReplayDataError(
        f"online transition {row} is replay-ineligible without supported "
        "schema-v4 analysis provenance"
    )


def load_online_actor_trajectory(
    path: pathlib.Path, fallback_frame_hz: float
) -> OnlineTrajectory:
    """Build a sampled command trajectory directly from Actor telemetry."""
    transitions = load_demo_transitions(path)
    if not is_online_actor_trajectory(transitions):
        raise ReplayDataError(f"not an online Actor trajectory: {path}")
    if fallback_frame_hz <= 0.0:
        raise ReplayDataError("fallback frame rate must be positive")

    first_info = transitions[0].get("infos", {})
    episode = str(first_info.get("source_episode", ""))
    record_schema_version = _online_record_schema_version(first_info, row=0)
    action_contract_version = _parse_exact_integer(
        first_info.get("action_contract_version", 4),
        field="online transition 0 action_contract_version",
    )
    cartesian_action_frame = str(
        first_info.get(
            "cartesian_action_frame",
            first_info.get("rotation_frame", "spatial_base"),
        )
    )
    if cartesian_action_frame not in {"spatial_base", "eef_body"}:
        raise ReplayDataError(
            f"online transition 0 has unsupported "
            f"cartesian_action_frame={cartesian_action_frame!r}"
        )
    cartesian_action_normalization = str(
        first_info.get(
            "cartesian_action_normalization",
            LINEAR_SCALE_CLIP_V1,
        )
    )
    if (
        cartesian_action_normalization
        not in SUPPORTED_NORMALIZATIONS
    ):
        raise ReplayDataError(
            "online transition 0 has unsupported Cartesian action "
            f"normalization={cartesian_action_normalization!r}"
        )
    required_normalization = _require_contract_normalization(
        action_contract_version,
        cartesian_action_normalization,
        context="online transition 0",
    )
    first_trace = first_info.get("action_trace", {})
    first_command = _finite_vector(
        first_trace.get("cartesian_command_before_mm_deg"),
        6,
        field="action_trace.cartesian_command_before_mm_deg",
        row=0,
    )
    first_gripper = float(first_trace.get("gripper_command_before_raw", math.nan))
    if not math.isfinite(first_gripper):
        raise ReplayDataError(
            "online transition 0 has invalid gripper_command_before_raw"
        )

    commands = [first_command]
    grippers = [first_gripper]
    monotonic_ns = []
    control_sources: list[str] = []
    learner_replay_eligible: list[bool] = []
    translation_action_error: list[float] = []
    angular_action_error: list[float] = []
    translation_discontinuity: list[float] = []
    angular_discontinuity: list[float] = []
    previous_after = first_command

    for row_index, row in enumerate(transitions):
        info = row.get("infos", {})
        if info.get("record_schema") != ONLINE_RECORD_SCHEMA:
            raise ReplayDataError(
                f"online transition {row_index} mixes record schemas"
            )
        if str(info.get("source_episode", "")) != episode:
            raise ReplayDataError(
                f"online transition {row_index} belongs to a different episode"
            )
        row_contract_version = _parse_exact_integer(
            info.get("action_contract_version", 4),
            field=(
                f"online transition {row_index} action_contract_version"
            ),
        )
        if row_contract_version != action_contract_version:
            raise ReplayDataError(
                f"online transition {row_index} mixes action contract "
                f"v{row_contract_version} with v{action_contract_version}"
            )
        row_normalization = str(
            info.get(
                "cartesian_action_normalization",
                LINEAR_SCALE_CLIP_V1,
            )
        )
        if row_normalization != cartesian_action_normalization:
            raise ReplayDataError(
                f"online transition {row_index} mixes normalization "
                f"{row_normalization!r} with "
                f"{cartesian_action_normalization!r}"
            )
        row_record_schema_version = _online_record_schema_version(
            info, row=row_index
        )
        if row_record_schema_version != record_schema_version:
            raise ReplayDataError(
                f"online transition {row_index} mixes record schema v"
                f"{row_record_schema_version} with v{record_schema_version}"
            )
        audit_action, replay_eligible = _online_audit_action(
            row,
            info,
            row=row_index,
            record_schema_version=record_schema_version,
        )
        trace = info.get("action_trace", {})
        before = _finite_vector(
            trace.get("cartesian_command_before_mm_deg"),
            6,
            field="action_trace.cartesian_command_before_mm_deg",
            row=row_index,
        )
        after = _finite_vector(
            trace.get("cartesian_command_after_mm_deg"),
            6,
            field="action_trace.cartesian_command_after_mm_deg",
            row=row_index,
        )
        gripper_after = float(
            trace.get("gripper_command_after_raw", math.nan)
        )
        if not math.isfinite(gripper_after):
            raise ReplayDataError(
                f"online transition {row_index} has invalid "
                "gripper_command_after_raw"
            )
        if required_normalization == CUBE_TO_BALL_V1:
            translation_value = info.get("translation_max_norm_m")
            if isinstance(translation_value, (bool, np.bool_)):
                raise ReplayDataError(
                    f"online transition {row_index} has invalid "
                    "translation maximum"
                )
            translation_array = np.asarray(
                translation_value, dtype=np.float64
            )
            if translation_array.ndim != 0:
                raise ReplayDataError(
                    f"online transition {row_index} translation maximum "
                    "must be scalar"
                )
            translation_scale: np.ndarray | float = float(
                translation_array
            )
            rotation_scale = float(
                info.get("rotation_max_norm_rad", math.nan)
            )
            if (
                not math.isfinite(translation_scale)
                or translation_scale <= 0.0
                or not math.isfinite(rotation_scale)
                or rotation_scale <= 0.0
            ):
                raise ReplayDataError(
                    f"online transition {row_index} action_contract_version "
                    f"{V8_ACTION_CONTRACT_VERSION} has invalid Cartesian "
                    "maximum"
                )
        else:
            translation_scale = _finite_vector(
                info.get("ee_delta_scale_m"),
                3,
                field="infos.ee_delta_scale_m",
                row=row_index,
            )
            rotation_scale = float(
                info.get("ee_rotation_delta_scale_rad", math.nan)
            )
            if not math.isfinite(rotation_scale) or rotation_scale <= 0.0:
                raise ReplayDataError(
                    f"online transition {row_index} has invalid rotation "
                    "scale"
                )

        before_rotation = _rpy_deg_to_matrix(before[3:])
        action_frame = str(
            info.get(
                "cartesian_action_frame",
                info.get("rotation_frame", "spatial_base"),
            )
        )
        if action_frame != cartesian_action_frame:
            raise ReplayDataError(
                f"online transition {row_index} mixes Cartesian action "
                f"frame {action_frame!r} with "
                f"{cartesian_action_frame!r}"
            )
        after_rotation = _rpy_deg_to_matrix(after[3:])
        if audit_action is None:
            translation_action_error.append(math.nan)
            angular_action_error.append(math.nan)
        else:
            try:
                translation_delta_m = decode_cartesian_action(
                    audit_action[:3],
                    translation_scale,
                    cartesian_action_normalization,
                )
                rotation_delta_vector = decode_cartesian_action(
                    audit_action[3:6],
                    rotation_scale,
                    cartesian_action_normalization,
                )
            except ValueError as exc:
                raise ReplayDataError(
                    f"online transition {row_index} cannot decode Cartesian "
                    f"action: {exc}"
                ) from exc
            if required_normalization == CUBE_TO_BALL_V1:
                translation_norm = float(np.linalg.norm(translation_delta_m))
                rotation_norm = float(np.linalg.norm(rotation_delta_vector))
                if translation_norm > math.nextafter(
                    float(translation_scale), math.inf
                ):
                    raise ReplayDataError(
                        f"online transition {row_index} decoded translation "
                        f"norm {translation_norm} exceeds {translation_scale}"
                    )
                if rotation_norm > math.nextafter(rotation_scale, math.inf):
                    raise ReplayDataError(
                        f"online transition {row_index} decoded rotation norm "
                        f"{rotation_norm} exceeds {rotation_scale}"
                    )
            translation_delta = translation_delta_m * 1000.0
            rotation_delta = _rotation_vector_to_matrix(
                rotation_delta_vector
            )
            if action_frame == "eef_body":
                predicted_position = (
                    before[:3] + before_rotation @ translation_delta
                )
                predicted_rotation = before_rotation @ rotation_delta
            elif action_frame == "spatial_base":
                predicted_position = before[:3] + translation_delta
                predicted_rotation = rotation_delta @ before_rotation
            else:
                raise ReplayDataError(
                    f"online transition {row_index} has unsupported "
                    f"cartesian_action_frame={action_frame!r}"
                )
            translation_action_error.append(
                float(np.linalg.norm(predicted_position - after[:3]))
            )
            angular_action_error.append(
                _angular_distance_deg(predicted_rotation, after_rotation)
            )
        if row_index > 0:
            translation_discontinuity.append(
                float(np.linalg.norm(before[:3] - previous_after[:3]))
            )
            angular_discontinuity.append(
                _angular_distance_deg(
                    _rpy_deg_to_matrix(before[3:]),
                    _rpy_deg_to_matrix(previous_after[3:]),
                )
            )
        previous_after = after
        commands.append(after)
        grippers.append(gripper_after)
        control_sources.append(str(info.get("control_source", "unknown")))
        learner_replay_eligible.append(replay_eligible)
        monotonic_value = int(info.get("monotonic_time_ns", 0))
        monotonic_ns.append(monotonic_value)

    period_s = 1.0 / fallback_frame_hz
    if monotonic_ns and all(value > 0 for value in monotonic_ns):
        after_times = np.asarray(monotonic_ns, dtype=np.float64) * 1e-9
        if len(after_times) == 1 or np.all(np.diff(after_times) > 0.0):
            timestamps = np.concatenate(
                ([after_times[0] - period_s], after_times)
            )
            timestamps -= timestamps[0]
        else:
            timestamps = np.arange(len(commands), dtype=np.float64) * period_s
    else:
        timestamps = np.arange(len(commands), dtype=np.float64) * period_s

    return OnlineTrajectory(
        path=path,
        episode=episode,
        record_schema_version=record_schema_version,
        action_contract_version=action_contract_version,
        cartesian_action_frame=cartesian_action_frame,
        cartesian_action_normalization=(
            cartesian_action_normalization
        ),
        transitions=transitions,
        timestamps_s=timestamps,
        cart_mm_deg=np.asarray(commands, dtype=np.float64),
        gripper_raw=np.asarray(grippers, dtype=np.float64),
        control_sources=tuple(control_sources),
        learner_replay_eligible=tuple(learner_replay_eligible),
        translation_action_error_mm=np.asarray(
            translation_action_error, dtype=np.float64
        ),
        angular_action_error_deg=np.asarray(
            angular_action_error, dtype=np.float64
        ),
        command_translation_discontinuity_mm=np.asarray(
            translation_discontinuity, dtype=np.float64
        ),
        command_angular_discontinuity_deg=np.asarray(
            angular_discontinuity, dtype=np.float64
        ),
    )


def _validate_contract(
    selection: DemoSelection,
    transitions: Sequence[dict[str, Any]],
) -> tuple[np.ndarray | float, float, str, str]:
    config = selection.manifest.get("config", {})
    if config.get("action_order") != EXPECTED_ACTION_ORDER:
        raise ReplayDataError(
            "manifest action_order is incompatible with 7D Cartesian command replay: "
            f"{config.get('action_order')!r}"
        )
    action_frame = config.get("cartesian_action_frame")
    rotation_composition = config.get("rotation_composition")
    translation_composition = config.get("translation_composition")
    if (
        action_frame is None
        and rotation_composition
        == "R_command_next = Exp(drot) @ R_command"
    ):
        # Backward-compatible manifest-v4 contract.
        action_frame = "spatial_base"
    if action_frame == "spatial_base":
        expected_rotation = "R_command_next = Exp(drot) @ R_command"
        expected_translation = "p_command_next = p_command + dp_base"
        if (
            translation_composition is not None
            and translation_composition != expected_translation
        ):
            raise ReplayDataError(
                "unsupported spatial-base translation composition: "
                f"{translation_composition!r}"
            )
    elif action_frame == "eef_body":
        expected_rotation = (
            "R_command_next = R_command @ Exp(drot_eef)"
        )
        expected_translation = (
            "p_command_next = p_command + R_command @ dp_eef"
        )
        if translation_composition != expected_translation:
            raise ReplayDataError(
                "unsupported EEF translation composition: "
                f"{translation_composition!r}"
            )
    else:
        raise ReplayDataError(
            f"unsupported Cartesian action frame: {action_frame!r}"
        )
    if rotation_composition != expected_rotation:
        raise ReplayDataError(
            f"unsupported rotation composition: {rotation_composition!r}"
        )
    action_source = config.get("action_source", {})
    if action_source.get("cartesian") != "joints/action/end recorded dc.armIn":
        raise ReplayDataError(
            f"unsupported absolute command source: {action_source.get('cartesian')!r}"
        )
    if config.get("gripper_convention") != "H5 0=open/1=close; policy +1=open/-1=close":
        raise ReplayDataError(
            f"unsupported gripper convention: {config.get('gripper_convention')!r}"
        )
    action_normalization = str(
        config.get(
            "cartesian_action_normalization",
            LINEAR_SCALE_CLIP_V1,
        )
    )
    if action_normalization not in SUPPORTED_NORMALIZATIONS:
        raise ReplayDataError(
            "unsupported Cartesian action normalization: "
            f"{action_normalization!r}"
        )
    schema_version = _parse_exact_integer(
        selection.manifest.get("schema_version", -1),
        field="manifest.schema_version",
    )
    if schema_version not in SUPPORTED_MANIFEST_VERSIONS:
        raise ReplayDataError(
            f"unsupported manifest schema_version: {schema_version}"
        )
    declared_contract_version = config.get("action_contract_version")
    if declared_contract_version is None:
        if schema_version == MANIFEST_VERSION:
            raise ReplayDataError(
                f"manifest schema_version {MANIFEST_VERSION} must explicitly "
                "declare config.action_contract_version; manifest schema and "
                "action-contract versions are independent"
            )
        declared_contract_version = transitions[0].get("infos", {}).get(
            "action_contract_version", 4
        )
    contract_version = _parse_exact_integer(
        declared_contract_version,
        field="config.action_contract_version",
    )
    required_normalization = _require_contract_normalization(
        contract_version,
        action_normalization,
        context="manifest config",
    )
    is_v8_action_contract = required_normalization == CUBE_TO_BALL_V1
    if is_v8_action_contract:
        translation_maximum = config.get("translation_max_norm_m")
        if isinstance(translation_maximum, (bool, np.bool_)):
            raise ReplayDataError(
                "invalid translation_max_norm_m: expected positive scalar"
            )
        translation_array = np.asarray(
            translation_maximum, dtype=np.float64
        )
        if translation_array.ndim != 0:
            raise ReplayDataError(
                "invalid translation_max_norm_m: expected positive scalar, "
                f"got shape {translation_array.shape}"
            )
        translation_scale: np.ndarray | float = float(translation_array)
        if (
            not math.isfinite(translation_scale)
            or translation_scale <= 0.0
        ):
            raise ReplayDataError(
                f"invalid translation_max_norm_m: {translation_scale}"
            )
        rotation_scale = float(
            config.get("rotation_max_norm_rad", math.nan)
        )
        if not math.isfinite(rotation_scale) or rotation_scale <= 0.0:
            raise ReplayDataError(
                f"invalid rotation_max_norm_rad: {rotation_scale}"
            )
    else:
        translation_scale = np.asarray(
            config.get("ee_delta_scale_m"), dtype=np.float64
        )
        if (
            translation_scale.shape != (3,)
            or not np.all(np.isfinite(translation_scale))
            or np.any(translation_scale <= 0.0)
        ):
            raise ReplayDataError(
                f"invalid ee_delta_scale_m: {translation_scale}"
            )
        rotation_scale = float(
            config.get("ee_rotation_delta_scale_rad", math.nan)
        )
        if not math.isfinite(rotation_scale) or rotation_scale <= 0.0:
            raise ReplayDataError(
                "invalid ee_rotation_delta_scale_rad: "
                f"{rotation_scale}"
            )
    if schema_version in (6, 7, MANIFEST_VERSION):
        counts = selection.manifest.get("counts", {})
        if counts.get("dropped_demo_transitions") != 0:
            raise ReplayDataError(
                f"manifest v{schema_version} must not drop trusted Demo transitions"
            )
        if schema_version in (6, 7):
            if counts.get("translation_component_clipped_transitions") != 0:
                raise ReplayDataError(
                    f"manifest v{schema_version} must not clip Demo "
                    "translation deltas"
                )
            if counts.get("rotation_clipped_transitions") != 0:
                raise ReplayDataError(
                    f"manifest v{schema_version} must not clip Demo "
                    "rotation deltas"
                )
        if schema_version == 7:
            selected_count = counts.get("selected_endpoint_transitions")
            demo_count = counts.get("demo_transitions")
            raw_count = counts.get("raw_source_adjacent_transitions")
            if (
                isinstance(selected_count, bool)
                or not isinstance(selected_count, int)
                or selected_count <= 0
                or isinstance(demo_count, bool)
                or not isinstance(demo_count, int)
                or selected_count != demo_count
            ):
                raise ReplayDataError(
                    "manifest v7 selected endpoint total does not match "
                    f"Demo total: selected={selected_count!r}, demo={demo_count!r}"
                )
            if (
                not isinstance(raw_count, int)
                or raw_count < int(selected_count)
            ):
                raise ReplayDataError(
                    "manifest v7 raw source transition total must be at "
                    f"least the selected total: raw={raw_count!r}, "
                    f"selected={selected_count!r}"
                )
        elif schema_version == MANIFEST_VERSION:
            demo_count = counts.get("demo_transitions")
            retained_count = counts.get("retained_adjacent_transitions")
            raw_count = counts.get("raw_source_adjacent_transitions")
            if (
                isinstance(demo_count, bool)
                or not isinstance(demo_count, int)
                or demo_count <= 0
                or isinstance(retained_count, bool)
                or not isinstance(retained_count, int)
                or isinstance(raw_count, bool)
                or not isinstance(raw_count, int)
                or demo_count != retained_count
                or demo_count != raw_count
            ):
                raise ReplayDataError(
                    "manifest v8 transition totals must match: "
                    f"demo={demo_count!r}, retained={retained_count!r}, "
                    f"raw={raw_count!r}"
                )
            if config.get("timing_semantics") != V8_TIMING_SEMANTICS:
                raise ReplayDataError(
                    "manifest v8 timing_semantics must be "
                    f"{V8_TIMING_SEMANTICS!r}"
                )
            if config.get("source_timestamps_role") != "provenance_only":
                raise ReplayDataError(
                    "manifest v8 source timestamps must be provenance_only"
                )
            period_s = float(
                config.get("demo_transition_period_s", math.nan)
            )
            if not math.isfinite(period_s) or period_s <= 0.0:
                raise ReplayDataError(
                    "manifest v8 has invalid demo_transition_period_s"
                )
    expected_count = int(selection.episode_entry["demo"]["transitions"])
    if len(transitions) != expected_count:
        raise ReplayDataError(
            f"manifest says {expected_count} transitions but PKL contains {len(transitions)}"
        )
    for index, row in enumerate(transitions):
        if "actions" not in row:
            raise ReplayDataError(f"transition {index} has no actions field")
        action = np.asarray(row["actions"], dtype=np.float64)
        if action.shape != (7,) or not np.all(np.isfinite(action)):
            raise ReplayDataError(f"transition {index} has invalid action: shape={action.shape}")
        if np.any(np.abs(action) > 1.0):
            raise ReplayDataError(f"transition {index} action exceeds normalized [-1,1]: {action}")
        info = row.get("infos", {})
        if schema_version in (6, 7, MANIFEST_VERSION):
            row_contract_version = _parse_exact_integer(
                info.get("action_contract_version", -1),
                field=f"transition {index} action_contract_version",
            )
            if row_contract_version != contract_version:
                raise ReplayDataError(
                    f"transition {index} does not declare v{contract_version} "
                    "action contract"
                )
            if info.get("cartesian_action_frame") != action_frame:
                raise ReplayDataError(
                    f"transition {index} action frame does not match manifest"
                )
            if (
                info.get("cartesian_action_normalization")
                != action_normalization
            ):
                raise ReplayDataError(
                    f"transition {index} normalization does not match manifest"
                )
            if action_normalization == SIGNED_RATIONAL_V1:
                if np.any(np.abs(action[:6]) >= 1.0):
                    raise ReplayDataError(
                        f"transition {index} signed-rational Cartesian "
                        "action must lie strictly inside (-1,1)"
                    )
                if bool(info.get("translation_component_clipped", False)):
                    raise ReplayDataError(
                        f"transition {index} unexpectedly clipped translation"
                    )
                if bool(info.get("rotation_delta_clipped", False)):
                    raise ReplayDataError(
                        f"transition {index} unexpectedly clipped rotation"
                    )
            elif is_v8_action_contract:
                row_translation_max = float(
                    info.get("translation_max_norm_m", math.nan)
                )
                row_rotation_max = float(
                    info.get("rotation_max_norm_rad", math.nan)
                )
                if row_translation_max != translation_scale:
                    raise ReplayDataError(
                        f"transition {index} translation maximum does not "
                        "match manifest"
                    )
                if row_rotation_max != rotation_scale:
                    raise ReplayDataError(
                        f"transition {index} rotation maximum does not match "
                        "manifest"
                    )
                try:
                    decoded_translation = decode_cartesian_action(
                        action[:3],
                        translation_scale,
                        action_normalization,
                    )
                    decoded_rotation = decode_cartesian_action(
                        action[3:6],
                        rotation_scale,
                        action_normalization,
                    )
                except ValueError as exc:
                    raise ReplayDataError(
                        f"transition {index} cannot decode v8 Cartesian "
                        f"action: {exc}"
                    ) from exc
                translation_norm = float(
                    np.linalg.norm(decoded_translation)
                )
                rotation_norm = float(np.linalg.norm(decoded_rotation))
                if translation_norm > math.nextafter(
                    float(translation_scale), math.inf
                ):
                    raise ReplayDataError(
                        f"transition {index} decoded translation norm "
                        f"{translation_norm} exceeds {translation_scale}"
                    )
                if rotation_norm > math.nextafter(rotation_scale, math.inf):
                    raise ReplayDataError(
                        f"transition {index} decoded rotation norm "
                        f"{rotation_norm} exceeds {rotation_scale}"
                    )
            if schema_version == 7:
                source_frame = int(info.get("source_frame", -1))
                next_source_frame = int(
                    info.get("next_source_frame", -1)
                )
                if int(info.get("source_frame_gap", -1)) != (
                    next_source_frame - source_frame
                ):
                    raise ReplayDataError(
                        f"transition {index} has inconsistent source frame gap"
                    )
                duration_s = float(
                    info.get("transition_duration_s", math.nan)
                )
                if not math.isfinite(duration_s) or duration_s <= 0.0:
                    raise ReplayDataError(
                        f"transition {index} has invalid transition duration"
                    )
            elif schema_version == MANIFEST_VERSION:
                source_frame = int(info.get("source_frame", -1))
                next_source_frame = int(
                    info.get("next_source_frame", -1)
                )
                if (
                    next_source_frame - source_frame != 1
                    or int(info.get("source_frame_gap", -1)) != 1
                ):
                    raise ReplayDataError(
                        f"transition {index} must retain one adjacent source frame"
                    )
                duration_s = float(
                    info.get("transition_duration_s", math.nan)
                )
                logical_s = float(
                    info.get("logical_timestamp_s", math.nan)
                )
                next_logical_s = float(
                    info.get("next_logical_timestamp_s", math.nan)
                )
                expected_logical_s = index * period_s
                expected_next_logical_s = (index + 1) * period_s
                if not math.isclose(
                    duration_s,
                    period_s,
                    rel_tol=1e-9,
                    abs_tol=1e-12,
                ):
                    raise ReplayDataError(
                        f"transition {index} duration does not match manifest period"
                    )
                if not (
                    math.isclose(
                        logical_s,
                        expected_logical_s,
                        rel_tol=1e-9,
                        abs_tol=1e-12,
                    )
                    and math.isclose(
                        next_logical_s,
                        expected_next_logical_s,
                        rel_tol=1e-9,
                        abs_tol=1e-12,
                    )
                ):
                    raise ReplayDataError(
                        f"transition {index} has discontinuous v8 logical timing"
                    )
        if not math.isclose(abs(float(action[6])), 1.0, rel_tol=0.0, abs_tol=1e-6):
            raise ReplayDataError(
                f"transition {index} gripper action must be policy -1 or +1, got {action[6]}"
            )
    return (
        translation_scale,
        rotation_scale,
        str(action_frame),
        action_normalization,
    )


def _source_indices(transitions: Sequence[dict[str, Any]]) -> np.ndarray:
    first_info = transitions[0].get("infos", {})
    if "source_frame" not in first_info or "next_source_frame" not in first_info:
        raise ReplayDataError("manifest-v4 transition 0 lacks source_frame provenance")
    current = int(first_info["source_frame"]) - 1
    if current < 0:
        raise ReplayDataError(f"invalid first source_frame={current + 1}")
    indices = [current]
    for row_index, row in enumerate(transitions):
        info = row.get("infos", {})
        source = int(info.get("source_frame", -1)) - 1
        following = int(info.get("next_source_frame", -1)) - 1
        if source != indices[-1] or following <= source:
            raise ReplayDataError(
                f"transition {row_index} is not a continuous increasing H5 endpoint: "
                f"source={source + 1}, next={following + 1}, expected_source={indices[-1] + 1}"
            )
        indices.append(following)
    return np.asarray(indices, dtype=np.int64)


def _v8_logical_timestamps(
    transitions: Sequence[dict[str, Any]],
) -> np.ndarray:
    """Build one command timestamp per v8 PKL row boundary."""
    first_info = transitions[0].get("infos", {})
    values = [float(first_info["logical_timestamp_s"])]
    values.extend(
        float(row.get("infos", {})["next_logical_timestamp_s"])
        for row in transitions
    )
    timestamps = np.asarray(values, dtype=np.float64)
    return timestamps - timestamps[0]


def _load_selected_h5_commands(
    path: pathlib.Path,
    indices: np.ndarray,
    fallback_frame_hz: float,
) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    with h5py.File(path, "r") as handle:
        required = [
            "joints/action/end/position",
            "joints/action/end/orientation",
            "joints/action/effector/position",
        ]
        missing = [key for key in required if key not in handle]
        if missing:
            raise ReplayDataError(f"source H5 is missing datasets: {missing}")
        position = np.asarray(handle[required[0]], dtype=np.float64)
        orientation = np.asarray(handle[required[1]], dtype=np.float64)
        gripper = np.asarray(handle[required[2]], dtype=np.float64).reshape(-1)
        if "timestamp" in handle:
            timestamp_ns = np.asarray(handle["timestamp"], dtype=np.int64).reshape(-1)
            timestamps = (timestamp_ns - timestamp_ns[0]).astype(np.float64) * 1e-9
        elif "joints/timestamp" in handle:
            timestamp_ns = np.asarray(handle["joints/timestamp"], dtype=np.int64).reshape(-1)
            timestamps = (timestamp_ns - timestamp_ns[0]).astype(np.float64) * 1e-9
        else:
            if fallback_frame_hz <= 0.0:
                raise ReplayDataError("fallback frame rate must be positive")
            timestamps = np.arange(position.shape[0], dtype=np.float64) / fallback_frame_hz
    if position.ndim != 2 or position.shape[1] < 3:
        raise ReplayDataError(f"invalid H5 Cartesian position shape: {position.shape}")
    if orientation.ndim != 2 or orientation.shape[1] < 4:
        raise ReplayDataError(f"invalid H5 Cartesian orientation shape: {orientation.shape}")
    if indices[-1] >= min(len(position), len(orientation), len(gripper), len(timestamps)):
        raise ReplayDataError(
            f"demo references source frame {indices[-1] + 1} beyond H5 datasets"
        )
    selected_timestamps = timestamps[indices]
    selected_timestamps = selected_timestamps - selected_timestamps[0]
    selected_position = position[indices, :3]
    selected_orientation = orientation[indices, :4]
    selected_gripper = gripper[indices]
    if not (
        np.all(np.isfinite(selected_position))
        and np.all(np.isfinite(selected_orientation))
        and np.all(np.isfinite(selected_gripper))
        and np.all(np.isfinite(selected_timestamps))
    ):
        raise ReplayDataError("selected source H5 commands contain non-finite values")
    if len(selected_timestamps) > 1 and np.any(np.diff(selected_timestamps) <= 0.0):
        raise ReplayDataError("source H5 timestamps are not strictly increasing")
    return (
        selected_position,
        selected_orientation,
        selected_gripper,
        selected_timestamps,
    )


def reconstruct_demo(selection: DemoSelection, fallback_frame_hz: float) -> ReconstructedDemo:
    transitions = load_demo_transitions(selection.demo_path)
    (
        translation_scale,
        rotation_scale,
        action_frame,
        action_normalization,
    ) = _validate_contract(selection, transitions)
    indices = _source_indices(transitions)
    original_position_m, original_quaternion, original_gripper, timestamps = _load_selected_h5_commands(
        selection.source_h5, indices, fallback_frame_hz
    )
    if (
        int(selection.manifest.get("schema_version", -1))
        == MANIFEST_VERSION
    ):
        timestamps = _v8_logical_timestamps(transitions)
    original_rotations = np.stack(
        [_quat_wxyz_to_matrix(value) for value in original_quaternion], axis=0
    )

    reconstructed_position_m = np.empty_like(original_position_m)
    reconstructed_rotations = np.empty_like(original_rotations)
    reconstructed_gripper = np.empty_like(original_gripper)
    # This first absolute source-H5 command is the only absolute trajectory
    # value used by reconstruction. Every following command comes from the PKL.
    reconstructed_position_m[0] = original_position_m[0]
    reconstructed_rotations[0] = original_rotations[0]
    reconstructed_gripper[0] = original_gripper[0]
    translation_clipped: list[int] = []
    rotation_clipped: list[int] = []
    for row_index, row in enumerate(transitions):
        action = np.asarray(row["actions"], dtype=np.float64)
        translation_delta = decode_cartesian_action(
            action[:3],
            translation_scale,
            action_normalization,
        )
        rotation_delta = decode_cartesian_action(
            action[3:6],
            rotation_scale,
            action_normalization,
        )
        if action_frame == "eef_body":
            reconstructed_position_m[row_index + 1] = (
                reconstructed_position_m[row_index]
                + reconstructed_rotations[row_index] @ translation_delta
            )
            reconstructed_rotations[row_index + 1] = (
                reconstructed_rotations[row_index]
                @ _rotation_vector_to_matrix(rotation_delta)
            )
        else:
            reconstructed_position_m[row_index + 1] = (
                reconstructed_position_m[row_index] + translation_delta
            )
            reconstructed_rotations[row_index + 1] = (
                _rotation_vector_to_matrix(rotation_delta)
                @ reconstructed_rotations[row_index]
            )
        # Policy +1=open/-1=close; H5 and shared memory use 0=open/1=close.
        reconstructed_gripper[row_index + 1] = 0.0 if action[6] >= 0.0 else 1.0
        info = row.get("infos", {})
        if bool(info.get("translation_component_clipped", False)):
            translation_clipped.append(row_index)
        if bool(info.get("rotation_delta_clipped", False)):
            rotation_clipped.append(row_index)

    reconstructed_cart = np.empty((len(indices), 6), dtype=np.float64)
    original_cart = np.empty((len(indices), 6), dtype=np.float64)
    reconstructed_cart[:, :3] = reconstructed_position_m * 1000.0
    original_cart[:, :3] = original_position_m * 1000.0
    for index in range(len(indices)):
        reconstructed_cart[index, 3:] = np.degrees(
            _matrix_to_rpy(reconstructed_rotations[index])
        )
        original_cart[index, 3:] = np.degrees(_matrix_to_rpy(original_rotations[index]))

    return ReconstructedDemo(
        selection=selection,
        transitions=transitions,
        source_indices=indices,
        timestamps_s=timestamps,
        cart_mm_deg=reconstructed_cart,
        gripper_raw=reconstructed_gripper,
        original_cart_mm_deg=original_cart,
        original_rotations=original_rotations,
        reconstructed_rotations=reconstructed_rotations,
        original_gripper_raw=original_gripper,
        translation_clipped_rows=tuple(translation_clipped),
        rotation_clipped_rows=tuple(rotation_clipped),
    )


def audit_reconstruction(demo: ReconstructedDemo, gripper_threshold: float) -> AuditResult:
    translation_error = np.linalg.norm(
        demo.cart_mm_deg[:, :3] - demo.original_cart_mm_deg[:, :3], axis=1
    )
    angular_error = np.asarray(
        [
            _angular_distance_deg(reconstructed, original)
            for reconstructed, original in zip(
                demo.reconstructed_rotations, demo.original_rotations
            )
        ],
        dtype=np.float64,
    )
    reconstructed_binary = demo.gripper_raw >= gripper_threshold
    original_binary = demo.original_gripper_raw >= gripper_threshold
    mismatch = tuple(int(value) for value in np.flatnonzero(reconstructed_binary != original_binary))
    return AuditResult(
        translation_error_mm=translation_error,
        angular_error_deg=angular_error,
        gripper_mismatch_rows=mismatch,
    )


def audit_loss_reasons(demo: ReconstructedDemo, audit: AuditResult) -> list[str]:
    reasons: list[str] = []
    clipped_union = set(demo.translation_clipped_rows) | set(demo.rotation_clipped_rows)
    if clipped_union:
        reasons.append(f"{len(clipped_union)} converter-clipped transitions")
    if audit.max_translation_error_mm > EXACT_TRANSLATION_TOLERANCE_MM:
        reasons.append(
            f"translation error {audit.max_translation_error_mm:.6f} mm exceeds "
            f"{EXACT_TRANSLATION_TOLERANCE_MM:.3f} mm"
        )
    if audit.max_angular_error_deg > EXACT_ANGULAR_TOLERANCE_DEG:
        reasons.append(
            f"angular error {audit.max_angular_error_deg:.6f} deg exceeds "
            f"{EXACT_ANGULAR_TOLERANCE_DEG:.3f} deg"
        )
    if audit.gripper_mismatch_rows:
        reasons.append(f"{len(audit.gripper_mismatch_rows)} gripper command mismatches")
    return reasons


def _format_clipped_rows(demo: ReconstructedDemo, rows: Sequence[int], limit: int) -> str:
    values = []
    for row in rows[:limit]:
        values.append(
            f"{int(demo.source_indices[row]) + 1}->{int(demo.source_indices[row + 1]) + 1}"
        )
    if len(rows) > limit:
        values.append(f"...(+{len(rows) - limit})")
    return ", ".join(values) if values else "none"


def print_audit(demo: ReconstructedDemo, audit: AuditResult, detail_limit: int) -> None:
    clipped_union = sorted(
        set(demo.translation_clipped_rows) | set(demo.rotation_clipped_rows)
    )
    selection = demo.selection
    print("\n[replay_rl][SELECTION]")
    print(f"  episode:       {selection.episode}")
    print(f"  demo_pkl:      {selection.demo_path}")
    print(f"  manifest:      {selection.manifest_path}")
    print(f"  source_h5:     {selection.source_h5}")
    print(f"  transitions:   {len(demo.transitions)}")
    print(f"  commands:      {demo.steps} (one H5 anchor + demo deltas)")
    timing_source = (
        "manifest logical timestamps"
        if int(selection.manifest.get("schema_version", -1))
        == MANIFEST_VERSION
        else "source H5 timestamps"
    )
    print(f"  duration:      {demo.duration_s:.6f} s ({timing_source})")
    print("\n[replay_rl][CONTRACT]")
    config = selection.manifest["config"]
    action_frame = config.get("cartesian_action_frame", "spatial_base")
    action_normalization = config.get(
        "cartesian_action_normalization",
        LINEAR_SCALE_CLIP_V1,
    )
    print(f"  action frame:  {action_frame}")
    print(f"  normalization: {action_normalization}")
    if action_normalization == CUBE_TO_BALL_V1:
        print(
            "  decode:        closed normalized cube -> physical "
            "Euclidean ball"
        )
        print(
            "  translation:   max vector norm="
            f"{float(config['translation_max_norm_m']):.12f} m"
        )
    elif action_normalization == SIGNED_RATIONAL_V1:
        print(
            "  decode:        delta = scale * action / "
            "(1 - abs(action)), component-wise"
        )
        print(
            f"  xyz soft scale:{config['ee_delta_scale_m']} m/component"
        )
    else:
        print(
            f"  translation:   action[:3] * "
            f"{config['ee_delta_scale_m']} m/component"
        )
    if action_frame == "eef_body":
        print("  position:      p_next = p_current + R_current @ dp_eef")
        if action_normalization == CUBE_TO_BALL_V1:
            print(
                "  rotation:      R_current @ Exp(decoded_drot_eef), "
                "max vector norm="
                f"{float(config['rotation_max_norm_rad']):.12f} rad"
            )
        elif action_normalization == SIGNED_RATIONAL_V1:
            print(
                "  rotation:      R_current @ Exp(decoded_drot_eef), "
                f"soft_scale="
                f"{float(config['ee_rotation_delta_scale_rad']):.12f}"
            )
        else:
            print(
                "  rotation:      R_current @ Exp(action[3:6] * "
                f"{float(config['ee_rotation_delta_scale_rad']):.12f})"
            )
    else:
        print("  position:      p_next = p_current + dp_base")
        print(
            "  rotation:      Exp(action[3:6] * "
            f"{float(config['ee_rotation_delta_scale_rad']):.12f}) @ R_current"
        )
    print("  gripper:       policy +1=open/-1=close -> H5/SHM 0=open/1=close")
    print("\n[replay_rl][OFFLINE AUDIT AGAINST ORIGINAL H5]")
    print(
        f"  translation error: max={audit.max_translation_error_mm:.6f} mm, "
        f"final={audit.final_translation_error_mm:.6f} mm"
    )
    print(
        f"  angular error:     max={audit.max_angular_error_deg:.6f} deg, "
        f"final={audit.final_angular_error_deg:.6f} deg"
    )
    print(
        f"  gripper mismatch:  {len(audit.gripper_mismatch_rows)} / {demo.steps} commands"
    )
    print(
        f"  clipped transitions: union={len(clipped_union)}, "
        f"translation={len(demo.translation_clipped_rows)}, "
        f"rotation={len(demo.rotation_clipped_rows)}"
    )
    print(
        "  translation clipped source frames: "
        + _format_clipped_rows(demo, demo.translation_clipped_rows, detail_limit)
    )
    print(
        "  rotation clipped source frames:    "
        + _format_clipped_rows(demo, demo.rotation_clipped_rows, detail_limit)
    )
    loss_reasons = audit_loss_reasons(demo, audit)
    if loss_reasons:
        print(
            "  result: LOSSY — normalized demo reconstruction does not exactly "
            "reproduce the original H5 command stream."
        )
        for reason in loss_reasons:
            print(f"          - {reason}")
    else:
        print(
            "  result: reconstruction matches H5 within "
            f"{EXACT_TRANSLATION_TOLERANCE_MM:.3f} mm / "
            f"{EXACT_ANGULAR_TOLERANCE_DEG:.3f} deg and has no gripper mismatch."
        )


def _max_or_zero(values: np.ndarray) -> float:
    return float(np.max(values)) if values.size else 0.0


def print_online_audit(trajectory: OnlineTrajectory) -> None:
    source_counts: dict[str, int] = {}
    for source in trajectory.control_sources:
        source_counts[source] = source_counts.get(source, 0) + 1
    print("\n[replay_rl][ONLINE ACTOR TRAJECTORY]")
    print(f"  episode:       {trajectory.episode}")
    print(f"  trajectory:    {trajectory.path}")
    print(
        f"  action:        contract=v"
        f"{trajectory.action_contract_version}, "
        f"frame={trajectory.cartesian_action_frame}, "
        f"normalization={trajectory.cartesian_action_normalization}"
    )
    print(f"  transitions:   {len(trajectory.transitions)}")
    print(
        f"  commands:      {trajectory.steps} "
        "(first dc.armIn before + every sampled dc.armIn after)"
    )
    print(f"  duration:      {trajectory.duration_s:.6f} s")
    print(f"  control rows:  {source_counts}")
    rejected_rows = sum(
        not eligible for eligible in trajectory.learner_replay_eligible
    )
    print(
        f"  learner rows:  "
        f"{len(trajectory.learner_replay_eligible) - rejected_rows} eligible, "
        f"{rejected_rows} analysis-only"
    )
    print("\n[replay_rl][ACTION VS RECORDED COMMAND]")
    print(
        "  per-row normalized-action decode error: "
        f"translation max={_max_or_zero(trajectory.translation_action_error_mm):.6f} mm, "
        f"rotation max={_max_or_zero(trajectory.angular_action_error_deg):.6f} deg"
    )
    print(
        "  between-row dc.armIn sampling gap:     "
        f"translation max={_max_or_zero(trajectory.command_translation_discontinuity_mm):.6f} mm, "
        f"rotation max={_max_or_zero(trajectory.command_angular_discontinuity_deg):.6f} deg"
    )
    print(
        "  replay source: absolute sampled dc.armIn commands, not reconstructed "
        "normalized deltas; no source H5 is required."
    )
    if "human_intervention" in source_counts:
        print(
            "  note: RemoteHil may write between Actor samples; the PKL captures "
            "the 30 Hz Actor-visible command sequence, not every C++ servo write."
        )


def _load_h5_replayer() -> ModuleType:
    if not H5_REPLAYER_PATH.is_file():
        raise ReplayDataError(f"H5 replay backend not found: {H5_REPLAYER_PATH}")
    module_name = "rokae_replay_h5_backend"
    spec = importlib.util.spec_from_file_location(module_name, H5_REPLAYER_PATH)
    if spec is None or spec.loader is None:
        raise ReplayDataError(f"cannot import H5 replay backend: {H5_REPLAYER_PATH}")
    module = importlib.util.module_from_spec(spec)
    sys.modules[module_name] = module
    spec.loader.exec_module(module)
    return module


def resolve_source_replay_selection(
    backend: ModuleType,
    source_h5: pathlib.Path,
    args: argparse.Namespace,
) -> Any:
    """Resolve an offline Demo's exact profile from its original H5 episode."""
    requested_service = args.servo_service
    selection_prepare_mode = args.prepare_mode
    if requested_service == "auto":
        requested_service = "manual"
        if selection_prepare_mode == "servo_only":
            # The shared H5 selector auto-selects a profile service for Home;
            # servo_only needs the same selection without changing preparation.
            selection_prepare_mode = "home"
    selection_args = argparse.Namespace(
        h5_path=str(source_h5),
        align="camera",
        source="action",
        profile=None,
        servo_service=requested_service,
        prepare_mode=selection_prepare_mode,
    )
    try:
        selection = backend.resolve_replay_selection(selection_args)
    except (FileNotFoundError, KeyError, TypeError, ValueError) as exc:
        raise ReplayDataError(
            f"cannot resolve source H5 control profile for {source_h5}: {exc}"
        ) from exc
    if selection.command_space != "cartesian":
        raise ReplayDataError(
            "RL Demo reconstruction requires a Cartesian source profile, got "
            f"{selection.profile or 'legacy-h5'} ({selection.command_space})"
        )
    return selection


def print_source_replay_selection(backend: ModuleType, selection: Any) -> None:
    print("\n[replay_rl][SOURCE CONTROL PROFILE]")
    print(f"  profile:        {selection.profile or 'legacy-h5'}")
    print(f"  profile source: {selection.profile_source}")
    print(
        "  servo service:  "
        f"{backend.SERVO_SERVICE_NAMES.get(selection.servo_service, 'manual')}"
    )


def execute_reconstruction(
    args: argparse.Namespace,
    demo: ReconstructedDemo,
    backend: ModuleType,
    selection: Any,
) -> None:
    replay_args = argparse.Namespace(
        command_space="cartesian",
        source="action",
        home_joints_deg=list(args.home_joints_deg),
        servo_service=selection.servo_service,
        write_period_ms=args.write_period_ms,
        speed=args.speed,
        fallback_frame_hz=args.fallback_frame_hz,
        prepare_mode=args.prepare_mode,
        settle_sec=args.settle_sec,
        servo_engage_sec=args.servo_engage_sec,
        transition_sec=args.transition_sec,
        gripper_threshold=args.gripper_threshold,
        log_every=args.log_every,
        shm_wait_sec=args.shm_wait_sec,
    )
    replay_args = backend.validate_replay_args(replay_args)
    trajectory = backend.Trajectory(
        h5_path=demo.selection.source_h5,
        source=f"rl_demo_reconstructed:{demo.selection.episode}",
        command_space="cartesian",
        timestamps_s=np.asarray(demo.timestamps_s, dtype=np.float64),
        arm_rad=None,
        cart_mm_deg=np.asarray(demo.cart_mm_deg, dtype=np.float64),
        gripper=np.asarray(demo.gripper_raw, dtype=np.float64),
    )
    backend._STOP_REQUESTED = False
    log_path, csv_path = backend.open_logs("cartesian")
    listener = threading.Thread(target=backend.keyboard_listener_thread, daemon=True)
    listener.start()
    node = None
    try:
        print("\n[replay_rl][MOTION ENABLED]")
        print(f"  reconstructed episode: {demo.selection.episode}")
        print(f"  backend log:            {log_path}")
        print(f"  backend step CSV:       {csv_path}")
        node = backend.H5ReplayNode(replay_args, trajectory)
        node.log_info("command source=manifest-v4 normalized demo reconstruction")
        node.run_replay()
    finally:
        try:
            if node is not None:
                node.close()
        finally:
            try:
                if replay_args.servo_service != "manual" or replay_args.prepare_mode in (
                    "servo_only",
                    "first",
                    "home",
                ):
                    import rclpy

                    if rclpy.ok():
                        rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass
            backend.close_logs()


def execute_online_trajectory(
    args: argparse.Namespace, trajectory: OnlineTrajectory
) -> None:
    backend = _load_h5_replayer()
    servo_service = "rl" if args.servo_service == "auto" else args.servo_service
    replay_args = argparse.Namespace(
        command_space="cartesian",
        source="action",
        home_joints_deg=list(args.home_joints_deg),
        servo_service=servo_service,
        write_period_ms=args.write_period_ms,
        speed=args.speed,
        fallback_frame_hz=args.fallback_frame_hz,
        prepare_mode=args.prepare_mode,
        settle_sec=args.settle_sec,
        servo_engage_sec=args.servo_engage_sec,
        transition_sec=args.transition_sec,
        gripper_threshold=args.gripper_threshold,
        log_every=args.log_every,
        shm_wait_sec=args.shm_wait_sec,
    )
    replay_args = backend.validate_replay_args(replay_args)
    replay_trajectory = backend.Trajectory(
        h5_path=trajectory.path,
        source=f"online_actor_absolute:{trajectory.episode}",
        command_space="cartesian",
        timestamps_s=np.asarray(trajectory.timestamps_s, dtype=np.float64),
        arm_rad=None,
        cart_mm_deg=np.asarray(trajectory.cart_mm_deg, dtype=np.float64),
        gripper=np.asarray(trajectory.gripper_raw, dtype=np.float64),
    )
    backend._STOP_REQUESTED = False
    log_path, csv_path = backend.open_logs("cartesian")
    listener = threading.Thread(target=backend.keyboard_listener_thread, daemon=True)
    listener.start()
    node = None
    try:
        print("\n[replay_rl][MOTION ENABLED]")
        print(f"  online episode: {trajectory.episode}")
        print(f"  backend log:    {log_path}")
        print(f"  backend CSV:    {csv_path}")
        node = backend.H5ReplayNode(replay_args, replay_trajectory)
        node.log_info("command source=online Actor sampled absolute dc.armIn")
        node.run_replay()
    finally:
        try:
            if node is not None:
                node.close()
        finally:
            try:
                if replay_args.servo_service != "manual" or replay_args.prepare_mode in (
                    "servo_only",
                    "first",
                    "home",
                ):
                    import rclpy

                    if rclpy.ok():
                        rclpy.shutdown()
            except Exception:  # noqa: BLE001
                pass
            backend.close_logs()


def build_arg_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "Audit and optionally replay one manifest-v4 spatial/base, "
            "manifest-v5 linear EEF/body, or manifest-v6 signed-rational "
            "EEF/body source-cadence Demo, manifest-v7 timestamp-selected "
            "signed-rational EEF/body Demo, manifest-v8 cube-to-ball "
            "EEF/body Demo, or one online Actor trajectory. Default is "
            "offline audit only."
        )
    )
    parser.add_argument(
        "demo",
        help=(
            "one *_demo.pkl, an offline demo directory/derived-data root, or "
            "one *_trajectory.pkl recorded by the Actor"
        ),
    )
    parser.add_argument(
        "--episode",
        help="episode name when demo is a directory, for example 10_58_47",
    )
    parser.add_argument(
        "--detail-limit",
        type=int,
        default=12,
        help="maximum clipped source-frame ranges printed per category",
    )
    parser.add_argument(
        "--execute",
        action="store_true",
        help="enable real ROS/shared-memory replay after the offline audit",
    )
    parser.add_argument(
        "--confirm-motion",
        action="store_true",
        help="second explicit acknowledgement that --execute may move the real robot",
    )
    parser.add_argument(
        "--allow-lossy",
        action="store_true",
        help="permit execution when converter clipping prevents exact H5 reconstruction",
    )
    parser.add_argument(
        "--prepare-mode",
        choices=["home", "manual", "none", "servo_only"],
        default="home",
        help="hardware preparation delegated to replay_h5_rokae.py (execution only)",
    )
    parser.add_argument(
        "--servo-service",
        choices=["auto", "manual", "rl"],
        default="auto",
        help=(
            "Cartesian servo service selection (execution only); auto reads "
            "the source H5 episode's control_profile.json and falls back to "
            "legacy RL when no sidecar exists"
        ),
    )
    parser.add_argument(
        "--home-joints-deg",
        type=float,
        nargs=7,
        default=DEFAULT_HOME_JOINTS_DEG,
        metavar=("J1", "J2", "J3", "J4", "J5", "J6", "J7"),
    )
    parser.add_argument("--write-period-ms", type=float, default=33.0)
    parser.add_argument("--speed", type=float, default=1.0)
    parser.add_argument("--fallback-frame-hz", type=float, default=30.0)
    parser.add_argument("--settle-sec", type=float, default=3.0)
    parser.add_argument("--servo-engage-sec", type=float, default=3.0)
    parser.add_argument("--transition-sec", type=float, default=3.0)
    parser.add_argument("--gripper-threshold", type=float, default=0.5)
    parser.add_argument("--log-every", type=int, default=20)
    parser.add_argument("--shm-wait-sec", type=float, default=10.0)
    return parser


def main(argv: Sequence[str] | None = None) -> int:
    parser = build_arg_parser()
    args = parser.parse_args(argv)
    if args.detail_limit < 0:
        parser.error("--detail-limit must be >= 0")
    if args.fallback_frame_hz <= 0.0:
        parser.error("--fallback-frame-hz must be > 0")
    if args.execute and not args.confirm_motion:
        parser.error("--execute requires --confirm-motion")
    if args.confirm_motion and not args.execute:
        parser.error("--confirm-motion is only valid with --execute")
    if args.allow_lossy and not args.execute:
        parser.error("--allow-lossy is only valid with --execute")

    try:
        input_path = pathlib.Path(args.demo).expanduser().resolve()
        if input_path.is_file() and input_path.suffix == ".pkl":
            possible_online_rows = load_demo_transitions(input_path)
            if is_online_actor_trajectory(possible_online_rows):
                online = load_online_actor_trajectory(
                    input_path, args.fallback_frame_hz
                )
                if args.episode is not None and args.episode != online.episode:
                    raise ReplayDataError(
                        f"--episode={args.episode} does not match online "
                        f"episode {online.episode}"
                    )
                print_online_audit(online)
                if not args.execute:
                    print(
                        "\n[replay_rl][AUDIT ONLY] No ROS service was called "
                        "and no shared-memory command was written."
                    )
                    return 0
                execute_online_trajectory(args, online)
                return 0

        selection = resolve_demo_selection(args.demo, args.episode)
        demo = reconstruct_demo(selection, args.fallback_frame_hz)
        audit = audit_reconstruction(demo, args.gripper_threshold)
        print_audit(demo, audit, args.detail_limit)
        loss_reasons = audit_loss_reasons(demo, audit)
        if not args.execute:
            print(
                "\n[replay_rl][AUDIT ONLY] No ROS service was called and no "
                "shared-memory command was written."
            )
            return 0
        if loss_reasons and not args.allow_lossy:
            raise ReplayDataError(
                "execution refused: this demo reconstruction is lossy ("
                + "; ".join(loss_reasons)
                + "). "
                "Review the audit and add --allow-lossy only if the reconstructed "
                "path is intentionally accepted."
            )
        backend = _load_h5_replayer()
        replay_selection = resolve_source_replay_selection(
            backend, demo.selection.source_h5, args
        )
        print_source_replay_selection(backend, replay_selection)
        execute_reconstruction(
            args, demo, backend, replay_selection
        )
        return 0
    except (ReplayDataError, FileNotFoundError, KeyError, ValueError) as exc:
        print(f"[replay_rl] ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
