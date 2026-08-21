#!/usr/bin/env python3
"""Interactive viewer for offline ROKAE RL data and online Actor episodes.

Usage:
    python view_pkl.py /path/to/10_58_47_demo.pkl
    python view_pkl.py /path/to/10_58_47_place_success.pkl
    python view_pkl.py /path/to/episode_000001_*_trajectory.pkl

The default GUI makes the converter's unit of data explicit:

    observation_t -> normalized action/reward -> next_observation_t

Use the slider, mouse wheel, Left/Right, or Previous/Next buttons to navigate.
The raw nested tree remains available on the left.  Images produced by the
converter are BGR arrays and are converted to RGB only for display.
"""

from __future__ import annotations

import argparse
import importlib.util
import pickle
from collections import Counter
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Literal

import numpy as np


ROOT = Path(__file__).resolve().parent
ROKAE_NORMALIZATION_PATH = (
    ROOT
    / "src/reinforcement_learning/hil-serl/serl_robot_infra"
    / "rokae_env/rokae_action_normalization.py"
)
_normalization_spec = importlib.util.spec_from_file_location(
    "_rokae_action_normalization_viewer",
    ROKAE_NORMALIZATION_PATH,
)
if _normalization_spec is None or _normalization_spec.loader is None:
    raise ImportError(
        f"cannot load ROKAE action normalization: {ROKAE_NORMALIZATION_PATH}"
    )
_normalization_module = importlib.util.module_from_spec(_normalization_spec)
_normalization_spec.loader.exec_module(_normalization_module)
decode_cartesian_action = _normalization_module.decode_action
LINEAR_SCALE_CLIP_V1 = _normalization_module.LINEAR_SCALE_CLIP_V1

SCALAR_TYPES = (str, bytes, int, float, bool, type(None), np.generic)
RL_REQUIRED_KEYS = {
    "observations",
    "actions",
    "next_observations",
    "rewards",
    "masks",
    "dones",
    "grasp_penalty",
    "infos",
}
CAMERAS = ("head", "left", "right")
STATE_ORDER = (
    "gripper_pose",
    "x_m",
    "y_m",
    "z_m",
    "rx_rad",
    "ry_rad",
    "rz_rad",
)
ACTION_ORDER = (
    "normalized_dx",
    "normalized_dy",
    "normalized_dz",
    "normalized_drot_x",
    "normalized_drot_y",
    "normalized_drot_z",
    "gripper",
)
CARTESIAN_ACTION_MODES = {
    "cartesian_armIn_command_delta_rotvec",
    "cartesian_armIn_command_eef_delta_rotvec",
}


class UnsupportedRlPklError(ValueError):
    """The PKL is not a converter-produced ROKAE RL data file."""


@dataclass(frozen=True)
class RlDatasetInfo:
    kind: Literal["demo", "reward_classifier", "online_trajectory"]
    rows: list[Mapping[str, Any]]
    episode: str
    label: str | None = None
    stage: str | None = None

    @property
    def unit_name(self) -> str:
        return (
            "classifier sample"
            if self.kind == "reward_classifier"
            else "transition"
        )


@dataclass(frozen=True)
class TreeEntry:
    label: str
    path: str
    value: Any
    has_children: bool


def _indent(level: int) -> str:
    return "  " * level


def _format_number(value: Any) -> str:
    try:
        value = float(value)
    except (TypeError, ValueError):
        return repr(value)
    if np.isnan(value) or np.isinf(value):
        return str(value)
    return f"{value:.6g}"


def _array_summary(arr: np.ndarray, *, max_values: int) -> str:
    summary = f"ndarray shape={arr.shape} dtype={arr.dtype}"
    if arr.size == 0:
        return summary + " empty"

    if np.issubdtype(arr.dtype, np.number) or np.issubdtype(arr.dtype, np.bool_):
        finite = arr[np.isfinite(arr)] if np.issubdtype(arr.dtype, np.floating) else arr
        if finite.size:
            summary += (
                f" min={_format_number(np.min(finite))}"
                f" max={_format_number(np.max(finite))}"
                f" mean={_format_number(np.mean(finite))}"
            )

    flat = arr.reshape(-1)
    if arr.size <= max_values:
        values = ", ".join(_format_number(x) for x in flat)
        summary += f" values=[{values}]"
    else:
        values = ", ".join(_format_number(x) for x in flat[:max_values])
        summary += f" first{max_values}=[{values}, ...]"
    return summary


def _scalar_summary(obj: Any) -> str:
    if isinstance(obj, bytes):
        return f"bytes len={len(obj)}"
    if isinstance(obj, str):
        text = obj if len(obj) <= 120 else obj[:117] + "..."
        return repr(text)
    if isinstance(obj, np.generic):
        return f"{type(obj).__name__}({_format_number(obj.item())})"
    return repr(obj)


def _is_sequence(obj: Any) -> bool:
    return isinstance(obj, Sequence) and not isinstance(obj, (str, bytes, bytearray))


def _has_tree_children(obj: Any) -> bool:
    if isinstance(obj, np.ndarray) or isinstance(obj, SCALAR_TYPES):
        return False
    if isinstance(obj, Mapping):
        return bool(obj)
    if _is_sequence(obj):
        return bool(obj)
    return False


def _tree_label(name: str, value: Any) -> str:
    if isinstance(value, np.ndarray):
        return f"{name}  ndarray {value.shape} {value.dtype}"
    if isinstance(value, Mapping):
        return f"{name}  {type(value).__name__} len={len(value)}"
    if _is_sequence(value):
        return f"{name}  {type(value).__name__} len={len(value)}"
    if isinstance(value, SCALAR_TYPES):
        return f"{name}  {_scalar_summary(value)}"
    return f"{name}  {type(value).__name__}"


def iter_tree_children(obj: Any, path: str, *, limit: int) -> list[TreeEntry]:
    """Return one lazy GUI tree level for obj."""
    entries: list[TreeEntry] = []
    if isinstance(obj, np.ndarray) or isinstance(obj, SCALAR_TYPES):
        return entries

    if isinstance(obj, Mapping):
        for key in list(obj.keys())[:limit]:
            value = obj[key]
            child_path = f"{path}.{key}" if path else str(key)
            entries.append(
                TreeEntry(
                    label=str(key),
                    path=child_path,
                    value=value,
                    has_children=_has_tree_children(value),
                )
            )
        if len(obj) > limit:
            entries.append(
                TreeEntry(
                    label=f"... {len(obj) - limit} more keys",
                    path=f"{path}.__more__",
                    value=None,
                    has_children=False,
                )
            )
        return entries

    if _is_sequence(obj):
        for idx, value in enumerate(obj[:limit]):
            child_path = f"{path}[{idx}]"
            entries.append(
                TreeEntry(
                    label=f"{path}[{idx}]" if path == "root" else f"[{idx}]",
                    path=child_path,
                    value=value,
                    has_children=_has_tree_children(value),
                )
            )
        if len(obj) > limit:
            entries.append(
                TreeEntry(
                    label=f"... {len(obj) - limit} more items",
                    path=f"{path}.__more__",
                    value=None,
                    has_children=False,
                )
            )
    return entries


def describe(
    obj: Any,
    *,
    name: str = "root",
    level: int = 0,
    max_depth: int = 5,
    limit: int = 3,
    max_values: int = 8,
) -> list[str]:
    """Return compact, multi-line structure summary for an object."""
    prefix = _indent(level)

    if isinstance(obj, np.ndarray):
        return [f"{prefix}{name}: {_array_summary(obj, max_values=max_values)}"]

    if isinstance(obj, SCALAR_TYPES):
        return [f"{prefix}{name}: {_scalar_summary(obj)}"]

    if isinstance(obj, Mapping):
        keys = list(obj.keys())
        lines = [f"{prefix}{name}: {type(obj).__name__} len={len(obj)} keys={keys[:limit]!r}"]
        if level >= max_depth:
            return lines + [f"{prefix}  ... max depth reached"]
        for key in keys[:limit]:
            value = obj[key]
            if isinstance(value, Mapping):
                lines.append(f"{prefix}  {key}:")
                lines.extend(
                    describe(
                        value,
                        name=type(value).__name__,
                        level=level + 2,
                        max_depth=max_depth,
                        limit=limit,
                        max_values=max_values,
                    )
                )
            else:
                lines.extend(
                    describe(
                        value,
                        name=str(key),
                        level=level + 1,
                        max_depth=max_depth,
                        limit=limit,
                        max_values=max_values,
                    )
                )
        if len(keys) > limit:
            lines.append(f"{prefix}  ... {len(keys) - limit} more keys")
        return lines

    if _is_sequence(obj):
        lines = [f"{prefix}{name}: {type(obj).__name__} len={len(obj)}"]
        if level >= max_depth:
            return lines + [f"{prefix}  ... max depth reached"]
        for idx, value in enumerate(list(obj)[:limit]):
            lines.extend(
                describe(
                    value,
                    name=f"{name}[{idx}]",
                    level=level + 1,
                    max_depth=max_depth,
                    limit=limit,
                    max_values=max_values,
                )
            )
        if len(obj) > limit:
            lines.append(f"{prefix}  ... {len(obj) - limit} more items")
        return lines

    return [f"{prefix}{name}: {type(obj).__name__} {repr(obj)[:160]}"]


def _transition_iter(data: Any) -> list[Mapping[str, Any]]:
    if isinstance(data, Mapping):
        return [data]
    if _is_sequence(data):
        return [x for x in data if isinstance(x, Mapping)]
    return []


def _safe_array(value: Any) -> np.ndarray | None:
    try:
        arr = np.asarray(value)
    except Exception:
        return None
    if arr.dtype == object:
        return None
    return arr


def transition_statistics(data: Any) -> list[str]:
    transitions = _transition_iter(data)
    if not transitions:
        return []

    lines = ["Transition statistics:"]
    lines.append(f"  transitions: {len(transitions)}")

    actions = []
    for transition in transitions:
        if "actions" not in transition:
            continue
        arr = _safe_array(transition["actions"])
        if arr is not None:
            actions.append(arr.reshape(-1))
    if actions:
        dims = Counter(a.shape[0] for a in actions)
        common_dim = dims.most_common(1)[0][0]
        same_dim = [a for a in actions if a.shape[0] == common_dim]
        stacked = np.stack(same_dim)
        lines.append(
            "  actions:"
            f" count={len(actions)} dim_counts={dict(sorted(dims.items()))}"
            f" min={_format_number(stacked.min())}"
            f" max={_format_number(stacked.max())}"
            f" mean={_format_number(stacked.mean())}"
        )
        lines.append(
            "  first_action: "
            + np.array2string(stacked[0], precision=4, suppress_small=True)
        )
        if common_dim >= 7:
            grip = np.round(stacked[:, 6], 3)
            grip_counts = Counter(float(x) for x in grip)
            lines.append(f"  gripper_action_counts: {dict(sorted(grip_counts.items()))}")

    for key in ("rewards", "masks", "dones", "truncated"):
        values = [t[key] for t in transitions if key in t]
        if not values:
            continue
        arr = _safe_array(values)
        if arr is not None and arr.size:
            if np.issubdtype(arr.dtype, np.number) or np.issubdtype(arr.dtype, np.bool_):
                lines.append(
                    f"  {key}: count={arr.size}"
                    f" min={_format_number(arr.min())}"
                    f" max={_format_number(arr.max())}"
                    f" mean={_format_number(arr.mean())}"
                    f" nonzero={int(np.count_nonzero(arr))}"
                )
            else:
                lines.append(f"  {key}: count={arr.size} values={Counter(values)}")

    first = transitions[0]
    obs = first.get("observations")
    if isinstance(obs, Mapping):
        lines.append(f"  observation_keys: {list(obs.keys())}")
        for key, value in obs.items():
            arr = _safe_array(value)
            if arr is not None:
                lines.append(f"    obs[{key}]: shape={arr.shape} dtype={arr.dtype}")

    next_obs = first.get("next_observations")
    if isinstance(next_obs, Mapping):
        lines.append(f"  next_observation_keys: {list(next_obs.keys())}")

    return lines


def _validate_observation(value: Any, *, row_index: int, field: str) -> None:
    if not isinstance(value, Mapping):
        raise UnsupportedRlPklError(f"row {row_index} {field} must be a mapping")
    expected = {"state", *CAMERAS}
    missing = expected - set(value)
    if missing:
        raise UnsupportedRlPklError(
            f"row {row_index} {field} is missing {sorted(missing)}"
        )
    state = np.asarray(value["state"])
    if state.shape != (1, 7) or not np.all(np.isfinite(state)):
        raise UnsupportedRlPklError(
            f"row {row_index} {field}.state must be finite shape (1,7), got {state.shape}"
        )
    for camera in CAMERAS:
        image = np.asarray(value[camera])
        if image.ndim != 4 or image.shape[0] != 1 or image.shape[-1] != 3:
            raise UnsupportedRlPklError(
                f"row {row_index} {field}.{camera} must have shape (1,H,W,3), got {image.shape}"
            )
        if image.dtype != np.uint8:
            raise UnsupportedRlPklError(
                f"row {row_index} {field}.{camera} must be uint8, got {image.dtype}"
            )


def validate_rl_dataset(data: Any) -> RlDatasetInfo:
    """Accept local offline demos/classifier data and online Actor episodes."""
    if not isinstance(data, list) or not data:
        raise UnsupportedRlPklError("root must be a non-empty list")
    if not all(isinstance(row, Mapping) for row in data):
        raise UnsupportedRlPklError("every root item must be a transition mapping")

    first_info = data[0].get("infos")
    if not isinstance(first_info, Mapping):
        raise UnsupportedRlPklError("row 0 infos must be a mapping")
    if "human_classifier_label" in first_info:
        kind: Literal["demo", "reward_classifier"] = "reward_classifier"
        required_info = {
            "human_classifier_label",
            "classifier_stage",
            "source_episode",
            "source_frame",
            "offline_annotation",
        }
        label = str(first_info["human_classifier_label"])
        stage = str(first_info["classifier_stage"])
        if label not in ("success", "failure"):
            raise UnsupportedRlPklError(f"unsupported classifier label: {label!r}")
    elif (
        first_info.get("record_schema")
        == "rokae_hilserl_online_trajectory"
    ):
        kind = "online_trajectory"
        required_info = {
            "record_schema",
            "record_schema_version",
            "source_episode",
            "source_frame",
            "next_source_frame",
            "episode_step",
            "actor_step",
            "control_source",
            "policy_proposed_action",
            "executed_action",
            "action_mode",
            "action_reference",
            "ee_delta_scale_m",
            "ee_rotation_delta_scale_rad",
            "rotation_frame",
            "action_trace",
        }
        label = None
        stage = None
    elif first_info.get("action_mode") in CARTESIAN_ACTION_MODES:
        kind = "demo"
        required_info = {
            "source_episode",
            "source_frame",
            "next_source_frame",
            "action_mode",
            "action_reference",
            "ee_delta_scale_m",
            "ee_rotation_delta_scale_rad",
            "rotation_frame",
        }
        label = None
        stage = None
    else:
        raise UnsupportedRlPklError(
            "infos does not identify a manifest-v4 demo, online Actor "
            "trajectory, or reward-classifier sample"
        )

    episode = str(first_info.get("source_episode", ""))
    expected_action_mode = first_info.get("action_mode")
    if (
        kind in {"demo", "online_trajectory"}
        and expected_action_mode not in CARTESIAN_ACTION_MODES
    ):
        raise UnsupportedRlPklError(
            f"unsupported Cartesian action_mode: {expected_action_mode!r}"
        )
    expected_normalization = str(
        first_info.get(
            "cartesian_action_normalization",
            LINEAR_SCALE_CLIP_V1,
        )
    )
    for index, row in enumerate(data):
        missing = RL_REQUIRED_KEYS - set(row)
        if missing:
            raise UnsupportedRlPklError(f"row {index} is missing {sorted(missing)}")
        _validate_observation(row["observations"], row_index=index, field="observations")
        _validate_observation(
            row["next_observations"], row_index=index, field="next_observations"
        )
        action = np.asarray(row["actions"])
        if action.shape != (7,) or not np.all(np.isfinite(action)):
            raise UnsupportedRlPklError(
                f"row {index} actions must be finite shape (7,), got {action.shape}"
            )
        info = row["infos"]
        if not isinstance(info, Mapping):
            raise UnsupportedRlPklError(f"row {index} infos must be a mapping")
        missing_info = required_info - set(info)
        if missing_info:
            raise UnsupportedRlPklError(
                f"row {index} infos is missing {sorted(missing_info)}"
            )
        if str(info["source_episode"]) != episode:
            raise UnsupportedRlPklError(
                f"row {index} source_episode differs from row 0"
            )
        if kind == "reward_classifier":
            if str(info["human_classifier_label"]) != label:
                raise UnsupportedRlPklError(f"row {index} mixes classifier labels")
            if str(info["classifier_stage"]) != stage:
                raise UnsupportedRlPklError(f"row {index} mixes classifier stages")
        elif info.get("action_mode") != expected_action_mode:
            raise UnsupportedRlPklError(f"row {index} has a different action_mode")
        if kind in {"demo", "online_trajectory"} and str(
            info.get(
                "cartesian_action_normalization",
                LINEAR_SCALE_CLIP_V1,
            )
        ) != expected_normalization:
            raise UnsupportedRlPklError(
                f"row {index} has a different Cartesian normalization"
            )
        if kind == "online_trajectory":
            if info.get("record_schema") != "rokae_hilserl_online_trajectory":
                raise UnsupportedRlPklError(
                    f"row {index} has a different online record schema"
                )
            if info.get("control_source") not in {
                "policy",
                "human_intervention",
                "manual_success_boundary",
            }:
                raise UnsupportedRlPklError(
                    f"row {index} has unsupported control_source="
                    f"{info.get('control_source')!r}"
                )
            for action_name in ("policy_proposed_action", "executed_action"):
                recorded_action = np.asarray(info[action_name])
                if recorded_action.shape != (7,) or not np.all(
                    np.isfinite(recorded_action)
                ):
                    raise UnsupportedRlPklError(
                        f"row {index} {action_name} must be finite shape (7,)"
                    )
    return RlDatasetInfo(
        kind=kind,
        rows=data,
        episode=episode,
        label=label,
        stage=stage,
    )


def _state_vector(observation: Mapping[str, Any]) -> np.ndarray:
    return np.asarray(observation["state"], dtype=np.float64).reshape(7)


def _format_named_vector(names: Sequence[str], values: np.ndarray, precision: int = 5) -> str:
    return "  ".join(
        f"{name}={float(value):.{precision}f}" for name, value in zip(names, values)
    )


def _state_lines(state: np.ndarray) -> list[str]:
    return [
        f"  gripper_pose={float(state[0]):.5f}",
        "  Cartesian position: "
        + _format_named_vector(STATE_ORDER[1:4], state[1:4]),
        "  static-XYZ orientation: "
        + _format_named_vector(STATE_ORDER[4:7], state[4:7]),
    ]


def rl_row_summary(dataset: RlDatasetInfo, index: int) -> list[str]:
    row = dataset.rows[index]
    info = row["infos"]
    observation = row["observations"]
    next_observation = row["next_observations"]
    state = _state_vector(observation)
    next_state = _state_vector(next_observation)
    action = np.asarray(row["actions"], dtype=np.float64).reshape(7)

    if dataset.kind == "demo":
        heading = (
            f"DEMO TRANSITION {index + 1}/{len(dataset.rows)}    "
            f"source frame {info['source_frame']} -> {info['next_source_frame']}"
        )
    elif dataset.kind == "online_trajectory":
        heading = (
            f"ONLINE ACTOR TRANSITION {index + 1}/{len(dataset.rows)}    "
            f"control={info['control_source']}  actor_step={info['actor_step']}"
        )
    else:
        heading = (
            f"REWARD-CLASSIFIER SAMPLE {index + 1}/{len(dataset.rows)}    "
            f"label={dataset.label.upper()}  stage={dataset.stage}  "
            f"source frame={info['source_frame']}"
        )

    lines = [heading, "=" * len(heading)]
    lines.append(
        "observation_t.state  [gripper, Cartesian dc.armOut xyz(m), static-XYZ rpy(rad)]"
    )
    lines.extend(_state_lines(state))
    lines.append("")
    if dataset.kind in {"demo", "online_trajectory"}:
        translation_scale = np.asarray(info["ee_delta_scale_m"], dtype=np.float64)
        rotation_scale = float(info["ee_rotation_delta_scale_rad"])
        normalization = str(
            info.get(
                "cartesian_action_normalization",
                LINEAR_SCALE_CLIP_V1,
            )
        )
        delta_mm = (
            decode_cartesian_action(
                action[:3],
                translation_scale,
                normalization,
            )
            * 1000.0
        )
        delta_deg = np.degrees(
            decode_cartesian_action(
                action[3:6],
                rotation_scale,
                normalization,
            )
        )
        action_frame = str(
            info.get(
                "cartesian_action_frame",
                info.get("rotation_frame", "spatial_base"),
            )
        )
        frame_label = (
            "EEF/body" if action_frame == "eef_body" else "base/spatial"
        )
        gripper_text = "OPEN (+1)" if action[6] >= 0.0 else "CLOSE (-1)"
        lines.extend(
            [
                "action_t  [normalized dc.armIn(t) -> dc.armIn(t+1) command delta]",
                "  normalized translation: "
                + _format_named_vector(ACTION_ORDER[:3], action[:3]),
                f"  normalization={normalization}  frame={action_frame}",
                f"  normalized {frame_label} rotation: "
                + _format_named_vector(ACTION_ORDER[3:6], action[3:6]),
                "  decoded translation: "
                + _format_named_vector(("dx_mm", "dy_mm", "dz_mm"), delta_mm),
                f"  decoded {frame_label} rotation: "
                + _format_named_vector(("drot_x_deg", "drot_y_deg", "drot_z_deg"), delta_deg),
                f"  decoded gripper: {gripper_text}",
                f"  clipping: translation={bool(info.get('translation_component_clipped', False))}  "
                f"rotation={bool(info.get('rotation_delta_clipped', False))}",
                f"  stage_events={info.get('stage_events', [])}",
                "",
            ]
        )
        if dataset.kind == "online_trajectory":
            proposed = np.asarray(
                info["policy_proposed_action"], dtype=np.float64
            ).reshape(7)
            trace = info.get("action_trace", {})
            lines.extend(
                [
                    "online control provenance",
                    f"  control_source={info['control_source']}  "
                    f"intervened={bool(info.get('intervened', False))}",
                    "  policy proposed: "
                    + _format_named_vector(ACTION_ORDER, proposed),
                    "  actually executed: "
                    + _format_named_vector(ACTION_ORDER, action),
                    "  proposal - executed: "
                    + _format_named_vector(ACTION_ORDER, proposed - action),
                    "  dc.armIn before [mm,deg]: "
                    + np.array2string(
                        np.asarray(
                            trace.get("cartesian_command_before_mm_deg", []),
                            dtype=np.float64,
                        ),
                        precision=3,
                    ),
                    "  dc.armIn after  [mm,deg]: "
                    + np.array2string(
                        np.asarray(
                            trace.get("cartesian_command_after_mm_deg", []),
                            dtype=np.float64,
                        ),
                        precision=3,
                    ),
                    "  dc.armOut before [mm,deg]: "
                    + np.array2string(
                        np.asarray(
                            trace.get("cartesian_feedback_before_mm_deg", []),
                            dtype=np.float64,
                        ),
                        precision=3,
                    ),
                    "  dc.armOut after  [mm,deg]: "
                    + np.array2string(
                        np.asarray(
                            trace.get("cartesian_feedback_after_mm_deg", []),
                            dtype=np.float64,
                        ),
                        precision=3,
                    ),
                    "",
                ]
            )
    else:
        lines.extend(
            [
                "classifier target",
                f"  human_classifier_label={dataset.label}",
                f"  classifier_stage={dataset.stage}",
                "  actions are zero placeholders; this sample trains image classification.",
                "",
            ]
        )
    lines.append("next_observation.state")
    lines.extend(_state_lines(next_state))
    lines.extend(
        [
            "",
            "RL fields",
            f"  reward={float(row['rewards']):.1f}  mask={float(row['masks']):.1f}  "
            f"done={bool(row['dones'])}  grasp_penalty={float(row['grasp_penalty']):.1f}",
            f"  episode={dataset.episode}  alignment={info.get('source_alignment')}",
        ]
    )
    return lines


def load_pickle(path: Path) -> Any:
    with path.open("rb") as f:
        return pickle.load(f)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description=(
            "View an offline demo/reward-classifier PKL or one online Actor "
            "trajectory PKL."
        )
    )
    parser.add_argument(
        "path",
        help="Path to one supported ROKAE RL .pkl file",
    )
    parser.add_argument(
        "--cli",
        action="store_true",
        help="Print the old terminal summary instead of opening the GUI window.",
    )
    parser.add_argument(
        "--index",
        type=int,
        default=0,
        help="Initially selected transition/sample (zero-based); CLI accepts -1 to skip detail",
    )
    parser.add_argument("--limit", type=int, default=5, help="Max keys/items shown at each level.")
    parser.add_argument(
        "--tree-limit",
        type=int,
        default=20000,
        help="GUI mode: max list items/keys shown under one expanded node.",
    )
    parser.add_argument("--depth", type=int, default=6, help="Max recursive depth.")
    parser.add_argument(
        "--max-values",
        type=int,
        default=8,
        help="Max scalar values printed from small/preview arrays.",
    )
    return parser


def print_cli_summary(
    path: Path,
    data: Any,
    dataset: RlDatasetInfo,
    *,
    index: int,
    limit: int,
    depth: int,
    max_values: int,
) -> None:
    print(f"Loaded: {path}")
    print(f"File size: {path.stat().st_size / (1024 * 1024):.2f} MiB")
    print(
        f"ROKAE RL type: {dataset.kind}; episode={dataset.episode}; "
        f"{dataset.unit_name}s={len(dataset.rows)}"
    )
    if dataset.kind == "reward_classifier":
        print(f"Classifier: stage={dataset.stage}; label={dataset.label}")
    print()

    stats = transition_statistics(data)
    if stats:
        for line in stats:
            print(line)

    if index >= 0:
        if index >= len(data):
            raise IndexError(f"--index {index} out of range for root len={len(data)}")
        print()
        for line in rl_row_summary(dataset, index):
            print(line)
        print()
        print("Raw nested structure of selected row:")
        for line in describe(
            data[index], name=f"root[{index}]", limit=max(1, limit),
            max_depth=max(0, depth), max_values=max(0, max_values)
        ):
            print(line)


def _selected_image_array(value: Any) -> np.ndarray | None:
    if not isinstance(value, np.ndarray):
        return None
    arr = value
    while arr.ndim > 3 and arr.shape[0] == 1:
        arr = arr[0]
    if arr.ndim == 2:
        arr = np.repeat(arr[:, :, None], 3, axis=2)
    if arr.ndim != 3 or arr.shape[2] not in (1, 3, 4):
        return None
    if arr.shape[2] == 1:
        arr = np.repeat(arr, 3, axis=2)
    elif arr.shape[2] == 4:
        arr = arr[:, :, :3]
    if arr.dtype != np.uint8:
        arr = np.clip(arr, 0, 255).astype(np.uint8)
    # Rokae HIL-SERL images are decoded with cv2, so stored arrays are usually BGR.
    return arr[:, :, ::-1].copy()


def _photo_image_from_array(tk_module: Any, arr: np.ndarray, *, max_side: int = 380) -> Any:
    h, w = arr.shape[:2]
    if h <= 0 or w <= 0:
        return None
    scale = max(1, min(max_side // max(h, w), 4))
    if scale > 1:
        arr = np.repeat(np.repeat(arr, scale, axis=0), scale, axis=1)
        h, w = arr.shape[:2]
    ppm = b"P6\n%d %d\n255\n" % (w, h) + arr[:, :, :3].tobytes()
    return tk_module.PhotoImage(data=ppm, format="PPM")


class PklTreeViewer:
    def __init__(
        self,
        tk_module: Any,
        ttk_module: Any,
        filedialog_module: Any,
        root: Any,
        path: Path,
        data: Any,
        dataset: RlDatasetInfo,
        args: Any,
    ):
        self.tk = tk_module
        self.ttk = ttk_module
        self.filedialog = filedialog_module
        self.root = root
        self.path = path
        self.data = data
        self.dataset = dataset
        self.args = args
        self.item_values: dict[str, tuple[str, Any]] = {}
        self.image_refs: dict[tuple[str, str], Any] = {}
        self.image_labels: dict[tuple[str, str], Any] = {}
        self.current_index = 0
        self.slider_updating = False

        self.root.title("view_pkl.py - ROKAE RL transition viewer")
        screen_width = int(self.root.winfo_screenwidth())
        screen_height = int(self.root.winfo_screenheight())
        window_width = min(1580, max(1100, screen_width - 80))
        window_height = min(940, max(760, screen_height - 80))
        self.root.geometry(f"{window_width}x{window_height}")
        self._build_widgets()
        self.load_data(path, data, dataset)

    def _build_widgets(self) -> None:
        top = self.ttk.Frame(self.root, padding=6)
        top.pack(fill=self.tk.X)

        self.path_var = self.tk.StringVar()
        self.path_entry = self.ttk.Entry(top, textvariable=self.path_var)
        self.path_entry.pack(side=self.tk.LEFT, fill=self.tk.X, expand=True, padx=(0, 6))

        self.open_button = self.ttk.Button(top, text="Open...", command=self._open_file)
        self.open_button.pack(side=self.tk.LEFT)

        navigation = self.ttk.Frame(self.root, padding=(6, 0, 6, 6))
        navigation.pack(fill=self.tk.X)
        self.kind_var = self.tk.StringVar()
        self.kind_label = self.ttk.Label(
            navigation, textvariable=self.kind_var, width=46, anchor=self.tk.W
        )
        self.kind_label.pack(side=self.tk.LEFT, padx=(0, 8))
        self.previous_button = self.ttk.Button(
            navigation, text="◀ Previous", command=lambda: self._step_transition(-1)
        )
        self.previous_button.pack(side=self.tk.LEFT)
        self.transition_scale = self.tk.Scale(
            navigation,
            from_=0,
            to=0,
            orient=self.tk.HORIZONTAL,
            resolution=1,
            showvalue=False,
            command=self._on_transition_scale,
        )
        self.transition_scale.pack(side=self.tk.LEFT, fill=self.tk.X, expand=True, padx=8)
        self.index_var = self.tk.StringVar()
        self.index_label = self.ttk.Label(
            navigation, textvariable=self.index_var, width=24, anchor=self.tk.CENTER
        )
        self.index_label.pack(side=self.tk.LEFT)
        self.next_button = self.ttk.Button(
            navigation, text="Next ▶", command=lambda: self._step_transition(1)
        )
        self.next_button.pack(side=self.tk.LEFT)

        main = self.ttk.PanedWindow(self.root, orient=self.tk.HORIZONTAL)
        main.pack(fill=self.tk.BOTH, expand=True, padx=6, pady=(0, 6))

        tree_frame = self.ttk.Frame(main)
        detail_frame = self.ttk.Frame(main)
        main.add(tree_frame, weight=1)
        main.add(detail_frame, weight=3)

        self.tree = self.ttk.Treeview(tree_frame, show="tree")
        tree_scroll_y = self.ttk.Scrollbar(tree_frame, orient=self.tk.VERTICAL, command=self.tree.yview)
        tree_scroll_x = self.ttk.Scrollbar(tree_frame, orient=self.tk.HORIZONTAL, command=self.tree.xview)
        self.tree.configure(yscrollcommand=tree_scroll_y.set, xscrollcommand=tree_scroll_x.set)
        self.tree.grid(row=0, column=0, sticky="nsew")
        tree_scroll_y.grid(row=0, column=1, sticky="ns")
        tree_scroll_x.grid(row=1, column=0, sticky="ew")
        tree_frame.rowconfigure(0, weight=1)
        tree_frame.columnconfigure(0, weight=1)

        self.detail = self.tk.Text(detail_frame, wrap="none", height=18)
        detail_scroll_y = self.ttk.Scrollbar(detail_frame, orient=self.tk.VERTICAL, command=self.detail.yview)
        detail_scroll_x = self.ttk.Scrollbar(detail_frame, orient=self.tk.HORIZONTAL, command=self.detail.xview)
        self.detail.configure(yscrollcommand=detail_scroll_y.set, xscrollcommand=detail_scroll_x.set)
        self.detail.grid(row=0, column=0, sticky="nsew")
        detail_scroll_y.grid(row=0, column=1, sticky="ns")
        detail_scroll_x.grid(row=1, column=0, sticky="ew")

        image_frame = self.ttk.LabelFrame(
            detail_frame,
            text="Images stored in the PKL (displayed RGB; arrays are BGR)",
            padding=6,
        )
        image_frame.grid(row=2, column=0, sticky="nsew", pady=(8, 0))
        for image_row, observation_key in enumerate(
            ("observations", "next_observations")
        ):
            for column, camera in enumerate(CAMERAS):
                cell = self.ttk.Frame(image_frame, padding=3)
                cell.grid(row=image_row, column=column, sticky="nsew")
                title = (
                    "observation_t" if observation_key == "observations"
                    else "next_observation"
                )
                self.ttk.Label(
                    cell, text=f"{title} / {camera}", anchor=self.tk.CENTER
                ).pack(fill=self.tk.X)
                label = self.ttk.Label(cell, anchor=self.tk.CENTER)
                label.pack(fill=self.tk.BOTH, expand=True)
                label.bind("<MouseWheel>", self._on_mouse_wheel)
                label.bind("<Button-4>", lambda _event: self._step_transition(-1))
                label.bind("<Button-5>", lambda _event: self._step_transition(1))
                self.image_labels[(observation_key, camera)] = label
        for column in range(len(CAMERAS)):
            image_frame.columnconfigure(column, weight=1)
        for image_row in range(2):
            image_frame.rowconfigure(image_row, weight=1)
        detail_frame.rowconfigure(0, weight=1)
        detail_frame.rowconfigure(2, weight=2)
        detail_frame.columnconfigure(0, weight=1)

        self.status_var = self.tk.StringVar()
        self.status = self.ttk.Label(self.root, textvariable=self.status_var, anchor=self.tk.W)
        self.status.pack(fill=self.tk.X, padx=6, pady=(0, 6))

        self.tree.bind("<<TreeviewOpen>>", self._on_open)
        self.tree.bind("<<TreeviewSelect>>", self._on_select)
        self.root.bind("<Left>", lambda _event: self._step_transition(-1))
        self.root.bind("<Right>", lambda _event: self._step_transition(1))
        self.root.bind("<Home>", lambda _event: self._show_transition(0))
        self.root.bind(
            "<End>", lambda _event: self._show_transition(len(self.dataset.rows) - 1)
        )

    def load_data(
        self, path: Path, data: Any, dataset: RlDatasetInfo
    ) -> None:
        self.path = path
        self.data = data
        self.dataset = dataset
        self.path_var.set(str(path))
        self.item_values.clear()
        for item in self.tree.get_children(""):
            self.tree.delete(item)
        root_item = self._insert_node("", "root", "root", data)
        self.tree.selection_set(root_item)
        self.tree.focus(root_item)
        self.slider_updating = True
        self.transition_scale.configure(to=max(0, len(dataset.rows) - 1))
        self.slider_updating = False
        initial = min(max(0, int(self.args.index)), len(dataset.rows) - 1)
        self._show_transition(initial)
        # Tree selection notifications are delivered asynchronously; restore
        # the purpose-built transition view after the initial root selection.
        self.root.after_idle(lambda selected=initial: self._show_transition(selected))
        self.status_var.set(
            f"Loaded validated {dataset.kind}: {path} "
            f"({path.stat().st_size / (1024 * 1024):.2f} MiB)"
        )

    def _on_transition_scale(self, value: str) -> None:
        if self.slider_updating:
            return
        self._show_transition(int(round(float(value))), update_slider=False)

    def _on_mouse_wheel(self, event: Any) -> str:
        self._step_transition(-1 if event.delta > 0 else 1)
        return "break"

    def _step_transition(self, delta: int) -> str:
        target = min(
            max(0, self.current_index + int(delta)), len(self.dataset.rows) - 1
        )
        self._show_transition(target)
        return "break"

    def _show_transition(self, index: int, *, update_slider: bool = True) -> None:
        index = min(max(0, int(index)), len(self.dataset.rows) - 1)
        self.current_index = index
        if update_slider:
            self.slider_updating = True
            self.transition_scale.set(index)
            self.slider_updating = False
        unit = self.dataset.unit_name
        self.index_var.set(f"{unit} {index + 1} / {len(self.dataset.rows)}")
        if self.dataset.kind == "demo":
            self.kind_var.set(
                f"DEMO · episode {self.dataset.episode} · transition trajectory"
            )
        elif self.dataset.kind == "online_trajectory":
            self.kind_var.set(
                f"ONLINE ACTOR · episode {self.dataset.episode} · "
                "Policy + VR trajectory"
            )
        else:
            self.kind_var.set(
                f"REWARD CLASSIFIER · {self.dataset.stage} · "
                f"{self.dataset.label.upper()}"
            )
        self.previous_button.configure(state="disabled" if index == 0 else "normal")
        self.next_button.configure(
            state="disabled" if index == len(self.dataset.rows) - 1 else "normal"
        )
        self._set_detail_text(rl_row_summary(self.dataset, index))
        row = self.dataset.rows[index]
        for observation_key in ("observations", "next_observations"):
            observation = row[observation_key]
            for camera in CAMERAS:
                key = (observation_key, camera)
                image = _selected_image_array(observation[camera])
                if image is None:
                    self.image_refs.pop(key, None)
                    self.image_labels[key].configure(image="", text="invalid image")
                    continue
                photo = _photo_image_from_array(self.tk, image, max_side=300)
                self.image_refs[key] = photo
                self.image_labels[key].configure(image=photo, text="")

    def _set_detail_text(self, lines: Sequence[str]) -> None:
        self.detail.configure(state=self.tk.NORMAL)
        self.detail.delete("1.0", self.tk.END)
        self.detail.insert(self.tk.END, "\n".join(lines))
        self.detail.configure(state=self.tk.DISABLED)

    def _insert_node(self, parent: str, name: str, path: str, value: Any) -> str:
        item = self.tree.insert(parent, self.tk.END, text=_tree_label(name, value), open=False)
        self.item_values[item] = (path, value)
        if _has_tree_children(value):
            self.tree.insert(item, self.tk.END, text="loading...")
        return item

    def _on_open(self, _event: Any) -> None:
        item = self.tree.focus()
        children = self.tree.get_children(item)
        if not children:
            return
        if len(children) != 1 or self.tree.item(children[0], "text") != "loading...":
            return
        self.tree.delete(children[0])
        path, value = self.item_values[item]
        for entry in iter_tree_children(value, path, limit=max(1, self.args.tree_limit)):
            self._insert_node(item, entry.label, entry.path, entry.value)

    def _on_select(self, _event: Any) -> None:
        selection = self.tree.selection()
        if not selection:
            return
        if selection[0] not in self.item_values:
            return
        path, value = self.item_values[selection[0]]
        self._show_value(path, value)

    def _show_value(self, path: str, value: Any) -> None:
        lines = [f"Path: {path}", f"Type: {type(value).__name__}", ""]
        lines.extend(
            describe(
                value,
                name=path,
                max_depth=max(0, self.args.depth),
                limit=max(1, self.args.limit),
                max_values=max(0, self.args.max_values),
            )
        )
        if path == "root":
            stats = transition_statistics(value)
            if stats:
                lines.extend(["", *stats])
        lines.extend(
            [
                "",
                "Raw-tree selection shown above. Use the navigation bar to return to",
                "the highlighted observation -> action/reward -> next_observation view.",
            ]
        )
        self._set_detail_text(lines)

    def _open_file(self) -> None:
        selected = self.filedialog.askopenfilename(
            title="Open pkl file",
            initialdir=str(self.path.parent),
            filetypes=[("Pickle files", "*.pkl"), ("All files", "*")],
        )
        if not selected:
            return
        path = Path(selected).expanduser().resolve()
        try:
            data = load_pickle(path)
            dataset = validate_rl_dataset(data)
        except Exception as exc:  # noqa: BLE001
            self.status_var.set(f"Failed to load {path}: {exc}")
            return
        self.load_data(path, data, dataset)


def run_gui(
    path: Path, data: Any, dataset: RlDatasetInfo, args: Any
) -> int:
    try:
        import tkinter as tk
        from tkinter import filedialog, ttk
    except Exception as exc:  # noqa: BLE001
        print(f"Cannot import tkinter: {exc}")
        print("Use --cli for terminal summary mode.")
        return 2

    try:
        root = tk.Tk()
    except tk.TclError as exc:
        print(f"Cannot open GUI window: {exc}")
        print("If you are on SSH, enable X11 forwarding or use: python view_pkl.py --cli")
        return 2
    PklTreeViewer(tk, ttk, filedialog, root, path, data, dataset, args)
    root.mainloop()
    return 0


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    path = Path(args.path).expanduser().resolve()
    if not path.is_file():
        print(f"PKL file not found: {path}")
        return 2
    if path.suffix.lower() != ".pkl":
        print(f"Expected a .pkl file: {path}")
        return 2
    try:
        data = load_pickle(path)
        dataset = validate_rl_dataset(data)
    except (OSError, pickle.UnpicklingError, UnsupportedRlPklError, ValueError) as exc:
        print(f"Cannot load supported ROKAE RL PKL: {exc}")
        return 2
    if args.cli:
        print_cli_summary(
            path,
            data,
            dataset,
            index=args.index,
            limit=args.limit,
            depth=args.depth,
            max_values=args.max_values,
        )
        return 0
    return run_gui(path, data, dataset, args)


if __name__ == "__main__":
    raise SystemExit(main())
