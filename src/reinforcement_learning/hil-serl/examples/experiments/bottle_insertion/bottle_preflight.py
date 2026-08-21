#!/usr/bin/env python3
"""ROS-free Bottle v8 dataset, split, and artifact preflight.

This module intentionally depends only on the Python standard library and
NumPy.  It never imports a task config, constructs an environment, initializes
ROS, or touches robot shared memory.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import pickle
import re
import sys
from dataclasses import dataclass
from pathlib import Path

import numpy as np


MANIFEST_SCHEMA = "rokae_rl_derived_dataset"
MANIFEST_SCHEMA_VERSION = 8
ACTION_CONTRACT_VERSION = 8
CARTESIAN_ACTION_FRAME = "eef_body"
CARTESIAN_ACTION_NORMALIZATION = "cube_to_ball_v1"
TRANSLATION_MAX_NORM_M = 0.03
ROTATION_MAX_NORM_RAD = math.radians(2.0)
CONTROL_HZ = 10.0
TRANSITION_PERIOD_S = 0.1
POLICY_CAMERA_KEYS = ("left", "right")

SPLIT_SCHEMA = "rokae_bottle_demo_split"
SPLIT_SCHEMA_VERSION = 1
ARTIFACT_SCHEMA = "rokae_bottle_artifact_family"
ARTIFACT_SCHEMA_VERSION = 1
ARTIFACT_MARKER = "artifact_family.json"
ARTIFACT_FAMILIES = frozenset({"sac", "imitation"})
_SHA256_RE = re.compile(r"[0-9a-f]{64}")

CANONICAL_POLICY_GATE_EPISODES = (
    "16_20_45",
    "16_22_37",
    "16_24_31",
    "16_26_20",
    "16_28_03",
    "16_29_53",
)


def canonical_json_bytes(value):
    return (
        json.dumps(
            value,
            sort_keys=True,
            separators=(",", ":"),
            ensure_ascii=False,
            allow_nan=False,
        )
        + "\n"
    ).encode("utf-8")


def _sha256_bytes(data):
    return hashlib.sha256(data).hexdigest()


def _sha256_file(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _exact_nonnegative_int(value, field):
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"{field} must be an exact nonnegative integer")
    return value


def _close_number(value, expected, field):
    if (
        isinstance(value, bool)
        or not isinstance(value, (int, float))
        or not math.isfinite(float(value))
        or not math.isclose(
            float(value), float(expected), rel_tol=1e-12, abs_tol=1e-12
        )
    ):
        raise ValueError(f"{field} must be {expected!r}, got {value!r}")


def _read_checksummed_json(path, *, expected_filename=None):
    path = Path(path).expanduser().resolve()
    if not path.is_file():
        raise ValueError(f"missing JSON document: {path}")
    checksum_path = path.with_suffix(".sha256")
    if not checksum_path.is_file():
        raise ValueError(f"missing checksum file: {checksum_path}")
    fields = checksum_path.read_text(encoding="utf-8").split()
    expected_name = expected_filename or path.name
    if len(fields) != 2 or fields[1] != expected_name:
        raise ValueError(f"invalid checksum file: {checksum_path}")
    if _SHA256_RE.fullmatch(fields[0]) is None:
        raise ValueError(f"invalid SHA256 in checksum file: {checksum_path}")
    data = path.read_bytes()
    digest = _sha256_bytes(data)
    if digest != fields[0]:
        raise ValueError(f"SHA256 mismatch: {path}")
    try:
        document = json.loads(data)
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"invalid JSON document: {path}") from exc
    return document, digest


def _validate_manifest_contract(manifest):
    if not isinstance(manifest, dict) or manifest.get("schema") != MANIFEST_SCHEMA:
        raise ValueError("unexpected Bottle Demo manifest schema")
    if manifest.get("schema_version") != MANIFEST_SCHEMA_VERSION:
        raise ValueError(
            "Bottle Demo requires independent manifest schema_version 8"
        )
    config = manifest.get("config")
    if not isinstance(config, dict):
        raise ValueError("Bottle Demo manifest config must be an object")
    if config.get("action_contract_version") != ACTION_CONTRACT_VERSION:
        raise ValueError("Bottle Demo requires action_contract_version 8")
    exact = {
        "cartesian_action_frame": CARTESIAN_ACTION_FRAME,
        "cartesian_action_normalization": CARTESIAN_ACTION_NORMALIZATION,
    }
    for field, expected in exact.items():
        if config.get(field) != expected:
            raise ValueError(
                f"Bottle Demo {field} must be {expected!r}, "
                f"got {config.get(field)!r}"
            )
    for field, expected in (
        ("translation_max_norm_m", TRANSLATION_MAX_NORM_M),
        ("rotation_max_norm_rad", ROTATION_MAX_NORM_RAD),
        ("demo_hz", CONTROL_HZ),
        ("demo_transition_period_s", TRANSITION_PERIOD_S),
    ):
        _close_number(config.get(field), expected, f"manifest.config.{field}")
    if config.get("image_size") not in (None, [128, 128]):
        raise ValueError("Bottle Demo image_size must be [128, 128]")
    return config


@dataclass(frozen=True)
class DemoSplitEntry:
    episode: str
    path: str
    transitions: int
    sha256: str
    absolute_path: Path


@dataclass(frozen=True)
class DemoPartition:
    name: str
    entries: tuple[DemoSplitEntry, ...]

    @property
    def demo_paths(self):
        return tuple(entry.absolute_path for entry in self.entries)

    @property
    def selected_transition_count(self):
        return sum(entry.transitions for entry in self.entries)


@dataclass(frozen=True)
class DemoSplitSelection:
    split_path: Path
    split_sha256: str
    manifest_path: Path
    manifest_sha256: str
    dataset_transition_count: int
    training: DemoPartition
    policy_gate: DemoPartition


def _manifest_entries(manifest_path, manifest, *, hash_files):
    root = Path(manifest_path).resolve().parent
    episodes = manifest.get("episodes")
    if not isinstance(episodes, list):
        raise ValueError("manifest.episodes must be a list")
    entries = []
    seen_episodes = set()
    seen_paths = set()
    for index, item in enumerate(episodes):
        if not isinstance(item, dict) or not isinstance(item.get("demo"), dict):
            raise ValueError(f"manifest.episodes[{index}] has no Demo entry")
        episode = item.get("episode")
        relative = item["demo"].get("path")
        if not isinstance(episode, str) or not episode:
            raise ValueError(f"manifest.episodes[{index}].episode is invalid")
        if not isinstance(relative, str) or not relative:
            raise ValueError(f"manifest.episodes[{index}].demo.path is invalid")
        relative_path = Path(relative)
        if relative_path.is_absolute():
            raise ValueError("Demo manifest paths must be relative")
        absolute = (root / relative_path).resolve()
        try:
            absolute.relative_to(root)
        except ValueError as exc:
            raise ValueError("Demo manifest path escapes the dataset root") from exc
        if episode in seen_episodes or absolute in seen_paths:
            raise ValueError("Demo manifest contains duplicate episode/path entries")
        if not absolute.is_file():
            raise ValueError(f"Demo PKL is missing: {absolute}")
        transitions = _exact_nonnegative_int(
            item["demo"].get("transitions"),
            f"manifest.episodes[{index}].demo.transitions",
        )
        if transitions <= 0:
            raise ValueError("Demo episodes must contain at least one transition")
        entries.append(
            {
                "episode": episode,
                "path": relative_path.as_posix(),
                "transitions": transitions,
                "sha256": _sha256_file(absolute) if hash_files else None,
                "absolute_path": absolute,
            }
        )
        seen_episodes.add(episode)
        seen_paths.add(absolute)
    dataset_count = _exact_nonnegative_int(
        manifest.get("counts", {}).get("demo_transitions"),
        "manifest.counts.demo_transitions",
    )
    if sum(item["transitions"] for item in entries) != dataset_count:
        raise ValueError("manifest Demo transition total is inconsistent")
    if manifest.get("counts", {}).get("episodes") not in (None, len(entries)):
        raise ValueError("manifest episode count is inconsistent")
    return entries, dataset_count


def _canonical_partitions(entries):
    by_episode = {item["episode"]: item for item in entries}
    missing = [ep for ep in CANONICAL_POLICY_GATE_EPISODES if ep not in by_episode]
    if missing:
        raise ValueError(f"canonical Policy-gate episodes are missing: {missing}")
    gate_set = set(CANONICAL_POLICY_GATE_EPISODES)
    training = [item for item in entries if item["episode"] not in gate_set]
    gate = [by_episode[episode] for episode in CANONICAL_POLICY_GATE_EPISODES]
    if len(entries) != 30 or len(training) != 24 or len(gate) != 6:
        raise ValueError("canonical Bottle split requires exactly 24 train and 6 gate episodes")
    return training, gate


def _public_split_entry(item):
    return {
        "episode": item["episode"],
        "path": item["path"],
        "transitions": item["transitions"],
        "sha256": item["sha256"],
    }


def create_canonical_demo_split(manifest_path, split_path):
    manifest_path = Path(manifest_path).expanduser().resolve()
    split_path = Path(split_path).expanduser().resolve()
    if split_path.parent != manifest_path.parent:
        raise ValueError("Demo split must be stored beside manifest.json")
    if split_path.exists() or split_path.with_suffix(".sha256").exists():
        raise FileExistsError(f"refusing to replace existing Demo split: {split_path}")
    manifest, manifest_sha256 = _read_checksummed_json(
        manifest_path, expected_filename="manifest.json"
    )
    _validate_manifest_contract(manifest)
    entries, dataset_count = _manifest_entries(
        manifest_path, manifest, hash_files=True
    )
    training, gate = _canonical_partitions(entries)
    document = {
        "schema": SPLIT_SCHEMA,
        "schema_version": SPLIT_SCHEMA_VERSION,
        "manifest": {
            "path": "manifest.json",
            "sha256": manifest_sha256,
            "dataset_transition_count": dataset_count,
        },
        "action": {
            "version": ACTION_CONTRACT_VERSION,
            "frame": CARTESIAN_ACTION_FRAME,
            "normalization": CARTESIAN_ACTION_NORMALIZATION,
            "translation_max_norm_m": TRANSLATION_MAX_NORM_M,
            "rotation_max_norm_rad": ROTATION_MAX_NORM_RAD,
        },
        "policy_camera_keys": list(POLICY_CAMERA_KEYS),
        "training": [_public_split_entry(item) for item in training],
        "policy_gate": [_public_split_entry(item) for item in gate],
    }
    data = canonical_json_bytes(document)
    digest = _sha256_bytes(data)
    split_path.parent.mkdir(parents=True, exist_ok=True)
    with split_path.open("xb") as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())
    checksum_path = split_path.with_suffix(".sha256")
    with checksum_path.open("x", encoding="utf-8") as stream:
        stream.write(f"{digest}  {split_path.name}\n")
        stream.flush()
        os.fsync(stream.fileno())
    return digest


def _validate_normalized_action(action, *, context):
    array = np.asarray(action)
    if array.shape != (7,) or not np.issubdtype(array.dtype, np.number):
        raise ValueError(f"{context} normalized action must have numeric shape (7,)")
    values = np.asarray(array, dtype=np.float64)
    if not np.all(np.isfinite(values)):
        raise ValueError(f"{context} normalized action must be finite")
    if np.any(np.abs(values[:6]) > 1.0):
        raise ValueError(f"{context} normalized action lies outside the v8 cube")
    if values[6] < -1.0 or values[6] > 1.0:
        raise ValueError(f"{context} normalized action gripper value is invalid")


def _validate_observation(observation, *, context):
    if not isinstance(observation, dict):
        raise ValueError(f"{context} must be an observation mapping")
    state = np.asarray(observation.get("state"))
    if state.shape != (1, 7) or not np.all(np.isfinite(state)):
        raise ValueError(f"{context} state must be finite with shape (1, 7)")
    for camera in POLICY_CAMERA_KEYS:
        image = np.asarray(observation.get(camera))
        if image.shape != (1, 128, 128, 3):
            raise ValueError(
                f"{context} {camera} image must have shape (1, 128, 128, 3)"
            )
        if not np.issubdtype(image.dtype, np.number) or not np.all(np.isfinite(image)):
            raise ValueError(f"{context} {camera} image must be finite numeric data")


def _validate_demo_rows(entry):
    try:
        with entry.absolute_path.open("rb") as stream:
            transitions = pickle.load(stream)
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"invalid trusted Demo PKL: {entry.absolute_path}") from exc
    if not isinstance(transitions, (list, tuple)):
        raise ValueError(f"Demo PKL must contain a transition sequence: {entry.absolute_path}")
    if len(transitions) != entry.transitions:
        raise ValueError(f"Demo transition count mismatch: {entry.absolute_path}")
    for index, transition in enumerate(transitions):
        context = f"{entry.episode}[{index}]"
        if not isinstance(transition, dict):
            raise ValueError(f"{context} transition must be a mapping")
        _validate_normalized_action(transition.get("actions"), context=context)
        _validate_observation(
            transition.get("observations"), context=f"{context}.observations"
        )
        _validate_observation(
            transition.get("next_observations"),
            context=f"{context}.next_observations",
        )
        for scalar in ("rewards", "masks"):
            value = np.asarray(transition.get(scalar))
            if value.size != 1 or not np.all(np.isfinite(value)):
                raise ValueError(f"{context}.{scalar} must be one finite scalar")
        if "dones" not in transition:
            raise ValueError(f"{context}.dones is missing")


def _entry_from_document(root, item, expected, *, partition, index):
    if not isinstance(item, dict):
        raise ValueError(f"split.{partition}[{index}] must be an object")
    public_expected = {
        "episode": expected["episode"],
        "path": expected["path"],
        "transitions": expected["transitions"],
    }
    if any(item.get(field) != value for field, value in public_expected.items()):
        raise ValueError(f"split.{partition}[{index}] does not match manifest/hash")
    if _SHA256_RE.fullmatch(str(item.get("sha256", ""))) is None:
        raise ValueError(f"split.{partition}[{index}] has an invalid PKL SHA256")
    absolute = (root / item["path"]).resolve()
    try:
        absolute.relative_to(root)
    except ValueError as exc:
        raise ValueError("split Demo path escapes dataset root") from exc
    if _sha256_file(absolute) != item["sha256"]:
        raise ValueError(f"Demo PKL SHA256 mismatch: {absolute}")
    return DemoSplitEntry(
        episode=item["episode"],
        path=item["path"],
        transitions=item["transitions"],
        sha256=item["sha256"],
        absolute_path=absolute,
    )


def validate_demo_split(split_path, *, validate_rows=True):
    split_path = Path(split_path).expanduser().resolve()
    document, split_sha256 = _read_checksummed_json(split_path)
    if not isinstance(document, dict) or document.get("schema") != SPLIT_SCHEMA:
        raise ValueError("unexpected Bottle Demo split schema")
    if document.get("schema_version") != SPLIT_SCHEMA_VERSION:
        raise ValueError("Bottle Demo split schema_version mismatch")
    root = split_path.parent
    manifest_binding = document.get("manifest")
    if not isinstance(manifest_binding, dict) or manifest_binding.get("path") != "manifest.json":
        raise ValueError("Bottle Demo split manifest binding is invalid")
    manifest_path = (root / "manifest.json").resolve()
    manifest, manifest_sha256 = _read_checksummed_json(
        manifest_path, expected_filename="manifest.json"
    )
    _validate_manifest_contract(manifest)
    if manifest_binding.get("sha256") != manifest_sha256:
        raise ValueError("Bottle Demo split manifest SHA256 mismatch")
    manifest_entries, dataset_count = _manifest_entries(
        manifest_path, manifest, hash_files=False
    )
    if manifest_binding.get("dataset_transition_count") != dataset_count:
        raise ValueError("Bottle Demo split transition count mismatch")
    expected_training, expected_gate = _canonical_partitions(manifest_entries)
    raw_training = document.get("training")
    raw_gate = document.get("policy_gate")
    if not isinstance(raw_training, list) or not isinstance(raw_gate, list):
        raise ValueError("Bottle Demo split partitions must be lists")
    actual_partition = (
        tuple(item.get("episode") for item in raw_training if isinstance(item, dict)),
        tuple(item.get("episode") for item in raw_gate if isinstance(item, dict)),
    )
    expected_partition = (
        tuple(item["episode"] for item in expected_training),
        tuple(item["episode"] for item in expected_gate),
    )
    if actual_partition != expected_partition:
        raise ValueError("Bottle Demo split does not use the canonical 24/6 partition")
    expected_action = {
        "version": ACTION_CONTRACT_VERSION,
        "frame": CARTESIAN_ACTION_FRAME,
        "normalization": CARTESIAN_ACTION_NORMALIZATION,
        "translation_max_norm_m": TRANSLATION_MAX_NORM_M,
        "rotation_max_norm_rad": ROTATION_MAX_NORM_RAD,
    }
    if document.get("action") != expected_action:
        raise ValueError("Bottle Demo split action contract mismatch")
    if document.get("policy_camera_keys") != list(POLICY_CAMERA_KEYS):
        raise ValueError("Bottle Demo split Policy camera order mismatch")
    training = tuple(
        _entry_from_document(
            root, item, expected, partition="training", index=index
        )
        for index, (item, expected) in enumerate(zip(raw_training, expected_training))
    )
    gate = tuple(
        _entry_from_document(
            root, item, expected, partition="policy_gate", index=index
        )
        for index, (item, expected) in enumerate(zip(raw_gate, expected_gate))
    )
    if validate_rows:
        for entry in (*training, *gate):
            _validate_demo_rows(entry)
    return DemoSplitSelection(
        split_path=split_path,
        split_sha256=split_sha256,
        manifest_path=manifest_path,
        manifest_sha256=manifest_sha256,
        dataset_transition_count=dataset_count,
        training=DemoPartition("training", training),
        policy_gate=DemoPartition("policy_gate", gate),
    )


def require_exact_demo_paths(paths, partition, *, label):
    actual = tuple(Path(path).expanduser().resolve() for path in paths or ())
    if actual != partition.demo_paths:
        raise ValueError(
            f"Bottle {label} paths must equal the exact canonical {label} partition"
        )
    return actual


def _artifact_document(family, selection):
    if family not in ARTIFACT_FAMILIES:
        raise ValueError(f"unsupported Bottle artifact family: {family!r}")
    return {
        "schema": ARTIFACT_SCHEMA,
        "schema_version": ARTIFACT_SCHEMA_VERSION,
        "family": family,
        "action": {
            "version": ACTION_CONTRACT_VERSION,
            "frame": CARTESIAN_ACTION_FRAME,
            "normalization": CARTESIAN_ACTION_NORMALIZATION,
            "translation_max_norm_m": TRANSLATION_MAX_NORM_M,
            "rotation_max_norm_rad": ROTATION_MAX_NORM_RAD,
        },
        "policy_camera_keys": list(POLICY_CAMERA_KEYS),
        "demos": {
            "manifest_sha256": selection.manifest_sha256,
            "split_sha256": selection.split_sha256,
            "dataset_transition_count": selection.dataset_transition_count,
            "training_transition_count": selection.training.selected_transition_count,
            "policy_gate_transition_count": selection.policy_gate.selected_transition_count,
        },
    }


def ensure_artifact_family(checkpoint_path, *, family, selection, create):
    root = Path(checkpoint_path).expanduser().resolve()
    marker_path = root / ARTIFACT_MARKER
    expected = _artifact_document(family, selection)
    if not marker_path.is_file():
        if not create:
            raise ValueError(f"missing artifact-family marker: {marker_path}")
        if root.exists() and any(root.iterdir()):
            raise ValueError(
                f"missing artifact-family marker in nonempty run: {root}"
            )
        root.mkdir(parents=True, exist_ok=True)
        data = canonical_json_bytes(expected)
        with marker_path.open("xb") as stream:
            stream.write(data)
            stream.flush()
            os.fsync(stream.fileno())
    try:
        actual = json.loads(marker_path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"invalid artifact-family marker: {marker_path}") from exc
    if actual.get("family") != family:
        raise ValueError(
            f"Bottle artifact family mismatch: expected {family!r}, "
            f"got {actual.get('family')!r}"
        )
    if actual != expected:
        raise ValueError(f"immutable Bottle artifact-family contract mismatch: {marker_path}")
    if family == "imitation" and (root / "run_contract.json").exists():
        raise ValueError("imitation artifact root contains a SAC run contract")
    return actual


def inspect_artifact_family(checkpoint_path, *, family, selection):
    root = Path(checkpoint_path).expanduser().resolve()
    marker = root / ARTIFACT_MARKER
    if marker.is_file():
        return ensure_artifact_family(
            root, family=family, selection=selection, create=False
        )
    if root.exists() and any(root.iterdir()):
        raise ValueError(f"missing artifact-family marker in nonempty run: {root}")
    return None


def validate_sac_run_contract_binding(checkpoint_path, selection, *, required):
    path = Path(checkpoint_path).expanduser().resolve() / "run_contract.json"
    if not path.is_file():
        if required:
            raise ValueError(f"missing Bottle SAC run contract: {path}")
        return None
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"invalid Bottle SAC run contract: {path}") from exc
    if (
        not isinstance(document, dict)
        or document.get("schema") != "rokae_bottle_sac_run_contract"
        or document.get("schema_version") != 1
    ):
        raise ValueError("Bottle SAC run contract schema mismatch")
    _exact_nonnegative_int(document.get("seed"), "run_contract.seed")
    algorithm = document.get("algorithm")
    if not isinstance(algorithm, dict):
        raise ValueError("Bottle SAC run contract algorithm is missing")
    expected_algorithm = {
        "name": "SAC-RLPD",
        "revision": "bottle-sac-pure-rlpd-v1",
        "cta_ratio": 2,
        "actor_updates_per_online_row": 4,
        "critic_updates_per_online_row": 8,
        "pure_sac_no_bc_anchor": True,
    }
    if any(algorithm.get(key) != value for key, value in expected_algorithm.items()):
        raise ValueError("Bottle SAC run contract algorithm mismatch")
    warmup = _exact_nonnegative_int(
        algorithm.get("configured_demo_warmup_steps"),
        "run_contract.configured_demo_warmup_steps",
    )
    del warmup
    batch_size = _exact_nonnegative_int(
        algorithm.get("batch_size"), "run_contract.batch_size"
    )
    if batch_size <= 0 or batch_size % 2:
        raise ValueError("Bottle SAC run contract batch_size must be positive/even")
    _close_number(algorithm.get("discount"), 0.97, "run_contract.discount")
    _close_number(
        algorithm.get("policy_init_final"),
        0.05,
        "run_contract.policy_init_final",
    )
    demos = document.get("demos") if isinstance(document, dict) else None
    exact = {
        "manifest_sha256": selection.manifest_sha256,
        "split_fingerprint": selection.split_sha256,
        "dataset_transition_count": selection.dataset_transition_count,
        "training_transition_count": selection.training.selected_transition_count,
        "policy_gate_transition_count": selection.policy_gate.selected_transition_count,
        "training_paths": [str(path) for path in selection.training.demo_paths],
        "policy_gate_paths": [str(path) for path in selection.policy_gate.demo_paths],
    }
    if not isinstance(demos, dict) or any(demos.get(k) != v for k, v in exact.items()):
        raise ValueError("Bottle SAC run contract Demo/split binding mismatch")
    if document.get("policy_camera_keys") != list(POLICY_CAMERA_KEYS):
        raise ValueError("Bottle SAC run contract Policy camera order mismatch")
    action = document.get("action", {})
    if (
        action.get("version") != ACTION_CONTRACT_VERSION
        or action.get("frame") != CARTESIAN_ACTION_FRAME
        or action.get("normalization") != CARTESIAN_ACTION_NORMALIZATION
    ):
        raise ValueError("Bottle SAC run contract action mismatch")
    _close_number(
        action.get("translation_max_norm_m"),
        TRANSLATION_MAX_NORM_M,
        "run_contract.action.translation_max_norm_m",
    )
    _close_number(
        action.get("rotation_max_norm_rad"),
        ROTATION_MAX_NORM_RAD,
        "run_contract.action.rotation_max_norm_rad",
    )
    gate = document.get("gate")
    if (
        not isinstance(gate, dict)
        or gate.get("revision") != "bottle-policy-gate-v1"
        or _SHA256_RE.fullmatch(str(gate.get("probe_fingerprint", ""))) is None
    ):
        raise ValueError("Bottle SAC run contract Policy gate mismatch")
    return document


def preflight_sac_entrypoint(
    *,
    checkpoint_path,
    demo_split,
    learner,
    actor,
    demo_paths=None,
    policy_gate_paths=None,
):
    if bool(learner) == bool(actor):
        raise ValueError("Bottle SAC requires exactly one learner/actor role")
    if not checkpoint_path or not demo_split:
        raise ValueError("Bottle SAC requires checkpoint_path and demo_split")
    selection = validate_demo_split(demo_split)
    if learner:
        require_exact_demo_paths(
            demo_paths, selection.training, label="training"
        )
        require_exact_demo_paths(
            policy_gate_paths, selection.policy_gate, label="policy_gate"
        )
        ensure_artifact_family(
            checkpoint_path, family="sac", selection=selection, create=True
        )
        validate_sac_run_contract_binding(
            checkpoint_path, selection, required=False
        )
    else:
        if demo_paths or policy_gate_paths:
            raise ValueError("Bottle SAC Actor must not accept Demo path overrides")
        ensure_artifact_family(
            checkpoint_path, family="sac", selection=selection, create=False
        )
        validate_sac_run_contract_binding(
            checkpoint_path, selection, required=True
        )
    return selection


def preflight_imitation_entrypoint(
    *,
    checkpoint_path,
    demo_split,
    mode,
    demo_paths=None,
):
    if mode not in {"bc_train", "bc_eval", "dagger_learner", "dagger_actor"}:
        raise ValueError(f"invalid Bottle imitation mode: {mode!r}")
    if not checkpoint_path or not demo_split:
        raise ValueError("Bottle imitation requires checkpoint_path and demo_split")
    selection = validate_demo_split(demo_split)
    if mode in {"bc_train", "dagger_learner"}:
        require_exact_demo_paths(
            demo_paths, selection.training, label="training"
        )
    elif demo_paths:
        raise ValueError("Bottle imitation Actor/eval must not accept Demo overrides")
    ensure_artifact_family(
        checkpoint_path,
        family="imitation",
        selection=selection,
        create=mode == "bc_train",
    )
    return selection


_RESERVED_FLAGS = {
    "learner": {
        "exp_name",
        "checkpoint_path",
        "demo_path",
        "policy_gate_path",
        "demo_split",
        "learner",
        "actor",
    },
    "actor": {
        "exp_name",
        "checkpoint_path",
        "demo_path",
        "policy_gate_path",
        "demo_split",
        "learner",
        "actor",
        "ip",
    },
    "bc": {
        "exp_name",
        "bc_checkpoint_path",
        "demo_path",
        "demo_split",
        "train_steps",
        "eval_n_trajs",
        "eval_checkpoint_step",
    },
    "dagger": {
        "exp_name",
        "checkpoint_path",
        "demo_path",
        "demo_split",
        "demo_buffer_path",
        "learner",
        "actor",
        "ip",
        "pretrain_steps",
        "max_intervention_transitions",
        "dagger_finetune_steps",
        "eval_checkpoint_step",
        "eval_n_trajs",
    },
}


def check_launch_args(launcher, arguments):
    reserved = _RESERVED_FLAGS.get(launcher)
    if reserved is None:
        raise ValueError(f"unknown Bottle launcher: {launcher!r}")
    for argument in arguments:
        if argument == "--":
            continue
        if not argument.startswith("--"):
            continue
        name = argument[2:].split("=", 1)[0].replace("-", "_")
        if name.startswith("no") and name[2:] in reserved:
            name = name[2:]
        if name in reserved:
            raise ValueError(
                f"launcher-owned flag cannot be overridden: --{name}"
            )


def _cli_create_split(args):
    digest = create_canonical_demo_split(args.manifest, args.output)
    print(digest)


def _cli_validate(args):
    selection = validate_demo_split(
        args.split, validate_rows=not args.skip_row_validation
    )
    if args.checkpoint_path:
        if args.artifact_mode == "create":
            ensure_artifact_family(
                args.checkpoint_path,
                family=args.artifact_family,
                selection=selection,
                create=True,
            )
        elif args.artifact_mode == "require":
            ensure_artifact_family(
                args.checkpoint_path,
                family=args.artifact_family,
                selection=selection,
                create=False,
            )
        else:
            inspect_artifact_family(
                args.checkpoint_path,
                family=args.artifact_family,
                selection=selection,
            )
        if args.artifact_family == "sac":
            validate_sac_run_contract_binding(
                args.checkpoint_path,
                selection,
                required=args.require_run_contract,
            )
    if args.emit == "training-paths":
        for path in selection.training.demo_paths:
            print(path)
    elif args.emit == "policy-gate-paths":
        for path in selection.policy_gate.demo_paths:
            print(path)
    elif args.emit == "summary":
        print(
            json.dumps(
                {
                    "manifest_sha256": selection.manifest_sha256,
                    "split_sha256": selection.split_sha256,
                    "dataset_transitions": selection.dataset_transition_count,
                    "training_transitions": selection.training.selected_transition_count,
                    "policy_gate_transitions": selection.policy_gate.selected_transition_count,
                },
                sort_keys=True,
            )
        )


def _cli_check_launch_args(args):
    check_launch_args(args.launcher, args.arguments)


def _parser():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    create = commands.add_parser("create-split")
    create.add_argument("--manifest", required=True)
    create.add_argument("--output", required=True)
    create.set_defaults(function=_cli_create_split)

    validate = commands.add_parser("validate")
    validate.add_argument("--split", required=True)
    validate.add_argument(
        "--emit",
        choices=("summary", "training-paths", "policy-gate-paths"),
        default="summary",
    )
    validate.add_argument("--skip-row-validation", action="store_true")
    validate.add_argument("--checkpoint-path")
    validate.add_argument("--artifact-family", choices=tuple(ARTIFACT_FAMILIES))
    validate.add_argument(
        "--artifact-mode", choices=("inspect", "require", "create"), default="inspect"
    )
    validate.add_argument("--require-run-contract", action="store_true")
    validate.set_defaults(function=_cli_validate)

    check = commands.add_parser("check-launch-args")
    check.add_argument("--launcher", choices=tuple(_RESERVED_FLAGS), required=True)
    check.add_argument("arguments", nargs=argparse.REMAINDER)
    check.set_defaults(function=_cli_check_launch_args)
    return parser


def main(argv=None):
    args = _parser().parse_args(argv)
    if args.command == "validate" and bool(args.checkpoint_path) != bool(
        args.artifact_family
    ):
        raise ValueError(
            "--checkpoint-path and --artifact-family must be provided together"
        )
    args.function(args)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError) as exc:
        print(f"[bottle_preflight][ERROR] {exc}", file=sys.stderr)
        raise SystemExit(2) from exc
