"""Immutable Bottle SAC run contract and checkpoint provenance helpers."""

from __future__ import annotations

import fcntl
import hashlib
import json
import math
import os
import re
import tempfile
import threading
from collections.abc import Mapping
from contextlib import contextmanager
from dataclasses import dataclass
from pathlib import Path

from flax import serialization

from experiments.bottle_insertion.policy_gate import (
    gate_report_sha256,
    parameter_sha256,
)


RUN_CONTRACT_SCHEMA = "rokae_bottle_sac_run_contract"
RUN_CONTRACT_SCHEMA_VERSION = 1
CHECKPOINT_PROVENANCE_SCHEMA = "rokae_bottle_sac_checkpoint_provenance"
CHECKPOINT_PROVENANCE_SCHEMA_VERSION = 2
ALGORITHM_REVISION = "bottle-sac-pure-rlpd-v1"
ONLINE_REPLAY_PROTOCOL = "bottle-online-replay-v1"
RETAINED_POLICY_SCHEMA = "rokae_bottle_retained_policy"
RETAINED_POLICY_SCHEMA_VERSION = 1
RETAINED_POLICY_FILENAME = "retained_policy.msgpack"
_SHA256_RE = re.compile(r"[0-9a-f]{64}")


def canonical_json_bytes(value):
    """Return the sole byte representation used for contract hashing."""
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


def canonical_sha256(value):
    return hashlib.sha256(canonical_json_bytes(value)).hexdigest()


def _fsync_directory(path):
    flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0)
    descriptor = os.open(os.fspath(path), flags)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def _durable_mkdir(path):
    """Create missing components one at a time and commit each parent entry."""
    path = Path(path).expanduser().resolve()
    missing = []
    cursor = path
    while not cursor.exists():
        missing.append(cursor)
        parent = cursor.parent
        if parent == cursor:
            raise OSError(f"cannot find existing ancestor for directory: {path}")
        cursor = parent
    if not cursor.is_dir():
        raise NotADirectoryError(cursor)
    for directory in reversed(missing):
        try:
            os.mkdir(directory)
        except FileExistsError:
            if not directory.is_dir():
                raise
        _fsync_directory(directory.parent)
    return path


_CHECKPOINT_LEASE_STATE_LOCK = threading.Lock()
_CHECKPOINT_LEASE_STATE = {}


@contextmanager
def bottle_checkpoint_lifecycle_lease(run_dir):
    """Hold the sole run-local learner checkpoint lease, reentrantly."""
    run_dir = _durable_mkdir(run_dir)
    lock_path = run_dir.parent / f".{run_dir.name}.learner_checkpoint.lock"
    key = os.fspath(lock_path)
    owner = threading.get_ident()
    with _CHECKPOINT_LEASE_STATE_LOCK:
        state = _CHECKPOINT_LEASE_STATE.get(key)
        if state is not None:
            if state["owner"] != owner:
                raise RuntimeError(
                    "Bottle checkpoint lifecycle lease is held by another thread"
                )
            state["depth"] += 1
        else:
            descriptor = os.open(lock_path, os.O_RDWR | os.O_CREAT, 0o600)
            try:
                _fsync_directory(lock_path.parent)
                fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                os.close(descriptor)
                raise RuntimeError(
                    "Bottle checkpoint lifecycle lease is already held"
                ) from exc
            except Exception:
                os.close(descriptor)
                raise
            _CHECKPOINT_LEASE_STATE[key] = {
                "depth": 1,
                "descriptor": descriptor,
                "owner": owner,
            }
    try:
        yield run_dir
    finally:
        with _CHECKPOINT_LEASE_STATE_LOCK:
            state = _CHECKPOINT_LEASE_STATE.get(key)
            if state is None or state["owner"] != owner:
                raise RuntimeError("Bottle checkpoint lifecycle lease state was lost")
            state["depth"] -= 1
            if state["depth"] == 0:
                descriptor = state["descriptor"]
                del _CHECKPOINT_LEASE_STATE[key]
                try:
                    fcntl.flock(descriptor, fcntl.LOCK_UN)
                finally:
                    os.close(descriptor)


def _atomic_create_bytes(path, data):
    """Publish bytes atomically without ever replacing an existing target."""
    path = Path(path)
    _durable_mkdir(path.parent)
    handle = tempfile.NamedTemporaryFile(
        mode="wb",
        prefix=f".{path.name}.",
        suffix=".tmp",
        dir=path.parent,
        delete=False,
    )
    temporary = Path(handle.name)
    try:
        with handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        try:
            os.link(temporary, path)
        except FileExistsError:
            _fsync_directory(path.parent)
            return False
        _fsync_directory(path.parent)
        return True
    finally:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass


def create_or_validate_run_contract(run_dir, contract):
    """Create ``run_contract.json`` once or validate semantic equivalence."""
    run_dir = Path(run_dir).expanduser().resolve()
    path = run_dir / "run_contract.json"
    expected_bytes = canonical_json_bytes(contract)
    created = _atomic_create_bytes(path, expected_bytes)
    if created:
        actual = contract
    else:
        try:
            actual = json.loads(path.read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"invalid existing run contract: {path}") from exc
        if actual != contract:
            raise ValueError(f"immutable run contract mismatch: {path}")
    return canonical_sha256(actual)


def _exact_nonnegative_int(value, field):
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"{field} must be an exact nonnegative integer")
    return value


def _checkpoint_directory(checkpoint_dir):
    checkpoint_dir = Path(checkpoint_dir).expanduser().resolve()
    if not checkpoint_dir.is_dir() or re.fullmatch(
        r"checkpoint_[0-9]+", checkpoint_dir.name
    ) is None:
        raise ValueError("retained policy requires an existing checkpoint_<step>")
    return checkpoint_dir


def _validated_retained_policy_payload(envelope):
    if not isinstance(envelope, Mapping):
        raise ValueError("retained policy envelope must be a mapping")
    run_digest = envelope.get("run_contract_sha256")
    if not isinstance(run_digest, str) or _SHA256_RE.fullmatch(run_digest) is None:
        raise ValueError("retained policy contract digest is invalid")
    generation = _exact_nonnegative_int(
        envelope.get("generation"), "retained policy generation"
    )
    if generation == 0:
        raise ValueError("retained policy generation must be positive")
    if envelope.get("gate_passed") is not True:
        raise ValueError("retained policy must bind an exact PASS")
    gate_hash = envelope.get("gate_report_sha256")
    gate_report = envelope.get("gate_report")
    if (
        not isinstance(gate_hash, str)
        or _SHA256_RE.fullmatch(gate_hash) is None
        or not isinstance(gate_report, Mapping)
        or gate_report_sha256(gate_report) != gate_hash
    ):
        raise ValueError("retained policy gate report hash mismatch")
    evaluator_report = gate_report.get("evaluator")
    if (
        not isinstance(evaluator_report, Mapping)
        or evaluator_report.get("passed") is not True
    ):
        raise ValueError("retained policy gate report does not bind a PASS")
    params_hash = envelope.get("params_sha256")
    if (
        not isinstance(params_hash, str)
        or _SHA256_RE.fullmatch(params_hash) is None
        or "params" not in envelope
        or parameter_sha256(envelope["params"]) != params_hash
        or gate_report.get("params_sha256") != params_hash
    ):
        raise ValueError("retained policy parameter hash mismatch")
    return {
        "schema": RETAINED_POLICY_SCHEMA,
        "schema_version": RETAINED_POLICY_SCHEMA_VERSION,
        "run_contract_sha256": run_digest,
        "generation": generation,
        "gate_passed": True,
        "gate_report_sha256": gate_hash,
        "gate_report": dict(gate_report),
        "params_sha256": params_hash,
        "params_state": serialization.to_state_dict(envelope["params"]),
    }


def write_retained_policy_artifact(checkpoint_dir, envelope):
    """Create the content-bound retained PASS before provenance is committed."""
    checkpoint_dir = _checkpoint_directory(checkpoint_dir)
    path = checkpoint_dir / RETAINED_POLICY_FILENAME
    if envelope is None:
        if path.exists():
            raise ValueError("unbound retained policy artifact already exists")
        return None
    payload = _validated_retained_policy_payload(envelope)
    data = serialization.msgpack_serialize(payload, in_place=False)
    digest = hashlib.sha256(data).hexdigest()
    if not _atomic_create_bytes(path, data) and path.read_bytes() != data:
        raise ValueError(f"immutable retained policy collision: {path}")
    return digest


def _read_bound_retained_policy_payload(checkpoint_dir, provenance):
    checkpoint_dir = _checkpoint_directory(checkpoint_dir)
    path = checkpoint_dir / RETAINED_POLICY_FILENAME
    generation = _exact_nonnegative_int(
        provenance.get("generation"), "generation"
    )
    expected_digest = provenance.get("retained_policy_sha256")
    if generation == 0:
        if expected_digest is not None:
            raise ValueError("generation zero must explicitly have no retained policy")
        if path.exists():
            raise ValueError("checkpoint contains an unbound retained policy artifact")
        return None
    if (
        not isinstance(expected_digest, str)
        or _SHA256_RE.fullmatch(expected_digest) is None
    ):
        raise ValueError("positive generation requires retained policy SHA256")
    if not path.is_file():
        raise ValueError(f"missing retained policy artifact: {path}")
    data = path.read_bytes()
    if hashlib.sha256(data).hexdigest() != expected_digest:
        raise ValueError("retained policy artifact SHA256 mismatch")
    try:
        payload = serialization.msgpack_restore(data)
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"invalid retained policy artifact: {path}") from exc
    if not isinstance(payload, Mapping):
        raise ValueError("retained policy artifact must be a mapping")
    if (
        payload.get("schema") != RETAINED_POLICY_SCHEMA
        or payload.get("schema_version") != RETAINED_POLICY_SCHEMA_VERSION
    ):
        raise ValueError("retained policy artifact schema mismatch")
    if payload.get("run_contract_sha256") != provenance.get(
        "run_contract_sha256"
    ):
        raise ValueError("retained policy artifact contract mismatch")
    if payload.get("generation") != generation:
        raise ValueError("retained policy artifact generation mismatch")
    if payload.get("gate_passed") is not True:
        raise ValueError("retained policy artifact does not bind a PASS")
    gate_report = payload.get("gate_report")
    gate_hash = payload.get("gate_report_sha256")
    if (
        not isinstance(gate_report, Mapping)
        or not isinstance(gate_hash, str)
        or _SHA256_RE.fullmatch(gate_hash) is None
        or gate_report_sha256(gate_report) != gate_hash
    ):
        raise ValueError("retained policy artifact gate report mismatch")
    evaluator_report = gate_report.get("evaluator")
    if (
        not isinstance(evaluator_report, Mapping)
        or evaluator_report.get("passed") is not True
    ):
        raise ValueError("retained policy artifact gate report is not a PASS")
    params_hash = payload.get("params_sha256")
    if (
        not isinstance(params_hash, str)
        or _SHA256_RE.fullmatch(params_hash) is None
        or gate_report.get("params_sha256") != params_hash
        or not isinstance(payload.get("params_state"), Mapping)
    ):
        raise ValueError("retained policy artifact parameter binding is invalid")
    if provenance.get("gate_result") == "PASS" and (
        params_hash != provenance.get("policy_params_sha256")
        or gate_hash != provenance.get("gate_report_sha256")
    ):
        raise ValueError("retained policy/current PASS binding mismatch")
    return payload


def load_retained_policy_artifact(
    checkpoint_dir,
    provenance,
    *,
    params_template,
):
    """Load exactly the provenance-bound retained PASS parameter tree."""
    payload = _read_bound_retained_policy_payload(checkpoint_dir, provenance)
    if payload is None:
        return None
    try:
        params = serialization.from_state_dict(
            params_template,
            payload["params_state"],
        )
    except Exception as exc:  # noqa: BLE001
        raise ValueError("retained policy parameter structure mismatch") from exc
    if parameter_sha256(params) != payload["params_sha256"]:
        raise ValueError("retained policy restored parameter hash mismatch")
    return {
        "params": params,
        "run_contract_sha256": payload["run_contract_sha256"],
        "generation": payload["generation"],
        "gate_passed": True,
        "gate_report_sha256": payload["gate_report_sha256"],
        "gate_report": dict(payload["gate_report"]),
        "params_sha256": payload["params_sha256"],
    }


def _read_verified_v8_manifest(path):
    path = Path(path).resolve()
    checksum_path = path.with_name("manifest.sha256")
    if not checksum_path.is_file():
        raise ValueError(f"missing Demo manifest checksum: {checksum_path}")
    lines = checksum_path.read_text(encoding="utf-8").splitlines()
    fields = lines[0].split() if len(lines) == 1 else ()
    if len(fields) != 2 or fields[1] != "manifest.json":
        raise ValueError(f"invalid Demo manifest checksum file: {checksum_path}")
    expected_digest = fields[0]
    if _SHA256_RE.fullmatch(expected_digest) is None:
        raise ValueError(f"invalid Demo manifest SHA256: {checksum_path}")
    manifest_bytes = path.read_bytes()
    actual_digest = hashlib.sha256(manifest_bytes).hexdigest()
    if actual_digest != expected_digest:
        raise ValueError(f"Demo manifest SHA256 mismatch: {path}")
    try:
        manifest = json.loads(manifest_bytes)
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"invalid Demo manifest JSON: {path}") from exc
    schema_version = manifest.get("schema_version")
    if (
        isinstance(schema_version, bool)
        or not isinstance(schema_version, int)
        or schema_version != 8
    ):
        raise ValueError(
            f"Bottle SAC requires Demo manifest schema_version 8, got {schema_version!r}"
        )
    action_version = manifest.get("config", {}).get("action_contract_version")
    if (
        isinstance(action_version, bool)
        or not isinstance(action_version, int)
        or action_version != 8
    ):
        raise ValueError(
            "Bottle SAC requires Demo action_contract_version 8, "
            f"got {action_version!r}"
        )
    from experiments.bottle_insertion.action_contract import (
        CARTESIAN_ACTION_FRAME,
        CARTESIAN_ACTION_NORMALIZATION,
        CONTROL_HZ,
        DEMO_TRANSITION_PERIOD_S,
        EE_ROTATION_MAX_NORM_RAD,
        EE_TRANSLATION_MAX_NORM_M,
    )

    config = manifest.get("config", {})
    expected_strings = {
        "cartesian_action_frame": CARTESIAN_ACTION_FRAME,
        "cartesian_action_normalization": CARTESIAN_ACTION_NORMALIZATION,
    }
    for field, expected in expected_strings.items():
        if config.get(field) != expected:
            raise ValueError(
                f"Bottle v8 Demo {field} mismatch: expected {expected!r}, "
                f"got {config.get(field)!r}"
            )
    expected_numbers = {
        "translation_max_norm_m": EE_TRANSLATION_MAX_NORM_M,
        "rotation_max_norm_rad": EE_ROTATION_MAX_NORM_RAD,
        "demo_hz": float(CONTROL_HZ),
        "demo_transition_period_s": DEMO_TRANSITION_PERIOD_S,
    }
    for field, expected in expected_numbers.items():
        actual = config.get(field)
        if (
            isinstance(actual, bool)
            or not isinstance(actual, (int, float))
            or not math.isfinite(float(actual))
            or not math.isclose(
                float(actual), float(expected), rel_tol=1e-12, abs_tol=1e-12
            )
        ):
            raise ValueError(
                f"Bottle v8 Demo {field} mismatch: expected {expected!r}, "
                f"got {actual!r}"
            )
    dataset_count = _exact_nonnegative_int(
        manifest.get("counts", {}).get("demo_transitions"),
        "manifest.counts.demo_transitions",
    )
    return manifest, actual_digest, dataset_count


def _manifest_demo_entries(manifest_path, manifest):
    root = Path(manifest_path).parent.resolve()
    entries = {}
    episode_total = 0
    episodes = manifest.get("episodes")
    if not isinstance(episodes, list):
        raise ValueError("Demo manifest episodes must be a list")
    for index, episode in enumerate(episodes):
        demo = episode.get("demo") if isinstance(episode, dict) else None
        if not isinstance(demo, dict):
            continue
        relative = demo.get("path")
        if not isinstance(relative, str) or not relative:
            raise ValueError(f"manifest.episodes[{index}].demo.path is invalid")
        relative_path = Path(relative)
        if relative_path.is_absolute():
            raise ValueError("Demo manifest paths must be relative")
        resolved = (root / relative_path).resolve()
        try:
            resolved.relative_to(root)
        except ValueError as exc:
            raise ValueError("Demo manifest path escapes dataset root") from exc
        count = _exact_nonnegative_int(
            demo.get("transitions"),
            f"manifest.episodes[{index}].demo.transitions",
        )
        if resolved in entries:
            raise ValueError(f"duplicate Demo path in manifest: {resolved}")
        entries[resolved] = count
        episode_total += count
    return entries, episode_total


@dataclass(frozen=True)
class DemoManifestSelection:
    manifest_path: Path
    manifest_sha256: str
    selected_transition_count: int
    dataset_transition_count: int
    demo_paths: tuple[Path, ...]


def resolve_demo_manifest(demo_paths):
    """Resolve selected PKLs to exactly one checksummed v8 dataset manifest."""
    paths = tuple(Path(path).expanduser().resolve() for path in demo_paths or ())
    if not paths:
        raise ValueError("at least one Demo path is required")
    if len(set(paths)) != len(paths):
        raise ValueError("selected Demo paths must be unique")

    cache = {}
    resolved_rows = []
    for demo_path in paths:
        if not demo_path.is_file():
            raise ValueError(f"selected Demo path is not a file: {demo_path}")
        matches = []
        for parent in (demo_path.parent, *demo_path.parents):
            manifest_path = parent / "manifest.json"
            if not manifest_path.is_file():
                continue
            key = manifest_path.resolve()
            if key not in cache:
                manifest, digest, dataset_count = _read_verified_v8_manifest(key)
                entries, episode_total = _manifest_demo_entries(key, manifest)
                if episode_total != dataset_count:
                    raise ValueError(
                        "Demo manifest transition count does not match episode entries"
                    )
                cache[key] = (digest, dataset_count, entries)
            digest, dataset_count, entries = cache[key]
            if demo_path in entries:
                matches.append((key, digest, dataset_count, entries[demo_path]))
        if len(matches) != 1:
            raise ValueError(
                f"selected Demo path must resolve to exactly one manifest: {demo_path}"
            )
        resolved_rows.append(matches[0])

    manifest_paths = {row[0] for row in resolved_rows}
    manifest_digests = {row[1] for row in resolved_rows}
    if len(manifest_paths) != 1 or len(manifest_digests) != 1:
        raise ValueError("selected Demo paths must share one manifest and SHA256")
    manifest_path = resolved_rows[0][0]
    return DemoManifestSelection(
        manifest_path=manifest_path,
        manifest_sha256=resolved_rows[0][1],
        selected_transition_count=sum(row[3] for row in resolved_rows),
        dataset_transition_count=resolved_rows[0][2],
        demo_paths=paths,
    )


_PROVENANCE_FIELDS = (
    "run_contract_sha256",
    "configured_demo_warmup_steps",
    "completed_demo_warmup_steps",
    "accepted_rows",
    "actor_updates_completed",
    "critic_updates_completed",
    "outer_updates_completed",
    "gate_result",
    "gate_report_sha256",
    "policy_params_sha256",
    "train_state_sha256",
    "generation",
    "retained_policy_sha256",
    "online_replay_protocol",
    "replay_frontier",
    "replay_row_count",
    "replay_chunk_count",
    "replay_prefix_sha256",
)


def _validate_checkpoint_provenance(provenance, *, require_complete_warmup):
    if not isinstance(provenance, dict):
        raise ValueError("checkpoint provenance must be an object")
    missing = [field for field in _PROVENANCE_FIELDS if field not in provenance]
    if missing:
        raise ValueError(f"checkpoint provenance missing fields: {missing}")
    if provenance.get("schema") != CHECKPOINT_PROVENANCE_SCHEMA:
        raise ValueError("checkpoint provenance schema mismatch")
    if provenance.get("schema_version") != CHECKPOINT_PROVENANCE_SCHEMA_VERSION:
        raise ValueError("checkpoint provenance schema version mismatch")
    digest = provenance["run_contract_sha256"]
    if not isinstance(digest, str) or _SHA256_RE.fullmatch(digest) is None:
        raise ValueError("checkpoint provenance contract digest is invalid")
    configured = _exact_nonnegative_int(
        provenance["configured_demo_warmup_steps"],
        "configured_demo_warmup_steps",
    )
    completed = _exact_nonnegative_int(
        provenance["completed_demo_warmup_steps"],
        "completed_demo_warmup_steps",
    )
    if completed > configured:
        raise ValueError("checkpoint completed warmup exceeds configured warmup")
    if require_complete_warmup and completed != configured:
        raise ValueError("checkpoint warmup is incomplete")
    accepted = _exact_nonnegative_int(provenance["accepted_rows"], "accepted_rows")
    actor_updates = _exact_nonnegative_int(
        provenance["actor_updates_completed"], "actor_updates_completed"
    )
    critic_updates = _exact_nonnegative_int(
        provenance["critic_updates_completed"], "critic_updates_completed"
    )
    outer_updates = _exact_nonnegative_int(
        provenance["outer_updates_completed"], "outer_updates_completed"
    )
    if actor_updates != outer_updates or critic_updates != 2 * outer_updates:
        raise ValueError("checkpoint optimizer counters violate fixed CTA=2")
    if actor_updates > 4 * accepted or critic_updates > 8 * accepted:
        raise ValueError("checkpoint optimizer counters exceed accepted-row credits")
    gate_result = provenance["gate_result"]
    if gate_result not in {"PASS", "FAIL"}:
        raise ValueError("checkpoint gate_result must be PASS or FAIL")
    gate_hash = provenance["gate_report_sha256"]
    if not isinstance(gate_hash, str) or _SHA256_RE.fullmatch(gate_hash) is None:
        raise ValueError("checkpoint gate_report_sha256 is invalid")
    params_hash = provenance["policy_params_sha256"]
    if (
        not isinstance(params_hash, str)
        or _SHA256_RE.fullmatch(params_hash) is None
    ):
        raise ValueError("checkpoint parameter SHA256 is invalid")
    train_state_hash = provenance["train_state_sha256"]
    if (
        not isinstance(train_state_hash, str)
        or _SHA256_RE.fullmatch(train_state_hash) is None
    ):
        raise ValueError("checkpoint train_state_sha256 is invalid")
    generation = _exact_nonnegative_int(provenance["generation"], "generation")
    if gate_result == "PASS" and generation == 0:
        raise ValueError("a passing checkpoint gate requires a positive generation")
    retained_policy_sha256 = provenance["retained_policy_sha256"]
    if generation == 0:
        if retained_policy_sha256 is not None:
            raise ValueError("generation zero must explicitly have no retained policy")
    elif (
        not isinstance(retained_policy_sha256, str)
        or _SHA256_RE.fullmatch(retained_policy_sha256) is None
    ):
        raise ValueError("positive generation requires retained policy SHA256")
    if provenance["online_replay_protocol"] != ONLINE_REPLAY_PROTOCOL:
        raise ValueError("checkpoint replay protocol mismatch")
    replay_frontier = _exact_nonnegative_int(
        provenance["replay_frontier"],
        "replay_frontier",
    )
    replay_rows = _exact_nonnegative_int(
        provenance["replay_row_count"],
        "replay_row_count",
    )
    replay_chunks = _exact_nonnegative_int(
        provenance["replay_chunk_count"],
        "replay_chunk_count",
    )
    replay_prefix = provenance["replay_prefix_sha256"]
    if (
        not isinstance(replay_prefix, str)
        or _SHA256_RE.fullmatch(replay_prefix) is None
    ):
        raise ValueError("checkpoint replay prefix digest is invalid")
    if (
        replay_rows != accepted
        or replay_rows != replay_frontier + 1
        or replay_chunks <= 0
        or replay_chunks > replay_rows
    ):
        raise ValueError("checkpoint replay frontier/count mismatch")
    return provenance


def write_checkpoint_provenance(
    checkpoint_dir,
    provenance,
    *,
    validate_for_restore=True,
):
    """Atomically commit provenance inside an already-saved Flax checkpoint."""
    checkpoint_dir = Path(checkpoint_dir).expanduser().resolve()
    if not checkpoint_dir.is_dir() or re.fullmatch(
        r"checkpoint_[0-9]+", checkpoint_dir.name
    ) is None:
        raise ValueError(
            "checkpoint provenance requires an existing checkpoint_<step> directory"
        )
    document = {
        "schema": CHECKPOINT_PROVENANCE_SCHEMA,
        "schema_version": CHECKPOINT_PROVENANCE_SCHEMA_VERSION,
        **dict(provenance),
    }
    _validate_checkpoint_provenance(
        document, require_complete_warmup=validate_for_restore
    )
    _read_bound_retained_policy_payload(checkpoint_dir, document)
    path = checkpoint_dir / "provenance.json"
    data = canonical_json_bytes(document)
    if not _atomic_create_bytes(path, data):
        try:
            existing = json.loads(path.read_text(encoding="utf-8"))
        except Exception as exc:  # noqa: BLE001
            raise ValueError(f"invalid existing checkpoint provenance: {path}") from exc
        if existing != document:
            raise ValueError(f"immutable checkpoint provenance mismatch: {path}")
    return path


def load_checkpoint_provenance(
    checkpoint_dir,
    *,
    expected_contract_sha256,
    expected_configured_warmup_steps,
):
    """Load the checkpoint commit marker and fail closed on any mismatch."""
    checkpoint_dir = Path(checkpoint_dir).expanduser().resolve()
    path = checkpoint_dir / "provenance.json"
    if not path.is_file():
        raise ValueError(f"missing checkpoint provenance: {path}")
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"invalid checkpoint provenance: {path}") from exc
    _validate_checkpoint_provenance(document, require_complete_warmup=True)
    _read_bound_retained_policy_payload(checkpoint_dir, document)
    if document["run_contract_sha256"] != expected_contract_sha256:
        raise ValueError("checkpoint contract digest mismatch")
    expected_warmup = _exact_nonnegative_int(
        expected_configured_warmup_steps,
        "expected_configured_warmup_steps",
    )
    if document["configured_demo_warmup_steps"] != expected_warmup:
        raise ValueError("checkpoint configured warmup mismatch")
    return document


def build_bottle_run_contract(
    *,
    seed,
    configured_demo_warmup_steps,
    discount,
    batch_size,
    cta_ratio,
    actor_updates_per_online_row,
    critic_updates_per_online_row,
    policy_camera_keys,
    training_demos,
    policy_gate_demos,
    probe_fingerprint,
    split_fingerprint=None,
    policy_init_final=0.05,
):
    """Build the immutable v8 Bottle SAC identity document."""
    from experiments.bottle_insertion.action_contract import (
        ACTION_CONTRACT_VERSION,
        CARTESIAN_ACTION_FRAME,
        CARTESIAN_ACTION_NORMALIZATION,
        EE_ROTATION_MAX_NORM_RAD,
        EE_TRANSLATION_MAX_NORM_M,
    )
    from experiments.bottle_insertion.policy_gate import GATE_REVISION

    seed = _exact_nonnegative_int(seed, "seed")
    warmup = _exact_nonnegative_int(
        configured_demo_warmup_steps, "configured_demo_warmup_steps"
    )
    batch_size = _exact_nonnegative_int(batch_size, "batch_size")
    cta_ratio = _exact_nonnegative_int(cta_ratio, "cta_ratio")
    actor_budget = _exact_nonnegative_int(
        actor_updates_per_online_row, "actor_updates_per_online_row"
    )
    critic_budget = _exact_nonnegative_int(
        critic_updates_per_online_row, "critic_updates_per_online_row"
    )
    if batch_size == 0 or batch_size % 2:
        raise ValueError("Bottle SAC requires a positive even batch_size")
    if cta_ratio != 2 or actor_budget != 4 or critic_budget != 8:
        raise ValueError("Bottle SAC run contract requires CTA=2 and fixed 4/8 budgets")
    camera_keys = tuple(policy_camera_keys)
    if camera_keys != ("left", "right"):
        raise ValueError("Bottle SAC Policy cameras must be ordered ('left', 'right')")
    if not isinstance(training_demos, DemoManifestSelection) or not isinstance(
        policy_gate_demos, DemoManifestSelection
    ):
        raise ValueError("training and Policy-gate Demo selections are required")
    if (
        training_demos.manifest_path != policy_gate_demos.manifest_path
        or training_demos.manifest_sha256 != policy_gate_demos.manifest_sha256
    ):
        raise ValueError("training and Policy-gate paths must share one Demo manifest")
    if (
        training_demos.dataset_transition_count
        != policy_gate_demos.dataset_transition_count
    ):
        raise ValueError("training and Policy-gate dataset counts must match")
    if (
        training_demos.selected_transition_count <= 0
        or policy_gate_demos.selected_transition_count <= 0
        or training_demos.selected_transition_count
        + policy_gate_demos.selected_transition_count
        != training_demos.dataset_transition_count
    ):
        raise ValueError(
            "training and Policy-gate Demo selections must be nonempty and "
            "cover the dataset exactly"
        )
    if set(training_demos.demo_paths) & set(policy_gate_demos.demo_paths):
        raise ValueError("training and Policy-gate Demo paths must be disjoint")
    if _SHA256_RE.fullmatch(str(probe_fingerprint)) is None:
        raise ValueError("probe_fingerprint must be a lowercase SHA256")
    if _SHA256_RE.fullmatch(str(split_fingerprint)) is None:
        raise ValueError("split_fingerprint must be a lowercase SHA256")

    return {
        "schema": RUN_CONTRACT_SCHEMA,
        "schema_version": RUN_CONTRACT_SCHEMA_VERSION,
        "seed": seed,
        "algorithm": {
            "name": "SAC-RLPD",
            "revision": ALGORITHM_REVISION,
            "discount": float(discount),
            "batch_size": batch_size,
            "cta_ratio": cta_ratio,
            "actor_updates_per_online_row": actor_budget,
            "critic_updates_per_online_row": critic_budget,
            "configured_demo_warmup_steps": warmup,
            "pure_sac_no_bc_anchor": True,
            "policy_init_final": float(policy_init_final),
        },
        "action": {
            "version": ACTION_CONTRACT_VERSION,
            "frame": CARTESIAN_ACTION_FRAME,
            "normalization": CARTESIAN_ACTION_NORMALIZATION,
            "translation_max_norm_m": float(EE_TRANSLATION_MAX_NORM_M),
            "rotation_max_norm_rad": float(EE_ROTATION_MAX_NORM_RAD),
        },
        "policy_camera_keys": list(camera_keys),
        "demos": {
            "manifest_sha256": training_demos.manifest_sha256,
            "dataset_transition_count": training_demos.dataset_transition_count,
            "training_transition_count": training_demos.selected_transition_count,
            "policy_gate_transition_count": (
                policy_gate_demos.selected_transition_count
            ),
            "training_paths": [str(path) for path in training_demos.demo_paths],
            "policy_gate_paths": [
                str(path) for path in policy_gate_demos.demo_paths
            ],
            "split_fingerprint": split_fingerprint,
        },
        "gate": {
            "revision": GATE_REVISION,
            "probe_fingerprint": str(probe_fingerprint),
        },
    }


def _validate_bottle_run_contract(document):
    from experiments.bottle_insertion.action_contract import (
        ACTION_CONTRACT_VERSION,
        CARTESIAN_ACTION_FRAME,
        CARTESIAN_ACTION_NORMALIZATION,
        EE_ROTATION_MAX_NORM_RAD,
        EE_TRANSLATION_MAX_NORM_M,
    )
    from experiments.bottle_insertion.policy_gate import GATE_REVISION

    if not isinstance(document, dict):
        raise ValueError("Bottle run contract must be an object")
    if document.get("schema") != RUN_CONTRACT_SCHEMA or document.get(
        "schema_version"
    ) != RUN_CONTRACT_SCHEMA_VERSION:
        raise ValueError("Bottle run contract schema mismatch")
    _exact_nonnegative_int(document.get("seed"), "run_contract.seed")
    algorithm = document.get("algorithm", {})
    if (
        algorithm.get("name") != "SAC-RLPD"
        or algorithm.get("revision") != ALGORITHM_REVISION
        or algorithm.get("cta_ratio") != 2
        or algorithm.get("actor_updates_per_online_row") != 4
        or algorithm.get("critic_updates_per_online_row") != 8
        or algorithm.get("pure_sac_no_bc_anchor") is not True
    ):
        raise ValueError("Bottle run contract algorithm mismatch")
    _exact_nonnegative_int(
        algorithm.get("configured_demo_warmup_steps"),
        "run_contract.configured_demo_warmup_steps",
    )
    batch_size = _exact_nonnegative_int(
        algorithm.get("batch_size"), "run_contract.batch_size"
    )
    if batch_size == 0 or batch_size % 2:
        raise ValueError("Bottle run contract batch_size must be positive and even")
    action = document.get("action", {})
    exact_action = {
        "version": ACTION_CONTRACT_VERSION,
        "frame": CARTESIAN_ACTION_FRAME,
        "normalization": CARTESIAN_ACTION_NORMALIZATION,
    }
    if any(action.get(key) != value for key, value in exact_action.items()):
        raise ValueError("Bottle run contract action mismatch")
    for field, expected in (
        ("translation_max_norm_m", EE_TRANSLATION_MAX_NORM_M),
        ("rotation_max_norm_rad", EE_ROTATION_MAX_NORM_RAD),
    ):
        actual = action.get(field)
        if not isinstance(actual, (int, float)) or isinstance(actual, bool) or not math.isclose(
            float(actual), float(expected), rel_tol=1e-12, abs_tol=1e-12
        ):
            raise ValueError(f"Bottle run contract action {field} mismatch")
    if document.get("policy_camera_keys") != ["left", "right"]:
        raise ValueError("Bottle run contract Policy camera order mismatch")
    demos = document.get("demos", {})
    digest = demos.get("manifest_sha256")
    if not isinstance(digest, str) or _SHA256_RE.fullmatch(digest) is None:
        raise ValueError("Bottle run contract Demo manifest digest is invalid")
    dataset_count = _exact_nonnegative_int(
        demos.get("dataset_transition_count"), "dataset_transition_count"
    )
    training_count = _exact_nonnegative_int(
        demos.get("training_transition_count"), "training_transition_count"
    )
    gate_count = _exact_nonnegative_int(
        demos.get("policy_gate_transition_count"), "policy_gate_transition_count"
    )
    if training_count <= 0 or gate_count <= 0 or training_count + gate_count != dataset_count:
        raise ValueError("Bottle run contract Demo split count mismatch")
    split_fingerprint = demos.get("split_fingerprint")
    if _SHA256_RE.fullmatch(str(split_fingerprint)) is None:
        raise ValueError("Bottle run contract Demo split fingerprint is invalid")
    training_paths = demos.get("training_paths")
    gate_paths = demos.get("policy_gate_paths")
    if (
        not isinstance(training_paths, list)
        or not isinstance(gate_paths, list)
        or not training_paths
        or not gate_paths
        or any(not isinstance(path, str) or not path for path in (*training_paths, *gate_paths))
    ):
        raise ValueError("Bottle run contract Demo path partitions are invalid")
    if (
        len(set(training_paths)) != len(training_paths)
        or len(set(gate_paths)) != len(gate_paths)
        or set(training_paths) & set(gate_paths)
    ):
        raise ValueError("Bottle run contract Demo path partitions are invalid")
    gate = document.get("gate", {})
    if gate.get("revision") != GATE_REVISION or _SHA256_RE.fullmatch(
        str(gate.get("probe_fingerprint", ""))
    ) is None:
        raise ValueError("Bottle run contract gate mismatch")
    return document


def load_bottle_run_contract(run_dir):
    """Load, structurally validate, and canonically hash the immutable contract."""
    path = Path(run_dir).expanduser().resolve() / "run_contract.json"
    if not path.is_file():
        raise ValueError(f"missing Bottle run contract: {path}")
    try:
        document = json.loads(path.read_text(encoding="utf-8"))
    except Exception as exc:  # noqa: BLE001
        raise ValueError(f"invalid Bottle run contract: {path}") from exc
    _validate_bottle_run_contract(document)
    return document, canonical_sha256(document)


def validate_bottle_run_contract_expected(
    document,
    *,
    seed,
    configured_demo_warmup_steps,
    discount,
    batch_size,
    cta_ratio,
    actor_updates_per_online_row,
    critic_updates_per_online_row,
    policy_camera_keys,
    policy_init_final,
):
    """Match a loaded contract to the current direct Actor/Learner config."""
    _validate_bottle_run_contract(document)
    algorithm = document["algorithm"]
    exact = {
        "seed": (document["seed"], seed),
        "batch_size": (algorithm["batch_size"], batch_size),
        "cta_ratio": (algorithm["cta_ratio"], cta_ratio),
        "actor update budget": (
            algorithm["actor_updates_per_online_row"],
            actor_updates_per_online_row,
        ),
        "critic update budget": (
            algorithm["critic_updates_per_online_row"],
            critic_updates_per_online_row,
        ),
        "Policy camera order": (
            document["policy_camera_keys"],
            list(policy_camera_keys),
        ),
    }
    for field, (actual, expected) in exact.items():
        if actual != expected:
            raise ValueError(f"Bottle run contract {field} mismatch")
    if (
        algorithm["configured_demo_warmup_steps"]
        != configured_demo_warmup_steps
    ):
        raise ValueError("Bottle run contract configured Demo warmup mismatch")
    for field, actual, expected in (
        ("discount", algorithm["discount"], discount),
        ("policy_init_final", algorithm["policy_init_final"], policy_init_final),
    ):
        if not math.isclose(
            float(actual), float(expected), rel_tol=1e-12, abs_tol=1e-12
        ):
            raise ValueError(f"Bottle run contract {field} mismatch")
    return document
