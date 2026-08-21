"""Immutable shared-filesystem WAL for accepted Bottle online transitions."""

from __future__ import annotations

import copy
import dataclasses
import fcntl
import hashlib
import os
import re
import stat
import tempfile
import threading
from pathlib import Path

from flax.serialization import msgpack_restore, msgpack_serialize

from experiments.bottle_insertion.run_contract import (
    ONLINE_REPLAY_PROTOCOL,
    canonical_sha256,
)


CHUNK_SCHEMA = "rokae_bottle_online_replay_chunk"
CHUNK_SCHEMA_VERSION = 2
EMPTY_PREFIX_SHA256 = hashlib.sha256(
    b"rokae_bottle_online_replay_empty_v1"
).hexdigest()
_SHA256_RE = re.compile(r"[0-9a-f]{64}")
_CHUNK_NAME_RE = re.compile(
    r"chunk_(?P<first>[0-9]+)_(?P<last>[0-9]+)_"
    r"(?P<sha256>[0-9a-f]{64})\.msgpack"
)


def _exact_nonnegative_int(value, field):
    if isinstance(value, bool) or not isinstance(value, int) or value < 0:
        raise ValueError(f"{field} must be an exact nonnegative integer")
    return value


def _next_prefix(previous_prefix, chunk_sha256):
    return canonical_sha256(
        {
            "chunk_sha256": chunk_sha256,
            "previous_prefix_sha256": previous_prefix,
        }
    )


def _fsync_directory(path):
    flags = os.O_RDONLY | getattr(os, "O_DIRECTORY", 0)
    descriptor = os.open(os.fspath(path), flags)
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def _durable_mkdir(path):
    """Create missing components one-by-one, fsyncing each parent entry."""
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


def _atomic_create_bytes(path, data):
    """Create one immutable file, accepting only an exact existing duplicate."""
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
            if path.read_bytes() != data:
                raise ValueError(f"immutable replay chunk collision: {path}")
            _fsync_directory(path.parent)
            return False
        _fsync_directory(path.parent)
        return True
    finally:
        try:
            temporary.unlink()
        except FileNotFoundError:
            pass


@dataclasses.dataclass(frozen=True)
class ReplayPrefixState:
    frontier: int
    row_count: int
    chunk_count: int
    prefix_sha256: str


@dataclasses.dataclass(frozen=True)
class OnlineReplaySnapshot:
    frontier: int
    row_count: int
    chunk_count: int
    prefix_sha256: str
    rows: tuple
    prefix_states: tuple

    def state_at_frontier(self, frontier):
        if frontier == -1:
            return ReplayPrefixState(-1, 0, 0, EMPTY_PREFIX_SHA256)
        for state in self.prefix_states:
            if state.frontier == frontier:
                return state
        raise ValueError(
            "checkpoint replay frontier is not an immutable chunk boundary"
        )

    def provenance_fields(self):
        return {
            "online_replay_protocol": ONLINE_REPLAY_PROTOCOL,
            "replay_frontier": self.frontier,
            "replay_row_count": self.row_count,
            "replay_chunk_count": self.chunk_count,
            "replay_prefix_sha256": self.prefix_sha256,
        }


class BottleOnlineReplayJournal:
    """Append and validate a contiguous hash chain of accepted episodes."""

    def __init__(self, run_dir, run_contract_sha256, *, writer=False):
        digest = str(run_contract_sha256)
        if _SHA256_RE.fullmatch(digest) is None:
            raise ValueError("run_contract_sha256 must be a lowercase SHA256")
        self.run_dir = Path(run_dir).expanduser().resolve()
        self.chunk_dir = self.run_dir / "online_replay" / "chunks"
        self.writer_lock_path = self.run_dir / "online_replay" / "writer.lock"
        self.run_contract_sha256 = digest
        self._lock = threading.RLock()
        self._writer_lock_fd = None
        if writer:
            self.acquire_writer_lease()

    def acquire_writer_lease(self):
        """Hold the single Actor-writer lease until this journal is closed."""
        with self._lock:
            if self._writer_lock_fd is not None:
                return
            _durable_mkdir(self.writer_lock_path.parent)
            descriptor = os.open(
                self.writer_lock_path,
                os.O_RDWR | os.O_CREAT,
                0o600,
            )
            try:
                fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError as exc:
                os.close(descriptor)
                raise RuntimeError(
                    "Bottle replay journal writer lease is already held"
                ) from exc
            except Exception:
                os.close(descriptor)
                raise
            self._writer_lock_fd = descriptor

    def close(self):
        with self._lock:
            descriptor = self._writer_lock_fd
            if descriptor is None:
                return
            self._writer_lock_fd = None
            try:
                fcntl.flock(descriptor, fcntl.LOCK_UN)
            finally:
                os.close(descriptor)

    def __del__(self):
        try:
            self.close()
        except Exception:  # noqa: BLE001 - destructor must not escape
            pass

    def _chunk_paths(self):
        if not self.chunk_dir.exists():
            return []
        parsed = []
        for path in self.chunk_dir.iterdir():
            if not path.name.startswith("chunk_"):
                continue
            if path.suffix == ".pkl":
                raise ValueError(f"unsupported legacy replay chunk: {path}")
            match = _CHUNK_NAME_RE.fullmatch(path.name)
            if match is None:
                raise ValueError(f"unsupported replay chunk filename: {path}")
            if not stat.S_ISREG(path.lstat().st_mode):
                raise ValueError(f"unsupported non-file replay chunk: {path}")
            parsed.append(
                (
                    int(match.group("first")),
                    int(match.group("last")),
                    match.group("sha256"),
                    path,
                )
            )
        return sorted(parsed, key=lambda item: (item[0], item[1], item[2]))

    def scan(self):
        with self._lock:
            rows = []
            prefix_states = []
            expected_seq = 0
            prefix_sha256 = EMPTY_PREFIX_SHA256
            for chunk_index, (name_first, name_last, name_sha, path) in enumerate(
                self._chunk_paths(),
                start=1,
            ):
                data = path.read_bytes()
                actual_sha = hashlib.sha256(data).hexdigest()
                if actual_sha != name_sha:
                    raise ValueError(f"replay chunk content hash mismatch: {path}")
                try:
                    payload = msgpack_restore(data)
                except Exception as exc:  # noqa: BLE001
                    raise ValueError(f"invalid replay chunk payload: {path}") from exc
                if not isinstance(payload, dict):
                    raise ValueError(f"invalid replay chunk object: {path}")
                if (
                    payload.get("schema") != CHUNK_SCHEMA
                    or payload.get("schema_version") != CHUNK_SCHEMA_VERSION
                    or payload.get("online_replay_protocol")
                    != ONLINE_REPLAY_PROTOCOL
                ):
                    raise ValueError(f"replay chunk schema mismatch: {path}")
                if (
                    payload.get("run_contract_sha256")
                    != self.run_contract_sha256
                ):
                    raise ValueError(f"replay chunk contract mismatch: {path}")
                first_seq = _exact_nonnegative_int(
                    payload.get("first_seq"),
                    "first_seq",
                )
                last_seq = _exact_nonnegative_int(
                    payload.get("last_seq"),
                    "last_seq",
                )
                if first_seq != name_first or last_seq != name_last:
                    raise ValueError(f"replay chunk filename/payload mismatch: {path}")
                if first_seq != expected_seq:
                    relation = "overlap" if first_seq < expected_seq else "gap"
                    raise ValueError(
                        f"replay row sequence is not contiguous ({relation}): {path}"
                    )
                if payload.get("prev_prefix_sha256") != prefix_sha256:
                    raise ValueError(f"replay prefix chain mismatch: {path}")
                chunk_rows = payload.get("rows")
                if not isinstance(chunk_rows, list) or not chunk_rows:
                    raise ValueError(f"replay chunk rows must be nonempty: {path}")
                if last_seq != first_seq + len(chunk_rows) - 1:
                    raise ValueError(f"replay chunk row count mismatch: {path}")
                for offset, row in enumerate(chunk_rows):
                    if not isinstance(row, dict):
                        raise ValueError(f"invalid replay row: {path}")
                    row_seq = _exact_nonnegative_int(
                        row.get("row_seq"),
                        "row_seq",
                    )
                    if row_seq != first_seq + offset:
                        raise ValueError(f"replay row sequence mismatch: {path}")
                    if not isinstance(row.get("intervened"), bool):
                        raise ValueError(f"invalid replay intervention marker: {path}")
                    if not isinstance(row.get("transition"), dict):
                        raise ValueError(f"invalid replay transition: {path}")
                    rows.append(row)
                expected_seq = last_seq + 1
                prefix_sha256 = _next_prefix(prefix_sha256, actual_sha)
                prefix_states.append(
                    ReplayPrefixState(
                        frontier=last_seq,
                        row_count=expected_seq,
                        chunk_count=chunk_index,
                        prefix_sha256=prefix_sha256,
                    )
                )
            return OnlineReplaySnapshot(
                frontier=expected_seq - 1,
                row_count=expected_seq,
                chunk_count=len(prefix_states),
                prefix_sha256=prefix_sha256,
                rows=tuple(rows),
                prefix_states=tuple(prefix_states),
            )

    def validate_checkpoint_prefix(self, provenance):
        if not isinstance(provenance, dict):
            raise ValueError("checkpoint replay provenance must be an object")
        if provenance.get("online_replay_protocol") != ONLINE_REPLAY_PROTOCOL:
            raise ValueError("checkpoint replay protocol mismatch")
        if provenance.get("run_contract_sha256") != self.run_contract_sha256:
            raise ValueError("checkpoint replay contract mismatch")
        frontier = _exact_nonnegative_int(
            provenance.get("replay_frontier"),
            "replay_frontier",
        )
        prefix_state = self.scan().state_at_frontier(frontier)
        expected = {
            "accepted_rows": prefix_state.row_count,
            "replay_row_count": prefix_state.row_count,
            "replay_chunk_count": prefix_state.chunk_count,
            "replay_prefix_sha256": prefix_state.prefix_sha256,
        }
        for field, value in expected.items():
            if provenance.get(field) != value:
                raise ValueError(f"checkpoint {field} mismatch")
        return prefix_state

    def append_episode(self, staged):
        staged = list(staged)
        with self._lock:
            if self._writer_lock_fd is None:
                raise RuntimeError(
                    "Bottle replay journal append requires the writer lease"
                )
            current = self.scan()
            if not staged:
                return current
            first_seq = current.frontier + 1
            rows = []
            for offset, item in enumerate(staged):
                if not isinstance(item, (tuple, list)) or len(item) != 2:
                    raise ValueError("staged replay rows must be (transition, intervened)")
                transition, intervened = item
                if not isinstance(transition, dict) or not isinstance(
                    intervened, bool
                ):
                    raise ValueError("invalid staged replay row")
                rows.append(
                    {
                        "row_seq": first_seq + offset,
                        "intervened": intervened,
                        "transition": copy.deepcopy(transition),
                    }
                )
            last_seq = rows[-1]["row_seq"]
            payload = {
                "schema": CHUNK_SCHEMA,
                "schema_version": CHUNK_SCHEMA_VERSION,
                "online_replay_protocol": ONLINE_REPLAY_PROTOCOL,
                "run_contract_sha256": self.run_contract_sha256,
                "first_seq": first_seq,
                "last_seq": last_seq,
                "prev_prefix_sha256": current.prefix_sha256,
                "rows": rows,
            }
            data = msgpack_serialize(payload)
            chunk_sha256 = hashlib.sha256(data).hexdigest()
            path = self.chunk_dir / (
                f"chunk_{first_seq}_{last_seq}_{chunk_sha256}.msgpack"
            )
            _atomic_create_bytes(path, data)
            return self.scan()
