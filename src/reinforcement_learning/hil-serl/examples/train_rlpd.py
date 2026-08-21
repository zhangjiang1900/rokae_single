#!/usr/bin/env python3

import glob
import functools
import json
import stat
import threading
import tempfile
import time
from collections import deque
import jax
import jax.numpy as jnp
import numpy as np
import tqdm
from absl import app, flags
from flax.training import checkpoints
import os
import copy
import pickle as pkl
from pathlib import Path
from gymnasium.wrappers.record_episode_statistics import RecordEpisodeStatistics

from serl_launcher.agents.continuous.sac import SACAgent
from serl_launcher.utils.timer_utils import Timer
from serl_launcher.utils.train_utils import concat_batches

from agentlace.trainer import TrainerServer, TrainerClient
from agentlace.data.data_store import QueuedDataStore

from serl_launcher.utils.launcher import (
    make_sac_pixel_agent,
    make_sac_pixel_agent_hybrid_single_arm,
    make_sac_pixel_agent_hybrid_dual_arm,
    make_trainer_config,
    make_wandb_logger,
)
from serl_launcher.data.data_store import MemoryEfficientReplayBufferDataStore

from experiments.mappings import CONFIG_MAPPING
from experiments.bottle_insertion.policy_gate import (
    PolicyEnvelopeReceiver,
    PolicyGate,
    PublicationController,
    parameter_sha256,
)
from experiments.bottle_insertion.bottle_preflight import (
    ensure_artifact_family,
    preflight_sac_entrypoint,
)
from rokae_env.rokae_intervention import PolicyResampleRequired
from experiments.bottle_insertion.replay_journal import (
    BottleOnlineReplayJournal,
    ReplayPrefixState,
)
from experiments.bottle_insertion.run_contract import (
    ONLINE_REPLAY_PROTOCOL,
    bottle_checkpoint_lifecycle_lease as _checkpoint_lifecycle_lease,
    build_bottle_run_contract,
    create_or_validate_run_contract,
    load_bottle_run_contract,
    load_checkpoint_provenance,
    load_retained_policy_artifact,
    resolve_demo_manifest,
    validate_bottle_run_contract_expected,
    write_checkpoint_provenance,
    write_retained_policy_artifact,
)
from eval_bottle_policy_offline import (
    DEFAULT_GATE_BATCH_SIZE,
    DEFAULT_GATE_SAMPLE_COUNT,
    DEFAULT_GATE_SEED,
    DEFAULT_SAC_GATE_THRESHOLDS,
    evaluate_sac_candidate,
    load_probe_episodes,
    probe_fingerprint as bottle_probe_fingerprint,
)

FLAGS = flags.FLAGS

flags.DEFINE_string("exp_name", None, "Name of experiment corresponding to folder.")
flags.DEFINE_integer("seed", 42, "Random seed.")
flags.DEFINE_boolean("learner", False, "Whether this is a learner.")
flags.DEFINE_boolean("actor", False, "Whether this is an actor.")
flags.DEFINE_string("ip", "localhost", "IP address of the learner.")
flags.DEFINE_multi_string("demo_path", None, "Path to the demo data.")
flags.DEFINE_multi_string(
    "policy_gate_path",
    None,
    "Held-out Bottle Demo PKLs used only by the injected Policy gate.",
)
flags.DEFINE_string(
    "demo_split",
    None,
    "Canonical Bottle v8 train/policy-gate split JSON.",
)
flags.DEFINE_string("checkpoint_path", None, "Path to save checkpoints.")
flags.DEFINE_string(
    "train_record_dir",
    None,
    "Optional root for one demo-compatible PKL per online Actor episode.",
)
flags.DEFINE_integer("eval_checkpoint_step", 0, "Step to evaluate the checkpoint.")
flags.DEFINE_integer("eval_n_trajs", 0, "Number of trajectories to evaluate.")
flags.DEFINE_boolean("save_video", False, "Save video.")

flags.DEFINE_boolean(
    "debug", False, "Debug mode."
)  # debug mode will disable wandb logging


devices = jax.local_devices()
num_devices = len(devices)
sharding = jax.sharding.PositionalSharding(devices)


class AcceptedRowCreditLedger:
    """Thread-safe optimizer credit derived only from accepted Actor rows."""

    def __init__(
        self,
        *,
        accepted_rows=0,
        actor_updates_completed=0,
        critic_updates_completed=0,
        outer_updates_completed=0,
        actor_updates_per_online_row=4,
        critic_updates_per_online_row=8,
    ):
        self._condition = threading.Condition()
        self.accepted_rows = int(accepted_rows)
        self.actor_updates_completed = int(actor_updates_completed)
        self.critic_updates_completed = int(critic_updates_completed)
        self.outer_updates_completed = int(outer_updates_completed)
        self.actor_updates_per_online_row = int(actor_updates_per_online_row)
        self.critic_updates_per_online_row = int(critic_updates_per_online_row)
        self._inflight_outer_updates = 0

    @staticmethod
    def _require_nonnegative_int(value, field):
        if isinstance(value, bool) or not isinstance(value, (int, np.integer)):
            raise ValueError(f"{field} must be an exact nonnegative integer")
        if int(value) < 0:
            raise ValueError(f"{field} must be an exact nonnegative integer")
        return int(value)

    @classmethod
    def from_provenance(cls, provenance, **budget_overrides):
        """Restore counters explicitly; replay length/index is never consulted."""
        required = (
            "accepted_rows",
            "actor_updates_completed",
            "critic_updates_completed",
            "outer_updates_completed",
        )
        if not isinstance(provenance, dict):
            raise ValueError("checkpoint provenance must be an object")
        values = {
            field: cls._require_nonnegative_int(provenance.get(field), field)
            for field in required
        }
        ledger = cls(**values, **budget_overrides)
        snapshot = ledger.snapshot()
        if snapshot["actor_available"] < 0 or snapshot["critic_available"] < 0:
            raise ValueError("checkpoint update counters exceed accepted-row credits")
        if values["actor_updates_completed"] != values["outer_updates_completed"]:
            raise ValueError("actor and outer update counters must match")
        if values["critic_updates_completed"] != 2 * values["outer_updates_completed"]:
            raise ValueError("critic update counter must equal 2 * outer updates")
        return ledger

    def data_callback(self, store_name, payload):
        """Agentlace callback; malformed/non-online payloads grant no credit."""
        try:
            if store_name != "actor_env" or not isinstance(payload, dict):
                return
            rows = payload.get("data", ())
            count = len(rows)
            self.accept_durable_rows(count)
        except Exception:  # noqa: BLE001 - transport callback must never escape
            return

    def accept_durable_rows(self, count):
        count = self._require_nonnegative_int(count, "accepted durable rows")
        if count == 0:
            return
        with self._condition:
            self.accepted_rows += count
            self._condition.notify_all()

    def snapshot(self):
        with self._condition:
            actor_available = (
                self.actor_updates_per_online_row * self.accepted_rows
                - self.actor_updates_completed
            )
            critic_available = (
                self.critic_updates_per_online_row * self.accepted_rows
                - self.critic_updates_completed
            )
            return {
                "accepted_rows": self.accepted_rows,
                "actor_updates_completed": self.actor_updates_completed,
                "critic_updates_completed": self.critic_updates_completed,
                "outer_updates_completed": self.outer_updates_completed,
                "actor_available": actor_available,
                "critic_available": critic_available,
            }

    def _has_outer_update_credit_unlocked(self):
        return (
            self.actor_updates_per_online_row * self.accepted_rows
            - self.actor_updates_completed
            - self._inflight_outer_updates
            >= 1
            and self.critic_updates_per_online_row * self.accepted_rows
            - self.critic_updates_completed
            - 2 * self._inflight_outer_updates
            >= 2
        )

    def _reserve_outer_update_unlocked(self):
        self._inflight_outer_updates += 1

    def try_reserve_outer_update(self):
        """Atomically spend the fixed CTA=2 credits when available."""
        with self._condition:
            if not self._has_outer_update_credit_unlocked():
                return False
            self._reserve_outer_update_unlocked()
            return True

    def reserve_outer_update(self, timeout=None):
        """Wait for and atomically spend one actor plus two critic credits."""
        with self._condition:
            available = self._condition.wait_for(
                self._has_outer_update_credit_unlocked,
                timeout=timeout,
            )
            if not available:
                return False
            self._reserve_outer_update_unlocked()
            return True

    def commit_outer_update(self):
        """Persist one successful CTA=2 optimizer reservation."""
        with self._condition:
            if self._inflight_outer_updates <= 0:
                raise RuntimeError("no in-flight outer update to commit")
            self._inflight_outer_updates -= 1
            self.actor_updates_completed += 1
            self.critic_updates_completed += 2
            self.outer_updates_completed += 1
            self._condition.notify_all()

    def rollback_outer_update(self):
        """Release a failed optimizer reservation without consuming credit."""
        with self._condition:
            if self._inflight_outer_updates <= 0:
                raise RuntimeError("no in-flight outer update to roll back")
            self._inflight_outer_updates -= 1
            self._condition.notify_all()

    def completed_outer_updates(self):
        with self._condition:
            return self.outer_updates_completed


class BottleReplayIngestor:
    """Rebuild and advance replay stores from the immutable Bottle journal."""

    def __init__(self, journal, replay_buffer, intervention_buffer, ledger):
        if not isinstance(journal, BottleOnlineReplayJournal):
            raise TypeError("journal must be a BottleOnlineReplayJournal")
        self.journal = journal
        self.replay_buffer = replay_buffer
        self.intervention_buffer = intervention_buffer
        self.ledger = ledger
        self._lock = threading.RLock()
        self._state = ReplayPrefixState(
            frontier=-1,
            row_count=0,
            chunk_count=0,
            prefix_sha256=journal.scan().prefix_sha256,
        )
        self._online_inserted_frontier = -1
        self._intervention_evaluated_frontier = -1
        self._credited_frontier = -1
        self._initialized = False

    def locked(self):
        return self._lock

    @staticmethod
    def _state_from_snapshot(snapshot):
        return ReplayPrefixState(
            frontier=snapshot.frontier,
            row_count=snapshot.row_count,
            chunk_count=snapshot.chunk_count,
            prefix_sha256=snapshot.prefix_sha256,
        )

    def _insert_rows(self, rows, *, credit):
        for row in tuple(rows):
            row_seq = row["row_seq"]
            if row_seq > self._online_inserted_frontier:
                if row_seq != self._online_inserted_frontier + 1:
                    raise RuntimeError("online replay ingestion is not contiguous")
                self.replay_buffer.insert(copy.deepcopy(row["transition"]))
                self._online_inserted_frontier = row_seq
            if row_seq > self._intervention_evaluated_frontier:
                if row_seq != self._intervention_evaluated_frontier + 1:
                    raise RuntimeError(
                        "intervention replay ingestion is not contiguous"
                    )
                if row["intervened"]:
                    self.intervention_buffer.insert(
                        copy.deepcopy(row["transition"])
                    )
                self._intervention_evaluated_frontier = row_seq
            if row_seq > self._credited_frontier:
                if row_seq != self._credited_frontier + 1:
                    raise RuntimeError("replay credit ingestion is not contiguous")
                if credit:
                    self.ledger.accept_durable_rows(1)
                self._credited_frontier = row_seq

    def _validate_checkpoint_state(self, snapshot, provenance):
        del snapshot
        prefix_state = self.journal.validate_checkpoint_prefix(provenance)
        if self.ledger.snapshot()["accepted_rows"] != prefix_state.row_count:
            raise ValueError("restored ledger/replay frontier mismatch")
        return prefix_state

    def initialize(self, checkpoint_provenance=None):
        with self._lock:
            if self._initialized:
                raise RuntimeError("Bottle replay ingestor is already initialized")
            snapshot = self.journal.scan()
            if checkpoint_provenance is None:
                checkpoint_state = ReplayPrefixState(
                    frontier=-1,
                    row_count=0,
                    chunk_count=0,
                    prefix_sha256=self._state.prefix_sha256,
                )
            else:
                checkpoint_state = self._validate_checkpoint_state(
                    snapshot,
                    checkpoint_provenance,
                )
            prefix_rows = snapshot.rows[: checkpoint_state.row_count]
            suffix_rows = snapshot.rows[checkpoint_state.row_count :]
            self._insert_rows(prefix_rows, credit=False)
            self._insert_rows(suffix_rows, credit=True)
            self._state = self._state_from_snapshot(snapshot)
            self._initialized = True
            return snapshot

    def sync(self):
        with self._lock:
            if not self._initialized:
                return self.initialize()
            snapshot = self.journal.scan()
            current = snapshot.state_at_frontier(self._state.frontier)
            if current != self._state:
                raise ValueError("durable replay prefix changed after ingestion")
            suffix_rows = snapshot.rows[self._state.row_count :]
            self._insert_rows(suffix_rows, credit=True)
            self._state = self._state_from_snapshot(snapshot)
            return snapshot

    def provenance_fields(self):
        with self._lock:
            accepted_rows = self.ledger.snapshot()["accepted_rows"]
            if accepted_rows != self._state.row_count:
                raise ValueError("ledger accepted rows do not match durable replay")
            return {
                "online_replay_protocol": ONLINE_REPLAY_PROTOCOL,
                "replay_frontier": self._state.frontier,
                "replay_row_count": self._state.row_count,
                "replay_chunk_count": self._state.chunk_count,
                "replay_prefix_sha256": self._state.prefix_sha256,
            }


def print_green(x, *, role="SYSTEM", event="STATUS"):
    tqdm.tqdm.write(
        "\n\033[92m[{}][{}]\n  {}\033[00m".format(
            str(role).upper(), str(event).upper(), x
        )
    )


def _report_runtime_device(role):
    backend = jax.default_backend()
    runtime_devices = jax.devices()
    visible = os.environ.get("CUDA_VISIBLE_DEVICES", "<unset>")
    print_green(
        f"{role} JAX backend={backend} devices={runtime_devices} "
        f"CUDA_VISIBLE_DEVICES={visible}",
        role=role,
        event="DEVICE",
    )
    require_gpu = os.environ.get("HILSERL_REQUIRE_GPU", "0") == "1"
    if require_gpu and backend != "gpu":
        raise RuntimeError(
            f"{role} requires a CUDA JAX backend, but selected {backend!r}; "
            f"CUDA_VISIBLE_DEVICES={visible} devices={runtime_devices}"
        )
    if require_gpu and not runtime_devices:
        raise RuntimeError(f"{role} requires at least one visible JAX GPU")
    return backend, tuple(runtime_devices), visible


def _learned_gripper_setup(setup_mode):
    return setup_mode in {
        "single-arm-learned-gripper",
        "dual-arm-learned-gripper",
    }


def _set_policy_ready_event(env, event):
    """Attach the fresh-policy gate without depending on ROKAE wrappers here."""
    current = env
    visited = set()
    while current is not None and id(current) not in visited:
        visited.add(id(current))
        setter = getattr(current, "set_policy_ready_event", None)
        if setter is not None:
            setter(event)
            return True
        current = getattr(current, "env", None)
    return False


def _attach_policy_readiness_or_raise(env, event, *, bottle_protocol):
    attached = _set_policy_ready_event(env, event)
    if bottle_protocol and not attached:
        raise RuntimeError("Bottle Actor could not attach the Policy readiness gate")
    return attached


def _set_policy_proposal_validator(env, policy_receiver):
    current = env
    visited = set()
    while current is not None and id(current) not in visited:
        visited.add(id(current))
        setter = getattr(current, "set_policy_proposal_validator", None)
        if setter is not None:
            setter(
                policy_receiver.proposal_status,
                pending_checker=policy_receiver.has_pending,
            )
            return True
        current = getattr(current, "env", None)
    return False


def _set_policy_proposal_generation(env, generation):
    current = env
    visited = set()
    while current is not None and id(current) not in visited:
        visited.add(id(current))
        setter = getattr(current, "set_policy_proposal_generation", None)
        if setter is not None:
            setter(generation)
            return True
        current = getattr(current, "env", None)
    return False


def _attach_policy_proposal_gate_or_raise(
    env, policy_receiver, *, bottle_protocol
):
    attached = (
        False
        if policy_receiver is None
        else _set_policy_proposal_validator(env, policy_receiver)
    )
    if bottle_protocol and not attached:
        raise RuntimeError("Bottle Actor could not attach the Policy proposal gate")
    return attached


def _require_current_policy_proposal(policy_receiver, proposal_generation):
    status = policy_receiver.proposal_status(proposal_generation)
    if status != "current":
        raise PolicyResampleRequired(status)


def _dispatch_policy_with_resampling(
    *,
    observation,
    rng_key,
    sample_action,
    dispatch_action,
    set_proposal_generation,
    policy_receiver,
    initial_action=None,
):
    """Dispatch exactly one fresh proposal, retrying with the same obs/key."""
    proposed = initial_action
    while True:
        proposal_generation = policy_receiver.current_generation()
        if proposed is None:
            proposed = sample_action(observation, rng_key)
        generation_attached = set_proposal_generation(proposal_generation)
        if generation_attached is False:
            raise RuntimeError(
                "Policy proposal generation could not be attached before dispatch"
            )
        try:
            result = dispatch_action(proposed)
        except PolicyResampleRequired as exc:
            if not policy_receiver.activate_pending():
                raise RuntimeError(
                    "Policy resample requested but pending activation failed"
                ) from exc
            proposed = None
            continue
        return proposed, result, proposal_generation


def _resolve_policy_proposal_for_recording(info, sampled_action):
    """Keep proposal provenance only after explicit Policy acceptance."""
    accepted = info.pop("policy_proposal_accepted", False) is True
    if not accepted:
        return False, None
    return True, np.asarray(sampled_action, dtype=np.float32).copy()


def _validate_actor_eval_request(eval_checkpoint_step, run_contract_sha256):
    if eval_checkpoint_step and run_contract_sha256 is not None:
        raise RuntimeError(
            "Bottle --eval_checkpoint bypasses the retained Policy gate envelope"
        )


def _online_training_start_count(*, replay_buffer, ledger):
    if ledger is not None:
        return ledger.snapshot()["accepted_rows"]
    return len(replay_buffer)


def _build_bottle_policy_gate_evaluator(
    agent,
    *,
    probe_entries,
    probe_fingerprint,
    thresholds,
    seed,
    sample_count,
    batch_size,
):
    """Freeze a checksummed held-out probe around the exact SAC architecture."""
    probe_entries = tuple(probe_entries)
    episodes = load_probe_episodes(probe_entries)
    candidate_evaluator = evaluate_sac_candidate
    expected_paths = tuple(
        str(Path(entry.absolute_path).resolve()) for entry in probe_entries
    )

    def evaluate(params, probe_paths):
        actual_paths = tuple(str(Path(path).resolve()) for path in probe_paths)
        if actual_paths != expected_paths:
            raise ValueError("Policy gate did not receive the exact held-out paths")
        return candidate_evaluator(
            agent,
            params,
            episodes,
            thresholds=thresholds,
            probe_fingerprint=probe_fingerprint,
            seed=seed,
            sample_count=sample_count,
            batch_size=batch_size,
        )

    return evaluate


def _store_executed_action(info, sampled_action):
    """Prefer the action that reached the robot after environment safety limits."""
    executed = info.pop("executed_action", None)
    if executed is None:
        return np.asarray(sampled_action, dtype=np.float32)
    return np.asarray(executed, dtype=np.float32)


def _resolve_actor_control_action(
    info, sampled_action, *, skip_replay_transition
):
    """Resolve source fact and optional causal label without conflating them."""
    human_source = bool(info.pop("intervention", False))
    replay_label = info.pop("intervene_action", None)
    executed_action = _store_executed_action(info, sampled_action)

    if human_source:
        if replay_label is None:
            if not skip_replay_transition:
                raise RuntimeError(
                    "human intervention has no in-contract action label"
                )
            executed_action = None
        else:
            replay_label = np.asarray(replay_label, dtype=np.float32)
            if (
                replay_label.shape != np.asarray(sampled_action).shape
                or not np.all(np.isfinite(replay_label))
                or np.any(np.abs(replay_label) > 1.0)
            ):
                raise RuntimeError(
                    "human intervention action label is not finite and in-contract"
                )
            executed_action = replay_label.copy()

    online_eligible = not bool(skip_replay_transition)
    return {
        "executed_action": executed_action,
        "intervened": human_source,
        "online_replay_eligible": online_eligible,
        "intervention_replay_eligible": bool(
            online_eligible and human_source and replay_label is not None
        ),
    }


def _validate_bottle_actor_control_provenance(
    *,
    bottle_protocol,
    skip_replay_transition,
    intervened,
    manual_success_requested,
    policy_proposal_accepted,
):
    """Reject replayable Bottle Policy rows without wrapper acceptance."""
    if not bottle_protocol or skip_replay_transition:
        return
    if intervened or manual_success_requested:
        return
    if policy_proposal_accepted is not True:
        raise RuntimeError(
            "Bottle replay requires an explicitly accepted Policy proposal"
        )


def _add_grasp_penalty(transition, info, setup_mode):
    """Keep every online row compatible with learned-gripper replay schema."""
    if _learned_gripper_setup(setup_mode):
        transition["grasp_penalty"] = np.float32(
            info.get("grasp_penalty", 0.0)
        )
    elif "grasp_penalty" in info:
        transition["grasp_penalty"] = np.float32(info["grasp_penalty"])


def _actor_start_step(checkpoint_path):
    """Resume after the highest saved actor buffer, or start safely at zero."""
    if not checkpoint_path:
        return 0

    prefix = "transitions_"
    steps = []
    for path in glob.glob(os.path.join(checkpoint_path, "buffer", "*.pkl")):
        stem = os.path.splitext(os.path.basename(path))[0]
        suffix = stem[len(prefix):] if stem.startswith(prefix) else ""
        if suffix.isdigit():
            steps.append(int(suffix))
    return max(steps) + 1 if steps else 0


def _numeric_transition_chunks(directory):
    """Return transitions_<integer>.pkl chunks in numeric step order."""
    chunks = []
    for path in Path(directory).glob("transitions_*.pkl"):
        suffix = path.stem[len("transitions_") :]
        if suffix.isdigit():
            chunks.append((int(suffix), path))
    return [path for _, path in sorted(chunks, key=lambda item: item[0])]


_DYNAMIC_TRAIN_STATE_FIELDS = (
    "params",
    "target_params",
    "opt_states",
    "rng",
    "step",
    "epsilon",
)


def _dynamic_train_state_sha256(state):
    """Hash every dynamic field restored into the Bottle learner state."""
    missing = [
        field for field in _DYNAMIC_TRAIN_STATE_FIELDS if not hasattr(state, field)
    ]
    if missing:
        raise ValueError(f"train state is missing dynamic fields: {missing}")
    return parameter_sha256(
        {field: getattr(state, field) for field in _DYNAMIC_TRAIN_STATE_FIELDS}
    )


def _restore_validated_checkpoint(validated_checkpoint, target):
    """Restore only the checkpoint whose provenance was already validated."""
    return checkpoints.restore_checkpoint(
        os.path.abspath(validated_checkpoint),
        target,
    )


def _checkpoint_number(checkpoint_path):
    name = os.path.basename(os.path.normpath(os.fspath(checkpoint_path)))
    prefix = "checkpoint_"
    suffix = name[len(prefix) :] if name.startswith(prefix) else ""
    if not suffix.isdigit():
        raise ValueError(f"invalid checkpoint path: {checkpoint_path}")
    return int(suffix)


def _latest_committed_checkpoint(run_dir, *, bottle_protocol):
    if run_dir is None or not os.path.isdir(run_dir):
        return None
    if not bottle_protocol:
        return checkpoints.latest_checkpoint(os.path.abspath(run_dir))
    committed = []
    for candidate in Path(run_dir).glob("checkpoint_*"):
        if not candidate.is_dir() or not (candidate / "provenance.json").is_file():
            continue
        try:
            checkpoint_number = _checkpoint_number(candidate)
        except ValueError:
            continue
        committed.append((checkpoint_number, candidate.resolve()))
    if not committed:
        return None
    return os.fspath(max(committed, key=lambda item: item[0])[1])


def _runtime_role(learner, actor):
    """Require one unambiguous runtime role before any lifecycle side effect."""
    learner = bool(learner)
    actor = bool(actor)
    if learner == actor:
        raise ValueError("exactly one of --learner or --actor must be set")
    return "learner" if learner else "actor"


def _startup_checkpoint_for_role(run_dir, *, bottle_protocol, actor):
    """Keep Bottle Actors detached from local learner checkpoint state."""
    if bottle_protocol and actor:
        return None
    return _latest_committed_checkpoint(
        run_dir,
        bottle_protocol=bottle_protocol,
    )


def _fsync_directory(path):
    descriptor = os.open(
        os.fspath(path),
        os.O_RDONLY | getattr(os, "O_DIRECTORY", 0),
    )
    try:
        os.fsync(descriptor)
    finally:
        os.close(descriptor)


def _durable_mkdir(path):
    """Create missing directories and durably commit each parent entry."""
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


def _validated_uncommitted_checkpoint(run_fd, checkpoint_name):
    try:
        checkpoint_stat = os.stat(
            checkpoint_name,
            dir_fd=run_fd,
            follow_symlinks=False,
        )
    except FileNotFoundError:
        return None
    if stat.S_ISLNK(checkpoint_stat.st_mode):
        raise ValueError(
            f"refusing to quarantine checkpoint symlink: {checkpoint_name}"
        )
    if not stat.S_ISDIR(checkpoint_stat.st_mode):
        raise ValueError(
            f"refusing to quarantine non-directory checkpoint: {checkpoint_name}"
        )
    try:
        os.stat(
            f"{checkpoint_name}/provenance.json",
            dir_fd=run_fd,
            follow_symlinks=False,
        )
    except FileNotFoundError:
        pass
    else:
        raise ValueError(
            f"refusing to replace committed Bottle checkpoint: {checkpoint_name}"
        )
    return checkpoint_stat


def _quarantine_uncommitted_checkpoint(run_dir, step):
    """Atomically retain a marker-less checkpoint that blocks a retry."""
    run_dir = Path(run_dir).expanduser().resolve()
    checkpoint = run_dir / f"checkpoint_{int(step)}"
    run_fd = os.open(
        run_dir,
        os.O_RDONLY | getattr(os, "O_DIRECTORY", 0),
    )
    try:
        initial_stat = _validated_uncommitted_checkpoint(
            run_fd,
            checkpoint.name,
        )
        if initial_stat is None:
            return None

        quarantine_dir = run_dir / "uncommitted_checkpoints"
        _durable_mkdir(quarantine_dir)
        quarantine_slot = Path(
            tempfile.mkdtemp(prefix=f"{checkpoint.name}.", dir=quarantine_dir)
        )
        _fsync_directory(quarantine_dir)
        slot_fd = os.open(
            quarantine_slot,
            os.O_RDONLY | getattr(os, "O_DIRECTORY", 0),
        )
        try:
            current_stat = _validated_uncommitted_checkpoint(
                run_fd,
                checkpoint.name,
            )
            if current_stat is None or (
                current_stat.st_dev,
                current_stat.st_ino,
                current_stat.st_mode,
            ) != (
                initial_stat.st_dev,
                initial_stat.st_ino,
                initial_stat.st_mode,
            ):
                raise ValueError("uncommitted checkpoint identity changed")
            os.replace(
                checkpoint.name,
                checkpoint.name,
                src_dir_fd=run_fd,
                dst_dir_fd=slot_fd,
            )
            _fsync_directory(quarantine_slot)
            _fsync_directory(run_dir)
        finally:
            os.close(slot_fd)
        return quarantine_slot / checkpoint.name
    finally:
        os.close(run_fd)


def _save_bottle_checkpoint(run_dir, target, *, step, keep):
    """Save without overwrite after recoverably moving one crash artifact."""
    _quarantine_uncommitted_checkpoint(run_dir, step)
    return checkpoints.save_checkpoint(
        os.path.abspath(run_dir),
        target,
        step=step,
        keep=keep,
        overwrite=False,
    )


def _commit_bottle_checkpoint(
    run_dir,
    target,
    *,
    step,
    keep,
    retained_envelope,
    provenance,
):
    """Durably publish state, retained PASS, then the sole commit marker."""
    with _checkpoint_lifecycle_lease(run_dir):
        saved_checkpoint = _save_bottle_checkpoint(
            run_dir,
            target,
            step=step,
            keep=keep,
        )
        retained_policy_sha256 = write_retained_policy_artifact(
            saved_checkpoint,
            retained_envelope,
        )
        write_checkpoint_provenance(
            saved_checkpoint,
            {
                **dict(provenance),
                "retained_policy_sha256": retained_policy_sha256,
            },
        )
        return saved_checkpoint


def _learner_start_step(
    latest_checkpoint,
    checkpoint_provenance,
    *,
    bottle_protocol,
):
    if latest_checkpoint is None:
        return 0
    checkpoint_number = _checkpoint_number(latest_checkpoint)
    if not bottle_protocol:
        return checkpoint_number + 1
    if checkpoint_provenance is None:
        raise ValueError("Bottle checkpoint requires validated provenance")
    completed_updates = AcceptedRowCreditLedger._require_nonnegative_int(
        checkpoint_provenance.get("outer_updates_completed"),
        "outer_updates_completed",
    )
    if checkpoint_number != completed_updates:
        raise ValueError(
            "checkpoint identity does not match provenance outer update count"
        )
    return completed_updates


def _checkpoint_identity(*, loop_step, completed_updates, bottle_protocol):
    return completed_updates if bottle_protocol else loop_step


def _checkpoint_due(checkpoint_identity, checkpoint_period):
    return bool(
        checkpoint_identity > 0
        and checkpoint_period
        and checkpoint_identity % checkpoint_period == 0
    )


def _gate_and_publish_candidate(
    agent,
    publication_controller,
    publish_network,
    *,
    block_until_ready=jax.block_until_ready,
):
    """Gate the exact ready parameters and broadcast only a fresh PASS."""
    agent = block_until_ready(agent)
    result = publication_controller.consider(agent.state.params)
    if result.passed:
        publication_controller.publish_last(publish_network)
    return agent, result


def _ensure_checkpoint_gate(
    agent,
    iteration_gate_result,
    publication_controller,
    publish_network,
    *,
    block_until_ready=jax.block_until_ready,
):
    if iteration_gate_result is not None:
        return agent, iteration_gate_result
    return _gate_and_publish_candidate(
        agent,
        publication_controller,
        publish_network,
        block_until_ready=block_until_ready,
    )


def _restored_policy_generation(checkpoint_provenance):
    if checkpoint_provenance is None:
        return 0
    return AcceptedRowCreditLedger._require_nonnegative_int(
        checkpoint_provenance.get("generation"),
        "generation",
    )


def _initialize_policy_publication(
    agent,
    *,
    offline_demo_iterator,
    configured_warmup_steps,
    checkpoint_provenance,
    publication_controller,
    publish_network,
    block_until_ready=jax.block_until_ready,
):
    """Bootstrap/gate a fresh Policy without touching normal SAC credits."""
    if checkpoint_provenance is not None:
        agent = block_until_ready(agent)
        expected_train_state_sha256 = checkpoint_provenance.get(
            "train_state_sha256"
        )
        if expected_train_state_sha256 is not None:
            actual_train_state_sha256 = _dynamic_train_state_sha256(agent.state)
            if actual_train_state_sha256 != expected_train_state_sha256:
                raise ValueError(
                    "restored train-state hash mismatch: checkpoint dynamic "
                    "state does not match provenance"
                )
        expected_params_sha256 = checkpoint_provenance.get(
            "policy_params_sha256"
        )
        if expected_params_sha256 is not None:
            actual_params_sha256 = parameter_sha256(agent.state.params)
            if actual_params_sha256 != expected_params_sha256:
                raise ValueError(
                    "restored parameter hash mismatch: checkpoint tensors do "
                    "not match provenance"
                )
        expected_generation = (
            checkpoint_provenance["generation"]
            if checkpoint_provenance.get("gate_result") == "PASS"
            else None
        )
        result = publication_controller.consider(
            agent.state.params,
            expected_generation=expected_generation,
            expected_gate_hash=checkpoint_provenance["gate_report_sha256"],
            expected_params_sha256=expected_params_sha256,
        )
        if result.report_sha256 != checkpoint_provenance["gate_report_sha256"]:
            raise ValueError("restored gate report hash mismatch")
        if result.status != checkpoint_provenance.get("gate_result"):
            raise ValueError("restored gate result status mismatch")
        if result.passed:
            publication_controller.publish_last(publish_network)
        return (
            agent,
            checkpoint_provenance["completed_demo_warmup_steps"],
            result,
        )
    warmup_steps = AcceptedRowCreditLedger._require_nonnegative_int(
        configured_warmup_steps, "configured_warmup_steps"
    )
    if warmup_steps == 0:
        return agent, 0, None
    if offline_demo_iterator is None:
        raise ValueError("nonzero Demo warmup requires a frozen offline iterator")
    for _ in range(warmup_steps):
        agent, _ = agent.update_demo_bc(next(offline_demo_iterator))
    agent = agent.sync_target_networks()
    agent, result = _gate_and_publish_candidate(
        agent,
        publication_controller,
        publish_network,
        block_until_ready=block_until_ready,
    )
    return agent, warmup_steps, result


def _pure_sac_outer_update(
    agent,
    replay_iterator,
    demo_iterator,
    *,
    critic_networks,
    actor_networks,
    concat_fn=concat_batches,
):
    """Run the fixed CTA=2 50/50 RLPD update with no BC anchor."""
    critic_batch = concat_fn(
        next(replay_iterator), next(demo_iterator), axis=0
    )
    agent, _ = agent.update(
        critic_batch,
        networks_to_update=critic_networks,
    )
    actor_batch = concat_fn(next(replay_iterator), next(demo_iterator), axis=0)
    agent, update_info = agent.update(
        actor_batch,
        networks_to_update=actor_networks,
    )
    return agent, update_info


def _credited_pure_sac_outer_update(
    agent,
    replay_iterator,
    demo_iterator,
    *,
    ledger,
    critic_networks,
    actor_networks,
    concat_fn=concat_batches,
    wait_timeout=None,
    block_until_ready=jax.block_until_ready,
):
    """Commit fixed credits only after both CTA=2 optimizer calls succeed."""
    if not ledger.reserve_outer_update(timeout=wait_timeout):
        raise TimeoutError("timed out waiting for accepted-row update credit")
    try:
        agent, update_info = _pure_sac_outer_update(
            agent,
            replay_iterator,
            demo_iterator,
            critic_networks=critic_networks,
            actor_networks=actor_networks,
            concat_fn=concat_fn,
        )
        agent = block_until_ready(agent)
    except BaseException:
        ledger.rollback_outer_update()
        raise
    ledger.commit_outer_update()
    return agent, update_info


def _make_rlpd_agent(
    config,
    *,
    exp_name,
    seed,
    sample_obs,
    sample_action,
):
    """Construct the configured Agent with Bottle-only Policy init scaling."""
    common = {
        "seed": seed,
        "sample_obs": sample_obs,
        "sample_action": sample_action,
        "image_keys": config.image_keys,
        "encoder_type": config.encoder_type,
        "discount": config.discount,
    }
    if config.setup_mode in {
        "single-arm-fixed-gripper",
        "dual-arm-fixed-gripper",
    }:
        return make_sac_pixel_agent(**common), False
    if config.setup_mode == "single-arm-learned-gripper":
        if exp_name == "bottle_insertion":
            common["policy_init_final"] = config.policy_init_final
        return make_sac_pixel_agent_hybrid_single_arm(**common), True
    if config.setup_mode == "dual-arm-learned-gripper":
        return make_sac_pixel_agent_hybrid_dual_arm(**common), True
    raise NotImplementedError(f"Unknown setup mode: {config.setup_mode}")


def _rlpd_trainer_config():
    trainer_config = make_trainer_config()
    for request_type in ("request-network", "sync-online-replay"):
        if request_type not in trainer_config.request_types:
            trainer_config.request_types.append(request_type)
    return trainer_config


def _actor_datastore_map(
    data_store,
    intervention_store,
    *,
    bottle_protocol,
):
    if bottle_protocol:
        return {}
    return {
        "actor_env": data_store,
        "actor_env_intvn": intervention_store,
    }


def _restore_legacy_actor_buffers(bottle_protocol):
    return not bottle_protocol


def _handle_online_replay_sync(
    payload,
    *,
    run_contract_sha256,
    replay_ingestor,
):
    if not isinstance(payload, dict):
        return {"success": False, "message": "invalid replay sync request"}
    if payload.get("run_contract_sha256") != run_contract_sha256:
        return {"success": False, "message": "run contract mismatch"}
    if replay_ingestor is None:
        return {"success": False, "message": "replay journal unavailable"}
    try:
        snapshot = replay_ingestor.sync()
        return {
            "success": True,
            "payload": {
                "replay_frontier": snapshot.frontier,
                "replay_row_count": snapshot.row_count,
                "replay_chunk_count": snapshot.chunk_count,
                "replay_prefix_sha256": snapshot.prefix_sha256,
            },
        }
    except Exception as exc:  # noqa: BLE001 - request path fails closed
        return {"success": False, "message": f"replay sync failed: {exc}"}


def _notify_online_replay(client, run_contract_sha256):
    response = client.request(
        "sync-online-replay",
        {"run_contract_sha256": run_contract_sha256},
    )
    if not isinstance(response, dict) or response.get("success") is not True:
        message = response.get("message") if isinstance(response, dict) else response
        raise RuntimeError(f"learner rejected durable replay sync: {message}")
    return response


def _episode_end_reason(reward, truncated, info):
    """Return the operator-facing reason for the actor entering reset."""
    if bool(info.get("camera_stale", False)):
        return "camera_stale"
    if bool(info.get("manual_failure_requested", False)):
        return "manual_failure"
    if bool(info.get("manual_success_requested", False)):
        return "manual_success"
    if float(reward) > 0.0 or bool(info.get("succeed", False)):
        return "reward_success"
    if bool(info.get("manual_reset_requested", False)):
        return "manual_reset"
    if truncated:
        return "timeout"
    return "environment_done"


def _actor_cycle_timing(started_monotonic_ns, ended_monotonic_ns, target_hz):
    """Describe one complete Policy -> env -> transition-processing cycle."""
    started_monotonic_ns = int(started_monotonic_ns)
    ended_monotonic_ns = int(ended_monotonic_ns)
    elapsed_s = max(
        0.0, (ended_monotonic_ns - started_monotonic_ns) / 1_000_000_000.0
    )
    target_hz = float(target_hz)
    target_period_s = 1.0 / target_hz
    overrun_s = max(0.0, elapsed_s - target_period_s)
    return {
        "started_monotonic_ns": started_monotonic_ns,
        "ended_monotonic_ns": ended_monotonic_ns,
        "elapsed_s": elapsed_s,
        "fps": (1.0 / elapsed_s) if elapsed_s > 0.0 else None,
        "target_hz": target_hz,
        "target_period_s": target_period_s,
        "overrun": bool(overrun_s > 0.0),
        "overrun_s": overrun_s,
    }


def _summarize_actor_cycle_timings(samples):
    """Return JSON-safe average/p90 complete-loop telemetry."""
    samples = list(samples)
    if not samples:
        return {}
    elapsed_s = np.asarray(
        [sample["elapsed_s"] for sample in samples], dtype=np.float64
    )
    overrun_s = np.asarray(
        [sample["overrun_s"] for sample in samples], dtype=np.float64
    )
    target_hz = float(samples[-1]["target_hz"])
    return {
        "window_steps": int(len(samples)),
        "target_hz": target_hz,
        "average_s": float(np.mean(elapsed_s)),
        "p90_s": float(np.percentile(elapsed_s, 90)),
        "average_fps": float(1.0 / np.mean(elapsed_s))
        if float(np.mean(elapsed_s)) > 0.0
        else None,
        "overrun_steps": int(np.count_nonzero(overrun_s > 0.0)),
        "overrun_ratio": float(np.mean(overrun_s > 0.0)),
        "average_overrun_s": float(np.mean(overrun_s)),
        "max_overrun_s": float(np.max(overrun_s)),
    }


def _stop_episode_motion(env, reason):
    """Run a hardware-specific stop barrier before reset/episode bookkeeping."""
    base_env = getattr(env, "unwrapped", env)
    stop = getattr(base_env, "stop_episode_motion", None)
    if stop is None:
        return False
    result = stop(reason=reason)
    if result is False:
        raise RuntimeError(
            f"episode boundary {reason!r} failed to stop robot motion"
        )
    return True


def _choose_checkpoint_action(checkpoint_path, *, input_fn=input):
    """Require an explicit resume or archive-and-restart decision."""
    prompt = (
        f"Checkpoint found at {checkpoint_path}. "
        "Enter y to load/resume, or n to archive the old run and start fresh "
        "(Ctrl+C cancels): "
    )
    while True:
        answer = str(input_fn(prompt)).strip().lower()
        if answer == "y":
            return "resume"
        if answer == "n":
            return "fresh"
        print_green(
            "invalid checkpoint choice; enter exactly y or n; Ctrl+C cancels",
            role="SYSTEM",
            event="CHECKPOINT",
        )


def _archive_checkpoint_run(checkpoint_path, *, timestamp=None):
    """Atomically preserve a complete old run before fresh training.

    Checkpoints and actor/demo buffers must move together.  Starting a new
    agent in a directory that still contains any of them would silently mix
    incompatible policy/data state.
    """
    source = os.path.abspath(checkpoint_path)
    protected = {os.path.abspath(os.sep), os.path.abspath(os.path.expanduser("~"))}
    if source in protected:
        raise ValueError(f"refusing to archive broad checkpoint path: {source}")
    if not os.path.isdir(source):
        raise FileNotFoundError(f"checkpoint run directory not found: {source}")
    if not glob.glob(os.path.join(source, "checkpoint_*")):
        raise ValueError(
            f"refusing to archive a directory without checkpoint_* entries: {source}"
        )
    stamp = timestamp or time.strftime("%Y%m%d_%H%M%S")
    base = f"{source}_archived_{stamp}"
    destination = base
    suffix = 2
    while os.path.exists(destination):
        destination = f"{base}_{suffix}"
        suffix += 1
    os.rename(source, destination)
    return destination


def _commit_episode_transitions(
    staged,
    data_store,
    intvn_data_store,
    transitions,
    demo_transitions,
    *,
    discard=False,
):
    """Atomically commit one episode, or drop all rows after operator error."""
    if discard:
        return 0, 0
    intervention_rows = 0
    for transition, intervened in staged:
        data_store.insert(transition)
        transitions.append(copy.deepcopy(transition))
        if intervened:
            intvn_data_store.insert(transition)
            demo_transitions.append(copy.deepcopy(transition))
            intervention_rows += 1
    return len(staged), intervention_rows


def _commit_bottle_episode_transitions(staged, journal, *, discard=False):
    """Durably publish one accepted Bottle episode before notifying Learner."""
    if discard:
        return 0, 0, journal.scan()
    staged = list(staged)
    snapshot = journal.append_episode(staged)
    intervention_rows = sum(1 for _, intervened in staged if intervened)
    return len(staged), intervention_rows, snapshot


def _mark_manual_failure_terminal(staged, recorded):
    """Make the last real B-labeled transition a zero-reward terminal."""
    if not staged:
        return False

    transition = staged[-1][0]
    transition["rewards"] = 0.0
    transition["dones"] = True
    transition["masks"] = 0.0

    for record in reversed(recorded):
        infos = record.get("infos")
        if not isinstance(infos, dict):
            continue
        if infos.get("learner_replay_eligible") is not True:
            continue
        record["rewards"] = 0.0
        record["dones"] = True
        record["masks"] = 0.0
        infos["manual_failure_terminal"] = True
        infos["succeed"] = False
        break
    return True


def _json_compatible(value):
    """Convert NumPy-rich episode metadata to a deterministic JSON value."""
    if isinstance(value, np.ndarray):
        return value.tolist()
    if isinstance(value, np.generic):
        return value.item()
    if isinstance(value, dict):
        return {str(key): _json_compatible(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_compatible(item) for item in value]
    return value


def _atomic_pickle_dump(path, value):
    """Write one complete episode without exposing a partial PKL."""
    path = os.path.abspath(os.fspath(path))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    handle = tempfile.NamedTemporaryFile(
        mode="wb",
        prefix=f".{os.path.basename(path)}.",
        suffix=".tmp",
        dir=os.path.dirname(path),
        delete=False,
    )
    temporary_path = handle.name
    try:
        with handle:
            pkl.dump(value, handle, protocol=pkl.HIGHEST_PROTOCOL)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary_path, path)
    except Exception:
        try:
            os.unlink(temporary_path)
        except FileNotFoundError:
            pass
        raise


def _atomic_json_dump(path, value):
    """Write episode metadata beside its PKL using the same atomic pattern."""
    path = os.path.abspath(os.fspath(path))
    os.makedirs(os.path.dirname(path), exist_ok=True)
    handle = tempfile.NamedTemporaryFile(
        mode="w",
        encoding="utf-8",
        prefix=f".{os.path.basename(path)}.",
        suffix=".tmp",
        dir=os.path.dirname(path),
        delete=False,
    )
    temporary_path = handle.name
    try:
        with handle:
            json.dump(
                _json_compatible(value),
                handle,
                ensure_ascii=False,
                indent=2,
                sort_keys=True,
            )
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temporary_path, path)
    except Exception:
        try:
            os.unlink(temporary_path)
        except FileNotFoundError:
            pass
        raise


def _create_train_record_run(record_root, *, run_id=None):
    """Create a unique, analysis-only Actor recording directory."""
    if not record_root:
        return None
    if run_id is None:
        run_id = time.strftime("%Y-%m-%d_%H-%M-%S") + f"_pid{os.getpid()}"
    run_dir = os.path.join(os.path.abspath(record_root), str(run_id))
    os.makedirs(os.path.join(run_dir, "accepted"), exist_ok=False)
    os.makedirs(os.path.join(run_dir, "discarded"), exist_ok=False)
    return run_dir


def _online_record_contract(env):
    """Read the active Cartesian contract without importing a task config."""
    base_env = getattr(env, "unwrapped", env)
    action_frame = str(
        getattr(base_env, "cartesian_action_frame", "spatial_base")
    )
    if action_frame not in {"spatial_base", "eef_body"}:
        raise ValueError(
            f"unsupported online Cartesian action frame {action_frame!r}"
        )
    normalization = str(
        getattr(
            base_env,
            "cartesian_action_normalization",
            "linear_scale_clip_v1",
        )
    )
    contract = {
        "action_contract_version": int(
            getattr(base_env, "action_contract_version", 4)
        ),
        "cartesian_action_frame": action_frame,
        "cartesian_action_normalization": normalization,
        "conversion_hz": float(getattr(base_env, "hz")),
    }
    if normalization == "cube_to_ball_v1":
        translation_max = float(
            getattr(base_env, "ee_translation_max_norm_m")
        )
        rotation_max = float(
            getattr(base_env, "ee_rotation_max_norm_rad")
        )
        if (
            not np.isfinite(translation_max)
            or translation_max <= 0.0
            or not np.isfinite(rotation_max)
            or rotation_max <= 0.0
        ):
            raise ValueError("online scalar action norms must be finite and positive")
        contract.update(
            {
                "translation_max_norm_m": translation_max,
                "rotation_max_norm_rad": rotation_max,
            }
        )
        return contract

    translation_scale = np.asarray(
        getattr(base_env, "ee_delta_scale_m"), dtype=np.float32
    )
    if translation_scale.shape != (3,):
        raise ValueError(
            "online recording requires a three-component ee_delta_scale_m"
        )
    contract.update(
        {
            "ee_delta_scale_m": translation_scale,
            "ee_rotation_delta_scale_rad": float(
                getattr(base_env, "ee_rot_delta_scale_rad")
            ),
        }
    )
    return contract


def _snapshot_actor_record_step_info(
    info,
    *,
    observation_camera_timing,
    next_observation_camera_timing,
    policy_proposal_accepted=None,
):
    """Freeze Actor step metadata before later replay-path mutations."""
    if policy_proposal_accepted is None:
        policy_proposal_accepted = (
            info.get("policy_proposal_accepted") is True
        )
    return {
        "succeed": bool(info.get("succeed", False)),
        "policy_proposal_accepted": bool(policy_proposal_accepted),
        "manual_success_requested": bool(
            info.get("manual_success_requested", False)
        ),
        "observation_camera_timing": copy.deepcopy(
            observation_camera_timing
        ),
        "next_observation_camera_timing": copy.deepcopy(
            next_observation_camera_timing
        ),
        "action_trace": copy.deepcopy(info.get("action_trace", {})),
        "intervention_action_out_of_contract": bool(
            info.get("intervention_action_out_of_contract", False)
        ),
        "action_label_valid": info.get("action_label_valid"),
        "intervention_action_unclipped": copy.deepcopy(
            info.get("intervention_action_unclipped")
        ),
        "skip_replay_reason": info.get("skip_replay_reason"),
        "runtime_action_rewrite_reasons": copy.deepcopy(
            info.get("runtime_action_rewrite_reasons", [])
        ),
    }


def _make_online_record_transition(
    transition,
    *,
    step_info,
    policy_proposed_action,
    executed_action,
    control_source,
    episode_id,
    episode_step,
    actor_step,
    contract,
    wall_time_ns=None,
    monotonic_time_ns=None,
):
    """Add analysis provenance to a demo-compatible transition copy."""
    if control_source not in {
        "policy",
        "human_intervention",
        "manual_success_boundary",
    }:
        raise ValueError(f"unsupported control_source={control_source!r}")
    policy_proposal_accepted = (
        step_info.get("policy_proposal_accepted") is True
    )
    if control_source == "policy" and not policy_proposal_accepted:
        raise ValueError("Policy control requires an accepted proposal")
    proposed = (
        np.asarray(policy_proposed_action, dtype=np.float32)
        if policy_proposal_accepted
        else None
    )
    executed = (
        None
        if executed_action is None
        else np.asarray(executed_action, dtype=np.float32)
    )
    if policy_proposal_accepted and proposed.shape != (7,):
        raise ValueError("online Policy action must be shape (7,)")
    if executed is None:
        if not (
            control_source == "human_intervention"
            and bool(step_info.get("skip_replay_transition", False))
            and step_info.get("action_label_valid") is False
        ):
            raise ValueError(
                "normalized executed action may be omitted only for skipped "
                "invalid human-label analysis"
            )
    elif executed.shape != (7,):
        raise ValueError("online executed action must be shape (7,)")

    policy_camera_keys = tuple(
        key
        for key in transition["observations"]
        if key != "state"
    )
    trace = copy.deepcopy(step_info.get("action_trace", {}))
    record = copy.deepcopy(transition)
    if executed is None:
        record.pop("actions", None)
    else:
        record["actions"] = executed.copy()
    record["infos"] = {
        "record_schema": "rokae_hilserl_online_trajectory",
        "record_schema_version": 4,
        "source_episode": str(episode_id),
        "source_alignment": "online_actor",
        "source_frame": int(episode_step) + 1,
        "next_source_frame": int(episode_step) + 2,
        "episode_step": int(episode_step),
        "actor_step": int(actor_step),
        "wall_time_ns": int(
            time.time_ns() if wall_time_ns is None else wall_time_ns
        ),
        "monotonic_time_ns": int(
            time.monotonic_ns()
            if monotonic_time_ns is None
            else monotonic_time_ns
        ),
        "control_source": control_source,
        "intervened": bool(control_source == "human_intervention"),
        "policy_action_was_executed": bool(control_source == "policy"),
        "policy_proposal_accepted": policy_proposal_accepted,
        "action_mode": (
            "cartesian_armIn_command_eef_delta_rotvec"
            if contract.get(
                "cartesian_action_frame", "spatial_base"
            )
            == "eef_body"
            else "cartesian_armIn_command_delta_rotvec"
        ),
        "action_contract_version": int(
            contract.get("action_contract_version", 4)
        ),
        "cartesian_action_frame": str(
            contract.get(
                "cartesian_action_frame", "spatial_base"
            )
        ),
        "cartesian_action_normalization": str(
            contract.get(
                "cartesian_action_normalization",
                "linear_scale_clip_v1",
            )
        ),
        "action_reference": (
            "actual normalized action executed by Policy safety layer or "
            "recovered from external VR dc.armIn command"
        ),
        "conversion_hz": float(contract["conversion_hz"]),
        "rotation_frame": str(
            contract.get(
                "cartesian_action_frame", "spatial_base"
            )
        ),
        "learner_replay_eligible": not bool(
            step_info.get("skip_replay_transition", False)
        ),
        "skip_replay_reason": step_info.get("skip_replay_reason"),
        "runtime_action_rewrite_reasons": copy.deepcopy(
            step_info.get("runtime_action_rewrite_reasons", [])
        ),
        "intervention_action_out_of_contract": bool(
            step_info.get(
                "intervention_action_out_of_contract", False
            )
        ),
        "action_label_valid": step_info.get("action_label_valid"),
        "intervention_action_unclipped": copy.deepcopy(
            step_info.get("intervention_action_unclipped")
        ),
        "observation_source": (
            "online dc.armOut plus configured Policy cameras "
            f"{'/'.join(policy_camera_keys)}"
        ),
        "observation_camera_keys": list(policy_camera_keys),
        "observation_camera_timing": copy.deepcopy(
            step_info.get("observation_camera_timing")
        ),
        "next_observation_camera_timing": copy.deepcopy(
            step_info.get("next_observation_camera_timing")
        ),
        "translation_component_clipped": bool(
            trace.get("translation_component_clipped", False)
        ),
        "translation_command_feedback_gap_limited": bool(
            trace.get("translation_command_feedback_gap_limited", False)
        ),
        "rotation_delta_clipped": bool(
            trace.get("rotation_delta_clipped", False)
        ),
        "stage_events": [],
        "succeed": bool(step_info.get("succeed", False)),
        "action_trace": trace,
    }
    if proposed is not None:
        record["infos"]["policy_proposed_action"] = proposed.copy()
    if executed is not None:
        record["infos"]["executed_action"] = executed.copy()
    if record["infos"]["cartesian_action_normalization"] == "cube_to_ball_v1":
        record["infos"].update(
            {
                "translation_max_norm_m": float(
                    contract["translation_max_norm_m"]
                ),
                "rotation_max_norm_rad": float(
                    contract["rotation_max_norm_rad"]
                ),
            }
        )
    else:
        record["infos"].update(
            {
                "ee_delta_scale_m": np.asarray(
                    contract["ee_delta_scale_m"], dtype=np.float32
                ),
                "ee_rotation_delta_scale_rad": float(
                    contract["ee_rotation_delta_scale_rad"]
                ),
            }
        )
    return record


def _summarize_episode_timing(transitions):
    """Aggregate camera/cycle provenance without replacing per-row raw data."""
    cycle_samples = []
    camera_rows = []
    for row in transitions:
        info = row.get("infos", {})
        cycle = info.get("actor_cycle_timing")
        if isinstance(cycle, dict) and "elapsed_s" in cycle:
            cycle_samples.append(cycle)
        timing = info.get("next_observation_camera_timing")
        if isinstance(timing, dict):
            camera_rows.append(timing)

    camera_summary = {}
    if camera_rows:
        receive_skews = [
            float(row["receive_skew_s"])
            for row in camera_rows
            if row.get("receive_skew_s") is not None
        ]
        ros_skews = [
            float(row["ros_stamp_skew_s"])
            for row in camera_rows
            if row.get("ros_stamp_skew_s") is not None
        ]
        camera_names = tuple(
            camera_rows[0].get("cameras", {}).keys()
        )
        per_camera = {}
        for camera in camera_names:
            entries = [
                row.get("cameras", {}).get(camera, {})
                for row in camera_rows
            ]
            entries = [entry for entry in entries if entry]
            ages = [
                float(entry["age_s"])
                for entry in entries
                if entry.get("age_s") is not None
            ]
            counters = [
                int(entry["frame_counter"])
                for entry in entries
                if entry.get("frame_counter") is not None
            ]
            per_camera[camera] = {
                "first_frame_counter": counters[0] if counters else None,
                "last_frame_counter": counters[-1] if counters else None,
                "max_age_s": max(ages) if ages else None,
                "p90_age_s": float(np.percentile(ages, 90))
                if ages
                else None,
            }
        camera_summary = {
            "anchor": camera_rows[-1].get("anchor"),
            "rows_with_timing": len(camera_rows),
            "receive_skew_p90_s": float(np.percentile(receive_skews, 90))
            if receive_skews
            else None,
            "receive_skew_max_s": max(receive_skews)
            if receive_skews
            else None,
            "ros_stamp_skew_p90_s": float(np.percentile(ros_skews, 90))
            if ros_skews
            else None,
            "ros_stamp_skew_max_s": max(ros_skews)
            if ros_skews
            else None,
            "cameras": per_camera,
        }
    return {
        "actor_cycle": _summarize_actor_cycle_timings(cycle_samples),
        "camera": camera_summary,
    }


def _save_online_episode(
    run_dir,
    transitions,
    *,
    episode_id,
    end_reason,
    discarded,
    started_wall_time_ns,
    ended_wall_time_ns=None,
    terminal_event=None,
):
    """Persist one accepted or discarded episode after the motion stop barrier."""
    if run_dir is None:
        return None
    bucket = "discarded" if discarded else "accepted"
    output_dir = os.path.join(os.path.abspath(run_dir), bucket)
    safe_reason = "".join(
        char if char.isalnum() or char in {"-", "_"} else "_"
        for char in str(end_reason)
    )
    basename = f"{episode_id}_{safe_reason}"
    trajectory_path = os.path.join(output_dir, f"{basename}_trajectory.pkl")
    metadata_path = os.path.join(output_dir, f"{basename}_metadata.json")

    if transitions:
        transitions[-1]["infos"]["episode_end_reason"] = str(end_reason)
        transitions[-1]["infos"]["episode_discarded"] = bool(discarded)
    source_counts = {}
    for row in transitions:
        source = str(row.get("infos", {}).get("control_source", "unknown"))
        source_counts[source] = source_counts.get(source, 0) + 1
    metadata = {
        "schema": "rokae_hilserl_online_episode_metadata",
        "schema_version": 2,
        "episode_id": str(episode_id),
        "end_reason": str(end_reason),
        "discarded": bool(discarded),
        "transitions": len(transitions),
        "control_source_counts": source_counts,
        "started_wall_time_ns": int(started_wall_time_ns),
        "ended_wall_time_ns": int(
            time.time_ns() if ended_wall_time_ns is None else ended_wall_time_ns
        ),
        "timing_summary": _summarize_episode_timing(transitions),
        "terminal_event": copy.deepcopy(terminal_event),
        "trajectory_file": os.path.basename(trajectory_path),
    }
    _atomic_pickle_dump(trajectory_path, transitions)
    _atomic_json_dump(metadata_path, metadata)
    return trajectory_path, metadata_path, metadata


##############################################################################


def actor(
    agent,
    data_store,
    intvn_data_store,
    env,
    sampling_rng,
    *,
    run_contract_sha256=None,
):
    """
    This is the actor loop, which runs when "--actor" is set to True.
    """
    _validate_actor_eval_request(FLAGS.eval_checkpoint_step, run_contract_sha256)
    if FLAGS.eval_checkpoint_step:
        success_counter = 0
        time_list = []

        ckpt = checkpoints.restore_checkpoint(
            os.path.abspath(FLAGS.checkpoint_path),
            agent.state,
            step=FLAGS.eval_checkpoint_step,
        )
        agent = agent.replace(state=ckpt)

        for episode in range(FLAGS.eval_n_trajs):
            obs, _ = env.reset()
            done = False
            start_time = time.time()
            while not done:
                sampling_rng, key = jax.random.split(sampling_rng)
                actions = agent.sample_actions(
                    observations=jax.device_put(obs),
                    argmax=False,
                    seed=key
                )
                actions = np.asarray(jax.device_get(actions))

                next_obs, reward, done, truncated, info = env.step(actions)
                obs = next_obs

                if done:
                    if reward:
                        dt = time.time() - start_time
                        time_list.append(dt)
                        print(dt)

                    success_counter += reward
                    print(reward)
                    print(f"{success_counter}/{episode + 1}")

        print(f"success rate: {success_counter / FLAGS.eval_n_trajs}")
        print(f"average time: {np.mean(time_list)}")
        return  # after done eval, return and exit
    
    bottle_protocol = run_contract_sha256 is not None
    replay_journal = (
        BottleOnlineReplayJournal(
            FLAGS.checkpoint_path,
            run_contract_sha256,
            writer=True,
        )
        if bottle_protocol
        else None
    )
    start_step = (
        replay_journal.scan().row_count
        if bottle_protocol
        else _actor_start_step(FLAGS.checkpoint_path)
    )

    datastore_dict = _actor_datastore_map(
        data_store,
        intvn_data_store,
        bottle_protocol=bottle_protocol,
    )

    client = TrainerClient(
        "actor_env",
        FLAGS.ip,
        _rlpd_trainer_config(),
        data_stores=datastore_dict,
        wait_for_server=True,
        timeout_ms=3000,
    )
    if bottle_protocol:
        _notify_online_replay(client, run_contract_sha256)

    # A fresh SAC actor is random.  ROKAE HIL keeps policy ownership disabled
    # until the learner publishes parameters after real gradient updates.  VR
    # intervention remains available to fill the learner's initial buffer.
    policy_ready = threading.Event()

    def apply_params(params):
        nonlocal agent
        agent = agent.replace(state=agent.state.replace(params=params))
        if not policy_ready.is_set():
            print_green(
                "received trained learner network; policy control is enabled "
                "when LB is released",
                role="ACTOR",
                event="NETWORK",
            )
    if run_contract_sha256 is not None:
        policy_receiver = PolicyEnvelopeReceiver(
            run_contract_sha256,
            apply_params,
            policy_ready,
        )
        client.recv_network_callback(policy_receiver.receive)
        response = client.request(
            "request-network",
            {"run_contract_sha256": run_contract_sha256},
        )
        if isinstance(response, dict) and response.get("success"):
            policy_receiver.receive(response.get("payload"))
    else:
        def update_params(params):
            apply_params(params)
            policy_ready.set()

        policy_receiver = None
        client.recv_network_callback(update_params)
    _attach_policy_readiness_or_raise(
        env,
        policy_ready,
        bottle_protocol=run_contract_sha256 is not None,
    )
    _attach_policy_proposal_gate_or_raise(
        env,
        policy_receiver,
        bottle_protocol=run_contract_sha256 is not None,
    )

    transitions = []
    demo_transitions = []
    episode_transitions = []
    episode_record_transitions = []

    record_run_dir = _create_train_record_run(FLAGS.train_record_dir)
    record_contract = (
        _online_record_contract(env) if record_run_dir is not None else None
    )
    if record_run_dir is not None:
        print_green(
            "demo-compatible online trajectories will be saved under\n"
            f"{record_run_dir}\n"
            "accepted/ contains Learner-eligible episodes, including right-B "
            "reward-0 manual failures; discarded/ is reserved for explicitly "
            "discarded invalid episodes",
            role="ACTOR",
            event="RECORD",
        )

    obs, reset_info = env.reset()
    observation_camera_timing = copy.deepcopy(
        reset_info.get("camera_timing")
    )
    episode_sequence = 1
    episode_id = (
        f"episode_{episode_sequence:06d}_"
        f"{time.strftime('%Y-%m-%d_%H-%M-%S')}"
    )
    episode_started_wall_time_ns = time.time_ns()
    done = False

    # training loop
    timer = Timer()
    running_return = 0.0
    already_intervened = False
    intervention_count = 0
    intervention_steps = 0
    base_env = getattr(env, "unwrapped", env)
    actor_target_hz = float(getattr(base_env, "hz", 30.0))
    if not np.isfinite(actor_target_hz) or actor_target_hz <= 0.0:
        raise ValueError(f"invalid Actor target frequency {actor_target_hz!r}")
    actor_cycle_samples = deque(maxlen=300)
    actor_cycle_count = 0

    pbar = tqdm.tqdm(
        range(start_step, config.max_steps), dynamic_ncols=True, desc="ACTOR"
    )
    for step in pbar:
        actor_cycle_started_ns = time.monotonic_ns()
        timer.tick("total")

        with timer.context("sample_actions"):
            key = None
            if step < config.random_steps:
                actions = env.action_space.sample()
            else:
                sampling_rng, key = jax.random.split(sampling_rng)
                actions = agent.sample_actions(
                    observations=jax.device_put(obs),
                    seed=key,
                    argmax=False, # False：从分布采样，带随机探索，  True   -> 取分布的 mode，动作更确定
                )
                actions = np.asarray(jax.device_get(actions))

        # Step environment
        with timer.context("step_env"):
            if policy_receiver is not None:
                def sample_current_agent(observation, retry_key):
                    if retry_key is None:
                        return env.action_space.sample()
                    sampled = agent.sample_actions(
                        observations=jax.device_put(observation),
                        seed=retry_key,
                        argmax=False,
                    )
                    return np.asarray(jax.device_get(sampled))

                actions, step_result, _ = _dispatch_policy_with_resampling(
                    observation=obs,
                    rng_key=key,
                    sample_action=sample_current_agent,
                    dispatch_action=env.step,
                    set_proposal_generation=lambda generation: (
                        _set_policy_proposal_generation(env, generation)
                    ),
                    policy_receiver=policy_receiver,
                    initial_action=actions,
                )
                next_obs, reward, done, truncated, info = step_result
            else:
                next_obs, reward, done, truncated, info = env.step(actions)
            (
                policy_proposal_accepted,
                policy_proposed_action,
            ) = _resolve_policy_proposal_for_recording(
                info,
                actions,
            )
            next_observation_camera_timing = copy.deepcopy(
                info.pop("camera_timing", None)
            )
            record_step_info = _snapshot_actor_record_step_info(
                info,
                observation_camera_timing=observation_camera_timing,
                next_observation_camera_timing=(
                    next_observation_camera_timing
                ),
                policy_proposal_accepted=policy_proposal_accepted,
            )
            info.pop("action_trace", None)
            if "left" in info:
                info.pop("left")
            if "right" in info:
                info.pop("right")
            skip_replay_transition = bool(
                info.pop("skip_replay_transition", False)
            )
            record_skipped_transition = bool(
                info.pop("record_skipped_transition", False)
            )
            record_step_info["skip_replay_transition"] = bool(
                skip_replay_transition
            )

            # Human source controls provenance/counters.  Only a separately
            # validated causal label may replace the replay action.
            resolved_control = _resolve_actor_control_action(
                info,
                actions,
                skip_replay_transition=skip_replay_transition,
            )
            _validate_bottle_actor_control_provenance(
                bottle_protocol=bottle_protocol,
                skip_replay_transition=skip_replay_transition,
                intervened=resolved_control["intervened"],
                manual_success_requested=record_step_info[
                    "manual_success_requested"
                ],
                policy_proposal_accepted=policy_proposal_accepted,
            )
            actions = resolved_control["executed_action"]
            intervened = resolved_control["intervened"]
            if intervened:
                intervention_steps += 1
                if not already_intervened:
                    intervention_count += 1
                already_intervened = True
            else:
                already_intervened = False

            running_return += reward
            transition = dict(
                observations=obs,
                next_observations=next_obs,
                rewards=reward,
                masks=1.0 - done,
                dones=done,
            )
            if actions is not None:
                transition["actions"] = actions
            _add_grasp_penalty(transition, info, config.setup_mode)
            online_record = None
            if not skip_replay_transition:
                episode_transitions.append(
                    (copy.deepcopy(transition), intervened)
                )
                if record_run_dir is not None:
                    if record_step_info["manual_success_requested"]:
                        control_source = "manual_success_boundary"
                    elif intervened:
                        control_source = "human_intervention"
                    else:
                        control_source = "policy"
                    online_record = _make_online_record_transition(
                        transition,
                        step_info=record_step_info,
                        policy_proposed_action=policy_proposed_action,
                        executed_action=actions,
                        control_source=control_source,
                        episode_id=episode_id,
                        episode_step=len(episode_record_transitions),
                        actor_step=step,
                        contract=record_contract,
                    )
                    episode_record_transitions.append(online_record)
            elif record_run_dir is not None and record_skipped_transition:
                # Keep exact external-command telemetry for analysis/replay,
                # while the false clipped action is excluded from learner
                # stores above.
                control_source = (
                    "human_intervention"
                    if intervened
                    else "policy"
                )
                online_record = _make_online_record_transition(
                    transition,
                    step_info=record_step_info,
                    policy_proposed_action=policy_proposed_action,
                    executed_action=actions,
                    control_source=control_source,
                    episode_id=episode_id,
                    episode_step=len(episode_record_transitions),
                    actor_step=step,
                    contract=record_contract,
                )
                episode_record_transitions.append(online_record)

            actor_cycle_timing = _actor_cycle_timing(
                actor_cycle_started_ns,
                time.monotonic_ns(),
                actor_target_hz,
            )
            record_step_info["actor_cycle_timing"] = copy.deepcopy(
                actor_cycle_timing
            )
            if online_record is not None:
                online_record["infos"]["actor_cycle_timing"] = copy.deepcopy(
                    actor_cycle_timing
                )
            actor_cycle_samples.append(actor_cycle_timing)
            actor_cycle_count += 1
            camera_stale = bool(info.get("camera_stale", False))
            if (
                actor_cycle_count == 30
                or actor_cycle_count % 300 == 0
                or camera_stale
            ):
                cycle_summary = _summarize_actor_cycle_timings(
                    actor_cycle_samples
                )
                print_green(
                    f"complete interaction loop, last "
                    f"{cycle_summary['window_steps']} steps\n"
                    f"average_s={cycle_summary['average_s']:.6f} "
                    f"p90_s={cycle_summary['p90_s']:.6f} "
                    f"average_fps={cycle_summary['average_fps']:.2f}\n"
                    f"target={cycle_summary['target_hz']:.1f} Hz "
                    f"overruns={cycle_summary['overrun_steps']}/"
                    f"{cycle_summary['window_steps']} "
                    f"({cycle_summary['overrun_ratio']:.1%})",
                    role="ACTOR",
                    event="LOOP_TIMING",
                )

            obs = next_obs
            observation_camera_timing = copy.deepcopy(
                next_observation_camera_timing
            )
            if done or truncated:
                episode_return = running_return
                end_reason = _episode_end_reason(reward, truncated, info)
                if end_reason == "manual_failure":
                    _mark_manual_failure_terminal(
                        episode_transitions,
                        episode_record_transitions,
                    )
                # A terminal reward only ends the Gym episode; it does not stop
                # a real Cartesian servo. Disable hardware motion immediately,
                # before replay commit and before waiting for the operator's X.
                _stop_episode_motion(env, end_reason)
                discard_episode = bool(info.get("discard_episode", False))
                staged_rows = len(episode_transitions)
                if bottle_protocol:
                    (
                        committed_rows,
                        committed_intervention_rows,
                        _,
                    ) = _commit_bottle_episode_transitions(
                        episode_transitions,
                        replay_journal,
                        discard=discard_episode,
                    )
                    if committed_rows:
                        _notify_online_replay(client, run_contract_sha256)
                else:
                    committed_rows, committed_intervention_rows = (
                        _commit_episode_transitions(
                            episode_transitions,
                            data_store,
                            intvn_data_store,
                            transitions,
                            demo_transitions,
                            discard=discard_episode,
                        )
                    )
                record_result = None
                if record_run_dir is not None:
                    terminal_event = None
                    if camera_stale:
                        terminal_event = {
                            "camera_stale": True,
                            "observation_camera_timing": copy.deepcopy(
                                record_step_info[
                                    "observation_camera_timing"
                                ]
                            ),
                            "next_observation_camera_timing": copy.deepcopy(
                                record_step_info[
                                    "next_observation_camera_timing"
                                ]
                            ),
                            "actor_cycle_timing": copy.deepcopy(
                                actor_cycle_timing
                            ),
                        }
                    try:
                        record_result = _save_online_episode(
                            record_run_dir,
                            episode_record_transitions,
                            episode_id=episode_id,
                            end_reason=end_reason,
                            discarded=discard_episode,
                            started_wall_time_ns=episode_started_wall_time_ns,
                            terminal_event=terminal_event,
                        )
                    except Exception as exc:  # noqa: BLE001
                        # The hardware is already stopped above. Recording must
                        # never weaken that barrier or silently resume motion.
                        print_green(
                            f"failed to save episode {episode_id}: {exc!r}; "
                            "robot remains at the normal stopped reset boundary",
                            role="ACTOR",
                            event="RECORD_ERROR",
                        )
                episode_transitions = []
                episode_record_transitions = []
                info["episode"]["intervention_count"] = intervention_count
                info["episode"]["intervention_steps"] = intervention_steps
                stats = {"environment": info}  # send stats to the learner to log
                client.request("send-stats", stats)
                print_green(
                    f"end reason={end_reason} actor_step={step} "
                    f"return={episode_return:.1f} "
                    f"interventions={intervention_count} "
                    f"intervention_steps={intervention_steps}\n"
                    f"staged_rows={staged_rows} committed_rows={committed_rows} "
                    f"committed_intervention_rows={committed_intervention_rows} "
                    f"discarded={discard_episode}\n"
                    f"trajectory_record="
                    f"{('disabled' if record_run_dir is None else 'ERROR' if record_result is None else record_result[0])}",
                    role="ACTOR",
                    event="EPISODE",
                )
                pbar.set_description(f"ACTOR last_return={episode_return:.1f}")
                running_return = 0.0
                intervention_count = 0
                intervention_steps = 0
                already_intervened = False
                if not bottle_protocol:
                    client.update()
                obs, reset_info = env.reset()
                observation_camera_timing = copy.deepcopy(
                    reset_info.get("camera_timing")
                )
                episode_sequence += 1
                episode_id = (
                    f"episode_{episode_sequence:06d}_"
                    f"{time.strftime('%Y-%m-%d_%H-%M-%S')}"
                )
                episode_started_wall_time_ns = time.time_ns()

        if (
            _restore_legacy_actor_buffers(bottle_protocol)
            and step > 0
            and config.buffer_period > 0
            and step % config.buffer_period == 0
        ):
            # dump to pickle file
            buffer_path = os.path.join(FLAGS.checkpoint_path, "buffer")
            demo_buffer_path = os.path.join(FLAGS.checkpoint_path, "demo_buffer")
            if not os.path.exists(buffer_path):
                os.makedirs(buffer_path)
            if not os.path.exists(demo_buffer_path):
                os.makedirs(demo_buffer_path)
            with open(os.path.join(buffer_path, f"transitions_{step}.pkl"), "wb") as f:
                pkl.dump(transitions, f)
                transitions = []
            with open(
                os.path.join(demo_buffer_path, f"transitions_{step}.pkl"), "wb"
            ) as f:
                pkl.dump(demo_transitions, f)
                demo_transitions = []

        timer.tock("total")

        if step % config.log_period == 0:
            stats = {
                "timer": timer.get_average_times(),
                "actor_complete_loop": _summarize_actor_cycle_timings(
                    actor_cycle_samples
                ),
            }
            client.request("send-stats", stats)


##############################################################################


def learner(
    rng,
    agent,
    replay_buffer,
    demo_buffer,
    wandb_logger=None,
    *,
    offline_demo_buffer=None,
    latest_checkpoint=None,
    checkpoint_provenance=None,
    run_contract_sha256=None,
    policy_gate_paths=(),
    probe_fingerprint=None,
    policy_gate_evaluator=None,
):
    """
    The learner loop, which runs when "--learner" is set to True.
    """
    bottle_protocol = run_contract_sha256 is not None
    start_step = _learner_start_step(
        latest_checkpoint,
        checkpoint_provenance,
        bottle_protocol=bottle_protocol,
    )
    step = start_step
    if bottle_protocol:
        if checkpoint_provenance is None:
            ledger = AcceptedRowCreditLedger(
                actor_updates_per_online_row=config.actor_updates_per_online_row,
                critic_updates_per_online_row=config.critic_updates_per_online_row,
            )
            controller_generation = 0
        else:
            ledger = AcceptedRowCreditLedger.from_provenance(
                checkpoint_provenance,
                actor_updates_per_online_row=config.actor_updates_per_online_row,
                critic_updates_per_online_row=config.critic_updates_per_online_row,
            )
            controller_generation = _restored_policy_generation(
                checkpoint_provenance
            )
        gate = PolicyGate(
            policy_gate_evaluator,
            probe_paths=policy_gate_paths,
            probe_fingerprint=probe_fingerprint,
        )
        publication_controller = PublicationController(
            run_contract_sha256,
            gate,
            generation=controller_generation,
        )
        if checkpoint_provenance is not None:
            retained_envelope = load_retained_policy_artifact(
                latest_checkpoint,
                checkpoint_provenance,
                params_template=agent.state.params,
            )
            if retained_envelope is not None:
                publication_controller.seed_retained(
                    retained_envelope,
                    expected_generation=controller_generation,
                )
        replay_journal = BottleOnlineReplayJournal(
            FLAGS.checkpoint_path,
            run_contract_sha256,
        )
        replay_ingestor = BottleReplayIngestor(
            replay_journal,
            replay_buffer,
            demo_buffer,
            ledger,
        )
        replay_ingestor.initialize(checkpoint_provenance)
    else:
        ledger = None
        publication_controller = None
        replay_ingestor = None

    completed_warmup_steps = 0
    initial_gate_result = None
    if bottle_protocol and checkpoint_provenance is not None:
        # A restore-integrity failure must abort before opening the trainer
        # server.  Retain a verified PASS here, then broadcast it only after
        # the server is live below.
        agent, completed_warmup_steps, initial_gate_result = (
            _initialize_policy_publication(
                agent,
                offline_demo_iterator=None,
                configured_warmup_steps=config.demo_warmup_steps,
                checkpoint_provenance=checkpoint_provenance,
                publication_controller=publication_controller,
                publish_network=lambda _envelope: None,
            )
        )

    def stats_callback(type: str, payload: dict) -> dict:
        """Callback for when server receives stats request."""
        if type == "send-stats":
            if wandb_logger is not None:
                wandb_logger.log(payload, step=step)
            return {}
        if type == "request-network" and publication_controller is not None:
            return publication_controller.handle_request(
                type,
                payload,
                publisher=server.publish_network,
            )
        if type == "sync-online-replay":
            return _handle_online_replay_sync(
                payload,
                run_contract_sha256=run_contract_sha256,
                replay_ingestor=replay_ingestor,
            )
        return {"success": False, "message": "unsupported request"}

    # Create server
    server = TrainerServer(
        _rlpd_trainer_config(),
        data_callback=None,
        request_callback=stats_callback,
    )
    if not bottle_protocol:
        server.register_data_store("actor_env", replay_buffer)
        server.register_data_store("actor_env_intvn", demo_buffer)
    server.start(threaded=True)

    if bottle_protocol:
        if checkpoint_provenance is None:
            warmup_iterator = None
            if config.demo_warmup_steps > 0:
                if offline_demo_buffer is None:
                    raise ValueError(
                        "Bottle warmup requires an offline-only Demo buffer"
                    )
                warmup_iterator = offline_demo_buffer.get_iterator(
                    sample_args={
                        "batch_size": config.batch_size,
                        "pack_obs_and_next_obs": True,
                    },
                    device=sharding.replicate(),
                )
            agent, completed_warmup_steps, initial_gate_result = (
                _initialize_policy_publication(
                    agent,
                    offline_demo_iterator=warmup_iterator,
                    configured_warmup_steps=config.demo_warmup_steps,
                    checkpoint_provenance=None,
                    publication_controller=publication_controller,
                    publish_network=server.publish_network,
                )
            )
        else:
            publication_controller.publish_last(server.publish_network)
        print_green(
            f"initial Policy gate="
            f"{('WITHHELD' if initial_gate_result is None else initial_gate_result.status)}",
            role="LEARNER",
            event="NETWORK",
        )
    else:
        print_green(
            "fresh run: untrained network is withheld; collect the first "
            f"{config.training_starts} steps with LB-held VR intervention",
            role="LEARNER",
            event="NETWORK",
        )

    # Loop to wait until replay_buffer is filled
    pbar = tqdm.tqdm(
        total=config.training_starts,
        initial=_online_training_start_count(
            replay_buffer=replay_buffer,
            ledger=ledger,
        ),
        desc="LEARNER online replay",
        position=0,
        leave=True,
    )
    while _online_training_start_count(
        replay_buffer=replay_buffer,
        ledger=ledger,
    ) < config.training_starts:
        current_rows = _online_training_start_count(
            replay_buffer=replay_buffer,
            ledger=ledger,
        )
        pbar.update(current_rows - pbar.n)
        time.sleep(1)
    current_rows = _online_training_start_count(
        replay_buffer=replay_buffer,
        ledger=ledger,
    )
    pbar.update(current_rows - pbar.n)
    pbar.close()

    # 50/50 sampling from RLPD, half from demo and half from online experience
    replay_iterator = replay_buffer.get_iterator(
        sample_args={
            "batch_size": config.batch_size // 2,
            "pack_obs_and_next_obs": True,
        },
        device=sharding.replicate(),
    )
    demo_iterator = demo_buffer.get_iterator(
        sample_args={
            "batch_size": config.batch_size // 2,
            "pack_obs_and_next_obs": True,
        },
        device=sharding.replicate(),
    )

    # wait till the replay buffer is filled with enough data
    timer = Timer()
    
    if isinstance(agent, SACAgent):
        train_critic_networks_to_update = frozenset({"critic"})
        train_networks_to_update = frozenset({"critic", "actor", "temperature"})
    else:
        train_critic_networks_to_update = frozenset({"critic", "grasp_critic"})
        train_networks_to_update = frozenset({"critic", "grasp_critic", "actor", "temperature"})

    for step in tqdm.tqdm(
        range(start_step, config.max_steps), dynamic_ncols=True, desc="LEARNER"
    ):
        iteration_gate_result = None
        if bottle_protocol:
            with timer.context("train"):
                agent, update_info = _credited_pure_sac_outer_update(
                    agent,
                    replay_iterator,
                    demo_iterator,
                    ledger=ledger,
                    critic_networks=train_critic_networks_to_update,
                    actor_networks=train_networks_to_update,
                )
            completed_updates = ledger.completed_outer_updates()
        else:
            agent, update_info = _pure_sac_outer_update(
                agent,
                replay_iterator,
                demo_iterator,
                critic_networks=train_critic_networks_to_update,
                actor_networks=train_networks_to_update,
            )
            completed_updates = step - start_step + 1
        if completed_updates % config.steps_per_update == 0:
            if bottle_protocol:
                agent, iteration_gate_result = _gate_and_publish_candidate(
                    agent,
                    publication_controller,
                    server.publish_network,
                )
                print_green(
                    f"candidate generation={publication_controller.generation} "
                    f"gate={iteration_gate_result.status}",
                    role="LEARNER",
                    event="NETWORK",
                )
            else:
                agent = jax.block_until_ready(agent)
                server.publish_network(agent.state.params)

        if step % config.log_period == 0 and wandb_logger:
            wandb_logger.log(update_info, step=step)
            wandb_logger.log({"timer": timer.get_average_times()}, step=step)

        checkpoint_identity = _checkpoint_identity(
            loop_step=step,
            completed_updates=completed_updates,
            bottle_protocol=bottle_protocol,
        )
        if _checkpoint_due(checkpoint_identity, config.checkpoint_period):
            if bottle_protocol:
                agent, iteration_gate_result = _ensure_checkpoint_gate(
                    agent,
                    iteration_gate_result,
                    publication_controller,
                    server.publish_network,
                )
                with replay_ingestor.locked():
                    iteration_ledger_snapshot = ledger.snapshot()
                    replay_provenance = replay_ingestor.provenance_fields()
                    _commit_bottle_checkpoint(
                        FLAGS.checkpoint_path,
                        agent.state,
                        step=checkpoint_identity,
                        keep=100,
                        retained_envelope=(
                            publication_controller.last_accepted_envelope
                        ),
                        provenance={
                            "run_contract_sha256": run_contract_sha256,
                            "configured_demo_warmup_steps": (
                                config.demo_warmup_steps
                            ),
                            "completed_demo_warmup_steps": (
                                completed_warmup_steps
                            ),
                            **{
                                key: value
                                for key, value in iteration_ledger_snapshot.items()
                                if key
                                in {
                                    "accepted_rows",
                                    "actor_updates_completed",
                                    "critic_updates_completed",
                                    "outer_updates_completed",
                                }
                            },
                            **replay_provenance,
                            "gate_result": iteration_gate_result.status,
                            "gate_report_sha256": (
                                iteration_gate_result.report_sha256
                            ),
                            "policy_params_sha256": (
                                iteration_gate_result.report["params_sha256"]
                            ),
                            "train_state_sha256": (
                                _dynamic_train_state_sha256(agent.state)
                            ),
                            "generation": publication_controller.generation,
                        },
                    )
            else:
                checkpoints.save_checkpoint(
                    os.path.abspath(FLAGS.checkpoint_path),
                    agent.state,
                    step=checkpoint_identity,
                    keep=100,
                )


##############################################################################


def _with_checkpoint_lifecycle_lease(function):
    @functools.wraps(function)
    def wrapped(*args, **kwargs):
        role = _runtime_role(FLAGS.learner, FLAGS.actor)
        if FLAGS.exp_name == "bottle_insertion" and role == "learner":
            if FLAGS.checkpoint_path is None:
                raise ValueError("Bottle SAC learner requires --checkpoint_path")
            with _checkpoint_lifecycle_lease(FLAGS.checkpoint_path):
                return function(*args, **kwargs)
        return function(*args, **kwargs)

    return wrapped


@_with_checkpoint_lifecycle_lease
def main(_):
    global config
    role = _runtime_role(FLAGS.learner, FLAGS.actor)
    bottle_split = None
    if FLAGS.exp_name == "bottle_insertion":
        bottle_split = preflight_sac_entrypoint(
            checkpoint_path=FLAGS.checkpoint_path,
            demo_split=FLAGS.demo_split,
            learner=role == "learner",
            actor=role == "actor",
            demo_paths=FLAGS.demo_path,
            policy_gate_paths=FLAGS.policy_gate_path,
        )
    config = CONFIG_MAPPING[FLAGS.exp_name]()
    _report_runtime_device(role)

    bottle_protocol = FLAGS.exp_name == "bottle_insertion"
    latest_checkpoint = _startup_checkpoint_for_role(
        FLAGS.checkpoint_path,
        bottle_protocol=bottle_protocol,
        actor=role == "actor",
    )
    if latest_checkpoint is not None:
        checkpoint_action = _choose_checkpoint_action(latest_checkpoint)
    else:
        checkpoint_action = "fresh"
    if checkpoint_action == "fresh" and latest_checkpoint is not None:
        archived_path = _archive_checkpoint_run(FLAGS.checkpoint_path)
        print_green(
            f"Archived the complete old run to {archived_path}.\n"
            f"Starting fresh at {os.path.abspath(FLAGS.checkpoint_path)}.",
            role=role,
            event="CHECKPOINT",
        )
        latest_checkpoint = None
        if bottle_protocol:
            ensure_artifact_family(
                FLAGS.checkpoint_path,
                family="sac",
                selection=bottle_split,
                create=True,
            )

    run_contract = None
    run_contract_sha256 = None
    checkpoint_provenance = None
    policy_gate_selection = None
    probe_fingerprint = None
    if FLAGS.exp_name == "bottle_insertion":
        if FLAGS.checkpoint_path is None:
            raise ValueError("Bottle SAC requires --checkpoint_path")
        if role == "learner":
            training_selection = resolve_demo_manifest(FLAGS.demo_path)
            policy_gate_selection = resolve_demo_manifest(FLAGS.policy_gate_path)
            probe_fingerprint = bottle_probe_fingerprint(
                manifest_sha256=policy_gate_selection.manifest_sha256,
                split_sha256=bottle_split.split_sha256,
                entries=bottle_split.policy_gate.entries,
                thresholds=DEFAULT_SAC_GATE_THRESHOLDS,
                seed=DEFAULT_GATE_SEED,
                sample_count=DEFAULT_GATE_SAMPLE_COUNT,
                batch_size=DEFAULT_GATE_BATCH_SIZE,
            )
            run_contract = build_bottle_run_contract(
                seed=FLAGS.seed,
                configured_demo_warmup_steps=config.demo_warmup_steps,
                discount=config.discount,
                batch_size=config.batch_size,
                cta_ratio=config.cta_ratio,
                actor_updates_per_online_row=(
                    config.actor_updates_per_online_row
                ),
                critic_updates_per_online_row=(
                    config.critic_updates_per_online_row
                ),
                policy_camera_keys=tuple(config.image_keys),
                training_demos=training_selection,
                policy_gate_demos=policy_gate_selection,
                probe_fingerprint=probe_fingerprint,
                split_fingerprint=bottle_split.split_sha256,
            )
            create_or_validate_run_contract(
                FLAGS.checkpoint_path,
                run_contract,
            )
            run_contract, run_contract_sha256 = load_bottle_run_contract(
                FLAGS.checkpoint_path
            )
        else:
            run_contract, run_contract_sha256 = load_bottle_run_contract(
                FLAGS.checkpoint_path
            )
            probe_fingerprint = run_contract["gate"]["probe_fingerprint"]
        validate_bottle_run_contract_expected(
            run_contract,
            seed=FLAGS.seed,
            configured_demo_warmup_steps=config.demo_warmup_steps,
            discount=config.discount,
            batch_size=config.batch_size,
            cta_ratio=config.cta_ratio,
            actor_updates_per_online_row=config.actor_updates_per_online_row,
            critic_updates_per_online_row=config.critic_updates_per_online_row,
            policy_camera_keys=tuple(config.image_keys),
            policy_init_final=config.policy_init_final,
        )
        if latest_checkpoint is not None:
            checkpoint_provenance = load_checkpoint_provenance(
                latest_checkpoint,
                expected_contract_sha256=run_contract_sha256,
                expected_configured_warmup_steps=config.demo_warmup_steps,
            )
            BottleOnlineReplayJournal(
                FLAGS.checkpoint_path,
                run_contract_sha256,
            ).validate_checkpoint_prefix(checkpoint_provenance)
            if role == "learner":
                _learner_start_step(
                    latest_checkpoint,
                    checkpoint_provenance,
                    bottle_protocol=True,
                )

    assert config.batch_size % num_devices == 0
    # seed
    rng = jax.random.PRNGKey(FLAGS.seed)
    rng, sampling_rng = jax.random.split(rng)

    assert FLAGS.exp_name in CONFIG_MAPPING, "Experiment folder not found."
    env = config.get_environment(
        fake_env=role == "learner",
        save_video=FLAGS.save_video,
        classifier=True,
    )
    env = RecordEpisodeStatistics(env)

    rng, sampling_rng = jax.random.split(rng)
    
    agent, include_grasp_penalty = _make_rlpd_agent(
        config,
        exp_name=FLAGS.exp_name,
        seed=FLAGS.seed,
        sample_obs=env.observation_space.sample(),
        sample_action=env.action_space.sample(),
    )

    # replicate agent across devices
    # need the jnp.array to avoid a bug where device_put doesn't recognize primitives
    agent = jax.device_put(
        jax.tree_map(jnp.array, agent), sharding.replicate()
    )

    if latest_checkpoint is not None:
        ckpt = _restore_validated_checkpoint(
            latest_checkpoint,
            agent.state,
        )
        agent = agent.replace(state=ckpt)
        ckpt_number = os.path.basename(
            latest_checkpoint
        )[11:]
        print_green(
            f"Loaded previous checkpoint at step {ckpt_number}.",
            role=role,
            event="CHECKPOINT",
        )

    def create_replay_buffer_and_wandb_logger():
        replay_buffer = MemoryEfficientReplayBufferDataStore(
            env.observation_space,
            env.action_space,
            capacity=config.replay_buffer_capacity,
            image_keys=config.image_keys,
            include_grasp_penalty=include_grasp_penalty,
        )
        # set up wandb and logging
        wandb_logger = make_wandb_logger(
            project="hil-serl",
            description=FLAGS.exp_name,
            debug=FLAGS.debug,
        )
        return replay_buffer, wandb_logger

    if role == "learner":
        sampling_rng = jax.device_put(sampling_rng, device=sharding.replicate())
        replay_buffer, wandb_logger = create_replay_buffer_and_wandb_logger()
        demo_buffer = MemoryEfficientReplayBufferDataStore(
            env.observation_space,
            env.action_space,
            capacity=config.replay_buffer_capacity,
            image_keys=config.image_keys,
            include_grasp_penalty=include_grasp_penalty,
        )
        offline_demo_buffer = MemoryEfficientReplayBufferDataStore(
            env.observation_space,
            env.action_space,
            capacity=config.replay_buffer_capacity,
            image_keys=config.image_keys,
            include_grasp_penalty=include_grasp_penalty,
        )

        assert FLAGS.demo_path is not None
        for path in FLAGS.demo_path:
            with open(path, "rb") as f:
                transitions = pkl.load(f)
                for transition in transitions:
                    if 'infos' in transition and 'grasp_penalty' in transition['infos']:
                        transition['grasp_penalty'] = transition['infos']['grasp_penalty']
                    demo_buffer.insert(transition)
                    offline_demo_buffer.insert(copy.deepcopy(transition))
        print_green(
            f"demo buffer size: {len(demo_buffer)}",
            role="LEARNER",
            event="BUFFER",
        )
        print_green(
            f"online buffer size: {len(replay_buffer)}",
            role="LEARNER",
            event="BUFFER",
        )

        if (
            _restore_legacy_actor_buffers(bottle_protocol)
            and FLAGS.checkpoint_path is not None
            and os.path.exists(os.path.join(FLAGS.checkpoint_path, "buffer"))
        ):
            for file in _numeric_transition_chunks(
                os.path.join(FLAGS.checkpoint_path, "buffer")
            ):
                with open(file, "rb") as f:
                    transitions = pkl.load(f)
                    for transition in transitions:
                        replay_buffer.insert(transition)
            print_green(
                f"Loaded previous buffer data. Replay buffer size: {len(replay_buffer)}",
                role="LEARNER",
                event="BUFFER",
            )

        if (
            _restore_legacy_actor_buffers(bottle_protocol)
            and FLAGS.checkpoint_path is not None
            and os.path.exists(os.path.join(FLAGS.checkpoint_path, "demo_buffer"))
        ):
            for file in _numeric_transition_chunks(
                os.path.join(FLAGS.checkpoint_path, "demo_buffer")
            ):
                with open(file, "rb") as f:
                    transitions = pkl.load(f)
                    for transition in transitions:
                        demo_buffer.insert(transition)
            print_green(
                f"Loaded previous demo buffer data. Demo buffer size: {len(demo_buffer)}",
                role="LEARNER",
                event="BUFFER",
            )

        # learner loop
        print_green("starting learner loop", role="LEARNER", event="START")
        learner(
            sampling_rng,
            agent,
            replay_buffer,
            demo_buffer=demo_buffer,
            wandb_logger=wandb_logger,
            offline_demo_buffer=offline_demo_buffer,
            latest_checkpoint=latest_checkpoint,
            checkpoint_provenance=checkpoint_provenance,
            run_contract_sha256=run_contract_sha256,
            policy_gate_paths=(
                policy_gate_selection.demo_paths
                if policy_gate_selection is not None
                else ()
            ),
            probe_fingerprint=probe_fingerprint,
            policy_gate_evaluator=_build_bottle_policy_gate_evaluator(
                agent,
                probe_entries=(
                    bottle_split.policy_gate.entries
                    if bottle_split is not None
                    else ()
                ),
                probe_fingerprint=probe_fingerprint,
                thresholds=DEFAULT_SAC_GATE_THRESHOLDS,
                seed=DEFAULT_GATE_SEED,
                sample_count=DEFAULT_GATE_SAMPLE_COUNT,
                batch_size=DEFAULT_GATE_BATCH_SIZE,
            ),
        )

    else:
        sampling_rng = jax.device_put(sampling_rng, sharding.replicate())
        data_store = QueuedDataStore(50000)  # the queue size on the actor
        intvn_data_store = QueuedDataStore(50000)

        # actor loop
        print_green("starting actor loop", role="ACTOR", event="START")
        actor(
            agent,
            data_store,
            intvn_data_store,
            env,
            sampling_rng,
            run_contract_sha256=run_contract_sha256,
        )
if __name__ == "__main__":
    app.run(main)
