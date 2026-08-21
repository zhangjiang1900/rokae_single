import copy
import hashlib
import inspect
import json
import math
import os
import pathlib
import pickle
import stat
import subprocess
import sys
import tempfile
import threading
import time
import types
import unittest
from unittest import mock

import gymnasium as gym
import numpy as np
from flax.serialization import msgpack_restore, msgpack_serialize

from serl_launcher.data.replay_buffer import ReplayBuffer


EXAMPLES_DIR = pathlib.Path(__file__).resolve().parents[2] / "examples"
if str(EXAMPLES_DIR) not in sys.path:
    sys.path.insert(0, str(EXAMPLES_DIR))

import train_rlpd  # noqa: E402
from experiments.bottle_insertion.config import TrainConfig as BottleTrainConfig  # noqa: E402


class TrainRLPDSafetyTest(unittest.TestCase):
    def test_selected_demo_paths_resolve_to_one_v8_manifest_sha_and_count(self):
        from experiments.bottle_insertion.run_contract import (
            canonical_json_bytes,
            resolve_demo_manifest,
        )

        with tempfile.TemporaryDirectory() as tmp_dir:
            root = pathlib.Path(tmp_dir) / "derived"
            demo_dir = root / "demo"
            demo_dir.mkdir(parents=True)
            first = demo_dir / "episode_a_demo.pkl"
            second = demo_dir / "episode_b_demo.pkl"
            first.write_bytes(b"synthetic-a")
            second.write_bytes(b"synthetic-b")
            manifest = {
                "schema": "rokae_rl_derived_dataset",
                "schema_version": 8,
                "config": {
                    "action_contract_version": 8,
                    "cartesian_action_frame": "eef_body",
                    "cartesian_action_normalization": "cube_to_ball_v1",
                    "translation_max_norm_m": 0.03,
                    "rotation_max_norm_rad": math.radians(2.0),
                    "demo_hz": 10.0,
                    "demo_transition_period_s": 0.1,
                },
                "counts": {"demo_transitions": 7},
                "episodes": [
                    {
                        "episode": "a",
                        "demo": {"path": "demo/episode_a_demo.pkl", "transitions": 3},
                    },
                    {
                        "episode": "b",
                        "demo": {"path": "demo/episode_b_demo.pkl", "transitions": 4},
                    },
                ],
            }
            manifest_bytes = canonical_json_bytes(manifest)
            (root / "manifest.json").write_bytes(manifest_bytes)
            digest = hashlib.sha256(manifest_bytes).hexdigest()
            (root / "manifest.sha256").write_text(
                f"{digest}  manifest.json\n", encoding="utf-8"
            )

            selection = resolve_demo_manifest([second, first])

            self.assertEqual(selection.manifest_path, root / "manifest.json")
            self.assertEqual(selection.manifest_sha256, digest)
            self.assertEqual(selection.selected_transition_count, 7)
            self.assertEqual(selection.dataset_transition_count, 7)
            self.assertEqual(selection.demo_paths, (second.resolve(), first.resolve()))

    def test_bottle_demo_manifest_rejects_v7_and_v8_physical_contract_mismatch(self):
        from experiments.bottle_insertion.run_contract import (
            canonical_json_bytes,
            resolve_demo_manifest,
        )

        base_config = {
            "action_contract_version": 8,
            "cartesian_action_frame": "eef_body",
            "cartesian_action_normalization": "cube_to_ball_v1",
            "translation_max_norm_m": 0.03,
            "rotation_max_norm_rad": math.radians(2.0),
            "demo_hz": 10.0,
            "demo_transition_period_s": 0.1,
        }
        mutations = (
            ("schema_version", 7),
            ("cartesian_action_frame", "spatial_base"),
            ("cartesian_action_normalization", "signed_rational_v1"),
            ("translation_max_norm_m", 0.02),
            ("rotation_max_norm_rad", 0.1),
            ("demo_hz", 30.0),
            ("demo_transition_period_s", 1.0 / 30.0),
        )
        with tempfile.TemporaryDirectory() as tmp_dir:
            for index, (field, value) in enumerate(mutations):
                with self.subTest(field=field):
                    root = pathlib.Path(tmp_dir) / str(index)
                    (root / "demo").mkdir(parents=True)
                    demo_path = root / "demo" / "episode_demo.pkl"
                    demo_path.write_bytes(b"synthetic")
                    config = dict(base_config)
                    schema_version = 8
                    if field == "schema_version":
                        schema_version = value
                    else:
                        config[field] = value
                    manifest = {
                        "schema": "rokae_rl_derived_dataset",
                        "schema_version": schema_version,
                        "config": config,
                        "counts": {"demo_transitions": 1},
                        "episodes": [
                            {
                                "episode": "one",
                                "demo": {
                                    "path": "demo/episode_demo.pkl",
                                    "transitions": 1,
                                },
                            }
                        ],
                    }
                    payload = canonical_json_bytes(manifest)
                    (root / "manifest.json").write_bytes(payload)
                    digest = hashlib.sha256(payload).hexdigest()
                    (root / "manifest.sha256").write_text(
                        f"{digest}  manifest.json\n", encoding="utf-8"
                    )
                    with self.assertRaises(ValueError):
                        resolve_demo_manifest([demo_path])

    def test_run_contract_is_canonical_and_immutable(self):
        from experiments.bottle_insertion.run_contract import (
            canonical_json_bytes,
            create_or_validate_run_contract,
        )

        with tempfile.TemporaryDirectory() as tmp_dir:
            run_dir = pathlib.Path(tmp_dir) / "run"
            original = {"schema_version": 1, "algorithm": {"name": "sac"}}
            digest = create_or_validate_run_contract(run_dir, original)
            contract_path = run_dir / "run_contract.json"
            original_bytes = contract_path.read_bytes()

            self.assertEqual(original_bytes, canonical_json_bytes(original))
            self.assertEqual(
                create_or_validate_run_contract(
                    run_dir,
                    {"algorithm": {"name": "sac"}, "schema_version": 1},
                ),
                digest,
            )
            self.assertEqual(contract_path.read_bytes(), original_bytes)
            with self.assertRaisesRegex(ValueError, "immutable run contract mismatch"):
                create_or_validate_run_contract(
                    run_dir,
                    {"schema_version": 1, "algorithm": {"name": "td3"}},
                )
            self.assertEqual(contract_path.read_bytes(), original_bytes)

    def test_run_contract_and_provenance_publish_with_durable_ordering(self):
        from experiments.bottle_insertion import run_contract

        def record_filesystem_events(events):
            real_mkdir = os.mkdir
            real_fsync = os.fsync
            real_link = os.link

            def mkdir(path, mode=0o777, *, dir_fd=None):
                if dir_fd is None:
                    result = real_mkdir(path, mode)
                else:
                    result = real_mkdir(path, mode, dir_fd=dir_fd)
                events.append(("mkdir", pathlib.Path(path).resolve()))
                return result

            def fsync(descriptor):
                mode = os.fstat(descriptor).st_mode
                target = pathlib.Path(
                    os.readlink(f"/proc/self/fd/{descriptor}")
                ).resolve()
                result = real_fsync(descriptor)
                events.append(
                    ("fsync_dir" if stat.S_ISDIR(mode) else "fsync_file", target)
                )
                return result

            def link(source, destination, *args, **kwargs):
                result = real_link(source, destination, *args, **kwargs)
                events.append(("link", pathlib.Path(destination).resolve()))
                return result

            return (
                mock.patch.object(run_contract.os, "mkdir", side_effect=mkdir),
                mock.patch.object(run_contract.os, "fsync", side_effect=fsync),
                mock.patch.object(run_contract.os, "link", side_effect=link),
            )

        with tempfile.TemporaryDirectory() as tmp_dir:
            root = pathlib.Path(tmp_dir).resolve()
            run_dir = root / "level_one" / "run"
            checkpoint_dir = root / "checkpoint_0"
            checkpoint_dir.mkdir()
            events = []
            mkdir_patch, fsync_patch, link_patch = record_filesystem_events(events)
            with mkdir_patch, fsync_patch, link_patch:
                run_contract.create_or_validate_run_contract(
                    run_dir,
                    {"schema_version": 1},
                )

            self.assertLess(
                events.index(("mkdir", root / "level_one")),
                events.index(("fsync_dir", root)),
            )
            self.assertLess(
                events.index(("fsync_dir", root)),
                events.index(("mkdir", run_dir)),
            )
            self.assertLess(
                events.index(("mkdir", run_dir)),
                events.index(("fsync_dir", root / "level_one")),
            )
            contract_link = ("link", run_dir / "run_contract.json")
            contract_file_fsync = next(
                event for event in events if event[0] == "fsync_file"
            )
            self.assertLess(events.index(contract_file_fsync), events.index(contract_link))
            self.assertLess(
                events.index(contract_link),
                events.index(("fsync_dir", run_dir)),
            )

            complete = {
                "run_contract_sha256": "e" * 64,
                "configured_demo_warmup_steps": 0,
                "completed_demo_warmup_steps": 0,
                "accepted_rows": 1,
                "actor_updates_completed": 0,
                "critic_updates_completed": 0,
                "outer_updates_completed": 0,
                "gate_result": "FAIL",
                "gate_report_sha256": "f" * 64,
                "policy_params_sha256": "c" * 64,
                "train_state_sha256": "b" * 64,
                "generation": 0,
                "retained_policy_sha256": None,
                "online_replay_protocol": "bottle-online-replay-v1",
                "replay_frontier": 0,
                "replay_row_count": 1,
                "replay_chunk_count": 1,
                "replay_prefix_sha256": "d" * 64,
            }
            events.clear()
            mkdir_patch, fsync_patch, link_patch = record_filesystem_events(events)
            with mkdir_patch, fsync_patch, link_patch:
                run_contract.write_checkpoint_provenance(
                    checkpoint_dir,
                    complete,
                )
            marker_link = ("link", checkpoint_dir / "provenance.json")
            marker_file_fsync = next(
                event for event in events if event[0] == "fsync_file"
            )
            self.assertLess(events.index(marker_file_fsync), events.index(marker_link))
            self.assertLess(
                events.index(marker_link),
                events.index(("fsync_dir", checkpoint_dir)),
            )

    def test_checkpoint_restore_requires_matching_complete_in_directory_provenance(self):
        from experiments.bottle_insertion.run_contract import (
            load_checkpoint_provenance,
            write_checkpoint_provenance,
        )

        contract_digest = "e" * 64
        complete = {
            "run_contract_sha256": contract_digest,
            "configured_demo_warmup_steps": 2,
            "completed_demo_warmup_steps": 2,
            "accepted_rows": 1,
            "actor_updates_completed": 4,
            "critic_updates_completed": 8,
            "outer_updates_completed": 4,
            "gate_result": "FAIL",
            "gate_report_sha256": "f" * 64,
            "policy_params_sha256": "c" * 64,
            "train_state_sha256": "b" * 64,
            "generation": 0,
            "retained_policy_sha256": None,
            "online_replay_protocol": "bottle-online-replay-v1",
            "replay_frontier": 0,
            "replay_row_count": 1,
            "replay_chunk_count": 1,
            "replay_prefix_sha256": "d" * 64,
        }
        with tempfile.TemporaryDirectory() as tmp_dir:
            run_dir = pathlib.Path(tmp_dir)
            checkpoint_dir = run_dir / "checkpoint_20"
            checkpoint_dir.mkdir()

            with self.assertRaisesRegex(ValueError, "missing checkpoint provenance"):
                load_checkpoint_provenance(
                    checkpoint_dir,
                    expected_contract_sha256=contract_digest,
                    expected_configured_warmup_steps=2,
                )

            marker = write_checkpoint_provenance(checkpoint_dir, complete)
            self.assertEqual(marker, checkpoint_dir / "provenance.json")
            self.assertFalse((run_dir / "checkpoint_20.json").exists())
            restored = load_checkpoint_provenance(
                checkpoint_dir,
                expected_contract_sha256=contract_digest,
                expected_configured_warmup_steps=2,
            )
            self.assertEqual(restored["accepted_rows"], 1)

            inconsistent_replay = run_dir / "checkpoint_22"
            inconsistent_replay.mkdir()
            with self.assertRaisesRegex(ValueError, "replay"):
                write_checkpoint_provenance(
                    inconsistent_replay,
                    {**complete, "replay_row_count": 2},
                )

            invalid_params_digest = run_dir / "checkpoint_23"
            invalid_params_digest.mkdir()
            with self.assertRaisesRegex(ValueError, "parameter"):
                write_checkpoint_provenance(
                    invalid_params_digest,
                    {**complete, "policy_params_sha256": "BAD"},
                )

            missing_state_digest = run_dir / "checkpoint_24"
            missing_state_digest.mkdir()
            without_state_digest = {
                key: value
                for key, value in complete.items()
                if key != "train_state_sha256"
            }
            with self.assertRaisesRegex(ValueError, "train_state_sha256"):
                write_checkpoint_provenance(
                    missing_state_digest,
                    without_state_digest,
                )

            missing_retained_digest = run_dir / "checkpoint_25"
            missing_retained_digest.mkdir()
            without_retained_digest = {
                key: value
                for key, value in complete.items()
                if key != "retained_policy_sha256"
            }
            with self.assertRaisesRegex(ValueError, "retained_policy_sha256"):
                write_checkpoint_provenance(
                    missing_retained_digest,
                    without_retained_digest,
                )

            with self.assertRaisesRegex(ValueError, "contract digest mismatch"):
                load_checkpoint_provenance(
                    checkpoint_dir,
                    expected_contract_sha256="0" * 64,
                    expected_configured_warmup_steps=2,
                )

            incomplete_dir = run_dir / "checkpoint_21"
            incomplete_dir.mkdir()
            write_checkpoint_provenance(
                incomplete_dir,
                {**complete, "completed_demo_warmup_steps": 1},
                validate_for_restore=False,
            )
            with self.assertRaisesRegex(ValueError, "warmup is incomplete"):
                load_checkpoint_provenance(
                    incomplete_dir,
                    expected_contract_sha256=contract_digest,
                    expected_configured_warmup_steps=2,
                )

    def test_checkpoint_restore_is_pinned_to_the_validated_checkpoint(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            target = {"validated_step": np.asarray(0, dtype=np.int32)}
            train_rlpd.checkpoints.save_checkpoint(
                tmp_dir,
                {"validated_step": np.asarray(20, dtype=np.int32)},
                step=20,
                keep=2,
            )
            validated_checkpoint = train_rlpd.checkpoints.latest_checkpoint(tmp_dir)

            # Simulate a newer checkpoint appearing after provenance validation.
            train_rlpd.checkpoints.save_checkpoint(
                tmp_dir,
                {"validated_step": np.asarray(21, dtype=np.int32)},
                step=21,
                keep=2,
            )

            restored = train_rlpd._restore_validated_checkpoint(
                validated_checkpoint,
                target,
            )

        self.assertEqual(int(restored["validated_step"]), 20)
        self.assertRegex(
            inspect.getsource(train_rlpd.main),
            r"_restore_validated_checkpoint\(\s*latest_checkpoint,\s*"
            r"agent\.state,\s*\)",
        )

    def test_train_state_digest_binds_every_dynamic_field(self):
        from experiments.bottle_insertion.policy_gate import parameter_sha256

        params = {"policy": np.asarray([1.0], dtype=np.float32)}
        fields = {
            "params": params,
            "target_params": {"policy": np.asarray([1.5], dtype=np.float32)},
            "opt_states": {
                "actor": {"momentum": np.asarray([2.0], dtype=np.float32)}
            },
            "rng": np.asarray([3, 4], dtype=np.uint32),
            "step": np.asarray(5, dtype=np.int32),
            "epsilon": np.asarray(0.1, dtype=np.float32),
        }
        digest_state = getattr(
            train_rlpd,
            "_dynamic_train_state_sha256",
            lambda state: parameter_sha256(state.params),
        )
        baseline = digest_state(types.SimpleNamespace(**fields))
        mutations = {
            "target_params": {
                "policy": np.asarray([9.0], dtype=np.float32)
            },
            "opt_states": {
                "actor": {"momentum": np.asarray([9.0], dtype=np.float32)}
            },
            "rng": np.asarray([9, 4], dtype=np.uint32),
            "step": np.asarray(9, dtype=np.int32),
            "epsilon": np.asarray(0.9, dtype=np.float32),
        }

        for field, value in mutations.items():
            with self.subTest(field=field):
                mutated = {**fields, field: value}
                self.assertNotEqual(
                    digest_state(types.SimpleNamespace(**mutated)),
                    baseline,
                )

    def test_bottle_run_contract_records_fixed_algorithm_action_data_and_probe(self):
        from experiments.bottle_insertion.run_contract import (
            DemoManifestSelection,
            build_bottle_run_contract,
            validate_bottle_run_contract_expected,
        )

        manifest = pathlib.Path("/synthetic/manifest.json")
        training = DemoManifestSelection(
            manifest, "1" * 64, 24, 30, (pathlib.Path("/synthetic/train.pkl"),)
        )
        heldout = DemoManifestSelection(
            manifest, "1" * 64, 6, 30, (pathlib.Path("/synthetic/gate.pkl"),)
        )

        contract = build_bottle_run_contract(
            seed=42,
            configured_demo_warmup_steps=20_000,
            discount=0.97,
            batch_size=256,
            cta_ratio=2,
            actor_updates_per_online_row=4,
            critic_updates_per_online_row=8,
            policy_camera_keys=("left", "right"),
            training_demos=training,
            policy_gate_demos=heldout,
            probe_fingerprint="2" * 64,
            split_fingerprint="3" * 64,
        )

        self.assertEqual(contract["algorithm"]["cta_ratio"], 2)
        self.assertEqual(contract["algorithm"]["actor_updates_per_online_row"], 4)
        self.assertEqual(contract["algorithm"]["critic_updates_per_online_row"], 8)
        self.assertTrue(contract["algorithm"]["pure_sac_no_bc_anchor"])
        self.assertEqual(contract["action"]["version"], 8)
        self.assertEqual(contract["action"]["frame"], "eef_body")
        self.assertEqual(contract["policy_camera_keys"], ["left", "right"])
        self.assertEqual(contract["demos"]["training_transition_count"], 24)
        self.assertEqual(contract["demos"]["policy_gate_transition_count"], 6)
        self.assertEqual(contract["gate"]["probe_fingerprint"], "2" * 64)
        self.assertNotIn("completed_demo_warmup_steps", contract)
        with self.assertRaisesRegex(ValueError, "configured Demo warmup mismatch"):
            validate_bottle_run_contract_expected(
                contract,
                seed=42,
                configured_demo_warmup_steps=0,
                discount=0.97,
                batch_size=256,
                cta_ratio=2,
                actor_updates_per_online_row=4,
                critic_updates_per_online_row=8,
                policy_camera_keys=("left", "right"),
                policy_init_final=0.05,
            )
        incomplete_heldout = DemoManifestSelection(
            manifest,
            "1" * 64,
            5,
            30,
            (pathlib.Path("/synthetic/gate.pkl"),),
        )
        with self.assertRaisesRegex(ValueError, "cover the dataset exactly"):
            build_bottle_run_contract(
                seed=42,
                configured_demo_warmup_steps=20_000,
                discount=0.97,
                batch_size=256,
                cta_ratio=2,
                actor_updates_per_online_row=4,
                critic_updates_per_online_row=8,
                policy_camera_keys=("left", "right"),
                training_demos=training,
                policy_gate_demos=incomplete_heldout,
                probe_fingerprint="2" * 64,
            )

    def test_policy_gate_fails_closed_and_failed_candidate_retains_last_pass(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
            parameter_sha256,
        )

        unavailable = PolicyGate(
            evaluator=None,
            probe_paths=("heldout.pkl",),
            probe_fingerprint="missing-production-probe",
        ).evaluate({"candidate": 0})
        self.assertFalse(unavailable.passed)
        self.assertEqual(
            unavailable.report["reason"], "gate_evaluator_unavailable"
        )

        gate = PolicyGate(
            evaluator=lambda params, probe_paths: {
                "passed": params["safe"],
                "probe": probe_paths[0],
            },
            probe_paths=("heldout.pkl",),
            probe_fingerprint="fake-fixed-probe-v1",
        )
        controller = PublicationController("a" * 64, gate)
        passing_params = {"safe": True, "id": 1}
        self.assertTrue(controller.consider(passing_params).passed)
        accepted = controller.last_accepted_envelope
        self.assertIs(accepted["params"], passing_params)
        self.assertEqual(accepted["generation"], 1)
        self.assertTrue(accepted["gate_passed"])
        self.assertEqual(
            accepted["params_sha256"],
            parameter_sha256(passing_params),
        )
        self.assertEqual(
            accepted["gate_report"]["params_sha256"],
            accepted["params_sha256"],
        )

        self.assertFalse(
            controller.consider({"safe": False, "id": 2}).passed
        )
        self.assertIs(controller.last_accepted_envelope, accepted)
        self.assertEqual(controller.generation, 1)

    def test_late_actor_request_rebroadcasts_last_accepted_envelope(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
        )

        contract_digest = "b" * 64
        controller = PublicationController(
            contract_digest,
            PolicyGate(
                lambda params, paths: {"passed": True, "paths": list(paths)},
                probe_paths=("heldout.pkl",),
                probe_fingerprint="fixed-probe-v1",
            ),
        )
        controller.consider({"weights": [1.0]})
        rebroadcasts = []

        response = controller.handle_request(
            "request-network",
            {"run_contract_sha256": contract_digest},
            publisher=rebroadcasts.append,
        )

        self.assertTrue(response["success"])
        self.assertIs(response["payload"], controller.last_accepted_envelope)
        self.assertEqual(rebroadcasts, [controller.last_accepted_envelope])

    def test_actor_rejects_malformed_mismatched_and_stale_policy_envelopes(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )

        applied = []
        ready = threading.Event()
        receiver = PolicyEnvelopeReceiver("c" * 64, applied.append, ready)
        controller = PublicationController(
            "c" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="actor-envelope-probe-v1",
            ),
        )
        controller.consider({"weight": 1})
        valid = controller.last_accepted_envelope

        self.assertFalse(receiver.receive({"params": {"random": True}}))
        self.assertFalse(receiver.receive({**valid, "run_contract_sha256": "d" * 64}))
        self.assertFalse(receiver.receive({**valid, "gate_passed": False}))
        missing_gate_hash = dict(valid)
        missing_gate_hash.pop("gate_report_sha256")
        missing_gate_hash["generation"] = 1
        self.assertFalse(receiver.receive(missing_gate_hash))
        self.assertFalse(receiver.receive({**valid, "gate_report_sha256": "BAD"}))

        tampered_applied = []
        tampered_receiver = PolicyEnvelopeReceiver(
            "c" * 64,
            tampered_applied.append,
            threading.Event(),
        )
        self.assertFalse(
            tampered_receiver.receive({**valid, "params": {"weight": 2}})
        )
        self.assertEqual(tampered_applied, [])

        self.assertTrue(receiver.receive(valid))
        self.assertFalse(receiver.receive(valid))
        self.assertFalse(receiver.receive({**valid, "generation": 0}))
        self.assertEqual(applied, [])
        self.assertFalse(ready.is_set())
        self.assertEqual(receiver.current_generation(), 0)
        self.assertEqual(receiver.pending_generation(), 1)
        self.assertTrue(receiver.activate_pending())
        self.assertEqual(applied, [{"weight": 1}])
        self.assertTrue(ready.is_set())
        self.assertEqual(receiver.current_generation(), 1)

    def test_policy_receiver_staged_snapshot_isolated_from_source_mutation(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )

        controller = PublicationController(
            "4" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="owned-snapshot-probe-v1",
            ),
        )
        controller.consider({"weight": [1]})
        source = copy.deepcopy(controller.last_accepted_envelope)
        applied = []
        receiver = PolicyEnvelopeReceiver(
            "4" * 64,
            lambda params: applied.append(copy.deepcopy(params)),
            threading.Event(),
        )

        self.assertTrue(receiver.receive(source))
        source["params"]["weight"][0] = 99
        source["generation"] = 99
        source["gate_report"]["evaluator"]["passed"] = False

        self.assertEqual(receiver.pending_generation(), 1)
        self.assertTrue(receiver.activate_pending())
        self.assertEqual(applied, [{"weight": [1]}])
        self.assertEqual(receiver.current_generation(), 1)

    def test_policy_receiver_validates_the_same_generation_snapshot_it_stages(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )

        class GenerationDriftEnvelope(dict):
            def get(self, key, default=None):
                value = super().get(key, default)
                if key == "generation":
                    self["generation"] = 0
                return value

        controller = PublicationController(
            "5" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="generation-snapshot-probe-v1",
            ),
        )
        controller.consider({"weight": [1]})
        source = GenerationDriftEnvelope(
            copy.deepcopy(controller.last_accepted_envelope)
        )
        applied = []
        receiver = PolicyEnvelopeReceiver(
            "5" * 64,
            lambda params: applied.append(copy.deepcopy(params)),
            threading.Event(),
        )

        self.assertTrue(receiver.receive(source))
        self.assertEqual(receiver.pending_generation(), 1)
        self.assertTrue(receiver.activate_pending())
        self.assertEqual(applied, [{"weight": [1]}])
        self.assertEqual(receiver.current_generation(), 1)

    def test_policy_receiver_serializes_callback_behind_activation_commit(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )

        controller = PublicationController(
            "6" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="activation-linearization-probe-v1",
            ),
        )
        controller.consider({"weight": 1})
        first = copy.deepcopy(controller.last_accepted_envelope)
        controller.consider({"weight": 2})
        second = copy.deepcopy(controller.last_accepted_envelope)

        active = {"weight": 0}
        ready = threading.Event()
        apply_started = threading.Event()
        allow_apply_to_finish = threading.Event()

        def apply(params):
            active.update(copy.deepcopy(params))
            apply_started.set()
            if not allow_apply_to_finish.wait(timeout=2.0):
                raise RuntimeError("activation synchronization timed out")

        receiver = PolicyEnvelopeReceiver("6" * 64, apply, ready)
        self.assertTrue(receiver.receive(first))

        activation_results = []
        activation_thread = threading.Thread(
            target=lambda: activation_results.append(receiver.activate_pending())
        )
        activation_thread.start()
        self.assertTrue(apply_started.wait(timeout=2.0))

        callback_started = threading.Event()
        callback_finished = threading.Event()
        callback_results = []

        def receive_newer():
            callback_started.set()
            callback_results.append(receiver.receive(second))
            callback_finished.set()

        callback_thread = threading.Thread(target=receive_newer)
        callback_thread.start()
        self.assertTrue(callback_started.wait(timeout=2.0))
        try:
            self.assertFalse(
                callback_finished.wait(timeout=0.2),
                "newer callback passed the in-flight apply/generation commit",
            )
        finally:
            allow_apply_to_finish.set()
            activation_thread.join(timeout=2.0)
            callback_thread.join(timeout=2.0)

        self.assertFalse(activation_thread.is_alive())
        self.assertFalse(callback_thread.is_alive())
        self.assertEqual(activation_results, [True])
        self.assertEqual(callback_results, [True])
        self.assertEqual(active, {"weight": 1})
        self.assertEqual(receiver.current_generation(), 1)
        self.assertEqual(receiver.pending_generation(), 2)
        self.assertTrue(ready.is_set())

        self.assertTrue(receiver.activate_pending())
        self.assertEqual(active, {"weight": 2})
        self.assertEqual(receiver.current_generation(), 2)
        self.assertIsNone(receiver.pending_generation())

    def test_policy_activation_failure_preserves_active_generation_and_readiness(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )

        controller = PublicationController(
            "e" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="activation-failure-probe-v1",
            ),
        )
        controller.consider({"weight": 1})
        ready = threading.Event()

        def reject(_params):
            raise RuntimeError("injected activation failure")

        receiver = PolicyEnvelopeReceiver("e" * 64, reject, ready)
        self.assertTrue(receiver.receive(controller.last_accepted_envelope))

        self.assertFalse(receiver.activate_pending())

        self.assertEqual(receiver.current_generation(), 0)
        self.assertEqual(receiver.pending_generation(), 1)
        self.assertFalse(ready.is_set())

    def test_policy_receiver_newest_pending_generation_wins(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )

        controller = PublicationController(
            "f" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="newest-pending-probe-v1",
            ),
        )
        controller.consider({"weight": 1})
        first = copy.deepcopy(controller.last_accepted_envelope)
        controller.consider({"weight": 2})
        second = copy.deepcopy(controller.last_accepted_envelope)
        applied = []
        receiver = PolicyEnvelopeReceiver(
            "f" * 64, applied.append, threading.Event()
        )

        self.assertTrue(receiver.receive(first))
        self.assertTrue(receiver.receive(second))
        self.assertEqual(receiver.pending_generation(), 2)
        self.assertTrue(receiver.activate_pending())

        self.assertEqual(applied, [{"weight": 2}])
        self.assertEqual(receiver.current_generation(), 2)

    def test_policy_receiver_accepts_late_retained_generation_jump(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )

        controller = PublicationController(
            "9" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="retained-jump-probe-v1",
            ),
        )
        controller.consider({"weight": 7})
        retained = {
            **controller.last_accepted_envelope,
            "generation": 7,
        }
        applied = []
        ready = threading.Event()
        receiver = PolicyEnvelopeReceiver(
            "9" * 64, applied.append, ready, generation=0
        )

        self.assertTrue(receiver.receive(retained))
        self.assertTrue(receiver.activate_pending())

        self.assertEqual(receiver.current_generation(), 7)
        self.assertEqual(applied, [{"weight": 7}])
        self.assertTrue(ready.is_set())

    def test_first_pending_policy_resamples_same_observation_and_rng_without_side_effects(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )

        controller = PublicationController(
            "1" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="first-resample-probe-v1",
            ),
        )
        controller.consider({"weight": 1})
        active = {"weight": 0}
        receiver = PolicyEnvelopeReceiver(
            "1" * 64,
            lambda params: active.update(params),
            threading.Event(),
        )
        self.assertTrue(receiver.receive(controller.last_accepted_envelope))
        observation = object()
        rng_key = object()
        samples = []
        proposal_generation = {"value": None}
        dispatch_side_effects = []

        def sample(obs, key):
            samples.append((obs, key, active["weight"]))
            return np.full(7, active["weight"], dtype=np.float32)

        def dispatch(action):
            train_rlpd._require_current_policy_proposal(
                receiver, proposal_generation["value"]
            )
            dispatch_side_effects.append(action.copy())
            return "accepted"

        action, result, generation = (
            train_rlpd._dispatch_policy_with_resampling(
                observation=observation,
                rng_key=rng_key,
                sample_action=sample,
                dispatch_action=dispatch,
                set_proposal_generation=lambda value: (
                    proposal_generation.__setitem__("value", value)
                ),
                policy_receiver=receiver,
            )
        )

        self.assertEqual(result, "accepted")
        self.assertEqual(generation, 1)
        np.testing.assert_array_equal(action, np.ones(7, dtype=np.float32))
        self.assertEqual(
            samples,
            [(observation, rng_key, 0), (observation, rng_key, 1)],
        )
        self.assertEqual(len(dispatch_side_effects), 1)

    def test_outer_wrapper_resample_has_one_physical_step_and_one_accounted_row(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )
        from rokae_env.rokae_intervention import HumanInterventionWrapper
        from rokae_env.rokae_wrappers import (
            MultiCameraBinaryRewardClassifierWrapper,
        )
        from serl_launcher.wrappers.chunking import ChunkingWrapper

        class BaseEnv(gym.Env):
            observation_space = gym.spaces.Dict(
                {
                    "state": gym.spaces.Box(
                        -np.inf, np.inf, shape=(1,), dtype=np.float32
                    ),
                    "left": gym.spaces.Box(
                        0, 255, shape=(1, 1, 3), dtype=np.uint8
                    ),
                }
            )
            action_space = gym.spaces.Box(
                -1.0, 1.0, shape=(7,), dtype=np.float32
            )

            def __init__(self):
                super().__init__()
                self.dispatched_actions = []

            @staticmethod
            def _observation(value):
                return {
                    "state": np.asarray([value], dtype=np.float32),
                    "left": np.full((1, 1, 3), value, dtype=np.uint8),
                }

            def reset(self, *, seed=None, options=None):
                super().reset(seed=seed)
                del options
                return self._observation(0), {}

            def step(self, action):
                self.dispatched_actions.append(
                    np.asarray(action, dtype=np.float32).copy()
                )
                return self._observation(1), 0.0, False, False, {}

        class NoInterventionSource:
            @staticmethod
            def get_action(_env):
                return None, False

        base = BaseEnv()
        human = HumanInterventionWrapper(base, NoInterventionSource())
        chunked = ChunkingWrapper(
            human, obs_horizon=1, act_exec_horizon=None
        )
        classifier_calls = []
        classified = MultiCameraBinaryRewardClassifierWrapper(
            chunked,
            lambda obs: classifier_calls.append(copy.deepcopy(obs)) or 0,
        )
        filtered = gym.wrappers.FilterObservation(
            classified, filter_keys=("state", "left")
        )
        outer = gym.wrappers.RecordEpisodeStatistics(filtered)
        observation, _ = outer.reset()

        controller = PublicationController(
            "4" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="outer-wrapper-resample-v1",
            ),
        )
        controller.consider({"weight": 1})
        active = {"weight": 0}
        receiver = PolicyEnvelopeReceiver(
            "4" * 64,
            lambda params: active.update(params),
            threading.Event(),
        )
        self.assertTrue(receiver.receive(controller.last_accepted_envelope))
        self.assertTrue(
            train_rlpd._attach_policy_proposal_gate_or_raise(
                outer, receiver, bottle_protocol=True
            )
        )
        rng_key = object()
        resamples = []

        def sample(obs, key):
            resamples.append((obs, key, active["weight"]))
            return np.full(7, active["weight"], dtype=np.float32)

        action, _result, generation = (
            train_rlpd._dispatch_policy_with_resampling(
                observation=observation,
                rng_key=rng_key,
                sample_action=sample,
                dispatch_action=outer.step,
                set_proposal_generation=lambda value: (
                    train_rlpd._set_policy_proposal_generation(outer, value)
                ),
                policy_receiver=receiver,
                initial_action=np.zeros(7, dtype=np.float32),
            )
        )

        self.assertEqual(generation, 1)
        self.assertEqual(len(resamples), 1)
        self.assertIs(resamples[0][0], observation)
        self.assertIs(resamples[0][1], rng_key)
        self.assertEqual(resamples[0][2], 1)
        np.testing.assert_array_equal(action, np.ones(7, dtype=np.float32))
        self.assertEqual(len(base.dispatched_actions), 1)
        np.testing.assert_array_equal(
            base.dispatched_actions[0], np.ones(7, dtype=np.float32)
        )
        self.assertEqual(len(classifier_calls), 1)
        np.testing.assert_array_equal(outer.episode_lengths, np.asarray([1]))
        np.testing.assert_array_equal(
            outer.episode_returns, np.asarray([0.0])
        )

    def test_missing_policy_acceptance_marker_fails_closed_for_recording(self):
        info = {}

        accepted, proposal = train_rlpd._resolve_policy_proposal_for_recording(
            info,
            np.ones(7, dtype=np.float32),
        )

        self.assertFalse(accepted)
        self.assertIsNone(proposal)

    def test_bottle_replay_rejects_unaccepted_nonhuman_policy_control(self):
        with self.assertRaisesRegex(
            RuntimeError, "explicitly accepted Policy proposal"
        ):
            train_rlpd._validate_bottle_actor_control_provenance(
                bottle_protocol=True,
                skip_replay_transition=False,
                intervened=False,
                manual_success_requested=False,
                policy_proposal_accepted=False,
            )

        for allowed in (
            {
                "skip_replay_transition": True,
                "intervened": False,
                "manual_success_requested": False,
                "policy_proposal_accepted": False,
            },
            {
                "skip_replay_transition": False,
                "intervened": True,
                "manual_success_requested": False,
                "policy_proposal_accepted": False,
            },
            {
                "skip_replay_transition": False,
                "intervened": False,
                "manual_success_requested": True,
                "policy_proposal_accepted": False,
            },
            {
                "skip_replay_transition": False,
                "intervened": False,
                "manual_success_requested": False,
                "policy_proposal_accepted": True,
            },
        ):
            with self.subTest(allowed=allowed):
                train_rlpd._validate_bottle_actor_control_provenance(
                    bottle_protocol=True,
                    **allowed,
                )

        train_rlpd._validate_bottle_actor_control_provenance(
            bottle_protocol=False,
            skip_replay_transition=False,
            intervened=False,
            manual_success_requested=False,
            policy_proposal_accepted=False,
        )

        actor_source = inspect.getsource(train_rlpd.actor)
        validation_index = actor_source.index(
            "_validate_bottle_actor_control_provenance("
        )
        self.assertLess(
            validation_index, actor_source.index("running_return += reward")
        )
        self.assertLess(
            validation_index,
            actor_source.index("episode_transitions.append("),
        )

    def test_missing_policy_generation_setter_fails_before_dispatch(self):
        receiver = mock.Mock()
        receiver.current_generation.return_value = 4
        dispatches = []

        with self.assertRaisesRegex(RuntimeError, "proposal generation"):
            train_rlpd._dispatch_policy_with_resampling(
                observation=object(),
                rng_key=object(),
                sample_action=mock.Mock(),
                dispatch_action=dispatches.append,
                set_proposal_generation=lambda _generation: False,
                policy_receiver=receiver,
                initial_action=np.zeros(7, dtype=np.float32),
            )

        self.assertEqual(dispatches, [])

    def test_stale_policy_proposal_activates_newest_pending_then_resamples(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )

        controller = PublicationController(
            "2" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="stale-resample-probe-v1",
            ),
        )
        controller.consider({"weight": 1})
        first = copy.deepcopy(controller.last_accepted_envelope)
        controller.consider({"weight": 2})
        second = copy.deepcopy(controller.last_accepted_envelope)
        active = {"weight": 0}
        receiver = PolicyEnvelopeReceiver(
            "2" * 64,
            lambda params: active.update(params),
            threading.Event(),
        )
        receiver.receive(first)
        receiver.activate_pending()
        sample_count = 0
        generation_holder = {"value": None}
        side_effects = []

        def sample(obs, key):
            nonlocal sample_count
            del obs, key
            sample_count += 1
            action = np.full(7, active["weight"], dtype=np.float32)
            if sample_count == 1:
                self.assertTrue(receiver.receive(second))
            return action

        def dispatch(action):
            train_rlpd._require_current_policy_proposal(
                receiver, generation_holder["value"]
            )
            side_effects.append(action.copy())
            return "accepted"

        action, _, generation = train_rlpd._dispatch_policy_with_resampling(
            observation=object(),
            rng_key=object(),
            sample_action=sample,
            dispatch_action=dispatch,
            set_proposal_generation=lambda value: generation_holder.__setitem__(
                "value", value
            ),
            policy_receiver=receiver,
        )

        self.assertEqual(sample_count, 2)
        self.assertEqual(generation, 2)
        np.testing.assert_array_equal(action, np.full(7, 2, dtype=np.float32))
        self.assertEqual(len(side_effects), 1)

    def test_callback_after_dispatch_linearization_stays_pending_for_next_boundary(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
        )

        controller = PublicationController(
            "3" * 64,
            PolicyGate(
                lambda _params, _paths: {"passed": True},
                probe_paths=("gate.pkl",),
                probe_fingerprint="linearization-probe-v1",
            ),
        )
        controller.consider({"weight": 1})
        first = copy.deepcopy(controller.last_accepted_envelope)
        controller.consider({"weight": 2})
        second = copy.deepcopy(controller.last_accepted_envelope)
        active = {"weight": 0}
        receiver = PolicyEnvelopeReceiver(
            "3" * 64,
            lambda params: active.update(params),
            threading.Event(),
        )
        receiver.receive(first)
        receiver.activate_pending()
        generation_holder = {"value": None}

        def dispatch(action):
            train_rlpd._require_current_policy_proposal(
                receiver, generation_holder["value"]
            )
            self.assertTrue(receiver.receive(second))
            return action.copy()

        action, _, generation = train_rlpd._dispatch_policy_with_resampling(
            observation=object(),
            rng_key=object(),
            sample_action=lambda _obs, _key: np.full(
                7, active["weight"], dtype=np.float32
            ),
            dispatch_action=dispatch,
            set_proposal_generation=lambda value: generation_holder.__setitem__(
                "value", value
            ),
            policy_receiver=receiver,
        )

        np.testing.assert_array_equal(action, np.ones(7, dtype=np.float32))
        self.assertEqual(generation, 1)
        self.assertEqual(receiver.current_generation(), 1)
        self.assertEqual(receiver.pending_generation(), 2)

    def test_bottle_training_budget_defaults_and_zero_warmup_override(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop("ROKAE_SAC_DEMO_WARMUP_STEPS", None)
            default_config = BottleTrainConfig()
        with mock.patch.dict(
            os.environ,
            {"ROKAE_SAC_DEMO_WARMUP_STEPS": "0"},
        ):
            zero_config = BottleTrainConfig()

        self.assertEqual(default_config.demo_warmup_steps, 20_000)
        self.assertEqual(zero_config.demo_warmup_steps, 0)
        self.assertEqual(default_config.actor_updates_per_online_row, 4)
        self.assertEqual(default_config.critic_updates_per_online_row, 8)
        self.assertEqual(default_config.cta_ratio, 2)
        self.assertEqual(default_config.batch_size % 2, 0)
        self.assertEqual(default_config.policy_init_final, 0.05)
        self.assertEqual(
            default_config.env_config_cls.MAX_EPISODE_LENGTH,
            int(
                round(
                    default_config.env_config_cls.MAX_EPISODE_DURATION_S
                    * default_config.env_config_cls.HZ
                )
            ),
        )
        self.assertEqual(default_config.env_config_cls.MAX_EPISODE_LENGTH, 100)

    def test_bottle_warmup_environment_override_rejects_non_exact_integers(self):
        for value in ("-1", "1.5", "+1", " 1", "01", ""):
            with self.subTest(value=value), mock.patch.dict(
                os.environ,
                {"ROKAE_SAC_DEMO_WARMUP_STEPS": value},
            ):
                with self.assertRaisesRegex(ValueError, "exact nonnegative integer"):
                    BottleTrainConfig()

    def test_learner_server_starts_after_durable_replay_initialization(self):
        source = inspect.getsource(train_rlpd.learner)
        self.assertIn("data_callback=None", source)
        self.assertLess(
            source.index("replay_ingestor.initialize("),
            source.index("server.start(threaded=True)"),
        )
        self.assertIn("_commit_bottle_checkpoint(", source)
        commit_source = inspect.getsource(train_rlpd._commit_bottle_checkpoint)
        self.assertLess(
            commit_source.index("_save_bottle_checkpoint("),
            commit_source.index("write_retained_policy_artifact("),
        )
        self.assertLess(
            commit_source.index("write_retained_policy_artifact("),
            commit_source.index("write_checkpoint_provenance("),
        )

    def test_bottle_checkpoint_identity_uses_completed_outer_updates(self):
        provenance = {"outer_updates_completed": 2_000}
        checkpoint = pathlib.Path("/synthetic/run/checkpoint_2000")

        self.assertEqual(
            train_rlpd._learner_start_step(
                checkpoint,
                provenance,
                bottle_protocol=True,
            ),
            2_000,
        )
        self.assertEqual(
            train_rlpd._checkpoint_identity(
                loop_step=1_999,
                completed_updates=2_000,
                bottle_protocol=True,
            ),
            2_000,
        )
        self.assertTrue(train_rlpd._checkpoint_due(2_000, 2_000))
        self.assertFalse(train_rlpd._checkpoint_due(2_001, 2_000))
        self.assertEqual(
            train_rlpd._learner_start_step(
                checkpoint,
                None,
                bottle_protocol=False,
            ),
            2_001,
        )
        with self.assertRaisesRegex(ValueError, "checkpoint.*outer update"):
            train_rlpd._learner_start_step(
                pathlib.Path("/synthetic/run/checkpoint_2001"),
                provenance,
                bottle_protocol=True,
            )

        source = inspect.getsource(train_rlpd.learner)
        self.assertIn("_checkpoint_identity(", source)
        self.assertIn("_learner_start_step(", source)
        self.assertNotIn("publication_controller.last_gate_result", source)
        self.assertEqual(source.count("ledger.snapshot()"), 1)

    def test_checkpoint_without_regular_gate_gates_exact_saved_candidate(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
        )

        evaluated = []
        publications = []
        params = {"completed_update": 2_000}
        agent = types.SimpleNamespace(
            state=types.SimpleNamespace(params=params),
        )
        controller = PublicationController(
            "6" * 64,
            PolicyGate(
                lambda candidate, _paths: (
                    evaluated.append(candidate),
                    {"passed": True},
                )[1],
                probe_paths=("gate.pkl",),
                probe_fingerprint="checkpoint-probe-v1",
            ),
        )

        gated_agent, gate_result = train_rlpd._ensure_checkpoint_gate(
            agent,
            None,
            controller,
            publications.append,
            block_until_ready=lambda candidate: candidate,
        )

        self.assertIs(gated_agent, agent)
        self.assertTrue(gate_result.passed)
        self.assertEqual(evaluated, [params])
        self.assertIs(publications[0]["params"], params)

        _, same_result = train_rlpd._ensure_checkpoint_gate(
            agent,
            gate_result,
            controller,
            publications.append,
            block_until_ready=lambda _candidate: (_ for _ in ()).throw(
                AssertionError("already-gated candidate evaluated twice")
            ),
        )
        self.assertIs(same_result, gate_result)
        self.assertEqual(len(publications), 1)

    def test_bottle_training_start_progress_uses_accepted_row_ledger_not_replay_len(self):
        ledger = train_rlpd.AcceptedRowCreditLedger()
        ledger.data_callback("actor_env", {"data": [{}, {}, {}]})

        self.assertEqual(
            train_rlpd._online_training_start_count(
                replay_buffer=mock.MagicMock(__len__=lambda _self: 999),
                ledger=ledger,
            ),
            3,
        )

    def test_bottle_actor_rejects_ungated_eval_checkpoint_bypass(self):
        with self.assertRaisesRegex(RuntimeError, "eval_checkpoint.*gate"):
            train_rlpd._validate_actor_eval_request(10, "a" * 64)
        train_rlpd._validate_actor_eval_request(0, "a" * 64)
        train_rlpd._validate_actor_eval_request(10, None)

    def test_bottle_actor_requires_policy_readiness_attachment(self):
        with self.assertRaisesRegex(RuntimeError, "readiness gate"):
            train_rlpd._attach_policy_readiness_or_raise(
                object(),
                threading.Event(),
                bottle_protocol=True,
            )

    def test_bottle_actor_attaches_generation_validator_through_wrapper_stack(self):
        calls = {}

        class Inner:
            def set_policy_proposal_validator(
                self, validator, *, pending_checker=None
            ):
                calls["validator"] = validator
                calls["pending_checker"] = pending_checker

            def set_policy_proposal_generation(self, generation):
                calls["generation"] = generation

        receiver = mock.Mock()
        receiver.proposal_status.return_value = "current"
        receiver.has_pending.return_value = False
        env = type("Outer", (), {"env": Inner()})()

        self.assertTrue(
            train_rlpd._attach_policy_proposal_gate_or_raise(
                env, receiver, bottle_protocol=True
            )
        )
        self.assertTrue(
            train_rlpd._set_policy_proposal_generation(env, 7)
        )

        self.assertEqual(calls["validator"](7), "current")
        self.assertFalse(calls["pending_checker"]())
        self.assertEqual(calls["generation"], 7)

    def test_production_bottle_gate_builder_evaluates_the_exact_candidate(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
        )

        candidate = {"candidate": np.asarray([1.0], dtype=np.float32)}
        entry = types.SimpleNamespace(
            episode="heldout",
            path="demo/heldout.pkl",
            sha256="d" * 64,
            transitions=3,
            absolute_path=pathlib.Path("heldout.pkl").resolve(),
        )
        with mock.patch.object(
            train_rlpd,
            "load_probe_episodes",
            return_value=("loaded-heldout",),
        ) as loader, mock.patch.object(
            train_rlpd,
            "evaluate_sac_candidate",
            return_value={"passed": True, "metrics": {"transitions": 3}},
        ) as evaluate:
            evaluator = train_rlpd._build_bottle_policy_gate_evaluator(
                object(),
                probe_entries=(entry,),
                probe_fingerprint="c" * 64,
                thresholds={"deterministic.continuous_abs_max": {"max": 0.8}},
                seed=7,
                sample_count=4,
                batch_size=2,
            )
            loader.assert_called_once_with((entry,))
            direct = evaluator(candidate, (entry.absolute_path,))
            self.assertTrue(direct["passed"])
            self.assertIs(evaluate.call_args.args[1], candidate)
            self.assertEqual(evaluate.call_args.args[2], ("loaded-heldout",))

        controller = PublicationController(
            "b" * 64,
            PolicyGate(
                evaluator,
                probe_paths=(entry.absolute_path,),
                probe_fingerprint="c" * 64,
            ),
        )
        result = controller.consider(candidate)

        self.assertTrue(result.passed)
        self.assertIsNotNone(controller.last_accepted_envelope)

        with self.assertRaisesRegex(ValueError, "exact held-out paths"):
            evaluator(candidate, ("different.pkl",))

    def test_policy_init_final_is_forwarded_only_to_bottle_hybrid_factory(self):
        config = types.SimpleNamespace(
            setup_mode="single-arm-learned-gripper",
            image_keys=["left", "right"],
            encoder_type="resnet-pretrained",
            discount=0.97,
            policy_init_final=0.05,
        )
        with mock.patch.object(
            train_rlpd,
            "make_sac_pixel_agent_hybrid_single_arm",
            return_value="agent",
        ) as factory:
            bottle = train_rlpd._make_rlpd_agent(
                config,
                exp_name="bottle_insertion",
                seed=42,
                sample_obs={"state": np.zeros(1)},
                sample_action=np.zeros(7),
            )
            self.assertEqual(bottle, ("agent", True))
            self.assertEqual(factory.call_args.kwargs["policy_init_final"], 0.05)

            train_rlpd._make_rlpd_agent(
                config,
                exp_name="rokae_grasp",
                seed=42,
                sample_obs={"state": np.zeros(1)},
                sample_action=np.zeros(7),
            )
            self.assertNotIn("policy_init_final", factory.call_args.kwargs)

    def test_actor_env_rows_issue_exact_fixed_update_credits(self):
        ledger = train_rlpd.AcceptedRowCreditLedger()

        ledger.data_callback("actor_env", {"data": [{} for _ in range(100)]})

        self.assertEqual(
            ledger.snapshot(),
            {
                "accepted_rows": 100,
                "actor_updates_completed": 0,
                "critic_updates_completed": 0,
                "outer_updates_completed": 0,
                "actor_available": 400,
                "critic_available": 800,
            },
        )

    def test_intervention_copy_is_ignored_and_outer_update_spends_one_actor_two_critic(self):
        ledger = train_rlpd.AcceptedRowCreditLedger()
        ledger.data_callback("actor_env_intvn", {"data": [{"duplicate": True}]})
        ledger.data_callback("actor_env", {"data": [{"accepted": True}]})

        reservations = []
        for _ in range(4):
            reservations.append(ledger.try_reserve_outer_update())
            ledger.commit_outer_update()
        reservations.append(ledger.try_reserve_outer_update())
        self.assertEqual(reservations, [True, True, True, True, False])
        self.assertEqual(
            ledger.snapshot(),
            {
                "accepted_rows": 1,
                "actor_updates_completed": 4,
                "critic_updates_completed": 8,
                "outer_updates_completed": 4,
                "actor_available": 0,
                "critic_available": 0,
            },
        )

    def test_credit_restore_is_provenance_based_and_monotonic_across_buffer_wrap(self):
        ledger = train_rlpd.AcceptedRowCreditLedger.from_provenance(
            {
                "accepted_rows": 100,
                "actor_updates_completed": 399,
                "critic_updates_completed": 798,
                "outer_updates_completed": 399,
            }
        )

        self.assertTrue(ledger.try_reserve_outer_update())
        ledger.commit_outer_update()
        self.assertFalse(ledger.try_reserve_outer_update())
        # A wrapped replay can be shorter than the historical accepted-row
        # total; only newly delivered actor_env rows advance the ledger.
        ledger.data_callback("actor_env", {"data": [{}, {}], "last_id": 1})

        self.assertEqual(ledger.snapshot()["accepted_rows"], 102)
        self.assertEqual(ledger.snapshot()["actor_available"], 8)
        self.assertEqual(ledger.snapshot()["critic_available"], 16)

    def test_restored_transition_chunks_are_sorted_numerically(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            directory = pathlib.Path(tmp_dir)
            for name in (
                "transitions_10.pkl",
                "transitions_2.pkl",
                "transitions_100.pkl",
                "ignore.pkl",
            ):
                (directory / name).write_bytes(b"synthetic")

            ordered = train_rlpd._numeric_transition_chunks(directory)

        self.assertEqual(
            [path.name for path in ordered],
            ["transitions_2.pkl", "transitions_10.pkl", "transitions_100.pkl"],
        )

    def test_bottle_online_replay_journal_is_contiguous_and_immutable(self):
        contract_digest = "3" * 64
        with tempfile.TemporaryDirectory() as tmp_dir:
            journal = train_rlpd.BottleOnlineReplayJournal(
                tmp_dir,
                contract_digest,
                writer=True,
            )
            first_transition = {
                "id": 0,
                "actions": np.asarray([0.0], dtype=np.float32),
            }
            second_transition = {
                "id": 1,
                "actions": np.asarray([1.0], dtype=np.float32),
            }

            snapshot = journal.append_episode(
                [(first_transition, False), (second_transition, True)]
            )

            self.assertEqual(snapshot.frontier, 1)
            self.assertEqual(snapshot.row_count, 2)
            self.assertEqual(snapshot.chunk_count, 1)
            self.assertEqual(
                [row["row_seq"] for row in snapshot.rows],
                [0, 1],
            )
            self.assertFalse(snapshot.rows[0]["intervened"])
            self.assertTrue(snapshot.rows[1]["intervened"])
            self.assertEqual(snapshot.rows[1]["transition"]["id"], 1)
            chunk_files = list(
                (pathlib.Path(tmp_dir) / "online_replay" / "chunks").glob(
                    "chunk_*.msgpack"
                )
            )
            self.assertEqual(len(chunk_files), 1)
            self.assertEqual(journal.scan().prefix_sha256, snapshot.prefix_sha256)

            payload = msgpack_restore(chunk_files[0].read_bytes())
            payload["rows"][0]["transition"]["id"] = 99
            conflicting_bytes = msgpack_serialize(payload)
            conflicting_sha = hashlib.sha256(conflicting_bytes).hexdigest()
            conflicting_path = chunk_files[0].with_name(
                f"chunk_0_1_{conflicting_sha}.msgpack"
            )
            conflicting_path.write_bytes(conflicting_bytes)

            with self.assertRaisesRegex(ValueError, "contiguous|overlap"):
                journal.scan()

    def test_replay_wal_msgpack_roundtrips_numpy_and_nested_transition(self):
        transition = {
            "observations": {
                "left": np.arange(24, dtype=np.uint8).reshape(2, 4, 3),
                "state": np.asarray([1.5, -2.0], dtype=np.float32),
            },
            "actions": np.asarray([0.1, -0.2, 1.0], dtype=np.float32),
            "rewards": np.float32(1.0),
            "dones": np.bool_(False),
            "nested": {
                "count": np.int32(3),
                "values": [np.float64(4.5), "safe"],
            },
        }
        with tempfile.TemporaryDirectory() as tmp_dir:
            journal = train_rlpd.BottleOnlineReplayJournal(
                tmp_dir,
                "3" * 64,
                writer=True,
            )
            snapshot = journal.append_episode([(transition, True)])
            chunk_files = list(
                (pathlib.Path(tmp_dir) / "online_replay" / "chunks").iterdir()
            )

            self.assertEqual(len(chunk_files), 1)
            self.assertEqual(chunk_files[0].suffix, ".msgpack")
            restored = snapshot.rows[0]["transition"]
            np.testing.assert_array_equal(
                restored["observations"]["left"],
                transition["observations"]["left"],
            )
            np.testing.assert_array_equal(
                restored["observations"]["state"],
                transition["observations"]["state"],
            )
            np.testing.assert_array_equal(
                restored["actions"],
                transition["actions"],
            )
            self.assertEqual(float(restored["rewards"]), 1.0)
            self.assertFalse(bool(restored["dones"]))
            self.assertEqual(int(restored["nested"]["count"]), 3)
            self.assertEqual(restored["nested"]["values"][1], "safe")

    def test_replay_scan_rejects_legacy_pickle_without_executing_reduce(self):
        class MaliciousPayload:
            def __init__(self, sentinel):
                self.sentinel = sentinel

            def __reduce__(self):
                return (
                    os.open,
                    (
                        os.fspath(self.sentinel),
                        os.O_CREAT | os.O_WRONLY,
                        0o600,
                    ),
                )

        with tempfile.TemporaryDirectory() as tmp_dir:
            root = pathlib.Path(tmp_dir)
            sentinel = root / "pickle_reduce_executed"
            chunk_dir = root / "online_replay" / "chunks"
            chunk_dir.mkdir(parents=True)
            data = pickle.dumps(MaliciousPayload(sentinel), protocol=4)
            digest = hashlib.sha256(data).hexdigest()
            legacy = chunk_dir / f"chunk_0_0_{digest}.pkl"
            legacy.write_bytes(data)
            journal = train_rlpd.BottleOnlineReplayJournal(root, "3" * 64)

            with self.assertRaisesRegex(ValueError, "legacy|unsupported"):
                journal.scan()

            self.assertFalse(sentinel.exists())

    def test_replay_scan_rejects_unknown_chunk_filename(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            root = pathlib.Path(tmp_dir)
            chunk_dir = root / "online_replay" / "chunks"
            chunk_dir.mkdir(parents=True)
            (chunk_dir / "chunk_surprise.bin").write_bytes(b"unknown")
            journal = train_rlpd.BottleOnlineReplayJournal(root, "3" * 64)

            with self.assertRaisesRegex(ValueError, "unsupported|filename"):
                journal.scan()

    def test_replay_exact_duplicate_retry_fsyncs_parent_after_prior_failure(self):
        from experiments.bottle_insertion import replay_journal

        real_fsync_directory = replay_journal._fsync_directory
        fsynced_directories = []

        def fail_first_directory_fsync(path):
            fsynced_directories.append(pathlib.Path(path).resolve())
            if len(fsynced_directories) == 1:
                raise OSError("injected replay directory fsync failure")
            return real_fsync_directory(path)

        with tempfile.TemporaryDirectory() as tmp_dir:
            chunk_dir = pathlib.Path(tmp_dir).resolve() / "chunks"
            chunk_dir.mkdir()
            chunk_path = chunk_dir / "chunk_0_0_synthetic.msgpack"
            data = b"immutable replay bytes"
            with mock.patch.object(
                replay_journal,
                "_fsync_directory",
                side_effect=fail_first_directory_fsync,
            ):
                with self.assertRaisesRegex(OSError, "injected"):
                    replay_journal._atomic_create_bytes(chunk_path, data)
                self.assertEqual(chunk_path.read_bytes(), data)

                created = replay_journal._atomic_create_bytes(chunk_path, data)

            self.assertFalse(created)
            self.assertEqual(fsynced_directories, [chunk_dir, chunk_dir])

    def test_first_replay_append_durably_commits_ancestors_before_chunk(self):
        from experiments.bottle_insertion import replay_journal

        real_mkdir = os.mkdir
        real_fsync = os.fsync
        real_link = os.link
        events = []

        def mkdir(path, mode=0o777, *, dir_fd=None):
            if dir_fd is None:
                result = real_mkdir(path, mode)
            else:
                result = real_mkdir(path, mode, dir_fd=dir_fd)
            events.append(("mkdir", pathlib.Path(path).resolve()))
            return result

        def fsync(descriptor):
            mode = os.fstat(descriptor).st_mode
            target = pathlib.Path(
                os.readlink(f"/proc/self/fd/{descriptor}")
            ).resolve()
            result = real_fsync(descriptor)
            events.append(
                ("fsync_dir" if stat.S_ISDIR(mode) else "fsync_file", target)
            )
            return result

        def link(source, destination, *args, **kwargs):
            result = real_link(source, destination, *args, **kwargs)
            events.append(("link", pathlib.Path(destination).resolve()))
            return result

        with tempfile.TemporaryDirectory() as tmp_dir:
            run_dir = pathlib.Path(tmp_dir).resolve() / "run"
            run_dir.mkdir()
            with mock.patch.object(
                replay_journal.os,
                "mkdir",
                side_effect=mkdir,
            ), mock.patch.object(
                replay_journal.os,
                "fsync",
                side_effect=fsync,
            ), mock.patch.object(
                replay_journal.os,
                "link",
                side_effect=link,
            ):
                journal = replay_journal.BottleOnlineReplayJournal(
                    run_dir,
                    "3" * 64,
                    writer=True,
                )
                journal.append_episode([({"id": 0}, False)])

            online_replay = run_dir / "online_replay"
            chunks = online_replay / "chunks"
            chunk_link = next(
                event
                for event in events
                if event[0] == "link" and event[1].parent == chunks
            )
            chunk_file_fsync = next(
                event
                for event in events
                if event[0] == "fsync_file" and event[1].parent == chunks
            )
            ordered = (
                ("mkdir", online_replay),
                ("fsync_dir", run_dir),
                ("mkdir", chunks),
                ("fsync_dir", online_replay),
                chunk_file_fsync,
                chunk_link,
                ("fsync_dir", chunks),
            )
            for before, after in zip(ordered, ordered[1:]):
                self.assertLess(events.index(before), events.index(after))

    def test_bottle_replay_journal_allows_only_one_live_writer(self):
        contract_digest = "3" * 64
        with tempfile.TemporaryDirectory() as tmp_dir:
            root = pathlib.Path(tmp_dir)
            start_path = root / "start"
            release_path = root / "release"
            child_script = (
                "import pathlib, sys, time\n"
                "from experiments.bottle_insertion.replay_journal import "
                "BottleOnlineReplayJournal\n"
                "root = pathlib.Path(sys.argv[1])\n"
                "digest = sys.argv[2]\n"
                "row_id = int(sys.argv[3])\n"
                "ready = root / f'ready_{row_id}'\n"
                "result = root / f'result_{row_id}'\n"
                "ready.write_text('ready', encoding='utf-8')\n"
                "deadline = time.monotonic() + 10.0\n"
                "while not (root / 'start').exists():\n"
                "    if time.monotonic() >= deadline:\n"
                "        raise TimeoutError('start barrier timed out')\n"
                "    time.sleep(0.01)\n"
                "journal = None\n"
                "try:\n"
                "    journal = BottleOnlineReplayJournal(root, digest, writer=True)\n"
                "    result.write_text('acquired', encoding='utf-8')\n"
                "    deadline = time.monotonic() + 10.0\n"
                "    while not (root / 'release').exists():\n"
                "        if time.monotonic() >= deadline:\n"
                "            raise TimeoutError('release barrier timed out')\n"
                "        time.sleep(0.01)\n"
                "    journal.append_episode([({'id': row_id}, False)])\n"
                "    result.write_text('committed', encoding='utf-8')\n"
                "except Exception as exc:\n"
                "    result.write_text(\n"
                "        f'error:{type(exc).__name__}:{exc}', encoding='utf-8'\n"
                "    )\n"
                "finally:\n"
                "    if journal is not None:\n"
                "        journal.close()\n"
            )
            processes = [
                subprocess.Popen(
                    [
                        sys.executable,
                        "-c",
                        child_script,
                        tmp_dir,
                        contract_digest,
                        str(row_id),
                    ],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                )
                for row_id in (0, 1)
            ]
            result_paths = [root / "result_0", root / "result_1"]
            try:
                deadline = time.monotonic() + 10.0
                while not all((root / f"ready_{row_id}").is_file() for row_id in (0, 1)):
                    if time.monotonic() >= deadline:
                        self.fail("writer processes did not reach the start barrier")
                    time.sleep(0.01)
                start_path.touch()

                deadline = time.monotonic() + 10.0
                initial_results = []
                while True:
                    initial_results = [
                        path.read_text(encoding="utf-8") if path.is_file() else ""
                        for path in result_paths
                    ]
                    if all(initial_results):
                        break
                    if time.monotonic() >= deadline:
                        self.fail("writer processes did not report lease outcomes")
                    time.sleep(0.01)
                self.assertEqual(initial_results.count("acquired"), 1)
                self.assertEqual(
                    sum(result.startswith("error:RuntimeError:") for result in initial_results),
                    1,
                )
                release_path.touch()

                child_outputs = [
                    process.communicate(timeout=10) for process in processes
                ]
                self.assertEqual([process.returncode for process in processes], [0, 0])
                self.assertEqual(child_outputs, [("", ""), ("", "")])
            finally:
                release_path.touch(exist_ok=True)
                for process in processes:
                    if process.poll() is None:
                        process.terminate()
                        process.wait(timeout=5)

            final_results = [
                path.read_text(encoding="utf-8") for path in result_paths
            ]
            self.assertEqual(final_results.count("committed"), 1)
            self.assertEqual(
                sum(result.startswith("error:RuntimeError:") for result in final_results),
                1,
            )
            snapshot = train_rlpd.BottleOnlineReplayJournal(
                tmp_dir,
                contract_digest,
            ).scan()
            self.assertEqual(snapshot.row_count, 1)
            self.assertIn(snapshot.rows[0]["transition"]["id"], (0, 1))
            reacquired = train_rlpd.BottleOnlineReplayJournal(
                tmp_dir,
                contract_digest,
                writer=True,
            )
            reacquired.close()

    def test_bottle_replay_resume_rebuilds_prefix_and_credits_only_suffix(self):
        contract_digest = "4" * 64
        with tempfile.TemporaryDirectory() as tmp_dir:
            journal = train_rlpd.BottleOnlineReplayJournal(
                tmp_dir,
                contract_digest,
                writer=True,
            )
            checkpoint_replay = journal.append_episode(
                [({"id": 0}, False), ({"id": 1}, True)]
            )
            provenance = {
                "run_contract_sha256": contract_digest,
                "accepted_rows": 2,
                "actor_updates_completed": 0,
                "critic_updates_completed": 0,
                "outer_updates_completed": 0,
                **checkpoint_replay.provenance_fields(),
            }
            journal.append_episode([({"id": 2}, True)])

            online_rows = []
            intervention_rows = []
            online_store = mock.Mock()
            online_store.insert.side_effect = lambda row: online_rows.append(
                copy.deepcopy(row)
            )
            intervention_store = mock.Mock()
            intervention_store.insert.side_effect = lambda row: (
                intervention_rows.append(copy.deepcopy(row))
            )
            ledger = train_rlpd.AcceptedRowCreditLedger.from_provenance(
                provenance
            )
            ingestor = train_rlpd.BottleReplayIngestor(
                journal,
                online_store,
                intervention_store,
                ledger,
            )

            restored = ingestor.initialize(provenance)

            self.assertEqual([row["id"] for row in online_rows], [0, 1, 2])
            self.assertEqual(
                [row["id"] for row in intervention_rows],
                [1, 2],
            )
            self.assertEqual(ledger.snapshot()["accepted_rows"], 3)
            self.assertEqual(restored.frontier, 2)
            self.assertEqual(ingestor.sync().frontier, 2)
            self.assertEqual(len(online_rows), 3)
            self.assertEqual(len(intervention_rows), 2)

    def test_bottle_replay_retry_completes_each_row_store_and_credit_once(self):
        contract_digest = "4" * 64
        with tempfile.TemporaryDirectory() as tmp_dir:
            journal = train_rlpd.BottleOnlineReplayJournal(
                tmp_dir,
                contract_digest,
                writer=True,
            )
            journal.append_episode(
                [({"id": 0}, False), ({"id": 1}, True)]
            )
            online_rows = []
            intervention_rows = []
            replay_store = mock.Mock()
            replay_store.insert.side_effect = lambda row: online_rows.append(row["id"])
            intervention_store = mock.Mock()
            failed_once = False

            def insert_intervention(row):
                nonlocal failed_once
                if not failed_once:
                    failed_once = True
                    raise RuntimeError("injected intervention insert failure")
                intervention_rows.append(row["id"])

            intervention_store.insert.side_effect = insert_intervention
            ledger = train_rlpd.AcceptedRowCreditLedger()
            ingestor = train_rlpd.BottleReplayIngestor(
                journal,
                replay_store,
                intervention_store,
                ledger,
            )

            with self.assertRaisesRegex(RuntimeError, "injected intervention"):
                ingestor.initialize()

            self.assertEqual(online_rows, [0, 1])
            self.assertEqual(intervention_rows, [])
            self.assertEqual(ledger.snapshot()["accepted_rows"], 1)

            snapshot = ingestor.initialize()

            self.assertEqual(online_rows, [0, 1])
            self.assertEqual(intervention_rows, [1])
            self.assertEqual(ledger.snapshot()["accepted_rows"], 2)
            self.assertEqual(snapshot.frontier, 1)
            self.assertEqual(ingestor.sync().frontier, 1)
            self.assertEqual(online_rows, [0, 1])
            self.assertEqual(intervention_rows, [1])

    def test_bottle_replay_ingestion_progress_is_constant_space(self):
        contract_digest = "4" * 64
        with tempfile.TemporaryDirectory() as tmp_dir:
            journal = train_rlpd.BottleOnlineReplayJournal(
                tmp_dir,
                contract_digest,
                writer=True,
            )
            journal.append_episode(
                [({"id": row_seq}, row_seq % 7 == 0) for row_seq in range(1_024)]
            )
            replay_store = mock.Mock()
            intervention_store = mock.Mock()
            ledger = train_rlpd.AcceptedRowCreditLedger()
            ingestor = train_rlpd.BottleReplayIngestor(
                journal,
                replay_store,
                intervention_store,
                ledger,
            )

            ingestor.initialize()

            self.assertEqual(replay_store.insert.call_count, 1_024)
            self.assertEqual(intervention_store.insert.call_count, 147)
            self.assertEqual(ledger.snapshot()["accepted_rows"], 1_024)
            self.assertEqual(ingestor._online_inserted_frontier, 1_023)
            self.assertEqual(ingestor._intervention_evaluated_frontier, 1_023)
            self.assertEqual(ingestor._credited_frontier, 1_023)
            self.assertFalse(
                any(isinstance(value, set) for value in vars(ingestor).values())
            )

    def test_bottle_transport_uses_replay_sync_not_agentlace_datastores(self):
        online_store = object()
        intervention_store = object()
        self.assertEqual(
            train_rlpd._actor_datastore_map(
                online_store,
                intervention_store,
                bottle_protocol=True,
            ),
            {},
        )
        self.assertEqual(
            train_rlpd._actor_datastore_map(
                online_store,
                intervention_store,
                bottle_protocol=False,
            ),
            {
                "actor_env": online_store,
                "actor_env_intvn": intervention_store,
            },
        )
        self.assertIn(
            "sync-online-replay",
            train_rlpd._rlpd_trainer_config().request_types,
        )

    def test_bottle_episode_commit_is_wal_first_and_discard_is_noop(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            journal = train_rlpd.BottleOnlineReplayJournal(
                tmp_dir,
                "5" * 64,
                writer=True,
            )

            committed = train_rlpd._commit_bottle_episode_transitions(
                [({"id": 0}, False), ({"id": 1}, True)],
                journal,
            )
            discarded = train_rlpd._commit_bottle_episode_transitions(
                [({"id": 2}, False)],
                journal,
                discard=True,
            )

            self.assertEqual(committed[:2], (2, 1))
            self.assertEqual(committed[2].frontier, 1)
            self.assertEqual(discarded[:2], (0, 0))
            self.assertEqual(discarded[2].frontier, 1)
            self.assertEqual(journal.scan().row_count, 2)

        actor_source = inspect.getsource(train_rlpd.actor)
        self.assertIn("_commit_bottle_episode_transitions(", actor_source)
        self.assertIn("_notify_online_replay(", actor_source)
        self.assertIn("_actor_datastore_map(", actor_source)

    def test_replay_sync_request_is_notification_only_and_idempotent(self):
        contract_digest = "6" * 64
        snapshot = types.SimpleNamespace(
            frontier=4,
            row_count=5,
            chunk_count=2,
            prefix_sha256="7" * 64,
        )
        ingestor = mock.Mock()
        ingestor.sync.return_value = snapshot

        first = train_rlpd._handle_online_replay_sync(
            {"run_contract_sha256": contract_digest},
            run_contract_sha256=contract_digest,
            replay_ingestor=ingestor,
        )
        duplicate = train_rlpd._handle_online_replay_sync(
            {"run_contract_sha256": contract_digest},
            run_contract_sha256=contract_digest,
            replay_ingestor=ingestor,
        )
        mismatch = train_rlpd._handle_online_replay_sync(
            {"run_contract_sha256": "8" * 64},
            run_contract_sha256=contract_digest,
            replay_ingestor=ingestor,
        )

        self.assertTrue(first["success"])
        self.assertTrue(duplicate["success"])
        self.assertEqual(first["payload"]["replay_frontier"], 4)
        self.assertFalse(mismatch["success"])
        self.assertEqual(ingestor.sync.call_count, 2)

    def test_latest_committed_checkpoint_skips_uncommitted_newer(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            run_dir = pathlib.Path(tmp_dir)
            committed = run_dir / "checkpoint_20"
            committed.mkdir()
            (committed / "provenance.json").write_text(
                "{}\n",
                encoding="utf-8",
            )
            (run_dir / "checkpoint_21").mkdir()

            selected = train_rlpd._latest_committed_checkpoint(
                run_dir,
                bottle_protocol=True,
            )

        self.assertEqual(pathlib.Path(selected), committed)

    def test_bottle_checkpoint_save_quarantines_uncommitted_collision(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            run_dir = pathlib.Path(tmp_dir)
            train_rlpd.checkpoints.save_checkpoint(
                run_dir,
                {"step": np.asarray(20, dtype=np.int32)},
                step=20,
                keep=100,
            )
            committed = run_dir / "checkpoint_20"
            (committed / "provenance.json").write_text("{}\n", encoding="utf-8")
            incomplete = run_dir / "checkpoint_21"
            incomplete.mkdir()
            (incomplete / "partial").write_text("recover me\n", encoding="utf-8")
            self.assertEqual(
                pathlib.Path(
                    train_rlpd._latest_committed_checkpoint(
                        run_dir,
                        bottle_protocol=True,
                    )
                ),
                committed,
            )
            save_checkpoint = getattr(
                train_rlpd,
                "_save_bottle_checkpoint",
                train_rlpd.checkpoints.save_checkpoint,
            )

            real_fsync_directory = getattr(
                train_rlpd,
                "_fsync_directory",
                lambda _path: None,
            )
            real_replace = train_rlpd.os.replace
            durability_events = []

            def fsync_directory(path):
                result = real_fsync_directory(path)
                durability_events.append(("fsync", pathlib.Path(path)))
                return result

            def replace(*args, **kwargs):
                result = real_replace(*args, **kwargs)
                durability_events.append(("replace",))
                return result

            with mock.patch.object(
                train_rlpd.checkpoints,
                "save_checkpoint",
                wraps=train_rlpd.checkpoints.save_checkpoint,
            ) as flax_save, mock.patch.object(
                train_rlpd,
                "_fsync_directory",
                side_effect=fsync_directory,
                create=True,
            ), mock.patch.object(
                train_rlpd.os,
                "replace",
                side_effect=replace,
            ):
                try:
                    saved = save_checkpoint(
                        run_dir,
                        {"step": np.asarray(21, dtype=np.int32)},
                        step=21,
                        keep=100,
                    )
                except Exception as exc:  # noqa: BLE001 - RED assertion
                    self.fail(
                        f"uncommitted checkpoint collision was not recoverable: {exc}"
                    )

            saved = pathlib.Path(saved)
            self.assertEqual(saved, run_dir / "checkpoint_21")
            self.assertFalse((saved / "partial").exists())
            quarantine_slots = list(
                (run_dir / "uncommitted_checkpoints").glob("checkpoint_21.*")
            )
            self.assertEqual(len(quarantine_slots), 1)
            quarantined = quarantine_slots[0] / "checkpoint_21"
            self.assertTrue(quarantined.is_dir())
            self.assertEqual(
                (quarantined / "partial").read_text(encoding="utf-8"),
                "recover me\n",
            )
            self.assertIs(flax_save.call_args.kwargs.get("overwrite"), False)
            expected_durability_order = (
                ("fsync", run_dir),
                ("fsync", run_dir / "uncommitted_checkpoints"),
                ("replace",),
                ("fsync", quarantine_slots[0]),
                ("fsync", run_dir),
            )
            self.assertEqual(
                tuple(durability_events[: len(expected_durability_order)]),
                expected_durability_order,
            )
            (saved / "provenance.json").write_text("{}\n", encoding="utf-8")
            self.assertEqual(
                pathlib.Path(
                    train_rlpd._latest_committed_checkpoint(
                        run_dir,
                        bottle_protocol=True,
                    )
                ),
                saved,
            )

    def test_bottle_checkpoint_commit_is_state_then_artifact_then_provenance(self):
        events = []
        retained_digest = "a" * 64
        provenance = {"generation": 1}
        retained_envelope = {"generation": 1}
        with tempfile.TemporaryDirectory() as tmp_dir:
            checkpoint_dir = pathlib.Path(tmp_dir) / "checkpoint_4"

            def save(*_args, **_kwargs):
                events.append("state")
                checkpoint_dir.mkdir()
                return checkpoint_dir

            def write_artifact(path, envelope):
                self.assertEqual(pathlib.Path(path), checkpoint_dir)
                self.assertIs(envelope, retained_envelope)
                events.append("artifact")
                return retained_digest

            def write_marker(path, document):
                self.assertEqual(pathlib.Path(path), checkpoint_dir)
                self.assertEqual(
                    document["retained_policy_sha256"],
                    retained_digest,
                )
                events.append("provenance")

            with mock.patch.object(
                train_rlpd,
                "_save_bottle_checkpoint",
                side_effect=save,
            ), mock.patch.object(
                train_rlpd,
                "write_retained_policy_artifact",
                side_effect=write_artifact,
            ), mock.patch.object(
                train_rlpd,
                "write_checkpoint_provenance",
                side_effect=write_marker,
            ):
                saved = train_rlpd._commit_bottle_checkpoint(
                    tmp_dir,
                    object(),
                    step=4,
                    keep=100,
                    retained_envelope=retained_envelope,
                    provenance=provenance,
                )

            self.assertEqual(pathlib.Path(saved), checkpoint_dir)
            self.assertEqual(events, ["state", "artifact", "provenance"])

            marker = mock.Mock()
            with mock.patch.object(
                train_rlpd,
                "_save_bottle_checkpoint",
                return_value=checkpoint_dir,
            ), mock.patch.object(
                train_rlpd,
                "write_retained_policy_artifact",
                side_effect=OSError("injected artifact fsync failure"),
            ), mock.patch.object(
                train_rlpd,
                "write_checkpoint_provenance",
                marker,
            ):
                with self.assertRaisesRegex(OSError, "artifact fsync failure"):
                    train_rlpd._commit_bottle_checkpoint(
                        tmp_dir,
                        object(),
                        step=4,
                        keep=100,
                        retained_envelope=retained_envelope,
                        provenance=provenance,
                    )
            marker.assert_not_called()

    def test_checkpoint_lifecycle_lease_is_cross_process_and_released(self):
        from experiments.bottle_insertion import run_contract

        self.assertTrue(
            callable(
                getattr(run_contract, "bottle_checkpoint_lifecycle_lease", None)
            ),
            "checkpoint lease must live in the lightweight run-contract module",
        )
        with tempfile.TemporaryDirectory() as tmp_dir:
            root = pathlib.Path(tmp_dir)
            child_script = (
                "import pathlib, sys, time\n"
                "from experiments.bottle_insertion.run_contract import "
                "bottle_checkpoint_lifecycle_lease\n"
                "root = pathlib.Path(sys.argv[1])\n"
                "worker = int(sys.argv[2])\n"
                "(root / f'ready_{worker}').write_text('ready', encoding='utf-8')\n"
                "deadline = time.monotonic() + 10.0\n"
                "while not (root / 'start').exists():\n"
                "    if time.monotonic() >= deadline:\n"
                "        raise TimeoutError('start barrier timed out')\n"
                "    time.sleep(0.01)\n"
                "try:\n"
                "    with bottle_checkpoint_lifecycle_lease(root):\n"
                "        (root / f'result_{worker}').write_text(\n"
                "            'acquired', encoding='utf-8'\n"
                "        )\n"
                "        deadline = time.monotonic() + 10.0\n"
                "        while not (root / 'release').exists():\n"
                "            if time.monotonic() >= deadline:\n"
                "                raise TimeoutError('release barrier timed out')\n"
                "            time.sleep(0.01)\n"
                "except Exception as exc:\n"
                "    (root / f'result_{worker}').write_text(\n"
                "        f'error:{type(exc).__name__}:{exc}', encoding='utf-8'\n"
                "    )\n"
            )
            processes = [
                subprocess.Popen(
                    [sys.executable, "-c", child_script, tmp_dir, str(worker)],
                    stdout=subprocess.PIPE,
                    stderr=subprocess.PIPE,
                    text=True,
                )
                for worker in (0, 1)
            ]
            result_paths = [root / "result_0", root / "result_1"]
            outputs = None
            try:
                deadline = time.monotonic() + 10.0
                while not all(
                    (root / f"ready_{worker}").is_file()
                    for worker in (0, 1)
                ):
                    if time.monotonic() >= deadline:
                        self.fail("checkpoint workers missed the start barrier")
                    time.sleep(0.01)
                (root / "start").touch()

                deadline = time.monotonic() + 10.0
                while True:
                    results = [
                        path.read_text(encoding="utf-8")
                        if path.is_file()
                        else ""
                        for path in result_paths
                    ]
                    if all(results):
                        break
                    if time.monotonic() >= deadline:
                        self.fail("checkpoint workers did not report lease outcomes")
                    time.sleep(0.01)
                self.assertEqual(results.count("acquired"), 1)
                self.assertEqual(
                    sum(
                        result.startswith("error:RuntimeError:")
                        for result in results
                    ),
                    1,
                )
                (root / "release").touch()
                outputs = [process.communicate(timeout=10) for process in processes]
                self.assertEqual([process.returncode for process in processes], [0, 0])
                self.assertTrue(all(stderr == "" for _stdout, stderr in outputs))
            finally:
                (root / "release").touch(exist_ok=True)
                if outputs is None:
                    for process in processes:
                        if process.poll() is None:
                            process.terminate()
                    for process in processes:
                        try:
                            process.communicate(timeout=5)
                        except subprocess.TimeoutExpired:
                            process.kill()
                            process.communicate(timeout=5)

            with run_contract.bottle_checkpoint_lifecycle_lease(root):
                pass

        self.assertIs(
            train_rlpd._checkpoint_lifecycle_lease,
            run_contract.bottle_checkpoint_lifecycle_lease,
        )

        self.assertIn(
            "@_with_checkpoint_lifecycle_lease",
            inspect.getsource(train_rlpd.main),
        )
        self.assertIn(
            "with _checkpoint_lifecycle_lease(run_dir):",
            inspect.getsource(train_rlpd._commit_bottle_checkpoint),
        )

    def test_checkpoint_lease_survives_archive_and_recreated_run_path(self):
        from experiments.bottle_insertion.run_contract import (
            bottle_checkpoint_lifecycle_lease,
        )

        child_script = (
            "import pathlib, sys\n"
            "from experiments.bottle_insertion.run_contract import "
            "bottle_checkpoint_lifecycle_lease\n"
            "try:\n"
            "    with bottle_checkpoint_lifecycle_lease(pathlib.Path(sys.argv[1])):\n"
            "        result = 'acquired'\n"
            "except RuntimeError:\n"
            "    result = 'blocked'\n"
            "print(result)\n"
        )

        def run_contender(run_dir):
            return subprocess.run(
                [sys.executable, "-c", child_script, os.fspath(run_dir)],
                capture_output=True,
                text=True,
                timeout=10,
                check=False,
            )

        with tempfile.TemporaryDirectory() as tmp_dir:
            run_dir = pathlib.Path(tmp_dir) / "bottle_run"
            (run_dir / "checkpoint_1").mkdir(parents=True)

            with bottle_checkpoint_lifecycle_lease(run_dir):
                archived = pathlib.Path(
                    train_rlpd._archive_checkpoint_run(
                        run_dir,
                        timestamp="20260818_120000",
                    )
                )
                run_dir.mkdir()
                with bottle_checkpoint_lifecycle_lease(run_dir):
                    blocked = run_contender(run_dir)

                self.assertTrue(archived.is_dir())
                self.assertEqual(blocked.returncode, 0, blocked.stderr)
                self.assertEqual(blocked.stdout.strip(), "blocked")
                self.assertEqual(blocked.stderr, "")

            acquired = run_contender(run_dir)

        self.assertEqual(acquired.returncode, 0, acquired.stderr)
        self.assertEqual(acquired.stdout.strip(), "acquired")
        self.assertEqual(acquired.stderr, "")

    def test_bottle_actor_skips_local_checkpoint_lifecycle(self):
        startup_checkpoint_for_role = getattr(
            train_rlpd,
            "_startup_checkpoint_for_role",
            None,
        )
        self.assertTrue(
            callable(startup_checkpoint_for_role),
            "startup checkpoint selection must be explicit for Bottle Actors",
        )
        sentinel = "/synthetic/checkpoint_7"
        with mock.patch.object(
            train_rlpd,
            "_latest_committed_checkpoint",
            return_value=sentinel,
        ) as latest_checkpoint:
            selected = startup_checkpoint_for_role(
                "/synthetic/run",
                bottle_protocol=True,
                actor=True,
            )

        self.assertIsNone(selected)
        latest_checkpoint.assert_not_called()

        for bottle_protocol, actor in ((True, False), (False, True)):
            with self.subTest(
                bottle_protocol=bottle_protocol,
                actor=actor,
            ), mock.patch.object(
                train_rlpd,
                "_latest_committed_checkpoint",
                return_value=sentinel,
            ) as latest_checkpoint:
                selected = startup_checkpoint_for_role(
                    "/synthetic/run",
                    bottle_protocol=bottle_protocol,
                    actor=actor,
                )

            self.assertEqual(selected, sentinel)
            latest_checkpoint.assert_called_once_with(
                "/synthetic/run",
                bottle_protocol=bottle_protocol,
            )

        self.assertIn(
            "_startup_checkpoint_for_role(",
            inspect.getsource(train_rlpd.main),
        )

    def test_runtime_role_flags_fail_closed_before_lifecycle_side_effects(self):
        runtime_role = getattr(train_rlpd, "_runtime_role", None)
        self.assertTrue(
            callable(runtime_role),
            "runtime role validation must be a pure explicit contract",
        )
        self.assertEqual(runtime_role(True, False), "learner")
        self.assertEqual(runtime_role(False, True), "actor")
        for learner, actor in ((False, False), (True, True)):
            with self.subTest(learner=learner, actor=actor):
                with self.assertRaisesRegex(ValueError, "exactly one"):
                    runtime_role(learner, actor)

                flags = types.SimpleNamespace(learner=learner, actor=actor)
                lifecycle_lease = mock.Mock()
                latest_checkpoint = mock.Mock()
                choose_checkpoint = mock.Mock()
                archive_checkpoint = mock.Mock()
                create_contract = mock.Mock()
                report_device = mock.Mock()
                config_mapping = mock.MagicMock()
                with mock.patch.object(
                    train_rlpd,
                    "FLAGS",
                    flags,
                ), mock.patch.object(
                    train_rlpd,
                    "_checkpoint_lifecycle_lease",
                    lifecycle_lease,
                ), mock.patch.object(
                    train_rlpd,
                    "_latest_committed_checkpoint",
                    latest_checkpoint,
                ), mock.patch.object(
                    train_rlpd,
                    "_choose_checkpoint_action",
                    choose_checkpoint,
                ), mock.patch.object(
                    train_rlpd,
                    "_archive_checkpoint_run",
                    archive_checkpoint,
                ), mock.patch.object(
                    train_rlpd,
                    "create_or_validate_run_contract",
                    create_contract,
                ), mock.patch.object(
                    train_rlpd,
                    "_report_runtime_device",
                    report_device,
                ), mock.patch.object(
                    train_rlpd,
                    "CONFIG_MAPPING",
                    config_mapping,
                ):
                    with self.assertRaisesRegex(ValueError, "exactly one"):
                        train_rlpd.main(None)

                lifecycle_lease.assert_not_called()
                latest_checkpoint.assert_not_called()
                choose_checkpoint.assert_not_called()
                archive_checkpoint.assert_not_called()
                create_contract.assert_not_called()
                report_device.assert_not_called()
                config_mapping.__getitem__.assert_not_called()

    def test_bottle_learner_wires_journal_before_server_and_checkpoint_marker(self):
        source = inspect.getsource(train_rlpd.learner)
        self.assertLess(
            source.index("replay_ingestor.initialize("),
            source.index("server.start(threaded=True)"),
        )
        self.assertLess(
            source.index("_initialize_policy_publication("),
            source.index("server = TrainerServer("),
        )
        self.assertLess(
            source.index("_initialize_policy_publication("),
            source.index("server.start(threaded=True)"),
        )
        self.assertIn("_handle_online_replay_sync(", source)
        self.assertIn("replay_ingestor.provenance_fields()", source)
        self.assertIn("with replay_ingestor.locked():", source)
        self.assertIn(
            "_restore_legacy_actor_buffers(bottle_protocol)",
            inspect.getsource(train_rlpd.main),
        )
        main_source = inspect.getsource(train_rlpd.main)
        self.assertLess(
            main_source.index(".validate_checkpoint_prefix("),
            main_source.index("_restore_validated_checkpoint("),
        )

    def test_nonzero_demo_warmup_is_exact_then_syncs_gates_and_publishes(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
        )

        events = []
        exact_params = {"updates": 0}

        class FakeAgent:
            def __init__(self):
                self.state = types.SimpleNamespace(params=exact_params)

            def update_demo_bc(self, batch):
                events.append(("warmup", batch))
                exact_params["updates"] += 1
                return self, {"loss": batch}

            def sync_target_networks(self):
                events.append(("sync", exact_params["updates"]))
                return self

        def evaluate(params, heldout_paths):
            self.assertIs(params, exact_params)
            events.append(("gate", params["updates"], heldout_paths))
            return {"passed": True}

        controller = PublicationController(
            "4" * 64,
            PolicyGate(
                evaluate,
                probe_paths=("gate.pkl",),
                probe_fingerprint="5" * 64,
            ),
        )
        publications = []

        agent, completed, gate_result = train_rlpd._initialize_policy_publication(
            FakeAgent(),
            offline_demo_iterator=iter(("a", "b", "c")),
            configured_warmup_steps=3,
            checkpoint_provenance=None,
            publication_controller=controller,
            publish_network=lambda envelope: (
                events.append(("publish", envelope["generation"])),
                publications.append(envelope),
            ),
            block_until_ready=lambda candidate: (
                events.append(("block", exact_params["updates"])),
                candidate,
            )[1],
        )

        self.assertIs(agent.state.params, exact_params)
        self.assertEqual(completed, 3)
        self.assertTrue(gate_result.passed)
        self.assertEqual(
            [event[0] for event in events],
            ["warmup", "warmup", "warmup", "sync", "block", "gate", "publish"],
        )
        self.assertIs(publications[0]["params"], exact_params)

    def test_resume_skips_warmup_and_gates_exact_restored_params_before_publish(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
        )

        events = []
        restored_params = {"restored": np.asarray([1.0], dtype=np.float32)}

        class FakeAgent:
            state = types.SimpleNamespace(params=restored_params)

            def update_demo_bc(self, _batch):
                raise AssertionError("resume must not rerun Demo warmup")

            def sync_target_networks(self):
                raise AssertionError("resume must not resync warmup targets")

        def evaluate(params, _paths):
            self.assertIs(params, restored_params)
            events.append("gate")
            return {"passed": True, "metric": 1.0}

        gate = PolicyGate(
            evaluate,
            probe_paths=("gate.pkl",),
            probe_fingerprint="6" * 64,
        )
        prior_result = gate.evaluate(restored_params)
        events.clear()
        controller = PublicationController("7" * 64, gate, generation=7)
        publications = []

        _, completed, result = train_rlpd._initialize_policy_publication(
            FakeAgent(),
            offline_demo_iterator=None,
            configured_warmup_steps=3,
            checkpoint_provenance={
                "completed_demo_warmup_steps": 3,
                "gate_result": "PASS",
                "gate_report_sha256": prior_result.report_sha256,
                "generation": 7,
            },
            publication_controller=controller,
            publish_network=lambda envelope: (
                events.append("publish"), publications.append(envelope)
            ),
            block_until_ready=lambda candidate: (
                events.append("block"), candidate
            )[1],
        )

        self.assertTrue(result.passed)
        self.assertEqual(completed, 3)
        self.assertEqual(events, ["block", "gate", "publish"])
        self.assertEqual(publications[0]["generation"], 7)
        self.assertIs(publications[0]["params"], restored_params)

    def test_resume_rejects_restored_parameter_provenance_mismatch(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
            parameter_sha256,
        )

        expected_params = {"weights": np.asarray([1.0], dtype=np.float32)}
        restored_params = {"weights": np.asarray([2.0], dtype=np.float32)}
        gate = PolicyGate(
            lambda _params, _paths: {"passed": True},
            probe_paths=("gate.pkl",),
            probe_fingerprint="6" * 64,
        )
        expected_report = gate.evaluate(expected_params)
        controller = PublicationController("7" * 64, gate, generation=7)
        publications = []
        agent = types.SimpleNamespace(
            state=types.SimpleNamespace(params=restored_params)
        )

        with self.assertRaisesRegex(ValueError, "restored parameter.*mismatch"):
            train_rlpd._initialize_policy_publication(
                agent,
                offline_demo_iterator=None,
                configured_warmup_steps=3,
                checkpoint_provenance={
                    "completed_demo_warmup_steps": 3,
                    "gate_result": "PASS",
                    "gate_report_sha256": expected_report.report_sha256,
                    "policy_params_sha256": parameter_sha256(expected_params),
                    "generation": 7,
                },
                publication_controller=controller,
                publish_network=publications.append,
                block_until_ready=lambda candidate: candidate,
            )

        self.assertEqual(publications, [])
        self.assertIsNone(controller.last_accepted_envelope)

    def test_resume_rejects_tampered_nonparameter_train_state(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
            parameter_sha256,
        )

        params = {"weights": np.asarray([2.0], dtype=np.float32)}
        original_state = types.SimpleNamespace(
            params=params,
            target_params={"weights": np.asarray([2.5], dtype=np.float32)},
            opt_states={"actor": {"count": np.asarray(3, dtype=np.int32)}},
            rng=np.asarray([4, 5], dtype=np.uint32),
            step=np.asarray(6, dtype=np.int32),
            epsilon=np.asarray(0.1, dtype=np.float32),
        )
        tampered_state = types.SimpleNamespace(
            **{
                **vars(original_state),
                "target_params": {
                    "weights": np.asarray([9.0], dtype=np.float32)
                },
            }
        )
        gate = PolicyGate(
            lambda _params, _paths: {"passed": True},
            probe_paths=("gate.pkl",),
            probe_fingerprint="6" * 64,
        )
        expected_report = gate.evaluate(params)
        controller = PublicationController("7" * 64, gate, generation=7)
        publications = []

        with self.assertRaisesRegex(ValueError, "train.state hash mismatch"):
            train_rlpd._initialize_policy_publication(
                types.SimpleNamespace(state=tampered_state),
                offline_demo_iterator=None,
                configured_warmup_steps=3,
                checkpoint_provenance={
                    "completed_demo_warmup_steps": 3,
                    "gate_result": "PASS",
                    "gate_report_sha256": expected_report.report_sha256,
                    "policy_params_sha256": parameter_sha256(params),
                    "train_state_sha256": train_rlpd._dynamic_train_state_sha256(
                        original_state
                    ),
                    "generation": 7,
                },
                publication_controller=controller,
                publish_network=publications.append,
                block_until_ready=lambda candidate: candidate,
            )

        self.assertEqual(publications, [])
        self.assertIsNone(controller.last_accepted_envelope)

    def test_restore_integrity_mismatches_abort_before_server_construction(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            parameter_sha256,
        )

        run_digest = "7" * 64
        params = {"weights": np.asarray([2.0], dtype=np.float32)}
        original_state = types.SimpleNamespace(
            params=params,
            target_params={"weights": np.asarray([2.5], dtype=np.float32)},
            opt_states={"actor": {"count": np.asarray(3, dtype=np.int32)}},
            rng=np.asarray([4, 5], dtype=np.uint32),
            step=np.asarray(6, dtype=np.int32),
            epsilon=np.asarray(0.1, dtype=np.float32),
        )
        tampered_state = types.SimpleNamespace(
            **{
                **vars(original_state),
                "target_params": {
                    "weights": np.asarray([9.0], dtype=np.float32)
                },
            }
        )

        def evaluator(_params, _paths):
            return {"passed": True, "metric": 1.0}

        gate = PolicyGate(
            evaluator,
            probe_paths=("gate.pkl",),
            probe_fingerprint="6" * 64,
        )
        passing_report = gate.evaluate(params)
        retained_envelope = {
            "params": params,
            "run_contract_sha256": run_digest,
            "generation": 7,
            "gate_passed": True,
            "gate_report_sha256": passing_report.report_sha256,
            "gate_report": passing_report.report,
            "params_sha256": parameter_sha256(params),
        }
        base_provenance = {
            "run_contract_sha256": run_digest,
            "accepted_rows": 1,
            "actor_updates_completed": 0,
            "critic_updates_completed": 0,
            "outer_updates_completed": 0,
            "completed_demo_warmup_steps": 3,
            "gate_result": "PASS",
            "gate_report_sha256": passing_report.report_sha256,
            "policy_params_sha256": parameter_sha256(params),
            "train_state_sha256": train_rlpd._dynamic_train_state_sha256(
                original_state
            ),
            "generation": 7,
        }

        class StubReplayIngestor:
            def __init__(self, *_args):
                pass

            def initialize(self, _provenance):
                return None

        cases = (
            (
                "parameter",
                {"policy_params_sha256": parameter_sha256({"weights": [1.0]})},
                original_state,
                "mismatch",
            ),
            (
                "gate_report",
                {"gate_report_sha256": "0" * 64},
                original_state,
                "mismatch",
            ),
            (
                "gate_status",
                {"gate_result": "FAIL"},
                original_state,
                "restored gate result status mismatch",
            ),
            (
                "train_state",
                {},
                tampered_state,
                "restored train-state hash mismatch",
            ),
        )
        for name, mutation, restored_state, expected_error in cases:
            with self.subTest(name=name), tempfile.TemporaryDirectory() as tmp_dir:
                checkpoint_dir = pathlib.Path(tmp_dir) / "checkpoint_0"
                checkpoint_dir.mkdir()
                retained_policy_sha256 = (
                    train_rlpd.write_retained_policy_artifact(
                        checkpoint_dir,
                        retained_envelope,
                    )
                )
                server_factory = mock.Mock(
                    side_effect=AssertionError(
                        "TrainerServer constructed before restore validation"
                    )
                )
                with mock.patch.object(
                    train_rlpd,
                    "config",
                    types.SimpleNamespace(
                        actor_updates_per_online_row=4,
                        critic_updates_per_online_row=8,
                        demo_warmup_steps=3,
                    ),
                    create=True,
                ), mock.patch.object(
                    train_rlpd,
                    "FLAGS",
                    types.SimpleNamespace(checkpoint_path=tmp_dir),
                ), mock.patch.object(
                    train_rlpd,
                    "BottleReplayIngestor",
                    StubReplayIngestor,
                ), mock.patch.object(
                    train_rlpd,
                    "TrainerServer",
                    server_factory,
                ):
                    with self.assertRaisesRegex(ValueError, expected_error):
                        train_rlpd.learner(
                            None,
                            types.SimpleNamespace(state=restored_state),
                            object(),
                            demo_buffer=object(),
                            latest_checkpoint=checkpoint_dir,
                            checkpoint_provenance={
                                **base_provenance,
                                "retained_policy_sha256": (
                                    retained_policy_sha256
                                ),
                                **mutation,
                            },
                            run_contract_sha256=run_digest,
                            policy_gate_paths=("gate.pkl",),
                            probe_fingerprint="6" * 64,
                            policy_gate_evaluator=evaluator,
                        )
                server_factory.assert_not_called()

    def test_exact_restored_gate_fail_starts_server_without_publication(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            parameter_sha256,
        )

        class ServerStarted(RuntimeError):
            pass

        events = []

        class StubReplayIngestor:
            def __init__(self, *_args):
                pass

            def initialize(self, _provenance):
                events.append("replay_initialized")

        class StubServer:
            def __init__(self, *_args, **_kwargs):
                events.append("server_constructed")

            def start(self, *, threaded):
                events.append(("server_started", threaded))
                raise ServerStarted

            def publish_network(self, _envelope):
                events.append("published")

        run_digest = "7" * 64
        params = {"weights": np.asarray([2.0], dtype=np.float32)}

        def evaluator(_params, _paths):
            return {
                "passed": False,
                "reason": "heldout_failure",
            }

        gate_report = PolicyGate(
            evaluator,
            probe_paths=("gate.pkl",),
            probe_fingerprint="6" * 64,
        ).evaluate(params)
        with tempfile.TemporaryDirectory() as tmp_dir, mock.patch.object(
            train_rlpd,
            "config",
            types.SimpleNamespace(
                actor_updates_per_online_row=4,
                critic_updates_per_online_row=8,
                demo_warmup_steps=3,
            ),
            create=True,
        ), mock.patch.object(
            train_rlpd,
            "FLAGS",
            types.SimpleNamespace(checkpoint_path=tmp_dir),
        ), mock.patch.object(
            train_rlpd,
            "BottleReplayIngestor",
            StubReplayIngestor,
        ), mock.patch.object(
            train_rlpd,
            "TrainerServer",
            StubServer,
        ):
            checkpoint_dir = pathlib.Path(tmp_dir) / "checkpoint_0"
            checkpoint_dir.mkdir()
            with self.assertRaises(ServerStarted):
                train_rlpd.learner(
                    None,
                    types.SimpleNamespace(
                        state=types.SimpleNamespace(params=params)
                    ),
                    object(),
                    demo_buffer=object(),
                    latest_checkpoint=checkpoint_dir,
                    checkpoint_provenance={
                        "accepted_rows": 1,
                        "actor_updates_completed": 0,
                        "critic_updates_completed": 0,
                        "outer_updates_completed": 0,
                        "completed_demo_warmup_steps": 3,
                        "gate_result": "FAIL",
                        "gate_report_sha256": gate_report.report_sha256,
                        "policy_params_sha256": parameter_sha256(params),
                        "generation": 0,
                        "retained_policy_sha256": None,
                    },
                    run_contract_sha256=run_digest,
                    policy_gate_paths=("gate.pkl",),
                    probe_fingerprint="6" * 64,
                    policy_gate_evaluator=evaluator,
                )

        self.assertEqual(
            events,
            [
                "replay_initialized",
                "server_constructed",
                ("server_started", True),
            ],
        )

    def test_fail_checkpoint_restart_retains_generation_seven_for_late_actor(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyEnvelopeReceiver,
            PolicyGate,
            PublicationController,
            parameter_sha256,
        )
        from experiments.bottle_insertion.run_contract import (
            load_checkpoint_provenance,
            write_checkpoint_provenance,
            write_retained_policy_artifact,
        )

        class ServerStarted(RuntimeError):
            pass

        run_digest = "7" * 64
        pass_params = {"weights": np.asarray([7.0], dtype=np.float32)}
        fail_params = {"weights": np.asarray([8.0], dtype=np.float32)}

        def evaluator(params, _paths):
            value = float(np.asarray(params["weights"])[0])
            return {
                "passed": value != 8.0,
                "candidate": value,
            }

        gate = PolicyGate(
            evaluator,
            probe_paths=("gate.pkl",),
            probe_fingerprint="6" * 64,
        )
        controller = PublicationController(run_digest, gate, generation=6)
        self.assertTrue(controller.consider(pass_params).passed)
        self.assertEqual(controller.generation, 7)
        failed_result = controller.consider(fail_params)
        self.assertFalse(failed_result.passed)
        self.assertEqual(
            controller.last_accepted_envelope["generation"],
            7,
        )

        current_state = types.SimpleNamespace(
            params=fail_params,
            target_params={"weights": np.asarray([8.5], dtype=np.float32)},
            opt_states={"actor": {"count": np.asarray(3, dtype=np.int32)}},
            rng=np.asarray([4, 5], dtype=np.uint32),
            step=np.asarray(6, dtype=np.int32),
            epsilon=np.asarray(0.1, dtype=np.float32),
        )
        events = []

        class StubReplayIngestor:
            def __init__(self, *_args):
                pass

            def initialize(self, _provenance):
                events.append("replay_initialized")

        class StubServer:
            instances = []

            def __init__(self, *_args, request_callback, **_kwargs):
                self.request_callback = request_callback
                self.published = []
                self.response = None
                self.__class__.instances.append(self)
                events.append("server_constructed")

            def start(self, *, threaded):
                events.append(("server_started", threaded))
                self.response = self.request_callback(
                    "request-network",
                    {"run_contract_sha256": run_digest},
                )
                raise ServerStarted

            def publish_network(self, envelope):
                self.published.append(envelope)

        with tempfile.TemporaryDirectory() as tmp_dir:
            checkpoint_dir = pathlib.Path(tmp_dir) / "checkpoint_0"
            checkpoint_dir.mkdir()
            retained_sha256 = write_retained_policy_artifact(
                checkpoint_dir,
                controller.last_accepted_envelope,
            )
            provenance = {
                "run_contract_sha256": run_digest,
                "configured_demo_warmup_steps": 3,
                "completed_demo_warmup_steps": 3,
                "accepted_rows": 1,
                "actor_updates_completed": 0,
                "critic_updates_completed": 0,
                "outer_updates_completed": 0,
                "gate_result": "FAIL",
                "gate_report_sha256": failed_result.report_sha256,
                "policy_params_sha256": parameter_sha256(fail_params),
                "train_state_sha256": train_rlpd._dynamic_train_state_sha256(
                    current_state
                ),
                "generation": 7,
                "retained_policy_sha256": retained_sha256,
                "online_replay_protocol": "bottle-online-replay-v1",
                "replay_frontier": 0,
                "replay_row_count": 1,
                "replay_chunk_count": 1,
                "replay_prefix_sha256": "d" * 64,
            }
            write_checkpoint_provenance(checkpoint_dir, provenance)
            restored_provenance = load_checkpoint_provenance(
                checkpoint_dir,
                expected_contract_sha256=run_digest,
                expected_configured_warmup_steps=3,
            )

            with mock.patch.object(
                train_rlpd,
                "config",
                types.SimpleNamespace(
                    actor_updates_per_online_row=4,
                    critic_updates_per_online_row=8,
                    demo_warmup_steps=3,
                ),
                create=True,
            ), mock.patch.object(
                train_rlpd,
                "FLAGS",
                types.SimpleNamespace(checkpoint_path=tmp_dir),
            ), mock.patch.object(
                train_rlpd,
                "BottleReplayIngestor",
                StubReplayIngestor,
            ), mock.patch.object(
                train_rlpd,
                "TrainerServer",
                StubServer,
            ):
                with self.assertRaises(ServerStarted):
                    train_rlpd.learner(
                        None,
                        types.SimpleNamespace(state=current_state),
                        object(),
                        demo_buffer=object(),
                        latest_checkpoint=checkpoint_dir,
                        checkpoint_provenance=restored_provenance,
                        run_contract_sha256=run_digest,
                        policy_gate_paths=("gate.pkl",),
                        probe_fingerprint="6" * 64,
                        policy_gate_evaluator=evaluator,
                    )

            server = StubServer.instances[-1]
            self.assertTrue(server.response["success"])
            self.assertEqual(server.response["payload"]["generation"], 7)
            self.assertEqual(len(server.published), 1)
            np.testing.assert_array_equal(
                server.published[0]["params"]["weights"],
                pass_params["weights"],
            )

            applied = []
            ready = threading.Event()
            receiver = PolicyEnvelopeReceiver(
                run_digest,
                applied.append,
                ready,
            )
            self.assertTrue(receiver.receive(server.response["payload"]))
            self.assertFalse(ready.is_set())
            self.assertEqual(receiver.current_generation(), 0)
            self.assertEqual(receiver.pending_generation(), 7)
            self.assertEqual(applied, [])
            self.assertTrue(receiver.activate_pending())
            self.assertTrue(ready.is_set())
            self.assertEqual(receiver.current_generation(), 7)
            np.testing.assert_array_equal(
                applied[0]["weights"],
                pass_params["weights"],
            )
            self.assertFalse(
                np.array_equal(applied[0]["weights"], fail_params["weights"])
            )

        restored = PublicationController(run_digest, gate, generation=7)
        restored.seed_retained(
            controller.last_accepted_envelope,
            expected_generation=7,
        )
        self.assertFalse(restored.consider(fail_params).passed)
        self.assertTrue(
            restored.consider(
                {"weights": np.asarray([9.0], dtype=np.float32)}
            ).passed
        )
        self.assertEqual(restored.generation, 8)

    def test_retained_policy_artifact_corruption_fails_closed(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
        )
        from experiments.bottle_insertion.run_contract import (
            load_retained_policy_artifact,
            write_retained_policy_artifact,
        )

        run_digest = "7" * 64
        params = {"weights": np.asarray([1.0], dtype=np.float32)}
        gate = PolicyGate(
            lambda _params, _paths: {"passed": True},
            probe_paths=("gate.pkl",),
            probe_fingerprint="6" * 64,
        )
        controller = PublicationController(run_digest, gate)
        result = controller.consider(params)
        self.assertTrue(result.passed)

        with tempfile.TemporaryDirectory() as tmp_dir:
            root = pathlib.Path(tmp_dir)
            checkpoint_dir = root / "checkpoint_1"
            checkpoint_dir.mkdir()
            artifact_sha256 = write_retained_policy_artifact(
                checkpoint_dir,
                controller.last_accepted_envelope,
            )
            provenance = {
                "run_contract_sha256": run_digest,
                "generation": 1,
                "retained_policy_sha256": artifact_sha256,
                "gate_result": "PASS",
                "gate_report_sha256": result.report_sha256,
                "policy_params_sha256": result.report["params_sha256"],
            }
            loaded = load_retained_policy_artifact(
                checkpoint_dir,
                provenance,
                params_template=params,
            )
            np.testing.assert_array_equal(
                loaded["params"]["weights"],
                params["weights"],
            )

            artifact_path = checkpoint_dir / "retained_policy.msgpack"
            original = artifact_path.read_bytes()
            artifact_path.write_bytes(original[:-1] + bytes([original[-1] ^ 1]))
            with self.assertRaisesRegex(ValueError, "SHA256 mismatch"):
                load_retained_policy_artifact(
                    checkpoint_dir,
                    provenance,
                    params_template=params,
                )

            missing_dir = root / "checkpoint_2"
            missing_dir.mkdir()
            with self.assertRaisesRegex(ValueError, "missing retained policy"):
                load_retained_policy_artifact(
                    missing_dir,
                    provenance,
                    params_template=params,
                )

            absent_dir = root / "checkpoint_0"
            absent_dir.mkdir()
            absent = {
                "run_contract_sha256": run_digest,
                "generation": 0,
                "retained_policy_sha256": None,
                "gate_result": "FAIL",
            }
            self.assertIsNone(
                load_retained_policy_artifact(
                    absent_dir,
                    absent,
                    params_template=params,
                )
            )
            (absent_dir / "retained_policy.msgpack").write_bytes(b"unbound")
            with self.assertRaisesRegex(ValueError, "unbound retained policy"):
                load_retained_policy_artifact(
                    absent_dir,
                    absent,
                    params_template=params,
                )

        rejecting_gate = PolicyGate(
            lambda _params, _paths: {"passed": False},
            probe_paths=("gate.pkl",),
            probe_fingerprint="6" * 64,
        )
        rejecting_controller = PublicationController(
            run_digest,
            rejecting_gate,
            generation=1,
        )
        with self.assertRaisesRegex(ValueError, "reproduce.*prior PASS"):
            rejecting_controller.seed_retained(
                controller.last_accepted_envelope,
                expected_generation=1,
            )

    def test_resume_generation_stays_monotonic_after_gate_failure(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
        )

        provenance = {
            "generation": 7,
            "gate_result": "PASS",
        }
        generation_floor = train_rlpd._restored_policy_generation(provenance)
        gate = PolicyGate(
            lambda _params, _paths: {"passed": True},
            probe_paths=("gate.pkl",),
            probe_fingerprint="resume-probe-v1",
        )

        verified = PublicationController("7" * 64, gate, generation=generation_floor)
        restored_params = {"weights": [7.0]}
        restored_report = gate.evaluate(restored_params)
        self.assertTrue(
            verified.consider(
                restored_params,
                expected_generation=7,
                expected_gate_hash=restored_report.report_sha256,
            ).passed
        )
        self.assertEqual(verified.last_accepted_envelope["generation"], 7)

        failed = PublicationController("7" * 64, gate, generation=generation_floor)
        self.assertFalse(
            failed.consider(
                restored_params,
                expected_generation=7,
                expected_gate_hash="0" * 64,
            ).passed
        )
        self.assertEqual(failed.generation, 7)
        self.assertTrue(failed.consider({"weights": [8.0]}).passed)
        self.assertEqual(failed.last_accepted_envelope["generation"], 8)

        skipped = PublicationController("7" * 64, gate, generation=7)
        skipped_params = {"weights": [9.0]}
        skipped_report = gate.evaluate(skipped_params)
        self.assertFalse(
            skipped.consider(
                skipped_params,
                expected_generation=8,
                expected_gate_hash=skipped_report.report_sha256,
            ).passed
        )
        self.assertEqual(skipped.generation, 7)

        self.assertRegex(
            inspect.getsource(train_rlpd.learner),
            r"_restored_policy_generation\(\s*checkpoint_provenance\s*\)",
        )

    def test_zero_warmup_does_not_bootstrap_sync_gate_or_publish_random_init(self):
        from experiments.bottle_insertion.policy_gate import (
            PolicyGate,
            PublicationController,
        )

        class FakeAgent:
            state = types.SimpleNamespace(params={"random": True})

            def update_demo_bc(self, _batch):
                raise AssertionError("zero warmup called update_demo_bc")

            def sync_target_networks(self):
                raise AssertionError("zero warmup called sync_target_networks")

        controller = PublicationController(
            "8" * 64,
            PolicyGate(
                lambda _params, _paths: (_ for _ in ()).throw(
                    AssertionError("random initialization reached the gate")
                ),
                probe_paths=("gate.pkl",),
                probe_fingerprint="9" * 64,
            ),
        )
        publications = []

        _, completed, result = train_rlpd._initialize_policy_publication(
            FakeAgent(),
            offline_demo_iterator=None,
            configured_warmup_steps=0,
            checkpoint_provenance=None,
            publication_controller=controller,
            publish_network=publications.append,
        )

        self.assertEqual(completed, 0)
        self.assertIsNone(result)
        self.assertEqual(publications, [])
        self.assertIsNone(controller.last_accepted_envelope)

    def test_normal_online_outer_update_is_pure_sac_without_demo_mask_or_bootstrap(self):
        calls = []

        class FakeAgent:
            def update(self, batch, *, networks_to_update):
                self.assert_batch(batch)
                calls.append((batch, networks_to_update))
                return self, {"call": len(calls)}

            @staticmethod
            def assert_batch(batch):
                if "demo_mask" in batch:
                    raise AssertionError("normal SAC update received demo_mask")

            def update_demo_bc(self, _batch):
                raise AssertionError("normal SAC update called Demo bootstrap")

        def combine(online, demo, *, axis):
            self.assertEqual(axis, 0)
            return {"online": online["id"], "demo": demo["id"]}

        agent, info = train_rlpd._pure_sac_outer_update(
            FakeAgent(),
            iter(({"id": "online-critic"}, {"id": "online-actor"})),
            iter(({"id": "demo-critic"}, {"id": "demo-actor"})),
            critic_networks=frozenset({"critic"}),
            actor_networks=frozenset({"critic", "actor", "temperature"}),
            concat_fn=combine,
        )

        self.assertIsInstance(agent, FakeAgent)
        self.assertEqual(info, {"call": 2})
        self.assertEqual(len(calls), 2)
        self.assertEqual(calls[0][0]["online"], "online-critic")
        self.assertEqual(calls[1][0]["demo"], "demo-actor")

    def test_failed_optimizer_update_rolls_back_inflight_credit(self):
        ledger = train_rlpd.AcceptedRowCreditLedger()
        ledger.data_callback("actor_env", {"data": [{}]})
        before = ledger.snapshot()

        class FailingAgent:
            calls = 0

            def update(self, _batch, *, networks_to_update):
                del networks_to_update
                self.calls += 1
                if self.calls == 2:
                    raise RuntimeError("injected optimizer failure")
                return self, {}

        with self.assertRaisesRegex(RuntimeError, "injected optimizer failure"):
            train_rlpd._credited_pure_sac_outer_update(
                FailingAgent(),
                iter(({}, {})),
                iter(({}, {})),
                ledger=ledger,
                critic_networks=frozenset({"critic"}),
                actor_networks=frozenset({"critic", "actor"}),
                concat_fn=lambda online, demo, axis: {
                    "online": online,
                    "demo": demo,
                    "axis": axis,
                },
                wait_timeout=0,
            )

        self.assertEqual(ledger.snapshot(), before)
        self.assertTrue(ledger.try_reserve_outer_update())
        ledger.rollback_outer_update()

    def test_deferred_optimizer_failure_rolls_back_credit_before_commit(self):
        ledger = train_rlpd.AcceptedRowCreditLedger()
        ledger.data_callback("actor_env", {"data": [{}]})
        before = ledger.snapshot()

        class DeferredAgent:
            def update(self, _batch, *, networks_to_update):
                del networks_to_update
                return self, {}

        agent = DeferredAgent()
        readiness_candidates = []

        def fail_when_synchronized(candidate):
            readiness_candidates.append(candidate)
            raise RuntimeError("injected deferred device failure")

        with self.assertRaisesRegex(
            RuntimeError,
            "injected deferred device failure",
        ):
            train_rlpd._credited_pure_sac_outer_update(
                agent,
                iter(({}, {})),
                iter(({}, {})),
                ledger=ledger,
                critic_networks=frozenset({"critic"}),
                actor_networks=frozenset({"critic", "actor"}),
                concat_fn=lambda online, demo, axis: {
                    "online": online,
                    "demo": demo,
                    "axis": axis,
                },
                wait_timeout=0,
                block_until_ready=fail_when_synchronized,
            )

        self.assertEqual(readiness_candidates, [agent])
        self.assertEqual(ledger.snapshot(), before)
        self.assertTrue(ledger.try_reserve_outer_update())
        ledger.rollback_outer_update()

    def test_episode_boundary_calls_real_robot_stop_barrier(self):
        class HardwareEnv:
            def __init__(self):
                self.unwrapped = self
                self.reasons = []

            def stop_episode_motion(self, *, reason):
                self.reasons.append(reason)
                return True

        env = HardwareEnv()

        stopped = train_rlpd._stop_episode_motion(env, "manual_success")

        self.assertTrue(stopped)
        self.assertEqual(env.reasons, ["manual_success"])

    def test_episode_boundary_without_hardware_stop_is_a_noop(self):
        self.assertFalse(
            train_rlpd._stop_episode_motion(object(), "reward_success")
        )

    def test_episode_boundary_rejects_failed_stop_barrier(self):
        env = mock.Mock()
        env.unwrapped.stop_episode_motion.return_value = False

        with self.assertRaisesRegex(RuntimeError, "failed to stop robot motion"):
            train_rlpd._stop_episode_motion(env, "timeout")

    def test_episode_end_reason_distinguishes_success_timeout_and_manual_reset(self):
        self.assertEqual(
            train_rlpd._episode_end_reason(1.0, False, {}),
            "reward_success",
        )
        self.assertEqual(
            train_rlpd._episode_end_reason(0.0, True, {}),
            "timeout",
        )
        self.assertEqual(
            train_rlpd._episode_end_reason(
                0.0, True, {"manual_reset_requested": True}
            ),
            "manual_reset",
        )
        self.assertEqual(
            train_rlpd._episode_end_reason(0.0, False, {}),
            "environment_done",
        )
        self.assertEqual(
            train_rlpd._episode_end_reason(
                0.0, True, {"manual_failure_requested": True}
            ),
            "manual_failure",
        )
        self.assertEqual(
            train_rlpd._episode_end_reason(
                1.0, False, {"manual_success_requested": True}
            ),
            "manual_success",
        )
        self.assertEqual(
            train_rlpd._episode_end_reason(
                0.0, True, {"camera_stale": True}
            ),
            "camera_stale",
        )

    def test_complete_actor_cycle_reports_average_p90_and_overruns(self):
        samples = [
            train_rlpd._actor_cycle_timing(0, 30_000_000, 30.0),
            train_rlpd._actor_cycle_timing(
                30_000_000, 70_000_000, 30.0
            ),
        ]

        summary = train_rlpd._summarize_actor_cycle_timings(samples)

        self.assertEqual(summary["window_steps"], 2)
        self.assertAlmostEqual(summary["average_s"], 0.035)
        self.assertAlmostEqual(summary["p90_s"], 0.039)
        self.assertEqual(summary["overrun_steps"], 1)
        self.assertAlmostEqual(summary["overrun_ratio"], 0.5)

    def test_checkpoint_resume_requires_explicit_y_and_reprompts_invalid_input(self):
        answers = iter(["", "yes", "c", "y"])

        action = train_rlpd._choose_checkpoint_action(
            "/tmp/checkpoint_2000", input_fn=lambda prompt: next(answers)
        )

        self.assertEqual(action, "resume")

    def test_checkpoint_n_selects_fresh_training(self):
        self.assertEqual(
            train_rlpd._choose_checkpoint_action(
                "/tmp/checkpoint_2000", input_fn=lambda prompt: "n"
            ),
            "fresh",
        )

    def test_checkpoint_ctrl_c_remains_the_cancel_path(self):
        def interrupt(_prompt):
            raise KeyboardInterrupt

        with self.assertRaises(KeyboardInterrupt):
            train_rlpd._choose_checkpoint_action(
                "/tmp/checkpoint_2000", input_fn=interrupt
            )

    def test_fresh_training_archives_checkpoint_and_buffers_together(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            run_path = pathlib.Path(tmp_dir) / "bottle_run"
            (run_path / "checkpoint_2000").mkdir(parents=True)
            (run_path / "buffer").mkdir()
            (run_path / "buffer" / "transitions_1000.pkl").write_bytes(b"buffer")
            (run_path / "demo_buffer").mkdir()

            archived = pathlib.Path(
                train_rlpd._archive_checkpoint_run(
                    run_path, timestamp="20260722_120000"
                )
            )

            self.assertFalse(run_path.exists())
            self.assertEqual(
                archived.name, "bottle_run_archived_20260722_120000"
            )
            self.assertTrue((archived / "checkpoint_2000").is_dir())
            self.assertEqual(
                (archived / "buffer" / "transitions_1000.pkl").read_bytes(),
                b"buffer",
            )
            self.assertTrue((archived / "demo_buffer").is_dir())

    def test_fresh_training_refuses_to_archive_non_checkpoint_directory(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            unrelated = pathlib.Path(tmp_dir) / "unrelated"
            unrelated.mkdir()
            (unrelated / "keep.txt").write_text("user data", encoding="utf-8")

            with self.assertRaisesRegex(ValueError, "without checkpoint"):
                train_rlpd._archive_checkpoint_run(
                    unrelated, timestamp="20260722_120000"
                )

            self.assertEqual(
                (unrelated / "keep.txt").read_text(encoding="utf-8"),
                "user data",
            )

    def test_episode_staging_discards_all_online_and_intervention_rows(self):
        online_store = mock.Mock()
        intervention_store = mock.Mock()
        saved_online = []
        saved_intervention = []
        staged = [({"id": 1}, False), ({"id": 2}, True)]

        committed = train_rlpd._commit_episode_transitions(
            staged,
            online_store,
            intervention_store,
            saved_online,
            saved_intervention,
            discard=True,
        )

        self.assertEqual(committed, (0, 0))
        online_store.insert.assert_not_called()
        intervention_store.insert.assert_not_called()
        self.assertEqual(saved_online, [])
        self.assertEqual(saved_intervention, [])

    def test_episode_staging_commits_interventions_only_after_acceptance(self):
        online_store = mock.Mock()
        intervention_store = mock.Mock()
        saved_online = []
        saved_intervention = []
        staged = [({"id": 1}, False), ({"id": 2}, True)]

        committed = train_rlpd._commit_episode_transitions(
            staged,
            online_store,
            intervention_store,
            saved_online,
            saved_intervention,
        )

        self.assertEqual(committed, (2, 1))
        self.assertEqual(online_store.insert.call_count, 2)
        intervention_store.insert.assert_called_once_with({"id": 2})
        self.assertEqual(saved_online, [{"id": 1}, {"id": 2}])
        self.assertEqual(saved_intervention, [{"id": 2}])

    def test_manual_failure_terminalizes_last_real_transition(self):
        staged = [
            (
                {
                    "rewards": 0.0,
                    "dones": False,
                    "masks": 1.0,
                },
                False,
            ),
            (
                {
                    "rewards": 0.0,
                    "dones": False,
                    "masks": 1.0,
                },
                True,
            ),
        ]
        recorded = [
            {
                "rewards": 0.0,
                "dones": False,
                "masks": 1.0,
                "infos": {
                    "succeed": False,
                    "learner_replay_eligible": True,
                },
            },
            {
                "rewards": 0.0,
                "dones": False,
                "masks": 1.0,
                "infos": {
                    "succeed": False,
                    "learner_replay_eligible": True,
                },
            },
        ]

        changed = train_rlpd._mark_manual_failure_terminal(
            staged, recorded
        )

        self.assertTrue(changed)
        self.assertFalse(staged[0][0]["dones"])
        self.assertEqual(staged[0][0]["masks"], 1.0)
        self.assertEqual(staged[-1][0]["rewards"], 0.0)
        self.assertTrue(staged[-1][0]["dones"])
        self.assertEqual(staged[-1][0]["masks"], 0.0)
        self.assertTrue(recorded[-1]["dones"])
        self.assertEqual(recorded[-1]["masks"], 0.0)
        self.assertTrue(
            recorded[-1]["infos"]["manual_failure_terminal"]
        )

    def test_manual_failure_skips_trailing_analysis_only_record(self):
        staged = [
            (
                {"rewards": 1.0, "dones": False, "masks": 1.0},
                False,
            )
        ]
        recorded = [
            {
                "rewards": 1.0,
                "dones": False,
                "masks": 1.0,
                "infos": {"learner_replay_eligible": True},
            },
            {
                "rewards": 0.0,
                "dones": False,
                "masks": 1.0,
                "infos": {
                    "learner_replay_eligible": False,
                    "skip_replay_reason": "runtime_action_rewrite",
                },
            },
            {
                "rewards": 0.0,
                "dones": False,
                "masks": 1.0,
                "infos": {},
            },
        ]

        changed = train_rlpd._mark_manual_failure_terminal(
            staged, recorded
        )

        self.assertTrue(changed)
        self.assertTrue(recorded[0]["dones"])
        self.assertEqual(recorded[0]["masks"], 0.0)
        self.assertFalse(recorded[1]["dones"])
        self.assertFalse(recorded[2]["dones"])
        self.assertNotIn("manual_failure_terminal", recorded[1]["infos"])
        self.assertNotIn("manual_failure_terminal", recorded[2]["infos"])

    def test_manual_failure_with_no_real_transition_is_a_noop(self):
        self.assertFalse(
            train_rlpd._mark_manual_failure_terminal([], [])
        )

    def test_actor_start_step_is_zero_without_saved_actor_buffer(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            checkpoint_path = pathlib.Path(tmp_dir)
            (checkpoint_path / "checkpoint_2000").mkdir()

            self.assertEqual(
                train_rlpd._actor_start_step(str(checkpoint_path)), 0
            )

    def test_actor_start_step_follows_highest_saved_buffer(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            buffer_path = pathlib.Path(tmp_dir) / "buffer"
            buffer_path.mkdir()
            for filename in (
                "transitions_20.pkl",
                "transitions_1000.pkl",
                "unrelated.pkl",
            ):
                (buffer_path / filename).touch()

            self.assertEqual(train_rlpd._actor_start_step(tmp_dir), 1001)

    def test_runtime_device_report_accepts_required_gpu(self):
        with (
            mock.patch.dict(
                os.environ,
                {"HILSERL_REQUIRE_GPU": "1", "CUDA_VISIBLE_DEVICES": "1"},
            ),
            mock.patch.object(train_rlpd.jax, "default_backend", return_value="gpu"),
            mock.patch.object(train_rlpd.jax, "devices", return_value=["cuda:0"]),
        ):
            backend, devices, visible = train_rlpd._report_runtime_device("actor")

        self.assertEqual(backend, "gpu")
        self.assertEqual(devices, ("cuda:0",))
        self.assertEqual(visible, "1")

    def test_runtime_device_report_rejects_cpu_when_gpu_is_required(self):
        with (
            mock.patch.dict(
                os.environ,
                {"HILSERL_REQUIRE_GPU": "1", "CUDA_VISIBLE_DEVICES": "0"},
            ),
            mock.patch.object(train_rlpd.jax, "default_backend", return_value="cpu"),
            mock.patch.object(train_rlpd.jax, "devices", return_value=["cpu:0"]),
            self.assertRaisesRegex(RuntimeError, "requires a CUDA JAX backend"),
        ):
            train_rlpd._report_runtime_device("learner")

    def test_learned_gripper_transition_defaults_grasp_penalty_to_float32_zero(self):
        transition = {}

        train_rlpd._add_grasp_penalty(
            transition,
            {},
            "single-arm-learned-gripper",
        )

        self.assertIn("grasp_penalty", transition)
        self.assertIsInstance(transition["grasp_penalty"], np.float32)
        self.assertEqual(float(transition["grasp_penalty"]), 0.0)

    def test_defaulted_transition_inserts_into_learned_gripper_schema(self):
        observation_space = gym.spaces.Dict(
            {
                "state": gym.spaces.Box(
                    -np.inf, np.inf, shape=(1,), dtype=np.float32
                )
            }
        )
        action_space = gym.spaces.Box(
            -1.0, 1.0, shape=(2,), dtype=np.float32
        )
        replay = ReplayBuffer(
            observation_space,
            action_space,
            capacity=4,
            include_grasp_penalty=True,
        )
        observation = {"state": np.zeros(1, dtype=np.float32)}
        transition = {
            "observations": observation,
            "actions": np.zeros(2, dtype=np.float32),
            "next_observations": observation,
            "rewards": 0.0,
            "masks": 1.0,
            "dones": False,
        }
        train_rlpd._add_grasp_penalty(
            transition,
            {},
            "single-arm-learned-gripper",
        )

        replay.insert(transition)

        self.assertEqual(len(replay), 1)
        self.assertEqual(float(replay.dataset_dict["grasp_penalty"][0]), 0.0)

    def test_environment_executed_action_replaces_sampled_action_for_replay(self):
        sampled = np.ones(7, dtype=np.float32)
        applied = np.linspace(-0.3, 0.3, 7, dtype=np.float32)
        info = {"executed_action": applied.copy()}

        stored = train_rlpd._store_executed_action(info, sampled)

        np.testing.assert_array_equal(stored, applied)
        self.assertNotIn("executed_action", info)

    def test_invalid_human_label_is_excluded_from_both_replay_paths(self):
        info = {
            "intervention": True,
            "action_label_valid": False,
            "intervention_action_out_of_contract": True,
        }

        resolved = train_rlpd._resolve_actor_control_action(
            info,
            np.zeros(7, dtype=np.float32),
            skip_replay_transition=True,
        )

        self.assertTrue(resolved["intervened"])
        self.assertIsNone(resolved["executed_action"])
        self.assertFalse(resolved["online_replay_eligible"])
        self.assertFalse(resolved["intervention_replay_eligible"])

    def test_human_source_without_label_fails_closed_when_not_skipped(self):
        with self.assertRaisesRegex(
            RuntimeError, "human intervention has no in-contract action label"
        ):
            train_rlpd._resolve_actor_control_action(
                {"intervention": True},
                np.zeros(7, dtype=np.float32),
                skip_replay_transition=False,
            )

    def test_human_replay_label_replaces_policy_or_guard_action(self):
        label = np.linspace(-0.8, 0.8, 7, dtype=np.float32)
        info = {
            "intervention": True,
            "intervene_action": label.copy(),
            "executed_action": np.ones(7, dtype=np.float32),
        }

        resolved = train_rlpd._resolve_actor_control_action(
            info,
            np.zeros(7, dtype=np.float32),
            skip_replay_transition=False,
        )

        np.testing.assert_array_equal(resolved["executed_action"], label)
        self.assertTrue(resolved["online_replay_eligible"])
        self.assertTrue(resolved["intervention_replay_eligible"])

    def test_fixed_gripper_transition_does_not_add_unused_schema_field(self):
        transition = {}

        train_rlpd._add_grasp_penalty(
            transition,
            {},
            "single-arm-fixed-gripper",
        )

        self.assertNotIn("grasp_penalty", transition)

    def test_online_record_keeps_only_an_accepted_policy_proposal(self):
        observation = {
            "state": np.zeros((1, 7), dtype=np.float32),
            "head": np.zeros((1, 2, 2, 3), dtype=np.uint8),
            "left": np.zeros((1, 2, 2, 3), dtype=np.uint8),
            "right": np.zeros((1, 2, 2, 3), dtype=np.uint8),
        }
        executed = np.linspace(-1.0, 1.0, 7, dtype=np.float32)
        proposed = -executed
        transition = {
            "observations": observation,
            "actions": executed,
            "next_observations": observation,
            "rewards": 0.0,
            "masks": 1.0,
            "dones": False,
            "grasp_penalty": np.float32(0.0),
        }
        trace = {
            "command_space": "cartesian",
            "cartesian_command_before_mm_deg": np.arange(6, dtype=np.float32),
            "cartesian_command_after_mm_deg": np.arange(6, dtype=np.float32) + 1,
            "gripper_command_before_raw": np.float32(0.0),
            "gripper_command_after_raw": np.float32(1.0),
        }
        observation_camera_timing = {
            "anchor": "left",
            "anchor_frame_counter": 10,
            "cameras": {
                "head": {"frame_counter": 9, "age_s": 0.004},
                "left": {"frame_counter": 10, "age_s": 0.001},
                "right": {"frame_counter": 8, "age_s": 0.006},
            },
        }
        next_observation_camera_timing = {
            "anchor": "left",
            "anchor_frame_counter": 11,
            "receive_skew_s": 0.005,
            "ros_stamp_skew_s": 0.004,
            "cameras": {
                "head": {"frame_counter": 10, "age_s": 0.003},
                "left": {"frame_counter": 11, "age_s": 0.001},
                "right": {"frame_counter": 9, "age_s": 0.005},
            },
        }

        record = train_rlpd._make_online_record_transition(
            transition,
            step_info={
                "succeed": False,
                "policy_proposal_accepted": True,
                "action_trace": trace,
                "observation_camera_timing": observation_camera_timing,
                "next_observation_camera_timing": (
                    next_observation_camera_timing
                ),
            },
            policy_proposed_action=proposed,
            executed_action=executed,
            control_source="policy",
            episode_id="episode_000001",
            episode_step=3,
            actor_step=103,
            contract={
                "action_contract_version": 5,
                "cartesian_action_frame": "eef_body",
                "conversion_hz": 30.0,
                "ee_delta_scale_m": np.full(3, 0.02, dtype=np.float32),
                "ee_rotation_delta_scale_rad": 0.01,
            },
            wall_time_ns=11,
            monotonic_time_ns=22,
        )

        self.assertEqual(
            set(transition),
            {
                "observations",
                "actions",
                "next_observations",
                "rewards",
                "masks",
                "dones",
                "grasp_penalty",
            },
        )
        self.assertEqual(
            set(record), set(transition) | {"infos"}
        )
        np.testing.assert_array_equal(record["actions"], executed)
        np.testing.assert_array_equal(
            record["infos"]["policy_proposed_action"], proposed
        )
        self.assertTrue(record["infos"]["policy_proposal_accepted"])
        np.testing.assert_array_equal(
            record["infos"]["executed_action"], executed
        )
        self.assertEqual(record["infos"]["control_source"], "policy")
        self.assertFalse(record["infos"]["intervened"])
        self.assertTrue(record["infos"]["policy_action_was_executed"])
        self.assertEqual(record["infos"]["episode_step"], 3)
        self.assertEqual(record["infos"]["actor_step"], 103)
        self.assertEqual(record["infos"]["wall_time_ns"], 11)
        self.assertEqual(record["infos"]["record_schema_version"], 4)
        self.assertEqual(
            record["infos"]["action_contract_version"], 5
        )
        self.assertEqual(
            record["infos"]["cartesian_action_frame"], "eef_body"
        )
        self.assertEqual(
            record["infos"]["observation_camera_keys"],
            ["head", "left", "right"],
        )
        self.assertTrue(record["infos"]["learner_replay_eligible"])
        self.assertEqual(
            record["infos"]["observation_camera_timing"][
                "anchor_frame_counter"
            ],
            10,
        )
        self.assertEqual(
            record["infos"]["next_observation_camera_timing"][
                "anchor_frame_counter"
            ],
            11,
        )

    def test_v8_online_record_contract_uses_scalar_norm_metadata(self):
        env = type(
            "V8RecordEnv",
            (),
            {
                "unwrapped": None,
                "action_contract_version": 8,
                "cartesian_action_frame": "eef_body",
                "cartesian_action_normalization": "cube_to_ball_v1",
                "ee_translation_max_norm_m": 0.03,
                "ee_rotation_max_norm_rad": np.deg2rad(2.0),
                "hz": 10,
            },
        )()
        env.unwrapped = env

        contract = train_rlpd._online_record_contract(env)

        self.assertAlmostEqual(contract["translation_max_norm_m"], 0.03)
        self.assertAlmostEqual(
            contract["rotation_max_norm_rad"], np.deg2rad(2.0)
        )
        self.assertNotIn("ee_delta_scale_m", contract)
        self.assertNotIn("ee_rotation_delta_scale_rad", contract)

    def test_online_record_preserves_ordered_runtime_rewrite_reasons(self):
        reasons = ["translation_speed_cap", "command_feedback_gap"]
        record = train_rlpd._make_online_record_transition(
            {
                "observations": {},
                "next_observations": {},
                "rewards": 0.0,
                "masks": 1.0,
                "dones": False,
                "actions": np.zeros(7, dtype=np.float32),
            },
            step_info={
                "policy_proposal_accepted": True,
                "skip_replay_transition": True,
                "skip_replay_reason": "runtime_action_rewrite",
                "runtime_action_rewrite_reasons": reasons,
            },
            policy_proposed_action=np.ones(7, dtype=np.float32),
            executed_action=np.zeros(7, dtype=np.float32),
            control_source="policy",
            episode_id="episode_rewrite",
            episode_step=2,
            actor_step=12,
            contract={
                "action_contract_version": 8,
                "cartesian_action_frame": "eef_body",
                "cartesian_action_normalization": "cube_to_ball_v1",
                "conversion_hz": 10.0,
                "translation_max_norm_m": 0.03,
                "rotation_max_norm_rad": np.deg2rad(2.0),
            },
        )
        reasons.append("late_mutation")

        self.assertEqual(
            record["infos"]["runtime_action_rewrite_reasons"],
            ["translation_speed_cap", "command_feedback_gap"],
        )
        self.assertFalse(record["infos"]["learner_replay_eligible"])

    def test_actor_record_step_info_deep_copies_runtime_rewrite_reasons(self):
        reasons = ["translation_speed_cap"]
        trace = {"cartesian_command_after_mm_deg": [1.0, 2.0, 3.0]}
        observation_timing = {"anchor_frame_counter": 7}
        next_observation_timing = {"anchor_frame_counter": 8}
        info = {
            "succeed": False,
            "policy_proposal_accepted": True,
            "action_trace": trace,
            "runtime_action_rewrite_reasons": reasons,
        }

        snapshot = train_rlpd._snapshot_actor_record_step_info(
            info,
            observation_camera_timing=observation_timing,
            next_observation_camera_timing=next_observation_timing,
        )
        reasons.append("late_reason")
        trace["cartesian_command_after_mm_deg"].append(4.0)
        observation_timing["anchor_frame_counter"] = 70
        next_observation_timing["anchor_frame_counter"] = 80

        self.assertEqual(
            snapshot["runtime_action_rewrite_reasons"],
            ["translation_speed_cap"],
        )
        self.assertEqual(
            snapshot["action_trace"]["cartesian_command_after_mm_deg"],
            [1.0, 2.0, 3.0],
        )
        self.assertEqual(
            snapshot["observation_camera_timing"]["anchor_frame_counter"], 7
        )
        self.assertEqual(
            snapshot["next_observation_camera_timing"][
                "anchor_frame_counter"
            ],
            8,
        )

    def test_online_record_rejects_policy_without_accepted_proposal(self):
        with self.assertRaisesRegex(
            ValueError, "Policy control requires an accepted proposal"
        ):
            train_rlpd._make_online_record_transition(
                {
                    "observations": {},
                    "next_observations": {},
                    "rewards": 0.0,
                    "masks": 1.0,
                    "dones": False,
                    "actions": np.zeros(7, dtype=np.float32),
                },
                step_info={"policy_proposal_accepted": False},
                policy_proposed_action=None,
                executed_action=np.zeros(7, dtype=np.float32),
                control_source="policy",
                episode_id="episode_missing_proposal",
                episode_step=0,
                actor_step=0,
                contract={
                    "action_contract_version": 8,
                    "cartesian_action_frame": "eef_body",
                    "cartesian_action_normalization": "cube_to_ball_v1",
                    "conversion_hz": 10.0,
                    "translation_max_norm_m": 0.03,
                    "rotation_max_norm_rad": np.deg2rad(2.0),
                },
            )

    def test_online_record_preserves_out_of_contract_intervention_for_analysis(self):
        transition = {
            "observations": {},
            "next_observations": {},
            "rewards": 0.0,
            "masks": 1.0,
            "dones": False,
        }
        record = train_rlpd._make_online_record_transition(
            transition,
            step_info={
                "succeed": False,
                "policy_proposal_accepted": False,
                "skip_replay_transition": True,
                "skip_replay_reason": (
                    "intervention_action_out_of_contract"
                ),
                "intervention_action_out_of_contract": True,
                "action_label_valid": False,
                "external_translation_delta_action_frame_m": np.asarray(
                    [0.0301, 0.0, 0.0], dtype=np.float32
                ),
                "external_rotation_delta_rotvec_rad": np.zeros(
                    3, dtype=np.float32
                ),
                "action_trace": {
                    "command_space": "cartesian",
                    "cartesian_command_before_mm_deg": np.zeros(
                        6, dtype=np.float32
                    ),
                    "cartesian_command_after_mm_deg": np.asarray(
                        [30.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                        dtype=np.float32,
                    ),
                    "gripper_command_before_raw": np.float32(0.0),
                    "gripper_command_after_raw": np.float32(1.0),
                    "translation_component_clipped": True,
                },
            },
            policy_proposed_action=None,
            executed_action=None,
            control_source="human_intervention",
            episode_id="episode_analysis",
            episode_step=0,
            actor_step=10,
            contract={
                "action_contract_version": 8,
                "cartesian_action_frame": "eef_body",
                "cartesian_action_normalization": "cube_to_ball_v1",
                "conversion_hz": 10.0,
                "translation_max_norm_m": 0.03,
                "rotation_max_norm_rad": np.deg2rad(2.0),
            },
        )

        self.assertNotIn("actions", record)
        self.assertNotIn("executed_action", record["infos"])
        self.assertFalse(record["infos"]["policy_proposal_accepted"])
        self.assertNotIn("policy_proposed_action", record["infos"])
        self.assertIsNone(
            record["infos"]["intervention_action_unclipped"]
        )
        self.assertFalse(
            record["infos"]["learner_replay_eligible"]
        )
        self.assertTrue(
            record["infos"]["intervention_action_out_of_contract"]
        )
        self.assertEqual(
            record["infos"]["skip_replay_reason"],
            "intervention_action_out_of_contract",
        )

    def test_schema_v4_analysis_records_round_trip_through_replay_reader(self):
        import importlib.util

        replay_path = pathlib.Path(__file__).resolve().parents[3] / "replay_rl.py"
        spec = importlib.util.spec_from_file_location(
            "_replay_rl_schema_v4_producer_roundtrip", replay_path
        )
        self.assertIsNotNone(spec)
        self.assertIsNotNone(spec.loader)
        replay = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = replay
        spec.loader.exec_module(replay)

        contract = {
            "action_contract_version": 8,
            "cartesian_action_frame": "eef_body",
            "cartesian_action_normalization": "cube_to_ball_v1",
            "conversion_hz": 10.0,
            "translation_max_norm_m": 0.03,
            "rotation_max_norm_rad": np.deg2rad(2.0),
        }

        def transition(action=None):
            row = {
                "observations": {},
                "next_observations": {},
                "rewards": 0.0,
                "masks": 1.0,
                "dones": False,
            }
            if action is not None:
                row["actions"] = action.copy()
            return row

        def trace(after_x_mm):
            return {
                "cartesian_command_before_mm_deg": np.zeros(
                    6, dtype=np.float32
                ),
                "cartesian_command_after_mm_deg": np.asarray(
                    [after_x_mm, 0.0, 0.0, 0.0, 0.0, 0.0],
                    dtype=np.float32,
                ),
                "gripper_command_before_raw": np.float32(0.0),
                "gripper_command_after_raw": np.float32(0.0),
                "external_translation_delta_action_frame_m": np.asarray(
                    [after_x_mm / 1000.0, 0.0, 0.0], dtype=np.float32
                ),
                "external_rotation_delta_action_frame_rad": np.zeros(
                    3, dtype=np.float32
                ),
            }

        human_record = train_rlpd._make_online_record_transition(
            transition(),
            step_info={
                "policy_proposal_accepted": False,
                "skip_replay_transition": True,
                "skip_replay_reason": (
                    "intervention_action_out_of_contract"
                ),
                "intervention_action_out_of_contract": True,
                "action_label_valid": False,
                "action_trace": trace(31.0),
            },
            policy_proposed_action=None,
            executed_action=None,
            control_source="human_intervention",
            episode_id="episode_roundtrip_human",
            episode_step=0,
            actor_step=0,
            contract=contract,
            monotonic_time_ns=100_000_000,
        )
        executed = np.asarray(
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], dtype=np.float32
        )
        rewrite_record = train_rlpd._make_online_record_transition(
            transition(executed),
            step_info={
                "policy_proposal_accepted": True,
                "skip_replay_transition": True,
                "skip_replay_reason": "runtime_action_rewrite",
                "runtime_action_rewrite_reasons": [
                    "translation_speed_limited"
                ],
                "action_trace": trace(30.0),
            },
            policy_proposed_action=np.full(
                7, 0.9, dtype=np.float32
            ),
            executed_action=executed,
            control_source="policy",
            episode_id="episode_roundtrip_rewrite",
            episode_step=0,
            actor_step=0,
            contract=contract,
            monotonic_time_ns=100_000_000,
        )

        with tempfile.TemporaryDirectory() as tmp_dir:
            human_path = pathlib.Path(tmp_dir) / "human_trajectory.pkl"
            rewrite_path = pathlib.Path(tmp_dir) / "rewrite_trajectory.pkl"
            with human_path.open("wb") as stream:
                pickle.dump([human_record], stream)
            with rewrite_path.open("wb") as stream:
                pickle.dump([rewrite_record], stream)

            human = replay.load_online_actor_trajectory(human_path, 10.0)
            rewrite = replay.load_online_actor_trajectory(rewrite_path, 10.0)

        self.assertEqual(human.record_schema_version, 4)
        self.assertNotIn("actions", human.transitions[0])
        self.assertTrue(np.isnan(human.translation_action_error_mm[0]))
        np.testing.assert_array_equal(
            human.cart_mm_deg[:, 0], np.asarray([0.0, 31.0])
        )
        self.assertEqual(rewrite.record_schema_version, 4)
        np.testing.assert_allclose(
            rewrite.translation_action_error_mm,
            np.zeros(1),
            rtol=0.0,
            atol=1e-12,
        )

    def test_online_episode_files_are_separated_and_demo_compatible(self):
        with tempfile.TemporaryDirectory() as tmp_dir:
            run_dir = train_rlpd._create_train_record_run(
                tmp_dir, run_id="run_test"
            )
            row = {
                "observations": {"state": np.zeros((1, 7), dtype=np.float32)},
                "actions": np.zeros(7, dtype=np.float32),
                "next_observations": {
                    "state": np.zeros((1, 7), dtype=np.float32)
                },
                "rewards": 1.0,
                "masks": 0.0,
                "dones": True,
                "grasp_penalty": np.float32(0.0),
                "infos": {
                    "control_source": "policy",
                    "actor_cycle_timing": train_rlpd._actor_cycle_timing(
                        0, 34_000_000, 30.0
                    ),
                    "next_observation_camera_timing": {
                        "anchor": "left",
                        "receive_skew_s": 0.005,
                        "ros_stamp_skew_s": 0.004,
                        "cameras": {
                            "head": {
                                "frame_counter": 1,
                                "age_s": 0.003,
                            },
                            "left": {
                                "frame_counter": 2,
                                "age_s": 0.001,
                            },
                            "right": {
                                "frame_counter": 1,
                                "age_s": 0.005,
                            },
                        },
                    },
                },
            }

            accepted = train_rlpd._save_online_episode(
                run_dir,
                [row],
                episode_id="episode_000001",
                end_reason="reward_success",
                discarded=False,
                started_wall_time_ns=10,
                ended_wall_time_ns=20,
            )
            discarded = train_rlpd._save_online_episode(
                run_dir,
                [copy.deepcopy(row)],
                episode_id="episode_000002",
                end_reason="operator_cancelled_discarded",
                discarded=True,
                started_wall_time_ns=30,
                ended_wall_time_ns=40,
                terminal_event={
                    "camera_stale": True,
                    "next_observation_camera_timing": {
                        "timed_out": True
                    },
                },
            )

            accepted_pkl = pathlib.Path(accepted[0])
            discarded_pkl = pathlib.Path(discarded[0])
            self.assertEqual(accepted_pkl.parent.name, "accepted")
            self.assertEqual(discarded_pkl.parent.name, "discarded")
            with accepted_pkl.open("rb") as handle:
                loaded = pickle.load(handle)
            self.assertIsInstance(loaded, list)
            self.assertEqual(len(loaded), 1)
            self.assertEqual(
                loaded[0]["infos"]["episode_end_reason"], "reward_success"
            )
            with pathlib.Path(accepted[1]).open(encoding="utf-8") as handle:
                metadata = json.load(handle)
            self.assertFalse(metadata["discarded"])
            self.assertEqual(metadata["control_source_counts"], {"policy": 1})
            self.assertEqual(metadata["schema_version"], 2)
            self.assertEqual(
                metadata["timing_summary"]["camera"]["anchor"], "left"
            )
            self.assertEqual(
                metadata["timing_summary"]["actor_cycle"]["window_steps"],
                1,
            )
            with pathlib.Path(discarded[1]).open(encoding="utf-8") as handle:
                discarded_metadata = json.load(handle)
            self.assertTrue(
                discarded_metadata["terminal_event"]["camera_stale"]
            )
            self.assertFalse(list(pathlib.Path(run_dir).rglob("*.tmp")))


if __name__ == "__main__":
    unittest.main()
