import hashlib
import json
import pickle
import os
import subprocess
import tempfile
import unittest
from pathlib import Path

import numpy as np


EPISODES = (
    "16_18_59",
    "16_19_43",
    "16_20_02",
    "16_20_19",
    "16_20_45",
    "16_21_09",
    "16_21_44",
    "16_21_55",
    "16_22_17",
    "16_22_37",
    "16_23_01",
    "16_23_24",
    "16_23_45",
    "16_24_11",
    "16_24_31",
    "16_24_52",
    "16_25_13",
    "16_25_39",
    "16_26_00",
    "16_26_20",
    "16_26_42",
    "16_27_01",
    "16_27_23",
    "16_27_44",
    "16_28_03",
    "16_28_23",
    "16_28_46",
    "16_29_08",
    "16_29_30",
    "16_29_53",
)

GATE_EPISODES = (
    "16_20_45",
    "16_22_37",
    "16_24_31",
    "16_26_20",
    "16_28_03",
    "16_29_53",
)


def _canonical_bytes(value):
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


def _sac_run_contract(selection):
    return {
        "schema": "rokae_bottle_sac_run_contract",
        "schema_version": 1,
        "seed": 42,
        "algorithm": {
            "name": "SAC-RLPD",
            "revision": "bottle-sac-pure-rlpd-v1",
            "discount": 0.97,
            "batch_size": 256,
            "cta_ratio": 2,
            "actor_updates_per_online_row": 4,
            "critic_updates_per_online_row": 8,
            "configured_demo_warmup_steps": 20_000,
            "pure_sac_no_bc_anchor": True,
            "policy_init_final": 0.05,
        },
        "action": {
            "version": 8,
            "frame": "eef_body",
            "normalization": "cube_to_ball_v1",
            "translation_max_norm_m": 0.03,
            "rotation_max_norm_rad": float(np.deg2rad(2.0)),
        },
        "policy_camera_keys": ["left", "right"],
        "demos": {
            "manifest_sha256": selection.manifest_sha256,
            "split_fingerprint": selection.split_sha256,
            "dataset_transition_count": selection.dataset_transition_count,
            "training_transition_count": selection.training.selected_transition_count,
            "policy_gate_transition_count": selection.policy_gate.selected_transition_count,
            "training_paths": [str(path) for path in selection.training.demo_paths],
            "policy_gate_paths": [str(path) for path in selection.policy_gate.demo_paths],
        },
        "gate": {
            "revision": "bottle-policy-gate-v1",
            "probe_fingerprint": "a" * 64,
        },
    }


class BottleV8Fixture:
    def __init__(self, root, *, schema_version=8, action_version=8):
        self.root = Path(root)
        self.demo_dir = self.root / "demo"
        self.demo_dir.mkdir(parents=True)
        self.manifest_path = self.root / "manifest.json"
        self.split_path = self.root / "demo_split.json"
        self.entries = []
        for episode in EPISODES:
            relative = f"demo/{episode}_demo.pkl"
            path = self.root / relative
            with path.open("wb") as stream:
                pickle.dump([self.transition()], stream)
            self.entries.append(
                {
                    "episode": episode,
                    "demo": {"path": relative, "transitions": 1},
                }
            )
        manifest = {
            "schema": "rokae_rl_derived_dataset",
            "schema_version": schema_version,
            "config": {
                "action_contract_version": action_version,
                "cartesian_action_frame": "eef_body",
                "cartesian_action_normalization": "cube_to_ball_v1",
                "translation_max_norm_m": 0.03,
                "rotation_max_norm_rad": float(np.deg2rad(2.0)),
                "demo_hz": 10.0,
                "demo_transition_period_s": 0.1,
                "image_size": [128, 128],
                "state_order": [
                    "gripper_pose",
                    "armOut_x_m",
                    "armOut_y_m",
                    "armOut_z_m",
                    "armOut_rx_rad",
                    "armOut_ry_rad",
                    "armOut_rz_rad",
                ],
            },
            "counts": {"episodes": 30, "demo_transitions": 30},
            "episodes": self.entries,
        }
        data = _canonical_bytes(manifest)
        self.manifest_path.write_bytes(data)
        digest = hashlib.sha256(data).hexdigest()
        (self.root / "manifest.sha256").write_text(
            f"{digest}  manifest.json\n", encoding="utf-8"
        )

    @staticmethod
    def transition():
        observation = {
            "state": np.zeros((1, 7), dtype=np.float32),
            "left": np.zeros((1, 128, 128, 3), dtype=np.uint8),
            "right": np.zeros((1, 128, 128, 3), dtype=np.uint8),
        }
        return {
            "observations": observation,
            "actions": np.asarray([0, 0, 0, 0, 0, 0, 1], dtype=np.float32),
            "next_observations": {
                key: value.copy() for key, value in observation.items()
            },
            "rewards": np.float32(0.0),
            "masks": np.float32(1.0),
            "dones": False,
        }


class BottleRlLaunchStaticV8Test(unittest.TestCase):
    def _api(self):
        try:
            from experiments.bottle_insertion import bottle_preflight
        except ImportError as exc:
            self.fail(f"shared Bottle preflight module is missing: {exc}")
        return bottle_preflight

    def test_canonical_split_hashes_exact_24_train_and_6_gate_episodes(self):
        api = self._api()
        with tempfile.TemporaryDirectory() as directory:
            fixture = BottleV8Fixture(directory)
            split_sha256 = api.create_canonical_demo_split(
                fixture.manifest_path, fixture.split_path
            )
            selection = api.validate_demo_split(fixture.split_path)

            self.assertEqual(selection.split_sha256, split_sha256)
            self.assertRegex(selection.manifest_sha256, r"^[0-9a-f]{64}$")
            self.assertEqual(selection.dataset_transition_count, 30)
            self.assertEqual(selection.training.selected_transition_count, 24)
            self.assertEqual(selection.policy_gate.selected_transition_count, 6)
            self.assertEqual(
                tuple(item.episode for item in selection.policy_gate.entries),
                GATE_EPISODES,
            )
            self.assertEqual(
                tuple(item.episode for item in selection.training.entries),
                tuple(ep for ep in EPISODES if ep not in GATE_EPISODES),
            )
            self.assertTrue(all(path.is_absolute() for path in selection.training.demo_paths))

    def test_split_rejects_v7_or_wrong_manifest_schema_independently(self):
        api = self._api()
        with tempfile.TemporaryDirectory() as directory:
            fixture = BottleV8Fixture(directory, action_version=7)
            with self.assertRaisesRegex(ValueError, "action_contract_version 8"):
                api.create_canonical_demo_split(
                    fixture.manifest_path, fixture.split_path
                )
        with tempfile.TemporaryDirectory() as directory:
            fixture = BottleV8Fixture(directory, schema_version=7)
            with self.assertRaisesRegex(ValueError, "schema_version 8"):
                api.create_canonical_demo_split(
                    fixture.manifest_path, fixture.split_path
                )

    def test_split_rejects_pkl_tamper_and_invalid_rows(self):
        api = self._api()
        with tempfile.TemporaryDirectory() as directory:
            fixture = BottleV8Fixture(directory)
            api.create_canonical_demo_split(fixture.manifest_path, fixture.split_path)
            tampered = fixture.demo_dir / "16_18_59_demo.pkl"
            tampered.write_bytes(tampered.read_bytes() + b"tamper")
            with self.assertRaisesRegex(ValueError, "SHA256"):
                api.validate_demo_split(fixture.split_path)

        with tempfile.TemporaryDirectory() as directory:
            fixture = BottleV8Fixture(directory)
            bad_path = fixture.demo_dir / "16_18_59_demo.pkl"
            bad = fixture.transition()
            bad["actions"][0] = np.float32(1.01)
            with bad_path.open("wb") as stream:
                pickle.dump([bad], stream)
            api.create_canonical_demo_split(fixture.manifest_path, fixture.split_path)
            with self.assertRaisesRegex(ValueError, "normalized action"):
                api.validate_demo_split(fixture.split_path)

    def test_split_rejects_covering_but_noncanonical_partition(self):
        api = self._api()
        with tempfile.TemporaryDirectory() as directory:
            fixture = BottleV8Fixture(directory)
            api.create_canonical_demo_split(fixture.manifest_path, fixture.split_path)
            document = json.loads(fixture.split_path.read_text(encoding="utf-8"))
            document["training"][0], document["policy_gate"][0] = (
                document["policy_gate"][0],
                document["training"][0],
            )
            data = _canonical_bytes(document)
            fixture.split_path.write_bytes(data)
            digest = hashlib.sha256(data).hexdigest()
            (fixture.root / "demo_split.sha256").write_text(
                f"{digest}  demo_split.json\n", encoding="utf-8"
            )
            with self.assertRaisesRegex(ValueError, "canonical.*partition"):
                api.validate_demo_split(fixture.split_path)

    def test_exact_path_enforcement_blocks_gate_injection_and_reordering(self):
        api = self._api()
        with tempfile.TemporaryDirectory() as directory:
            fixture = BottleV8Fixture(directory)
            api.create_canonical_demo_split(fixture.manifest_path, fixture.split_path)
            selection = api.validate_demo_split(fixture.split_path)
            api.require_exact_demo_paths(
                selection.training.demo_paths,
                selection.training,
                label="training",
            )
            with self.assertRaisesRegex(ValueError, "exact canonical training"):
                api.require_exact_demo_paths(
                    (*selection.training.demo_paths, selection.policy_gate.demo_paths[0]),
                    selection.training,
                    label="training",
                )
            with self.assertRaisesRegex(ValueError, "exact canonical training"):
                api.require_exact_demo_paths(
                    tuple(reversed(selection.training.demo_paths)),
                    selection.training,
                    label="training",
                )

    def test_artifact_family_marker_is_immutable_and_rejects_old_runs(self):
        api = self._api()
        with tempfile.TemporaryDirectory() as directory:
            fixture = BottleV8Fixture(Path(directory) / "dataset")
            api.create_canonical_demo_split(fixture.manifest_path, fixture.split_path)
            selection = api.validate_demo_split(fixture.split_path)
            sac_root = Path(directory) / "sac"
            marker = api.ensure_artifact_family(
                sac_root,
                family="sac",
                selection=selection,
                create=True,
            )
            self.assertEqual(marker["family"], "sac")
            api.ensure_artifact_family(
                sac_root,
                family="sac",
                selection=selection,
                create=False,
            )
            with self.assertRaisesRegex(ValueError, "artifact family"):
                api.ensure_artifact_family(
                    sac_root,
                    family="imitation",
                    selection=selection,
                    create=False,
                )

    def test_direct_entrypoint_preflights_bind_roles_paths_and_run_contract(self):
        api = self._api()
        with tempfile.TemporaryDirectory() as directory:
            fixture = BottleV8Fixture(Path(directory) / "dataset")
            api.create_canonical_demo_split(fixture.manifest_path, fixture.split_path)
            selection = api.validate_demo_split(fixture.split_path)
            sac_root = Path(directory) / "sac"
            learner = api.preflight_sac_entrypoint(
                checkpoint_path=sac_root,
                demo_split=fixture.split_path,
                learner=True,
                actor=False,
                demo_paths=selection.training.demo_paths,
                policy_gate_paths=selection.policy_gate.demo_paths,
            )
            self.assertEqual(learner.split_sha256, selection.split_sha256)
            with self.assertRaisesRegex(ValueError, "exact canonical training"):
                api.preflight_sac_entrypoint(
                    checkpoint_path=sac_root,
                    demo_split=fixture.split_path,
                    learner=True,
                    actor=False,
                    demo_paths=(
                        *selection.training.demo_paths,
                        selection.policy_gate.demo_paths[0],
                    ),
                    policy_gate_paths=selection.policy_gate.demo_paths,
                )

            run_contract = _sac_run_contract(selection)
            (sac_root / "run_contract.json").write_bytes(
                _canonical_bytes(run_contract)
            )
            actor = api.preflight_sac_entrypoint(
                checkpoint_path=sac_root,
                demo_split=fixture.split_path,
                learner=False,
                actor=True,
            )
            self.assertEqual(actor.split_sha256, selection.split_sha256)
            run_contract["action"]["translation_max_norm_m"] = 0.3
            (sac_root / "run_contract.json").write_bytes(
                _canonical_bytes(run_contract)
            )
            with self.assertRaisesRegex(ValueError, "translation_max_norm_m"):
                api.preflight_sac_entrypoint(
                    checkpoint_path=sac_root,
                    demo_split=fixture.split_path,
                    learner=False,
                    actor=True,
                )

            imitation_root = Path(directory) / "imitation"
            api.preflight_imitation_entrypoint(
                checkpoint_path=imitation_root,
                demo_split=fixture.split_path,
                mode="bc_train",
                demo_paths=selection.training.demo_paths,
            )
            api.preflight_imitation_entrypoint(
                checkpoint_path=imitation_root,
                demo_split=fixture.split_path,
                mode="dagger_learner",
                demo_paths=selection.training.demo_paths,
            )
            with self.assertRaisesRegex(ValueError, "artifact family"):
                api.preflight_sac_entrypoint(
                    checkpoint_path=imitation_root,
                    demo_split=fixture.split_path,
                    learner=False,
                    actor=True,
                )

    def test_launcher_owned_flags_cannot_be_injected(self):
        api = self._api()
        api.check_launch_args("learner", ("--debug",))
        for launcher, flag in (
            ("learner", "--demo_path=/gate.pkl"),
            ("actor", "--checkpoint_path=/legacy"),
            ("bc", "--bc_checkpoint_path=/sac"),
            ("dagger", "--actor=false"),
        ):
            with self.subTest(launcher=launcher, flag=flag):
                with self.assertRaisesRegex(ValueError, "cannot be overridden"):
                    api.check_launch_args(launcher, (flag,))

    def test_preflight_only_launchers_exit_without_sourcing_runtime_env(self):
        api = self._api()
        repo = Path(__file__).resolve().parents[2]
        scripts = repo / "examples/experiments/bottle_insertion"
        crop = Path("/home/zj/rokae_single/record_data/2026-08-17/rl_crop.json")
        classifier = Path(
            "/home/zj/rokae_single/src/reinforcement_learning/checkpoint/"
            "reward_classifier/reward_classifier_08_17_grasp"
        )
        with tempfile.TemporaryDirectory() as directory:
            fixture = BottleV8Fixture(Path(directory) / "dataset")
            api.create_canonical_demo_split(fixture.manifest_path, fixture.split_path)
            selection = api.validate_demo_split(fixture.split_path)
            sac_root = Path(directory) / "sac"
            api.ensure_artifact_family(
                sac_root, family="sac", selection=selection, create=True
            )
            contract = _sac_run_contract(selection)
            (sac_root / "run_contract.json").write_bytes(_canonical_bytes(contract))
            imitation_root = Path(directory) / "imitation"
            api.ensure_artifact_family(
                imitation_root,
                family="imitation",
                selection=selection,
                create=True,
            )
            (imitation_root / "checkpoint_20000").mkdir()

            common = {
                **os.environ,
                "PREFLIGHT_ONLY": "1",
                "ROKAE_SAC_DEMO_SPLIT": str(fixture.split_path),
                "ROKAE_RL_CROP_CONFIG": str(crop),
                "ROKAE_REWARD_CLASSIFIER_CKPT": str(classifier),
            }
            commands = (
                (
                    ["bash", str(scripts / "run_learner.sh"), "--debug"],
                    {**common, "CHECKPOINT_PATH": str(Path(directory) / "fresh_sac")},
                ),
                (
                    ["bash", str(scripts / "run_actor.sh")],
                    {**common, "CHECKPOINT_PATH": str(sac_root)},
                ),
                (
                    ["bash", str(scripts / "train_bc.sh"), "eval"],
                    {
                        **common,
                        "IMITATION_CHECKPOINT_PATH": str(imitation_root),
                        "BC_EVAL_CHECKPOINT_STEP": "20000",
                    },
                ),
                (
                    ["bash", str(scripts / "train_dagger.sh"), "learner"],
                    {
                        **common,
                        "IMITATION_CHECKPOINT_PATH": str(imitation_root),
                    },
                ),
            )
            for command, environment in commands:
                with self.subTest(script=Path(command[1]).name):
                    completed = subprocess.run(
                        command,
                        cwd=repo,
                        env=environment,
                        text=True,
                        stdout=subprocess.PIPE,
                        stderr=subprocess.STDOUT,
                        timeout=30,
                        check=False,
                    )
                    self.assertEqual(completed.returncode, 0, completed.stdout)
                    self.assertIn("PREFLIGHT_ONLY=1", completed.stdout)
                    self.assertNotIn("[env_hilserl]", completed.stdout)

            legacy_root = Path(directory) / "legacy"
            (legacy_root / "checkpoint_100").mkdir(parents=True)
            with self.assertRaisesRegex(ValueError, "missing artifact-family marker"):
                api.ensure_artifact_family(
                    legacy_root,
                    family="sac",
                    selection=selection,
                    create=True,
                )

    def test_launchers_preflight_before_env_and_do_not_construct_fake_env(self):
        root = Path(__file__).resolve().parents[2]
        scripts = (
            root / "examples/experiments/bottle_insertion/run_learner.sh",
            root / "examples/experiments/bottle_insertion/run_actor.sh",
            root / "examples/experiments/bottle_insertion/train_bc.sh",
            root / "examples/experiments/bottle_insertion/train_dagger.sh",
        )
        for script in scripts:
            with self.subTest(script=script.name):
                source = script.read_text(encoding="utf-8")
                self.assertIn("bottle_preflight.py", source)
                self.assertIn("check-launch-args", source)
                self.assertNotIn("get_environment(", source)
                self.assertNotIn("signed_rational_v1", source)
                self.assertNotIn("eef_v7", source)
                self.assertLess(
                    source.index('PREFLIGHT_ONLY:-0'),
                    source.index('source "$HILSERL_ROOT/env_hilserl.sh"'),
                )

    def test_direct_python_entrypoints_enforce_preflight_before_environment(self):
        root = Path(__file__).resolve().parents[2] / "examples"
        expectations = {
            "train_rlpd.py": "preflight_sac_entrypoint",
            "train_bc.py": "preflight_imitation_entrypoint",
            "train_hgdagger.py": "preflight_imitation_entrypoint",
        }
        for filename, call in expectations.items():
            with self.subTest(filename=filename):
                source = (root / filename).read_text(encoding="utf-8")
                self.assertIn(call, source)
                self.assertLess(source.index(call, source.index("def main(")), source.index("get_environment(", source.index("def main(")))


if __name__ == "__main__":
    unittest.main()
