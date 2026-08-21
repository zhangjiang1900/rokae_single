import importlib.util
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import h5py
import numpy as np


REPO_ROOT = Path(__file__).resolve().parents[1]
REPLAY_RL_PATH = REPO_ROOT / "src/reinforcement_learning/replay_rl.py"


class ReplayRlRelocationTest(unittest.TestCase):
    @staticmethod
    def _load_replay_rl():
        spec = importlib.util.spec_from_file_location(
            "replay_rl_relocation_test_module", REPLAY_RL_PATH
        )
        if spec is None or spec.loader is None:
            raise RuntimeError(f"cannot import {REPLAY_RL_PATH}")
        module = importlib.util.module_from_spec(spec)
        sys.modules[spec.name] = module
        spec.loader.exec_module(module)
        return module

    def test_help_starts_after_script_relocation(self):
        result = subprocess.run(
            [sys.executable, str(REPLAY_RL_PATH), "--help"],
            cwd=REPO_ROOT,
            text=True,
            capture_output=True,
            check=False,
        )
        self.assertEqual(result.returncode, 0, result.stderr)

    def test_repository_relative_dependencies_exist(self):
        module = self._load_replay_rl()

        self.assertEqual(module.ROOT, REPO_ROOT)
        self.assertTrue(module.ROKAE_NORMALIZATION_PATH.is_file())
        self.assertTrue(module.H5_REPLAYER_PATH.is_file())

    def test_offline_demo_defaults_to_source_control_profile(self):
        module = self._load_replay_rl()
        args = module.build_arg_parser().parse_args(["demo.pkl"])
        self.assertEqual(args.servo_service, "auto")

        with tempfile.TemporaryDirectory() as tmp:
            recording_dir = Path(tmp)
            source_h5 = recording_dir / "episode_align_camera.h5"
            with h5py.File(source_h5, "w") as handle:
                handle.create_dataset(
                    "joints/action/end/position",
                    data=np.asarray([[0.4, 0.0, 0.5]], dtype=np.float64),
                )
                handle.create_dataset(
                    "joints/action/end/orientation",
                    data=np.asarray([[1.0, 0.0, 0.0, 0.0]], dtype=np.float64),
                )
                handle.create_dataset(
                    "metadata.json",
                    data=json.dumps(
                        {"notes": {"primary_action_space": "cartesian"}}
                    ),
                )
            profile = {
                "profile": "vr_cart",
                "profiles_match": True,
                "profile_consistent": True,
                "events": [],
                "arm": {"profile": "vr_cart", "period_s": 1.0 / 30.0},
                "system": {"profile": "vr_cart", "period_s": 1.0 / 30.0},
            }
            (recording_dir / "control_profile.json").write_text(
                json.dumps(profile), encoding="utf-8"
            )

            selection = module.resolve_source_replay_selection(
                module._load_h5_replayer(), source_h5, args
            )

        self.assertEqual(selection.profile, "vr_cart")
        self.assertEqual(selection.profile_source, "control_profile.json")
        self.assertEqual(selection.command_space, "cartesian")
        self.assertEqual(selection.servo_service, "vr_cart")


if __name__ == "__main__":
    unittest.main()
