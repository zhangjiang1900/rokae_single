import contextlib
import io
import pickle
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))


class ViewPklTest(unittest.TestCase):
    def test_prints_compact_transition_summary(self):
        import view_pkl

        transition = {
            "observations": {
                "state": np.zeros((1, 8), dtype=np.float32),
                "head": np.zeros((1, 128, 128, 3), dtype=np.uint8),
            },
            "actions": np.array([0.1, -0.2, 0.0, 0.3, 0.0, 0.0, 0.0, -1.0], dtype=np.float32),
            "rewards": 1.0,
            "dones": True,
        }
        with TemporaryDirectory() as td:
            path = Path(td) / "demo.pkl"
            with path.open("wb") as f:
                pickle.dump([transition], f)

            out = io.StringIO()
            with contextlib.redirect_stdout(out):
                view_pkl.main([str(path), "--cli", "--index", "0"])

        text = out.getvalue()
        self.assertIn("Loaded:", text)
        self.assertIn("root: list len=1", text)
        self.assertIn("observations:", text)
        self.assertIn("head: ndarray shape=(1, 128, 128, 3) dtype=uint8", text)
        self.assertIn("actions: ndarray shape=(8,) dtype=float32", text)
        self.assertIn("Transition statistics:", text)

    def test_parser_uses_default_demo_path_and_gui_mode(self):
        import view_pkl

        args = view_pkl.build_parser().parse_args([])

        self.assertEqual(Path(args.path), view_pkl.DEFAULT_PKL_PATH)
        self.assertFalse(args.cli)

    def test_tree_entries_expose_transition_hierarchy(self):
        import view_pkl

        transition = {
            "observations": {
                "state": np.zeros((1, 8), dtype=np.float32),
                "head": np.zeros((1, 128, 128, 3), dtype=np.uint8),
            },
            "actions": np.zeros((8,), dtype=np.float32),
        }

        root_children = view_pkl.iter_tree_children([transition], "root", limit=10)
        self.assertEqual(root_children[0].path, "root[0]")
        self.assertTrue(root_children[0].has_children)

        transition_children = view_pkl.iter_tree_children(transition, "root[0]", limit=10)
        labels = [entry.label for entry in transition_children]
        self.assertIn("observations", labels)
        self.assertIn("actions", labels)

        obs_children = view_pkl.iter_tree_children(
            transition["observations"], "root[0].observations", limit=10
        )
        obs_labels = [entry.label for entry in obs_children]
        self.assertIn("head", obs_labels)


if __name__ == "__main__":
    unittest.main()
