import tempfile
import unittest
from pathlib import Path

import h5py
import numpy as np

from h5_quality import h5_motion_stats


class H5QualityTest(unittest.TestCase):
    def test_stationary_uses_physical_speed_and_repeat_stays_separate(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "quality.h5"
            timestamp_ns = np.asarray([0, 20_000_000, 40_000_000], dtype=np.int64)
            # 0.001 degree per 20 ms = 0.05 degree/s: not repeated, but stationary
            # under the documented 0.1 degree/s physical threshold.
            joint_rad = np.radians(
                np.asarray([[0.0] * 7, [0.001] * 7, [0.002] * 7], dtype=np.float64)
            )
            position = np.asarray(
                [[0.4, 0.0, 0.3], [0.4, 0.0, 0.3], [0.4, 0.0, 0.3]],
                dtype=np.float64,
            )
            orientation = np.asarray(
                [[1.0, 0.0, 0.0, 0.0]] * 3,
                dtype=np.float64,
            )
            with h5py.File(path, "w") as hf:
                hf.create_dataset("timestamp", data=timestamp_ns)
                hf.create_dataset("joints/state/arm/position", data=joint_rad)
                hf.create_dataset("joints/action/arm/position", data=joint_rad)
                hf.create_dataset("joints/state/end/position", data=position)
                hf.create_dataset("joints/state/end/orientation", data=orientation)
                hf.create_dataset("joints/action/end/position", data=position)
                hf.create_dataset("joints/action/end/orientation", data=orientation)

            stats = h5_motion_stats(path)

        self.assertEqual(stats["n"], 3)
        self.assertEqual(stats["joint"]["state"]["repeat"], 0.0)
        self.assertEqual(stats["joint"]["state"]["stationary"], 1.0)
        self.assertAlmostEqual(
            stats["joint"]["state"]["speed_p95_deg_s"], 0.05, places=6
        )
        self.assertEqual(stats["tcp"]["state"]["repeat"], 1.0)
        self.assertEqual(stats["tcp"]["state"]["stationary"], 1.0)


if __name__ == "__main__":
    unittest.main()
