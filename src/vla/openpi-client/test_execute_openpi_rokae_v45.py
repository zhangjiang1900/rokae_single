#!/usr/bin/env python3

import importlib.util
import pathlib
import unittest

import numpy as np


SCRIPT = pathlib.Path(__file__).with_name("execute_openpi_rokae_v45.py")


def load_v45():
    spec = importlib.util.spec_from_file_location("execute_openpi_rokae_v45", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class V45ReachLogicTest(unittest.TestCase):
    def test_reached_when_max_joint_gap_is_within_threshold(self):
        v45 = load_v45()
        target = np.radians([0.0, 10.0, 20.0, 30.0, 0.0, 5.0, 1.0])
        actual = np.radians([0.2, 9.4, 20.3, 29.6, -0.1, 5.5, 0.7])

        self.assertAlmostEqual(v45.max_joint_gap_deg(target, actual), 0.6, places=6)
        self.assertTrue(v45.should_stop_move(target, actual, reach_threshold_deg=1.0))

    def test_not_reached_when_any_joint_gap_exceeds_threshold(self):
        v45 = load_v45()
        target = np.radians([0.0, 10.0, 20.0, 30.0, 0.0, 5.0, 1.0])
        actual = np.radians([0.2, 8.5, 20.3, 29.6, -0.1, 5.5, 0.7])

        self.assertAlmostEqual(v45.max_joint_gap_deg(target, actual), 1.5, places=6)
        self.assertFalse(v45.should_stop_move(target, actual, reach_threshold_deg=1.0))


if __name__ == "__main__":
    unittest.main()
