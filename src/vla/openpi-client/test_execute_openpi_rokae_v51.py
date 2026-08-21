#!/usr/bin/env python3

import importlib.util
import pathlib
import unittest

import numpy as np


SCRIPT = pathlib.Path(__file__).with_name("execute_openpi_rokae_v51.py")


def load_v51():
    spec = importlib.util.spec_from_file_location("execute_openpi_rokae_v51", SCRIPT)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class V51OpenPiStylePlanTest(unittest.TestCase):
    def test_default_executes_full_chunk_horizon(self):
        v51 = load_v51()
        self.assertEqual(v51.DEFAULT_ACTIONS_TO_EXECUTE, v51.DEFAULT_PLAN_HORIZON)

    def test_sequential_plan_returns_configured_prefix_then_exhausts(self):
        v51 = load_v51()
        chunk = np.arange(4 * 8, dtype=np.float64).reshape(4, 8)
        plan = v51.SequentialActionPlan(horizon=4, actions_to_execute=2)

        plan.load(chunk, source="c1", chunk_t0=7, infer_ms=12.5, raw_horizon=4)

        for expected_index in range(2):
            item = plan.next_action()
            self.assertIsNotNone(item)
            self.assertEqual(item["action_index"], expected_index)
            self.assertEqual(item["cursor_after"], expected_index + 1)
            np.testing.assert_allclose(item["action"], chunk[expected_index])

        self.assertIsNone(plan.next_action())

    def test_actions_to_execute_is_clamped_to_raw_horizon(self):
        v51 = load_v51()
        chunk = np.arange(2 * 8, dtype=np.float64).reshape(2, 8)
        plan = v51.SequentialActionPlan(horizon=4, actions_to_execute=3)

        plan.load(chunk, source="c1", chunk_t0=7, infer_ms=12.5, raw_horizon=2)

        self.assertIsNotNone(plan.next_action())
        self.assertIsNotNone(plan.next_action())
        self.assertIsNone(plan.next_action())

    def test_normalize_chunk_pads_short_chunks_with_last_action(self):
        v51 = load_v51()
        chunk = np.arange(2 * 8, dtype=np.float64).reshape(2, 8)

        normalized = v51.normalize_chunk(chunk, horizon=4)

        self.assertEqual(normalized.shape, (4, 8))
        np.testing.assert_allclose(normalized[0], chunk[0])
        np.testing.assert_allclose(normalized[1], chunk[1])
        np.testing.assert_allclose(normalized[2], chunk[1])
        np.testing.assert_allclose(normalized[3], chunk[1])


if __name__ == "__main__":
    unittest.main()
