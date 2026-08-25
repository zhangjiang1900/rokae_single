import importlib.util
import sys
import unittest
from pathlib import Path

import numpy as np


MODULE_PATH = (
    Path(__file__).resolve().parents[1]
    / "src"
    / "reinforcement_learning"
    / "reward_mark.py"
)


def _load_reward_mark():
    if not MODULE_PATH.is_file():
        return None
    spec = importlib.util.spec_from_file_location("reward_mark", MODULE_PATH)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    return module


reward_mark = _load_reward_mark()


class RewardRuleTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(
            reward_mark,
            "standalone src/reinforcement_learning/reward_mark.py is missing",
        )

    def test_later_inclusive_ranges_override_earlier_ranges(self):
        rules = [
            reward_mark.RewardRule(2, 5, 1.0),
            reward_mark.RewardRule(5, 5, 100.0),
        ]

        actual = reward_mark.build_reward_array(6, rules)

        np.testing.assert_array_equal(actual, [0, 1, 1, 1, 100, 0])
        self.assertEqual(actual.dtype, np.dtype(np.float32))

    def test_rule_validation_rejects_invalid_frames_and_nonfinite_values(self):
        invalid = [
            (0, 1, 1),
            (3, 2, 1),
            (1, 7, 1),
            (1.5, 2, 1),
            (True, 2, 1),
            (1, 1, np.nan),
            (1, 1, np.inf),
            (1, 1, "not-a-number"),
        ]
        for start, end, value in invalid:
            with self.subTest(start=start, end=end, value=value):
                with self.assertRaises(reward_mark.RewardMarkError):
                    reward_mark.validate_rule(start, end, value, frame_count=6)

    def test_success_is_a_required_binary_integer(self):
        self.assertEqual(reward_mark.validate_is_success(0), np.uint8(0))
        self.assertEqual(reward_mark.validate_is_success(1), np.uint8(1))
        for value in (None, -1, 2, True, False, 1.0, "1"):
            with self.subTest(value=value):
                with self.assertRaises(reward_mark.RewardMarkError):
                    reward_mark.validate_is_success(value)


if __name__ == "__main__":
    unittest.main()
