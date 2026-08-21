import unittest

from record_control_profile import (
    action_space_for_profile,
    build_control_profile_snapshot,
    validate_profile_pair,
)


def state(owner, profile="vr_joint", **overrides):
    result = {
        "owner": owner,
        "profile": profile,
        "active": True,
        "mode": 2 if owner == "arm" else 4,
        "period_s": 0.008,
        "config_revision": "schema-v2",
        "config_fingerprint": "abc123",
        "received_monotonic": 10.0,
    }
    result.update(overrides)
    return result


class RecordControlProfileTest(unittest.TestCase):
    def test_valid_pair_is_ready_without_requiring_equal_periods(self):
        system = state("system", period_s=0.010)
        arm = state("arm", period_s=0.008)
        result = validate_profile_pair(system, arm, now_monotonic=10.5)
        self.assertTrue(result["ready"])
        self.assertEqual(result["profile"], "vr_joint")
        self.assertEqual(result["reason"], "ready: vr_joint")

    def test_missing_stale_and_inactive_states_are_rejected(self):
        arm = state("arm")
        self.assertIn(
            "missing system",
            validate_profile_pair(None, arm, 10.5)["reason"],
        )
        stale_system = state("system", received_monotonic=8.0)
        self.assertIn(
            "stale system",
            validate_profile_pair(stale_system, arm, 10.5)["reason"],
        )
        inactive_arm = state("arm", active=False)
        self.assertIn(
            "arm inactive",
            validate_profile_pair(state("system"), inactive_arm, 10.5)["reason"],
        )

    def test_profile_and_config_mismatches_are_rejected(self):
        arm = state("arm")
        wrong_profile = state("system", profile="vr_cart")
        result = validate_profile_pair(wrong_profile, arm, 10.5)
        self.assertFalse(result["ready"])
        self.assertIn("profile mismatch", result["reason"])

        wrong_config = state("system", config_fingerprint="different")
        result = validate_profile_pair(wrong_config, arm, 10.5)
        self.assertFalse(result["ready"])
        self.assertIn("config mismatch", result["reason"])

    def test_snapshot_omits_process_local_receive_clock(self):
        snapshot = build_control_profile_snapshot(
            state("system"), state("arm"), "2026-08-06T20:00:00+08:00"
        )
        self.assertEqual(snapshot["schema_version"], 1)
        self.assertEqual(snapshot["profile"], "vr_joint")
        self.assertTrue(snapshot["profiles_match"])
        self.assertTrue(snapshot["profile_consistent"])
        self.assertNotIn("received_monotonic", snapshot["system"])
        self.assertNotIn("received_monotonic", snapshot["arm"])

    def test_action_space_comes_from_exact_profile(self):
        for profile in ("vr_joint", "vla_joint", "rl_joint"):
            self.assertEqual(action_space_for_profile(profile), "joint")
        for profile in ("vr_cart", "vla_cart", "rl_cart", "cartesian"):
            self.assertEqual(action_space_for_profile(profile), "cartesian")
        self.assertIsNone(action_space_for_profile("none"))


if __name__ == "__main__":
    unittest.main()
