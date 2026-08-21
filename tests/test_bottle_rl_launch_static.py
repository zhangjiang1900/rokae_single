import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
RUN_LEARNER = ROOT / (
    "src/reinforcement_learning/hil-serl/examples/experiments/"
    "bottle_insertion/run_learner.sh"
)


class BottleRlLaunchStaticTest(unittest.TestCase):
    def test_learner_requires_latest_v8_manifest_semantics(self):
        script = RUN_LEARNER.read_text(encoding="utf-8")

        self.assertIn("MANIFEST_SCHEMA_VERSION = 8", script)
        self.assertIn(
            'manifest.get("schema_version") != MANIFEST_SCHEMA_VERSION',
            script,
        )
        self.assertIn('cfg.get("timing_semantics")', script)
        self.assertIn('!= "all_adjacent_source_transitions_retimed"', script)
        self.assertIn(
            'cfg.get("source_timestamps_role") != "provenance_only"',
            script,
        )
        self.assertIn("retained_adjacent_transitions", script)
        self.assertNotIn("selected_endpoint_transitions", script)
        self.assertNotIn(
            "Demo cadence does not match central RL transition period",
            script,
        )
        self.assertNotIn("runtime_hz=", script)

    def test_manifest_schema_and_action_contract_versions_remain_separate(self):
        script = RUN_LEARNER.read_text(encoding="utf-8")

        self.assertIn("MANIFEST_SCHEMA_VERSION = 8", script)
        self.assertIn("assert contract_version == 7", script)
        self.assertIn(
            'cfg.get("action_contract_version") != contract_version',
            script,
        )
        self.assertNotIn(
            'manifest.get("schema_version") != contract_version',
            script,
        )


if __name__ == "__main__":
    unittest.main()
