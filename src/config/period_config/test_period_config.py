import json
import tempfile
import unittest
from pathlib import Path

from period_config import load_period_config


class PeriodConfigTest(unittest.TestCase):
    def test_load_current_config(self):
        config = load_period_config(Path(__file__).with_name("period_config.json"))
        self.assertEqual(config.schema_version, 2)
        self.assertEqual(config.profile_names, (
            "vr_joint", "vr_cart", "vla_joint", "vla_cart",
            "rl_joint", "rl_cart", "cartesian",
        ))
        self.assertEqual(config.arm.vr_joint.servo_period_s, 0.008)
        self.assertEqual(config.arm.vla_cart.lookahead_s, 0.008)
        self.assertEqual(config.arm.rl_joint.gain, 0.0)
        self.assertEqual(config.system.vr_joint.control_period_s, 0.008)
        self.assertEqual(config.system.rl_cart.control_period_s, 0.008)
        self.assertEqual(config.arm.runtime.state_receive_period_s, 0.001)
        self.assertEqual(config.arm.runtime.state_publish_period_s, 0.008)
        self.assertAlmostEqual(config.vla.inference.action_period_s, 1.0 / 30.0)
        self.assertEqual(config.vla.inference.joint_writer_period_s, 0.008)
        self.assertEqual(config.vla.inference.cart_writer_period_s, 0.008)
        self.assertEqual(config.vla.inference.interpolation_period_s, 0.008)
        self.assertEqual(config.rl.inference.transition_period_s, 0.1)
        self.assertEqual(config.rl.data_transformer.demo_transition_period_s, 0.1)
        self.assertEqual(config.rl.data_transformer.classifier_sample_period_s, 0.1)

        # Compatibility accessors retain the current public surface.
        self.assertEqual(config.vr_joint.servo_period_s, 0.008)
        self.assertEqual(config.vla_joint.lookahead_s, 0.008)
        self.assertEqual(config.cartesian.servo_period_s, 0.008)
        self.assertEqual(config.cartesian.lookahead_s, 0.008)
        self.assertAlmostEqual(config.vla_action_period_s, 1.0 / 30.0)
        self.assertAlmostEqual(config.rl_transition_period_s, 0.1)
        self.assertAlmostEqual(config.v5_interpolation_period_s, 0.008)

    def test_current_config_has_only_owner_sections(self):
        source = json.loads(
            Path(__file__).with_name("period_config.json").read_text(encoding="utf-8")
        )
        for legacy_key in ("pipelines", "data_cadence", "v5", "telemetry"):
            self.assertNotIn(legacy_key, source)
        for owner in ("arm", "system", "vla", "rl"):
            self.assertIn(owner, source)

    def test_rejects_schema_version_one(self):
        source = json.loads(
            Path(__file__).with_name("period_config.json").read_text(encoding="utf-8")
        )
        source["schema_version"] = 1
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "period_config.json"
            path.write_text(json.dumps(source), encoding="utf-8")
            with self.assertRaisesRegex(
                ValueError, "unsupported period config schema_version"
            ):
                load_period_config(path)

    def test_rejects_millisecond_value_in_seconds_field(self):
        source = json.loads(
            Path(__file__).with_name("period_config.json").read_text(encoding="utf-8")
        )
        source["arm"]["vr_joint"]["sdk"]["servo_period_s"] = 8.0
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "period_config.json"
            path.write_text(json.dumps(source), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "servo_period_s"):
                load_period_config(path)

    def test_rejects_missing_sdk_parameter(self):
        source = json.loads(
            Path(__file__).with_name("period_config.json").read_text(encoding="utf-8")
        )
        del source["arm"]["cartesian"]["sdk"]["gain"]
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "period_config.json"
            path.write_text(json.dumps(source), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "gain"):
                load_period_config(path)

    def test_rejects_invalid_vla_interpolation_period(self):
        source = json.loads(
            Path(__file__).with_name("period_config.json").read_text(encoding="utf-8")
        )
        source["vla"]["inference"]["interpolation_period_s"] = 0.0
        with tempfile.TemporaryDirectory() as temp_dir:
            path = Path(temp_dir) / "period_config.json"
            path.write_text(json.dumps(source), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "vla.inference.interpolation_period_s"):
                load_period_config(path)


if __name__ == "__main__":
    unittest.main()
