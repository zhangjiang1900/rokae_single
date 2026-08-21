import unittest
from pathlib import Path


class RecordServoModeStaticTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source = (Path(__file__).resolve().parents[1] / "record.py").read_text()

    def test_mode_comes_from_live_system_info_topic(self):
        self.assertIn("from system_common.msg import SystemInfo", self.source)
        self.assertIn('SERVO_MODE_TOPIC = "/system_vr/get_info"', self.source)
        self.assertIn("SystemInfo, SERVO_MODE_TOPIC, self._on_system_info", self.source)
        self.assertIn("msg.ctrl_mode == SERVO_MODE_CARTESIAN", self.source)
        self.assertIn("msg.ctrl_mode == SERVO_MODE_JOINT", self.source)

    def test_parameter_service_probe_is_removed(self):
        self.assertNotIn("GetParameters", self.source)
        self.assertNotIn("_poll_servo_mode", self.source)

    def test_exact_arm_and_system_profiles_gate_recording(self):
        self.assertIn(
            "from control_profile_common.msg import ControlProfile", self.source
        )
        self.assertIn(
            'ARM_CONTROL_PROFILE_TOPIC = "/arm/control_profile"', self.source
        )
        self.assertIn(
            'SYSTEM_CONTROL_PROFILE_TOPIC = "/system_vr/control_profile"',
            self.source,
        )
        self.assertIn("DurabilityPolicy.TRANSIENT_LOCAL", self.source)
        self.assertIn("validate_profile_pair", self.source)
        self.assertIn("_require_control_profile", self.source)
        self.assertGreaterEqual(self.source.count("_require_control_profile()"), 2)

    def test_profile_snapshot_is_monitored_and_finalized(self):
        self.assertIn("build_control_profile_snapshot", self.source)
        self.assertIn("mark_profile_inconsistent", self.source)
        self.assertIn('"control_profile.json"', self.source)
        self.assertIn("_write_control_profile_metadata", self.source)
        self.assertIn("_monitor_control_profile", self.source)


if __name__ == "__main__":
    unittest.main()
