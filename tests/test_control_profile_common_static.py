import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
COMMON = ROOT / "src/common/src/control_profile_common"


class ControlProfileCommonStaticTest(unittest.TestCase):
    def test_isolated_control_profile_interface_exists(self):
        message_path = COMMON / "msg/ControlProfile.msg"
        self.assertTrue(message_path.is_file())
        message = message_path.read_text(encoding="utf-8")
        for field in (
            "std_msgs/Header header",
            "string owner",
            "string profile",
            "bool active",
            "int32 mode",
            "float64 period_s",
            "string config_revision",
            "string config_fingerprint",
        ):
            self.assertIn(field, message)

        cmake = (COMMON / "CMakeLists.txt").read_text(encoding="utf-8")
        package = (COMMON / "package.xml").read_text(encoding="utf-8")
        self.assertIn("project(control_profile_common)", cmake)
        self.assertIn('"msg/ControlProfile.msg"', cmake)
        self.assertIn("<name>control_profile_common</name>", package)

    def test_existing_arm_and_system_messages_remain_profile_agnostic(self):
        arm_info = (
            ROOT / "src/common/src/arm_common/msg/ArmInfo.msg"
        ).read_text(encoding="utf-8")
        system_info = (
            ROOT / "src/common/src/system_common/msg/SystemInfo.msg"
        ).read_text(encoding="utf-8")
        for source in (arm_info, system_info):
            self.assertNotIn("control_profile", source)
            self.assertNotIn("servo_profile", source)
            self.assertNotIn("period_profile", source)

    def test_arm_and_system_publish_owner_specific_profile_topics(self):
        arm_driver_header = (
            ROOT / "src/arm/src/rokae_ar5_07.h"
        ).read_text(encoding="utf-8")
        arm_header = (
            ROOT / "src/arm/src/rokae_arm_driver_node_ar5.h"
        ).read_text(encoding="utf-8")
        arm_source = (
            ROOT / "src/arm/src/rokae_arm_driver_node_ar5.cpp"
        ).read_text(encoding="utf-8")
        system_header = (
            ROOT / "src/system/src/system_node_vr.h"
        ).read_text(encoding="utf-8")
        system_source = (
            ROOT / "src/system/src/system_node_vr.cpp"
        ).read_text(encoding="utf-8")

        self.assertIn(
            '#include "control_profile_common/msg/control_profile.hpp"',
            arm_header,
        )
        self.assertIn('"/arm/control_profile"', arm_source)
        self.assertIn("transient_local()", arm_source)
        self.assertIn('control_profile_msg.owner = "arm"', arm_source)
        self.assertIn("struct ServoProfileStatus", arm_driver_header)
        self.assertIn(
            "ServoProfileStatus getControlProfileStatus() const",
            arm_driver_header,
        )
        self.assertIn("mutable std::mutex control_profile_mtx_", arm_driver_header)
        self.assertEqual(arm_source.count("getControlProfileStatus()"), 1)
        self.assertNotIn("getActiveServoProfile()", arm_source)
        self.assertNotIn("getActiveServoPeriodSeconds()", arm_source)

        self.assertIn(
            '#include "control_profile_common/msg/control_profile.hpp"',
            system_header,
        )
        self.assertIn('"/system_vr/control_profile"', system_source)
        self.assertIn("transient_local()", system_source)
        self.assertIn('control_profile_msg.owner = "system"', system_source)
        self.assertIn("period_profile_", system_source)
        self.assertIn("system_period_s_", system_source)

        for path in (
            ROOT / "src/arm/CMakeLists.txt",
            ROOT / "src/arm/package.xml",
            ROOT / "src/system/CMakeLists.txt",
            ROOT / "src/system/package.xml",
        ):
            self.assertIn(
                "control_profile_common", path.read_text(encoding="utf-8")
            )

    def test_cartesian_home_uses_selected_system_profile_service(self):
        system_source = (
            ROOT / "src/system/src/system_node_vr.cpp"
        ).read_text(encoding="utf-8")
        coordinator_source = (
            ROOT
            / "src/system/src/plan/cartesian_servo_home_coordinator.cpp"
        ).read_text(encoding="utf-8")

        self.assertIn(
            "armServoServiceForProfile(selected_period_profile)",
            system_source,
        )
        self.assertIn("switch_servo_service", coordinator_source)
        self.assertNotIn(
            'node.create_client<SwitchServo>(\n            "/arm/switch_servo_rl"',
            coordinator_source,
        )
        self.assertNotIn("RL ServoL", coordinator_source)


if __name__ == "__main__":
    unittest.main()
