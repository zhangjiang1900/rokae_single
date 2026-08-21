import json
import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CPP = ROOT / "src/arm/src/rokae_ar5_07.cpp"
HEADER = ROOT / "src/arm/src/rokae_ar5_07.h"
DRIVER_NODE_CPP = ROOT / "src/arm/src/rokae_arm_driver_node_ar5.cpp"
VLA_V3 = ROOT / "src/vla/openpi-client/execute_openpi_rokae_v3.py"
VLA_V4 = ROOT / "src/vla/openpi-client/execute_openpi_rokae_v4.py"
VLA_FINAL = ROOT / "src/vla/openpi-client/execute_openpi_rokae_final.py"
RL_ENV = ROOT / "src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/rokae_env.py"
CAS_PLAN = ROOT / "src/system/src/plan/remote_plan_rokae_cas_test.cpp"
HIL_PLAN = ROOT / "src/system/src/plan/remote_plan_rokae_hil_intervention.cpp"
ARM_CONFIG = ROOT / "src/config/arm_config"
PERIOD_CONFIG = ROOT / "src/config/period_config/period_config.json"


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


def function_body(source: str, signature: str) -> str:
    start = source.find(signature)
    if start < 0:
        raise AssertionError(f"missing function signature: {signature}")
    brace = source.find("{", start)
    if brace < 0:
        raise AssertionError(f"missing function body: {signature}")
    depth = 0
    for index in range(brace, len(source)):
        char = source[index]
        if char == "{":
            depth += 1
        elif char == "}":
            depth -= 1
            if depth == 0:
                return source[brace + 1:index]
    raise AssertionError(f"unterminated function body: {signature}")


class RokaeRlCartesianServoStaticTest(unittest.TestCase):
    def test_rl_cart_sdk_loop_is_fast_while_policy_stays_10hz(self):
        config = json.loads(read(PERIOD_CONFIG))

        self.assertEqual(
            config["arm"]["rl_cart"]["sdk"]["servo_period_s"],
            0.008,
        )
        self.assertEqual(
            config["arm"]["rl_cart"]["sdk"]["lookahead_s"],
            0.1,
        )
        self.assertEqual(
            config["arm"]["runtime"]["state_receive_period_s"],
            0.001,
        )
        self.assertEqual(
            config["system"]["rl_cart"]["control_period_s"],
            0.1,
        )
        self.assertEqual(
            config["rl"]["inference"]["transition_period_s"],
            0.1,
        )

    def test_rl_cartesian_feedback_publishes_only_fresh_sdk_packets(self):
        cpp = read(CPP)
        body = function_body(cpp, "void *AR5::_controlThreadFunc_Cas")

        self.assertIn("received_state_bytes", body)
        fresh_body = function_body(body, "if (received_state_bytes > 0)")
        self.assertIn("RtSupportedFields::tcpPose_m", fresh_body)
        self.assertIn("RtSupportedFields::jointPos_m", fresh_body)
        self.assertIn("dc.shmArmOut.set(&dc.armOut)", fresh_body)

    def test_vr_and_rl_cartesian_filters_have_separate_lowercase_files(self):
        cas = read(CAS_PLAN)
        hil = read(HIL_PLAN)

        self.assertIn('"cart_filter_vr.json"', cas)
        self.assertIn('"cart_filter_home_vr.json"', cas)
        self.assertIn('"cart_filter_rl.json"', hil)
        self.assertIn('"cart_filter_home_rl.json"', hil)
        for name in (
            "cart_filter_vr.json",
            "cart_filter_home_vr.json",
            "cart_filter_rl.json",
            "cart_filter_home_rl.json",
        ):
            self.assertTrue((ARM_CONFIG / name).is_file())
            self.assertEqual(name, name.lower())
        self.assertNotIn('"Cart_filter.json"', cas + hil)
        self.assertNotIn('"cart_filter_home.json"', cas + hil)

    def test_explicit_profiles_have_services_and_active_consumers(self):
        driver = read(DRIVER_NODE_CPP)
        for domain in ("vr", "vla", "rl"):
            for geometry in ("joint", "cart"):
                self.assertIn(
                    f'"/arm/switch_servo_{domain}_{geometry}"', driver
                )

        self.assertIn('"/arm/switch_servo_vla_joint"', read(VLA_V3))
        self.assertIn('"/arm/switch_servo_vla_cart"', read(VLA_V3))
        self.assertIn('"/arm/switch_servo_vla_cart"', read(VLA_V4))
        self.assertIn('"/arm/switch_servo_vla_cart"', read(VLA_FINAL))
        self.assertIn('"/arm/switch_servo_rl_cart"', read(RL_ENV))

    def test_control_thread_names_are_vr_joint_and_rl_cartesian(self):
        cpp = read(CPP)
        header = read(HEADER)

        self.assertIn("void *_controlThreadFunc_joint();", header)
        self.assertIn("void *_controlThreadFunc_VLA();", header)
        self.assertIn("bool switchServoMode_vr(bool servo_mode);", header)
        self.assertNotRegex(header, re.compile(r"void\s+\*_controlThreadFunc_v2\s*\("))
        self.assertNotRegex(header, re.compile(r"bool\s+switchServoMode_v4\s*\("))
        self.assertRegex(cpp, re.compile(r"void\s+\*AR5::_controlThreadFunc_joint\s*\("))
        self.assertRegex(cpp, re.compile(r"void\s+\*AR5::_controlThreadFunc_VLA\s*\("))
        self.assertRegex(cpp, re.compile(r"bool\s+AR5::switchServoMode_vr\s*\("))
        self.assertNotRegex(cpp, re.compile(r"void\s+\*AR5::_controlThreadFunc_v2\s*\("))
        self.assertNotRegex(cpp, re.compile(r"bool\s+AR5::switchServoMode_v4\s*\("))

    def test_control_thread_waits_then_dispatches_by_servo_mode(self):
        cpp = read(CPP)
        thread_entry = function_body(cpp, "void* AR5::threadFuncControl")

        self.assertIn("while (ar5_driver->is_driver_run_left)", thread_entry)
        self.assertIn("rt_cartesian_servo_active_", thread_entry)
        self.assertIn("rt_vla_servo_active_", thread_entry)
        self.assertIn("rt_joint_servo_active_", thread_entry)
        self.assertIn("_controlThreadFunc_joint()", thread_entry)
        self.assertIn("_controlThreadFunc_VLA()", thread_entry)
        self.assertIn("_controlThreadFunc_Cas()", thread_entry)
        self.assertIn("clock_nanosleep", thread_entry)

    def test_old_servo_loop_state_has_been_removed(self):
        header = read(HEADER)
        cpp = read(CPP)
        removed_state = [
            "rt_joint_servo_started_",
            "rt_use_control_loop_fallback_",
            "rt_use_control_loop_v3_",
            "rt_control_loop_v3_started_",
            "rt_use_control_loop_v4_",
            "rt_control_loop_v4_started_",
            "rt_use_control_loop_v5_",
            "rt_control_loop_v5_started_",
            "rt_use_control_loop_v6_",
            "rt_control_loop_v6_started_",
            "rt_use_control_loop_v7_",
            "rt_control_loop_v7_started_",
            "rt_use_control_loop_rl_cartesian_",
            "follow_model_v3_",
            "follow_position_v3_",
            "rt_v2_callback_seen_",
            "rt_v2_callback_count_",
            "rt_v3_",
            "rt_v4_",
            "rt_v5_",
            "rt_v6_",
            "rt_v7_",
        ]
        for name in removed_state:
            self.assertNotIn(name, header)
            self.assertNotIn(name, cpp)

        self.assertIn("rt_servo_started_", header)
        self.assertIn("rt_joint_servo_active_", header)
        self.assertIn("rt_vla_servo_active_", header)
        self.assertIn("rt_cartesian_servo_active_", header)

    def test_joint_and_cartesian_loops_return_to_dispatcher_on_mode_change(self):
        cpp = read(CPP)
        joint_body = function_body(cpp, "void *AR5::_controlThreadFunc_joint")
        vla_body = function_body(cpp, "void *AR5::_controlThreadFunc_VLA")
        cart_body = function_body(cpp, "void *AR5::_controlThreadFunc_Cas")

        self.assertIn("rt_cartesian_servo_active_", joint_body)
        self.assertIn("rt_vla_servo_active_", joint_body)
        self.assertIn("!rt_joint_servo_active_", joint_body)
        self.assertIn("return nullptr", joint_body)
        self.assertIn("rt_cartesian_servo_active_", vla_body)
        self.assertIn("rt_joint_servo_active_", vla_body)
        self.assertIn("!rt_vla_servo_active_", vla_body)
        self.assertIn("return nullptr", vla_body)
        self.assertIn("!rt_cartesian_servo_active_", cart_body)
        self.assertIn("rt_joint_servo_active_", cart_body)
        self.assertIn("rt_vla_servo_active_", cart_body)
        self.assertIn("return nullptr", cart_body)

    def test_rl_switch_starts_cartesian_servo_and_primes_current_pose(self):
        cpp = read(CPP)
        legacy_body = function_body(cpp, "bool AR5::switchServoMode_RL")
        body = function_body(cpp, "bool AR5::switchServoModeCartesianImpl")

        self.assertIn("PeriodProfile::CartesianLegacy", legacy_body)
        self.assertIn("switchServoModeCartesianImpl", legacy_body)
        self.assertIn("struct SwitchingGuard", body)
        self.assertIn("switching_guard(this)", body)
        self.assertIn("rt_switching_.store(true)", body)
        self.assertIn("rt_switching_.store(false)", body)
        self.assertIn("RtSupportedFields::tcpPose_m", body)
        self.assertIn("RtControllerMode::cartesianPosition", body)
        self.assertIn("rokae::CartesianPosition", body)
        self.assertIn("left_arm_cart", body)
        self.assertRegex(body, re.compile(r"sendCommand\s*\(\s*cmd_cart"))
        self.assertIn("rt_cartesian_servo_active_ = true", body)
        self.assertIn("rt_cartesian_servo_active_ = false", body)
        self.assertIn("rt_joint_servo_active_ = false", body)
        self.assertIn("rt_vla_servo_active_ = false", body)
        self.assertNotIn("cmd_joint_value_left", body)
        self.assertNotIn("cmdCartEuler", body)

    def test_cartesian_thread_reads_cartesian_shm_and_sends_cartesian_position(self):
        cpp = read(CPP)
        body = function_body(cpp, "void *AR5::_controlThreadFunc_Cas")

        self.assertIn("rt_cartesian_servo_active_", body)
        self.assertIn("dc.armIn.left_arm_cart", body)
        self.assertIn("rokae::CartesianPosition", body)
        self.assertIn("postureToTransArray", body)
        self.assertRegex(body, re.compile(r"sendCommand\s*\(\s*cmd_cart"))
        self.assertRegex(body, re.compile(r"/\s*1000(?:\.0)?"))
        self.assertIn("deg2rad", body)
        self.assertNotIn("dc.armIn.left_arm_joints", body)
        self.assertNotIn("sendCommand(cmd_joint_value_left)", body)
        self.assertNotIn("cmdCartEuler", body)

    def test_joint_thread_preserves_joint_servo_path_only(self):
        cpp = read(CPP)
        body = function_body(cpp, "void *AR5::_controlThreadFunc_joint")

        self.assertIn("rt_joint_servo_active_", body)
        self.assertIn("dc.armIn.left_arm_joints", body)
        self.assertIn("sendCommand(cmd_joint_value_left)", body)
        self.assertNotIn("follow_position", body)
        self.assertNotIn("v7_active", body)
        self.assertNotIn("dc.armIn.left_arm_cart", body)
        self.assertIn("servo_period_s_", body)

    def test_vla_thread_is_separate_30hz_joint_servo_path(self):
        cpp = read(CPP)
        header = read(HEADER)
        body = function_body(cpp, "void *AR5::_controlThreadFunc_VLA")

        self.assertIn("double servo_period_vla_s_ = 0.0", header)
        self.assertIn("servo_profiles_", header)
        self.assertIn("rt_vla_servo_active_", body)
        self.assertIn("dc.armIn.left_arm_joints", body)
        self.assertIn("sendCommand(cmd_joint_value_left)", body)
        self.assertIn("servo_period_vla_s_", body)
        self.assertNotIn("left_arm_cart", body)

    def test_vr_and_vla_joint_switches_clear_rl_cartesian_branch(self):
        cpp = read(CPP)
        vr_wrapper = function_body(cpp, "bool AR5::switchServoMode_vr")
        vla_wrapper = function_body(cpp, "bool AR5::switchServoMode_VLA")
        vr_body = function_body(cpp, "bool AR5::switchServoModeVrJointImpl")
        vla_body = function_body(cpp, "bool AR5::switchServoModeDirectJointImpl")

        self.assertIn("switchServoModeVrJoint", vr_wrapper)
        self.assertIn("switchServoModeVlaJoint", vla_wrapper)
        self.assertIn("RtControllerMode::jointPosition", vr_body)
        self.assertIn("rt_joint_servo_active_ = true", vr_body)
        self.assertIn("rt_vla_servo_active_ = false", vr_body)
        self.assertIn("rt_cartesian_servo_active_ = false", vr_body)
        self.assertIn("RtControllerMode::jointPosition", vla_body)
        self.assertRegex(
            vla_body,
            re.compile(r"setServoJoint\s*\(\s*servo_period_vla_s_"),
        )
        self.assertIn("rt_vla_servo_active_ = true", vla_body)
        self.assertIn("rt_joint_servo_active_ = false", vla_body)
        self.assertIn("rt_cartesian_servo_active_ = false", vla_body)

    def test_driver_no_longer_references_removed_ar5_methods(self):
        header = read(HEADER)
        cpp = read(DRIVER_NODE_CPP)

        removed_methods = [
            "switchServoMode(bool",
            "switchServoMode_v2",
            "switchServoMode_v3",
            "switchServoMode_v5",
            "switchServoMode_v6",
            "switchServoMode_v7",
            "ensureServoModeByCommandFlag",
            "calCartesionDistances",
        ]
        for method in removed_methods:
            self.assertNotIn(method, header)
            self.assertNotIn(f"ar5_arm_driver->{method}", cpp)

        servo_move_body = function_body(cpp, "void RokaeArmDriverNode::handle_servo_move_enable(")
        switch_body = function_body(cpp, "void RokaeArmDriverNode::handle_arm_switch_servo(")
        set_cart_body = function_body(cpp, "void RokaeArmDriverNode::handle_arm_set_cart(")
        circular_body = function_body(cpp, "void RokaeArmDriverNode::handle_arm_set_circular(")

        self.assertIn("switchServoMode_vr", servo_move_body)
        self.assertIn("switchServoMode_vr", switch_body)
        self.assertIn("cartesian_distance", set_cart_body)
        self.assertIn("cartesian_distance", circular_body)

    def test_set_joint_prepares_nrt_after_realtime_servo(self):
        cpp = read(CPP)
        body = function_body(cpp, "bool AR5::setJoint_left")

        self.assertIn("struct SwitchingGuard", body)
        self.assertIn("switching_guard(this)", body)
        self.assertIn("rt_cartesian_servo_active_ = false", body)
        self.assertIn("rt_joint_servo_active_ = false", body)
        self.assertIn("rt_vla_servo_active_ = false", body)
        self.assertIn("stopServoJoint", body)
        self.assertIn("stopReceiveRobotState", body)
        self.assertIn("MotionControlMode::NrtCommand", body)
        self.assertLess(body.find("MotionControlMode::NrtCommand"), body.find("MoveAbsJCommand"))

    def test_set_joint_service_returns_human_readable_message(self):
        cpp = read(DRIVER_NODE_CPP)
        body = function_body(cpp, "void RokaeArmDriverNode::handle_arm_set_joints(")

        self.assertIn("response->message", body)
        self.assertIn("set_joint home/move reached target", body)
        self.assertIn("setJoint_left failed", body)

    def test_driver_node_does_not_keep_dead_servo_parameters_or_handlers(self):
        header = read(ROOT / "src/arm/src/rokae_arm_driver_node_ar5.h")
        cpp = read(DRIVER_NODE_CPP)

        removed_node_symbols = [
            "switch_servo_impl",
            "handle_arm_switch_servo_v2",
            "handle_arm_switch_servo_v3",
        ]
        for symbol in removed_node_symbols:
            self.assertNotIn(symbol, header)
            self.assertNotIn(symbol, cpp)

        removed_parameters = [
            "vr_teleop_enabled",
            "vr_teleop_use_rotation",
            "vr_teleop_position_limit_mm",
            "vr_teleop_ik_period_ms",
            "vr_teleop_sim_udp",
            "vr_teleop_sim_udp_sample_period_ms",
        ]
        for parameter in removed_parameters:
            self.assertNotIn(f'declare_parameter("{parameter}"', cpp)

        switch_body = function_body(
            cpp, "void RokaeArmDriverNode::handle_arm_switch_servo(")
        self.assertIn("switchServoMode_vr", switch_body)
        self.assertNotIn("get_parameter", switch_body)


if __name__ == "__main__":
    unittest.main()
