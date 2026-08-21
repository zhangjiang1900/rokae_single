import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
HIL_CPP = ROOT / "src/system/src/plan/remote_plan_rokae_hil_intervention.cpp"
HIL_H = ROOT / "src/system/src/plan/remote_plan_rokae_hil_intervention.h"
ORIGINAL_CPP = ROOT / "src/system/src/plan/remote_plan_rokae_cas_test.cpp"
MANAGER_CPP = ROOT / "src/system/src/manager/manager.cpp"
MANAGER_H = ROOT / "src/system/src/manager/manager.h"
SYSTEM_NODE_VR_CPP = ROOT / "src/system/src/system_node_vr.cpp"
VR_RECORD = ROOT / "VR_record.sh"
RL_EXECUTE = ROOT / "RL_execute.sh"
TRAIN_RLPD = ROOT / "src/reinforcement_learning/hil-serl/examples/train_rlpd.py"
RUN_ACTOR = ROOT / (
    "src/reinforcement_learning/hil-serl/examples/experiments/"
    "bottle_insertion/run_actor.sh"
)
ROKAE_INTERVENTION = ROOT / (
    "src/reinforcement_learning/hil-serl/serl_robot_infra/rokae_env/"
    "rokae_intervention.py"
)


def read(path: Path) -> str:
    return path.read_text(encoding="utf-8")


class RokaeHilInterventionStaticTest(unittest.TestCase):
    def test_hil_plan_is_registered_under_a_separate_fsm_mode(self):
        manager_h = read(MANAGER_H)
        manager_cpp = read(MANAGER_CPP)
        system_node = read(SYSTEM_NODE_VR_CPP)

        self.assertIn("RemoteHil = 6", manager_h)
        self.assertIn("RemotePlanRokaeHilInterventionClass", read(HIL_H))
        self.assertIn(
            "std::make_shared<Plan::RemotePlanRokaeHilInterventionClass>()",
            manager_cpp,
        )
        self.assertIn(
            'fsm.addCommon(*_remote_hil, KeyEnum::RemoteHil, "RemoteHil", 0)',
            manager_cpp,
        )
        self.assertIn('remote_plan_type == "rl_cart"', system_node)
        self.assertNotIn('remote_plan_type == "hil"', system_node)
        self.assertNotIn('remote_plan_type == "remote_hil"', system_node)
        self.assertIn("remote_ctrl_mode_ = 6", system_node)

    def test_rl_cart_is_the_only_external_hil_selector_and_arm_service(self):
        selector = "remote_plan_type:=rl_cart"

        self.assertIn(selector, read(RUN_ACTOR))
        self.assertIn(selector, read(ROKAE_INTERVENTION))
        self.assertIn(selector, read(RL_EXECUTE))
        self.assertNotIn("remote_plan_type:=hil", read(RUN_ACTOR))
        self.assertNotIn("remote_plan_type:=hil", read(ROKAE_INTERVENTION))
        self.assertNotIn("remote_plan_type:=hil", read(RL_EXECUTE))
        self.assertIn("/arm/switch_servo_rl_cart", read(HIL_CPP))
        self.assertNotIn("/arm/switch_servo_rl before intervention", read(HIL_CPP))

    def test_invalid_external_selector_exits_system_node_with_failure(self):
        system_node = read(SYSTEM_NODE_VR_CPP)
        main_body = system_node.split("int main(int argc, char **argv)", 1)[1]
        catch_body = main_body.split(
            "catch (const std::exception &e)", 1
        )[1].split("return 0;", 1)[0]

        self.assertIn("return 1;", catch_body)

    def test_rl_execute_training_section_uses_latest_demo_contract(self):
        training_section = read(RL_EXECUTE).split("#learner", 1)[1]

        self.assertIn(
            "/record_data/2026-08-07/rl_derived/v8_10hz/demo",
            training_section,
        )
        self.assertIn(
            "/record_data/2026-08-07/rl_crop.json",
            training_section,
        )
        self.assertIn(
            "/checkpoint/reward_classifier/reward_classifier_08_07_grasp",
            training_section,
        )
        self.assertIn("bottle_cartesian_eef_v7_grasp_08_07_run_01", training_section)
        self.assertNotIn("bottle_cartesian_eef_v6", training_section)
        self.assertNotIn("2026-07-27_15-11-58/demo", training_section)

    def test_hil_plan_gates_arm_and_gripper_writes_together(self):
        cpp = read(HIL_CPP)

        self.assertIn("bool write_intervention_command = false", cpp)
        self.assertIn("if (write_intervention_command)", cpp)
        self.assertIn("writeCartesianCommand(command_pose, outRef);", cpp)
        self.assertIn("writeGripper(outRef);", cpp)
        self.assertIn("final ServoL target preserved, plan is read-only", cpp)
        self.assertIn("resetCartesianTracker(current_tf, current_pose);", cpp)
        self.assertIn("qm_.resetCache(true, false);", cpp)

    def test_hil_lb_edges_zero_reanchor_and_release_without_feedback_write(self):
        cpp = read(HIL_CPP)
        header = read(HIL_H)

        self.assertNotIn("intervention_owned_last_cycle_", header)
        self.assertIn("readCurrentCartesianCommand", header)
        self.assertIn("dc.shmArmIn.get(&dc.armIn, true);", cpp)
        self.assertIn("resetCartesianTracker(command_tf, command_anchor_pose);", cpp)
        self.assertIn(
            "std::copy_n(\n                        command_cart,\n"
            "                        kCartesianDof,\n"
            "                        last_command_cart_);",
            cpp,
        )
        self.assertIn("left_remote_cmd_.pos_delta.setZero();", cpp)
        self.assertIn("left_remote_cmd_.rot_delta.setIdentity();", cpp)
        self.assertIn("LB rising command-continuity anchor", cpp)
        self.assertIn("from armIn xyz_mm=[", cpp)
        self.assertIn("armOut_command_position_gap_mm=", cpp)
        self.assertIn("HIL invalid armIn command; release LB before retry", cpp)
        self.assertNotIn("LB rising re-anchor from armOut", cpp)
        self.assertIn("final ServoL target preserved, plan is read-only", cpp)
        self.assertNotIn("writeCartesianCommand(current_pose, outRef);", cpp)
        self.assertNotIn("live pose copied to armIn", cpp)

    def test_hil_can_wait_read_only_until_servol_primes_cartesian_state(self):
        cpp = read(HIL_CPP)
        hey_start = cpp.index(
            "bool RemotePlanRokaeHilInterventionClass::hey("
        )
        run_start = cpp.index(
            "bool RemotePlanRokaeHilInterventionClass::run("
        )
        hey_body = cpp[hey_start:run_start]
        missing_feedback_branch = hey_body.split(
            "if (!readCurrentTcp(current_tf, current_pose))", 1
        )[1].split("resetCartesianTracker(current_tf, current_pose);", 1)[0]

        self.assertIn("last_command_cart_valid_ = false;", hey_body)
        self.assertIn(
            "HIL waiting for valid Cartesian feedback / RL ServoL; read-only",
            missing_feedback_branch,
        )
        self.assertIn("updateRobotTelemetry(outRef);", missing_feedback_branch)
        self.assertIn("return true;", missing_feedback_branch)
        self.assertNotIn("return false;", missing_feedback_branch)
        self.assertNotIn("writeCartesianCommand", missing_feedback_branch)
        self.assertNotIn("writeGripper", missing_feedback_branch)

        run_body = cpp[run_start:]
        invalid_feedback_branch = run_body.split(
            "if (!readCurrentTcp(current_tf, current_pose))", 1
        )[1].split("updateRobotTelemetry(outRef);", 2)[1]
        self.assertIn(
            "HIL invalid arm feedback; no intervention command written",
            invalid_feedback_branch,
        )
        self.assertIn("return quitFlag;", invalid_feedback_branch)

    def test_hil_x_reset_is_actor_owned_and_not_inserted_into_replay(self):
        cpp = read(HIL_CPP)
        intervention = read(ROKAE_INTERVENTION)
        train_rlpd = read(TRAIN_RLPD)

        self.assertIn("left_remote_cmd_.init_flag = false;", cpp)
        self.assertIn('"/system_vr/vr_state"', intervention)
        self.assertIn("wait_for_reset_request", intervention)
        self.assertIn("skip_replay_transition", intervention)
        self.assertIn("if not skip_replay_transition:", train_rlpd)

    def test_original_cartesian_recording_mode_remains_separate(self):
        original = read(ORIGINAL_CPP)
        vr_record = read(VR_RECORD)

        self.assertNotIn("RemotePlanRokaeHilInterventionClass", original)
        self.assertNotIn("HIL policy active", original)
        self.assertIn("remote_plan_type:=cartesian", vr_record)
        self.assertNotIn("remote_plan_type:=hil", vr_record)


if __name__ == "__main__":
    unittest.main()
