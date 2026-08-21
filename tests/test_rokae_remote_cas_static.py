import re
import unittest
from pathlib import Path


ROOT = Path(__file__).resolve().parents[1]
CAS_CPP = ROOT / "src/system/src/plan/remote_plan_rokae_cas.cpp"
CAS_H = ROOT / "src/system/src/plan/remote_plan_rokae_cas.h"
MANAGER_CPP = ROOT / "src/system/src/manager/manager.cpp"
MANAGER_H = ROOT / "src/system/src/manager/manager.h"
SYSTEM_NODE_VR_CPP = ROOT / "src/system/src/system_node_vr.cpp"
SYSTEM_NODE_VR_H = ROOT / "src/system/src/system_node_vr.h"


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


class RokaeRemoteCasStaticTest(unittest.TestCase):
    def test_remote_cas_plan_is_separate_from_joint_remote_plan(self):
        header = read(CAS_H)
        manager_h = read(MANAGER_H)
        manager_cpp = read(MANAGER_CPP)

        self.assertIn("class RemotePlanRokaeCasClass", header)
        self.assertIn("RemoteCas = 5", manager_h)
        self.assertIn("RemotePlanRokaeCasClass", manager_h)
        self.assertIn("std::make_shared<Plan::RemotePlanRokaeCasClass>()", manager_cpp)
        self.assertIn('fsm.addCommon(*_remote_cas, KeyEnum::RemoteCas, "RemoteCas", 0)', manager_cpp)

    def test_remote_cas_uses_vr_delta_without_ik(self):
        cpp = read(CAS_CPP)
        run_body = function_body(cpp, "bool RemotePlanRokaeCasClass::run")

        self.assertIn("vr_handler_.processRawData", run_body)
        self.assertIn("qm_.getDeltaVR", run_body)
        self.assertIn("anchor_tcp_tf_", run_body)
        self.assertIn("writeCartesianTarget", run_body)
        self.assertNotIn("quatIK_rokae", cpp)
        self.assertNotIn("quatIK(", cpp)

    def test_remote_cas_writes_cartesian_shm_not_joint_targets(self):
        cpp = read(CAS_CPP)
        writer_body = function_body(cpp, "void RemotePlanRokaeCasClass::writeCartesianTarget")
        run_body = function_body(cpp, "bool RemotePlanRokaeCasClass::run")

        self.assertIn("dc.armIn.left_arm_cart", writer_body)
        self.assertIn("dc.shmArmIn.set", writer_body)
        self.assertNotIn("dc.armIn.left_arm_joints", writer_body)
        self.assertNotIn("lowpass_filter", cpp)
        self.assertNotRegex(run_body, re.compile(r"dc\.armIn\.left_arm_joints\s*\["))

    def test_remote_cas_has_cartesian_tracker_filter(self):
        cpp = read(CAS_CPP)
        header = read(CAS_H)

        self.assertIn('#include "motion/arm_vel_planner.hpp"', header)
        self.assertIn("cart_pos_filter_", header)
        self.assertIn("filtered_orientation_", header)
        self.assertIn("angular_velocity_rad_", header)
        self.assertIn("resetCartesianTracker", header)
        self.assertIn("filterCartesianTarget", header)

        self.assertIn("kCartesianErrorClipMm", cpp)
        self.assertIn("kCartesianMaxVelocityMmS", cpp)
        self.assertIn("kCartesianMaxAccelerationMmS2", cpp)
        self.assertIn("kCartesianMaxJerkMmS3", cpp)
        self.assertIn("kRotationalErrorClipRad", cpp)
        self.assertIn("kRotationalMaxVelocityRadS", cpp)
        self.assertIn("kRotationalMaxAccelerationRadS2", cpp)
        self.assertIn("kRotationalMaxJerkRadS3", cpp)
        self.assertIn("kMaxAnchorDeltaMm", cpp)
        self.assertIn("kMaxAnchorRotRad", cpp)
        self.assertIn("slerp_limited_rotation", cpp)
        self.assertIn("applyWorkspaceLimits", cpp)
        self.assertIn("clipReferenceError", cpp)
        self.assertIn("ArmVelPlanner", cpp)
        self.assertIn("filterCartesianTarget", cpp)
        self.assertNotIn("limitStep", cpp)

    def test_system_node_vr_defaults_to_joint_and_can_select_cartesian(self):
        cpp = read(SYSTEM_NODE_VR_CPP)
        header = read(SYSTEM_NODE_VR_H)

        self.assertIn('declare_parameter<std::string>("remote_plan_type", "joint")', cpp)
        self.assertIn('remote_plan_type == "cartesian"', cpp)
        self.assertIn("remote_ctrl_mode_ = 5", cpp)
        self.assertIn("remote_ctrl_mode_ = 4", cpp)
        self.assertIn("int remote_ctrl_mode_ = 4", header)


if __name__ == "__main__":
    unittest.main()
