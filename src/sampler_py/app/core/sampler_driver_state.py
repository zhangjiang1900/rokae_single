import rclpy
from rclpy.node import Node

from driver_pvt.msg import DriverPVT, Limb, Joint
from end_pos.msg import EndPos

from system_common.msg import SystemInfo
from geometry_msgs.msg import Pose, Vector3
from app.core.config import logger, opts
import numpy as np


joints_num_for_limbs = [
    opts.robot.dof.lleg,
    opts.robot.dof.rleg,
    opts.robot.dof.larm,
    opts.robot.dof.rarm,
    opts.robot.dof.waist,
    opts.robot.dof.neck,
    opts.robot.dof.rhand,
    opts.robot.dof.lhand,
]

CARTESIAN_REMOTE_CTRL_MODE = 5


def _to_pose(raw) -> list:
    """Convert arm_quat field to float list with xyz scaled mm→m."""
    p = [float(x) for x in raw]
    p[:3] = [v * 0.001 for v in p[:3]]
    return p


class SamplerDriverState(Node):
    def __init__(self):
        super().__init__('sampler_driver_state')

        self.driver_pvt_pub = self.create_publisher(DriverPVT, opts.driver.pvt_topic, 10)
        self.end_pos_pub = self.create_publisher(EndPos, opts.driver.end_pos_topic, 10)

        self._has_chassis = bool(opts.chassis.chassis_pose_topic)
        if self._has_chassis:
            self.chassis_pose_pub = self.create_publisher(Pose, opts.chassis.chassis_pose_topic, 10)
            self.chassis_action_speed_pub = self.create_publisher(
                Vector3, opts.chassis.chassis_action_speed_topic, 10)
            self.chassis_state_speed_pub = self.create_publisher(
                Vector3, opts.chassis.chassis_state_speed_topic, 10)

        self.create_subscription(SystemInfo, '/system_vr/get_info', self.system_info_callback, 10)

        # Build DriverPVT message template once — structure is static across calls.
        # publish() serialises synchronously so reuse is safe.
        self._pvt_msg = DriverPVT()
        for n in joints_num_for_limbs:
            limb = Limb()
            for _ in range(n):
                limb.joints.append(Joint())   # ROS defaults are already 0.0
            self._pvt_msg.limbs.append(limb)

        logger.info("SamplerDriverState initialized, subscribing to /system_vr/get_info")

    def system_info_callback(self, msg: SystemInfo):
        pvt = self._pvt_msg

        for j in range(opts.robot.dof.larm):
            pvt.limbs[2].joints[j].q = float(msg.arm_joints_left[j])
            pvt.limbs[2].joints[j].q_exp = float(msg.arm_joints_left_exp[j])

        for j in range(opts.robot.dof.rarm):
            pvt.limbs[3].joints[j].q = float(msg.arm_joints_right[j])
            pvt.limbs[3].joints[j].q_exp = float(msg.arm_joints_right_exp[j])

        if opts.robot.dof.waist > 0:
            pvt.limbs[4].joints[0].q = float(np.deg2rad(msg.waist[0]))
            pvt.limbs[4].joints[0].q_exp = float(np.deg2rad(msg.waist_exp[0]))
        if opts.robot.dof.waist > 1:
            pvt.limbs[4].joints[1].q = float(msg.waist[1]) * 0.001
            pvt.limbs[4].joints[1].q_exp = float(msg.waist_exp[1]) * 0.001

        if opts.robot.dof.rhand > 0:
            pvt.limbs[6].joints[0].q = float(msg.gripper.cur_pose[1]) * 0.001
            pvt.limbs[6].joints[0].q_exp = float(msg.gripper_right_exp) * 0.001

        if opts.robot.dof.lhand > 0:
            pvt.limbs[7].joints[0].q = float(msg.gripper.cur_pose[0]) * 0.001
            pvt.limbs[7].joints[0].q_exp = float(msg.gripper_left_exp) * 0.001

        self.driver_pvt_pub.publish(pvt)

        end_pose_msg = EndPos()
        end_pose_msg.ee_pose_l = _to_pose(msg.arm_quat_left)
        # Cartesian mode has a real dc.armIn TCP command.  Joint mode has no
        # Cartesian armIn command, so leave the expected TCP invalid (all
        # zeros); bag_to_h5 will derive action/end from the recorded joint
        # action instead of mislabelling feedback as a command.
        end_pose_msg.ee_pose_l_exp = (
            _to_pose(msg.arm_quat_left_exp)
            if msg.ctrl_mode == CARTESIAN_REMOTE_CTRL_MODE
            else [0.0] * 7
        )
        end_pose_msg.ee_pose_r = _to_pose(msg.arm_quat_right)
        end_pose_msg.ee_pose_r_exp = [0.0] * 7
        self.end_pos_pub.publish(end_pose_msg)

        if not self._has_chassis:
            return

        chassis_pose_msg = Pose()
        chassis_pose_msg.position.x = float(msg.chassis.pose[1]) * 0.001
        chassis_pose_msg.position.y = float(msg.chassis.pose[2]) * 0.001
        chassis_pose_msg.position.z = float(np.deg2rad(msg.chassis.pose[0]))
        chassis_pose_msg.orientation.w = 1.0
        self.chassis_pose_pub.publish(chassis_pose_msg)

        chassis_action_speed_msg = Vector3()
        chassis_action_speed_msg.x = float(msg.chassis_ctrl.vx)
        chassis_action_speed_msg.y = float(np.deg2rad(msg.chassis_ctrl.vy))
        self.chassis_action_speed_pub.publish(chassis_action_speed_msg)

        chassis_state_speed_msg = Vector3()
        linear_x = float(msg.chassis.speed[1])
        linear_y = float(msg.chassis.speed[2])
        linear_speed = np.sign(linear_x) * np.linalg.norm([linear_x, linear_y])
        chassis_state_speed_msg.x = float(linear_speed)
        chassis_state_speed_msg.y = float(np.deg2rad(msg.chassis.speed[0]))
        self.chassis_state_speed_pub.publish(chassis_state_speed_msg)


def main(args=None):
    rclpy.init(args=args)
    node = SamplerDriverState()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        logger.error("Shutting down SamplerDriverState...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
