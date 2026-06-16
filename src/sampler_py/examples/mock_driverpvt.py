import rclpy
from rclpy.node import Node
from driver_pvt.msg import DriverPVT, Limb, Joint


class MockDriverPvtNode(Node):
    def __init__(self):
        super().__init__("MockDriverPvtNode")

        # 声明参数
        self.declare_parameter("interval_ms", 100)
        self.declare_parameter("loong_type", "loong")
        self.declare_parameter("topic", "driver_pvt")

        self.interval_ms = self.get_parameter("interval_ms").get_parameter_value().integer_value
        self.loong_type = self.get_parameter("loong_type").get_parameter_value().string_value
        self.topic_name = self.get_parameter("topic").get_parameter_value().string_value

        # 创建 publisher
        self.publisher = self.create_publisher(DriverPVT, self.topic_name, 10)

        # 创建定时器
        self.timer = self.create_timer(self.interval_ms / 1000.0, self.timer_callback)

        self.get_logger().info(f"MockDriverPvtNode ready. loong_type: {self.loong_type}, interval_ms: {self.interval_ms}")

    def timer_callback(self):
        msg = DriverPVT()

        if self.loong_type == "loong":
            test_joint = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
            joints_num_for_limbs = [6, 6, 7, 7, 3, 2, 6, 6]

            for i, num_joints in enumerate(joints_num_for_limbs):
                limb = Limb()
                for j in range(num_joints):
                    joint = Joint()
                    joint.q = test_joint[0] * i + j
                    joint.q_exp = test_joint[1] * i + j
                    joint.qd = test_joint[2] * i + j
                    joint.qd_exp = test_joint[3] * i + j
                    joint.tau = test_joint[4] * i + j
                    joint.tau_exp = test_joint[5] * i + j
                    limb.joints.append(joint)
                msg.limbs.append(limb)

        elif self.loong_type == "leloong":
            test_joint = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0]
            joints_num_for_limbs = [6, 6, 7, 7, 3, 2, 1, 1]

            for num_joints in joints_num_for_limbs:
                limb = Limb()
                for _ in range(num_joints):
                    joint = Joint()
                    joint.q = test_joint[0]
                    joint.q_exp = test_joint[1]
                    joint.qd = test_joint[2]
                    joint.qd_exp = test_joint[3]
                    joint.tau = test_joint[4]
                    joint.tau_exp = test_joint[5]
                    limb.joints.append(joint)
                msg.limbs.append(limb)

        elif self.loong_type == "loong_wheel_arm_dof7_jaw":
            joints_num_for_limbs = [0, 0, 7, 7, 0, 0, 1, 1]
            joint_q_action_state = [
                [0.479959, -0.993453, 1.42724, 2.291, 1.02715, 0.22432, -0.305293],
                [0.112067, -1.16426, -1.4303, 2.16065, -1.11821, -0.243583, 0.678786],
            ]
            effector_q_action_state = [[1.0], [1.0]]

            for i, num_joints in enumerate(joints_num_for_limbs):
                limb = Limb()
                if num_joints == 7:
                    for j in range(num_joints):
                        joint = Joint()
                        joint.q = joint_q_action_state[i % 2][j]
                        joint.q_exp = joint_q_action_state[i % 2][j]
                        joint.qd = 0.0
                        joint.qd_exp = 0.0
                        joint.tau = 0.0
                        joint.tau_exp = 0.0
                        limb.joints.append(joint)
                elif num_joints == 1:
                    joint = Joint()
                    joint.q = effector_q_action_state[i % 2][0]
                    joint.q_exp = effector_q_action_state[i % 2][0]
                    joint.qd = 0.0
                    joint.qd_exp = 0.0
                    joint.tau = 0.0
                    joint.tau_exp = 0.0
                    limb.joints.append(joint)

                msg.limbs.append(limb)

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MockDriverPvtNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
