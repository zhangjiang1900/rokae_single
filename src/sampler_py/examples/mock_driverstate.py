import rclpy
from rclpy.node import Node

from driver_state.msg import DriverState, Joint, Limb


class MockDriverStateNode(Node):
    def __init__(self):
        super().__init__("MockDriverStateNode")

        # 声明参数
        self.declare_parameter("interval_ms", 100)
        self.declare_parameter("type", "loong")
        self.declare_parameter("topic", "driver_state")

        self.interval_ms = self.get_parameter("interval_ms").get_parameter_value().integer_value
        self.loong_type = self.get_parameter("type").get_parameter_value().string_value
        self.topic_name = self.get_parameter("topic").get_parameter_value().string_value

        # 创建 publisher
        self.publisher = self.create_publisher(DriverState, self.topic_name, 10)

        # 定时器（毫秒 → 秒）
        self.timer = self.create_timer(self.interval_ms / 1000.0, self.timer_callback)

        self.get_logger().info(f"MockDriverStateNode ready. loong_type: {self.loong_type}, interval_ms: {self.interval_ms}")

    def timer_callback(self):
        msg = DriverState()

        if self.loong_type == "loong":
            test_joint = [1, 2, 3.3]
            joints_num_for_limbs = [6, 6, 7, 7, 3, 2, 6, 6]

            for i, num_joints in enumerate(joints_num_for_limbs):
                limb = Limb()
                for j in range(num_joints):
                    joint = Joint()
                    joint.status_word = test_joint[0] * i + j
                    joint.error_code = test_joint[1] * i + j
                    joint.temperature = test_joint[2] * i + j
                    joint.enable = False
                    limb.joints.append(joint)
                msg.limbs.append(limb)

        elif self.loong_type == "leloong":
            test_joint = [1, 2, 3.3]
            joints_num_for_limbs = [6, 6, 7, 7, 3, 2, 1, 1]

            for i, num_joints in enumerate(joints_num_for_limbs):
                limb = Limb()
                for j in range(num_joints):
                    joint = Joint()
                    joint.status_word = test_joint[0] * i + j
                    joint.error_code = test_joint[1] * i + j
                    joint.temperature = test_joint[2] * i + j
                    joint.enable = False
                    # C++ 里你写了 limb.joints.push_back(joint) 两次，这里我保持一致
                    limb.joints.append(joint)
                    limb.joints.append(joint)
                msg.limbs.append(limb)

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MockDriverStateNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
