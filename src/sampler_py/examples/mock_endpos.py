import rclpy
from rclpy.node import Node
from end_pos.msg import EndPos


class MockEndPosNode(Node):
    def __init__(self):
        super().__init__("MockEndPosNode")

        # 声明参数
        self.declare_parameter("interval_ms", 100)
        self.declare_parameter("loong_type", "loong")
        self.declare_parameter("topic", "end_pos")

        self.interval_ms = self.get_parameter("interval_ms").get_parameter_value().integer_value
        self.loong_type = self.get_parameter("loong_type").get_parameter_value().string_value
        self.topic_name = self.get_parameter("topic").get_parameter_value().string_value

        # 创建 publisher
        self.publisher = self.create_publisher(EndPos, self.topic_name, 10)

        # 定时器 (ms 转 s)
        self.timer = self.create_timer(self.interval_ms / 1000.0, self.timer_callback)

        self.get_logger().info(f"MockEndPosNode ready. loong_type: {self.loong_type}, interval_ms: {self.interval_ms}")

    def timer_callback(self):
        msg = EndPos()

        ee_pose_l_exp = [1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0]
        ee_pose_r_exp = [8.0, 9.0, 10.0, 11.0, 12.0, 13.0, 14.0]

        # 填充消息
        for i in range(7):
            msg.ee_pose_l_exp[i] = ee_pose_l_exp[i]
            msg.ee_pose_r_exp[i] = ee_pose_r_exp[i]
            msg.ee_pose_l[i] = ee_pose_l_exp[i]
            msg.ee_pose_r[i] = ee_pose_r_exp[i]

        self.publisher.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = MockEndPosNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
