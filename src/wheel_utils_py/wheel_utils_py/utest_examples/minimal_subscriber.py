import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from std_msgs.msg import String


class MinimalSubscriber(Node):

    def __init__(self):
        super().__init__('utest_py_minimal_subscriber')
        self.subscription = self.create_subscription(
            String,
            '/utest/py_minimal_topic',
            self.listener_callback,
            10)
        self.subscription  # prevent unused variable warning
        self.last_message = None

    def listener_callback(self, msg):
        self.last_message = msg.data


def main(args=None):
    rclpy.init(args=args)
    minimal_subscriber = MinimalSubscriber()

    try:
        rclpy.spin(minimal_subscriber)
    except (KeyboardInterrupt, ExternalShutdownException):
        print("Shutting down subscriber node.")
    finally:
        minimal_subscriber.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
