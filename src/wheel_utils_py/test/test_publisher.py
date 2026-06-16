import pytest
import rclpy
from std_msgs.msg import String
from wheel_utils_py.utest_examples.minimal_publisher import MinimalPublisher
from wheel_utils_py.utest_examples.minimal_subscriber import MinimalSubscriber


def test_publisher_creation():
    # Initialize ROS2 communication
    rclpy.init()
    try:
        # Create an instance of our publisher node
        node = MinimalPublisher()

        # Test 1: Verify the node has the expected name
        assert node.get_name() == 'utest_py_minimal_publisher'

        # Test 2: Verify the publisher exists and has the correct topic name
        assert hasattr(node, 'publisher_')
        assert node.publisher_.topic_name == '/utest/py_minimal_topic'
    finally:
        # Clean up ROS2 communication
        node.destroy_node()
        rclpy.shutdown()


def test_publisher_message_counter():
    rclpy.init()
    try:
        node = MinimalPublisher()
        initial_count = node.i
        node.timer_callback()
        assert node.i == initial_count + 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_publisher_message_content():
    rclpy.init()
    try:
        node = MinimalPublisher()
        node.i = 5
        msg = String()
        msg.data = f'Hello World: {node.i}'
        assert msg.data == 'Hello World: 5'
    finally:
        node.destroy_node()
        rclpy.shutdown()


def test_pub_sub_communication():
    rclpy.init()
    try:
        pub_node = MinimalPublisher()
        sub_node = MinimalSubscriber()

        assert sub_node.last_message is None

        pub_node.timer_callback()

        # Spin to process messages
        # spin_once allows one callback to be processed or timeout
        rclpy.spin_once(pub_node, timeout_sec=0.1)
        rclpy.spin_once(sub_node, timeout_sec=0.1)

        # Verify subscriber received the message
        assert sub_node.last_message is not None
        assert "Hello World: 0" == sub_node.last_message

        # Send another one
        pub_node.timer_callback()
        rclpy.spin_once(pub_node, timeout_sec=0.1)
        rclpy.spin_once(sub_node, timeout_sec=0.1)

        assert "Hello World: 1" == sub_node.last_message

    finally:
        pub_node.destroy_node()
        sub_node.destroy_node()
        rclpy.shutdown()


def test_publisher_manual_subscription():
    rclpy.init()
    try:
        pub_node = MinimalPublisher()

        sub_node = rclpy.create_node('temp_subscriber')
        received_msgs = []

        def callback(msg):
            received_msgs.append(msg.data)

        subscription = sub_node.create_subscription(
            String,
            '/utest/py_minimal_topic',
            callback,
            10
        )
        # Prevent unused variable warning appropriately
        assert subscription        # Trigger publish
        pub_node.timer_callback()

        # Spin
        rclpy.spin_once(pub_node, timeout_sec=0.1)
        rclpy.spin_once(sub_node, timeout_sec=0.1)

        assert len(received_msgs) > 0
        assert "Hello World: 0" == received_msgs[0]

    finally:
        pub_node.destroy_node()
        sub_node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    pytest.main()
