from example_interfaces.srv import AddTwoInts

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node


class MinimalService(Node):

    def __init__(self):
        super().__init__('utest_py_minimal_service')
        self.srv = self.create_service(AddTwoInts, 'add_two_ints',
                                       self.add_two_ints_callback)

    def add_two_ints_callback(self, request, response):
        response.sum = request.a + request.b
        return response


def main():
    rclpy.init()
    minimal_service = MinimalService()
    try:
        rclpy.spin(minimal_service)
    except (KeyboardInterrupt, ExternalShutdownException):
        print("Shutting down service node.")
    finally:
        minimal_service.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
