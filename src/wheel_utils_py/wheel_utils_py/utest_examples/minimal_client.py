from example_interfaces.srv import AddTwoInts

import rclpy
from rclpy.node import Node


class MinimalClientAsync(Node):

    def __init__(self):
        super().__init__('utest_py_minimal_client')
        self.cli = self.create_client(AddTwoInts, 'add_two_ints')
        while not self.cli.wait_for_service(timeout_sec=1.0):
            print("service not available, waiting again...")
        self.req = AddTwoInts.Request()

    def send_async_request(self):
        self.req.a = 41
        self.req.b = 1
        return self.cli.call_async(self.req)


def main(args=None):
    rclpy.init()
    minimal_client = MinimalClientAsync()
    future = minimal_client.send_async_request()
    rclpy.spin_until_future_complete(minimal_client, future)
    response = future.result()
    print('Result of add_two_ints: for %d + %d = %d' %
          (minimal_client.req.a, minimal_client.req.b, response.sum))


if __name__ == '__main__':
    main()
