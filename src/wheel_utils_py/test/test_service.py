import pytest
import rclpy
from wheel_utils_py.utest_examples.minimal_service import MinimalService
from wheel_utils_py.utest_examples.minimal_client import MinimalClientAsync


class TestService:
    @pytest.fixture(scope="class", autouse=True)
    def setup_teardown_class(self, request):
        print("\n[Setup] 启动 ROS 上下文, 创建 Service 和 Client 节点...")
        rclpy.init()

        cls = request.cls
        cls.service_node = MinimalService()
        cls.client_node = MinimalClientAsync()

        yield

        print("\n[Teardown] 销毁节点, 关闭 ROS 上下文...")
        cls.client_node.destroy_node()
        cls.service_node.destroy_node()
        rclpy.shutdown()

    def test_add_two_ints(self):
        print("[Test] 发送请求: 41 + 1")

        future = self.client_node.send_async_request()

        while rclpy.ok():
            rclpy.spin_once(self.client_node, timeout_sec=0.1)
            rclpy.spin_once(self.service_node, timeout_sec=0.1)

            if future.done():
                break

        try:
            response = future.result()
            print(f"[Result] 收到响应: {response.sum}")
        except Exception as e:
            pytest.fail(f"Service call failed: {e}")

        assert response.sum == 42


if __name__ == '__main__':
    pytest.main(['-v', '-s'])
