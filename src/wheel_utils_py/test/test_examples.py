import pytest
import numpy as np

from wheel_utils_py.utest_examples.examples import plus_one, my_raise_func


def test_plus_one():
    assert plus_one(3) == 4
    assert plus_one(-1) == 0
    assert plus_one(0) == 1


def test_floats():
    assert (0.1 + 0.2) == pytest.approx(0.3)


def test_arrays():
    a = np.array([1.0, 2.0, 3.0])
    b = np.array([0.9999, 2.0001, 3.0])
    assert a == pytest.approx(b, 0.01)


def test_zero_division():
    with pytest.raises(ZeroDivisionError):
        1 / 0


def test_match():
    with pytest.raises(ValueError, match=r".* 123 .*"):
        my_raise_func()


class TestRobot:
    @pytest.fixture(scope="class", autouse=True)
    def setup_teardown_class(self, request):
        print("\n[Setup] 准备机器人环境...")

        # 获取当前的测试类
        cls = request.cls

        cls.robot_name = "RobotX"  # cls.robot_name = MyTestClass().robot_name
        cls.is_connected = True

        yield  # 上面是 setup 部分，yield 之后是 teardown 部分

        print("\n[Teardown] 断开机器人...")
        cls.is_connected = False
        cls.robot_name = None

    def test_move(self):
        # 这里的 self 是 TestRobot.cls的实例
        print(f"[{self.robot_name}] 正在移动...")
        assert self.is_connected is True

    def test_grab(self):
        print(f"[{self.robot_name}] 正在抓取...")
        assert self.robot_name == "RobotX"


if __name__ == '__main__':
    pytest.main()
