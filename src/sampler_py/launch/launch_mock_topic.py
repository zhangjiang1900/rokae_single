# launch/launch_mock_data.launch.py
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            Node(
                package="sampler_py",
                executable="mock_driverpvt",
                name="mock_driverpvt",
                output="screen",
                parameters=[
                    {
                        "topic": "driver_pvt",
                        "interval_ms": 10,
                    }
                ],
            ),
            Node(
                package="sampler_py",
                executable="mock_endpos",
                name="mock_endpos",
                output="screen",
                parameters=[
                    {
                        "topic": "end_pos",
                        "interval_ms": 10,
                    }
                ],
            ),
            Node(
                package="sampler_py",
                executable="mock_driverstate",
                name="mock_driverstate",
                output="screen",
                parameters=[
                    {
                        "topic": "driver_state",
                        "interval_ms": 10,
                    }
                ],
            ),
        ]
    )
