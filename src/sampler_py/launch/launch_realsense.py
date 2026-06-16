"""
Launch the custom RealSense camera publisher node (rs_camera_node).
This replaces the realsense2_camera ROS2 package when it is not installed.
Camera config is read from config.toml automatically.
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="sampler_py",
            executable="rs_camera_node",
            name="rs_camera_node",
            output="screen",
            emulate_tty=True,
        )
    ])
