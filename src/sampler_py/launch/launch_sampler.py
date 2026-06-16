# launch/check_and_start.launch.py
import logging
import os
import subprocess
from pathlib import Path

try:
    import coloredlogs
except ImportError:
    coloredlogs = None
import toml

from launch import LaunchDescription
from launch.actions import EmitEvent, LogInfo, OpaqueFunction
from launch.events import Shutdown
from launch_ros.actions import Node

logger = logging.getLogger(__name__)
format_string = "%(asctime)s %(message)s"
if coloredlogs:
    coloredlogs.install(level="DEBUG", logger=logger, fmt=format_string, datefmt="%Y-%m-%d")
else:
    logging.basicConfig(level=logging.DEBUG, format=format_string, datefmt="%Y-%m-%d")

config_path = os.path.expanduser(os.path.join(
    os.environ.get("WHEEL_CONFIG_HOME") or "~/rokae_single/src",
    "config/sampler_config/config.toml",
))
config = toml.load(open(config_path, "r", encoding="utf-8"))


def get_ros2_topics():
    """获取 ros2 topic list 的结果"""
    try:
        result = subprocess.run(
            ["ros2", "topic", "list"],
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            check=True,
            text=True,
        )
        return [t.strip() for t in result.stdout.splitlines() if t.strip()]
    except subprocess.CalledProcessError as e:
        return []


def check_camera_config(cameras, ros_topics):
    """检查所有相机配置并逐条打印结果"""
    has_error = False
    for cam in cameras:
        name = cam.get("name", "unknown")

        # 彩色图像
        color_topic = cam["color_topic"]
        if color_topic in ros_topics:
            logger.info(f"✅ [{name}] 彩色图像话题存在: {color_topic}")
        else:
            logger.error(f"❌ [{name}] 彩色图像话题缺失: {color_topic}")
            logger.warning("   ↳ 1. 检查相机color话题是否发布")
            logger.warning("   ↳ 2. 检查 config.toml 中【cameras.color_topic】是否配置正确")
            has_error = True

        # 深度图像
        if cam.get("depth_enable", False):
            depth_topic = cam["depth_topic"]
            if depth_topic in ros_topics:
                logger.info(f"✅ [{name}] 深度图像话题存在: {depth_topic}")
            else:
                logger.error(f"❌ [{name}] 深度图像话题缺失: {depth_topic}")
                logger.warning("   ↳ 1. 检查相机depth话题是否发布")
                logger.warning(
                    "   ↳ 2. 检查 config.toml 中【cameras.color_topic】是否配置正确"
                )
                has_error = True

    return has_error


def check_driver_config(driver, ros_topics):
    """检查电机驱动相关话题"""
    has_error = False

    pvt_topic = driver.get("pvt_topic")
    end_pos_topic = driver.get("end_pos_topic")
    if pvt_topic:
        if pvt_topic in ros_topics and end_pos_topic in ros_topics:
            logger.info(f"✅  电机话题存在: {pvt_topic}")
        else:
            logger.error(f"❌  电机话题缺失")
            logger.warning("   ↳ 1. 检查运控程序是否已启动")
            logger.warning("   ↳ 2. 检查 config.toml 【driver.pvt_topic】是否配置正确")
            logger.warning("   ↳ 3. 如果运控与数采在同一主控上，需要用 root 权限运行数据采集程序")

            has_error = True

    return has_error


def launch_setup(context, *args, **kwargs):
    return [
            Node(
                package="sampler_py",
                executable="sampler",
                name="sampler_py",
                output="screen",
                emulate_tty=True,
            ),
            Node(
            package="sampler_py",
            executable="sampler_driver_state",
            name="pub_sampler_driver_state",
            output="screen",
            emulate_tty=True,
        )
    ]
    # cameras = config.get("cameras", [])
    # driver = config.get("driver", {})
    # ros_topics = get_ros2_topics()

    # # 检查相机和驱动
    # cam_err = check_camera_config(cameras, ros_topics)
    # drv_err = check_driver_config(driver, ros_topics)

    # if cam_err or drv_err:
    #     logger.warning("⛔ 存在缺失的话题，请根据上面提示检查相机驱动或运控程序。")
    #     return [EmitEvent(event=Shutdown(reason="topic check failed"))]
    # else:
    #     logger.info("🎉 所有相机和驱动话题检查通过，启动数据采集程序。")
    #     return [
    #         Node(
    #             package="sampler_py",
    #             executable="sampler",
    #             name="sampler_py",
    #             output="screen",
    #             emulate_tty=True,
    #         ),
    #         Node(
    #         package="sampler_py",
    #         executable="sampler_driver_state",
    #         name="pub_sampler_driver_state",
    #         output="screen",
    #         emulate_tty=True,
    #     )
    #     ]


def generate_launch_description():
    return LaunchDescription(
        [
            OpaqueFunction(function=launch_setup),
        ]
    )
