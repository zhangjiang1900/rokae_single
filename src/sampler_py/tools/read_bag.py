#!/usr/bin/env python3
import argparse
import importlib
from dataclasses import dataclass, field
from typing import List, Union

import cv2
import numpy as np
import rosbag2_py
from cv_bridge import CvBridge
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Image

bridge = CvBridge()


# ----------------------- 转换类 -----------------------
@dataclass
class EndPosData:
    end_pos_exp: List[float] = field(default_factory=list)
    end_ori_exp: List[float] = field(default_factory=list)
    end_pos: List[float] = field(default_factory=list)
    end_ori: List[float] = field(default_factory=list)

    @classmethod
    def from_msg(cls, msg):
        self = cls()
        self.end_pos_exp = list(msg.ee_pose_l_exp[:3]) + list(msg.ee_pose_r_exp[:3])
        self.end_ori_exp = list(msg.ee_pose_l_exp[3:]) + list(msg.ee_pose_r_exp[3:])
        self.end_pos = list(msg.ee_pose_l[:3]) + list(msg.ee_pose_r[:3])
        self.end_ori = list(msg.ee_pose_l[3:]) + list(msg.ee_pose_r[3:])
        return self


@dataclass
class DriverPVTData:
    state_j_effort: List[float] = field(default_factory=list)
    state_j_position: List[float] = field(default_factory=list)
    state_j_velocity: List[float] = field(default_factory=list)
    action_j_effort: List[float] = field(default_factory=list)
    action_j_position: List[float] = field(default_factory=list)
    action_j_velocity: List[float] = field(default_factory=list)
    state_e_effort: List[float] = field(default_factory=list)
    state_e_position: List[float] = field(default_factory=list)
    state_e_velocity: List[float] = field(default_factory=list)
    action_e_effort: List[float] = field(default_factory=list)
    action_e_position: List[float] = field(default_factory=list)
    action_e_velocity: List[float] = field(default_factory=list)

    @classmethod
    def from_msg(cls, msg):
        self = cls()
        for limb in msg.limbs[:-2]:
            self.state_j_effort.extend([j.tau for j in limb.joints])
            self.state_j_position.extend([j.q for j in limb.joints])
            self.state_j_velocity.extend([j.qd for j in limb.joints])
            self.action_j_effort.extend([j.tau_exp for j in limb.joints])
            self.action_j_position.extend([j.q_exp for j in limb.joints])
            self.action_j_velocity.extend([j.qd_exp for j in limb.joints])
        for limb in msg.limbs[-2:]:
            self.state_e_effort.extend([j.tau for j in limb.joints])
            self.state_e_position.extend([j.q for j in limb.joints])
            self.state_e_velocity.extend([j.qd for j in limb.joints])
            self.action_e_effort.extend([j.tau_exp for j in limb.joints])
            self.action_e_position.extend([j.q_exp for j in limb.joints])
            self.action_e_velocity.extend([j.qd_exp for j in limb.joints])
        return self


def imgmsg_to_cv2(msg: Union[CompressedImage, Image]):
    if isinstance(msg, CompressedImage):
        cv_image = bridge.compressed_imgmsg_to_cv2(msg)
    else:
        cv_image = bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
    return cv_image


# ----------------------- 读取 bag -----------------------
def import_message_type(type_str: str):
    """
    动态导入 ROS2 消息类型
    例如：
        'sensor_msgs/msg/CompressedImage' -> sensor_msgs.msg.CompressedImage
        'end_pos/msg/EndPos' -> end_pos.msg.EndPos
    """
    module_path, msg_name = type_str.rsplit("/", 1)  # 'sensor_msgs/msg', 'CompressedImage'
    module_path = module_path.replace("/", ".")  # 'sensor_msgs.msg'
    module = importlib.import_module(module_path)
    return getattr(module, msg_name)


def read_bag_file(bag_path: str, topic_name: str, fps: float, preview: bool):
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id="sqlite3")
    converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
    reader = rosbag2_py.SequentialReader()
    reader.open(storage_options, converter_options)

    topic_types = reader.get_all_topics_and_types()
    type_map = {t.name: t.type for t in topic_types}
    if topic_name not in type_map:
        print(f"❌ 话题 '{topic_name}' 不在 bag 文件中，可用话题: {list(type_map.keys())}")
        return

    msg_type_str = type_map[topic_name]
    msg_type = import_message_type(msg_type_str)
    print(f"开始读取 '{topic_name}' (类型 {msg_type})")

    frame_count = 0

    while reader.has_next():
        topic, data, t = reader.read_next()
        if topic != topic_name:
            continue
        msg = deserialize_message(data, msg_type)

        # 图像显示
        if preview and isinstance(msg, (CompressedImage, Image)):
            img = imgmsg_to_cv2(msg)
            cv2.imshow("bag image", img)
            key = cv2.waitKey(int(1000 / fps))
            if key == ord("q"):
                print("退出播放")
                break
            elif key == ord("p"):
                print("暂停播放，按任意键继续")
                cv2.waitKey(0)

        # 自定义数据打印
        if msg_type_str.endswith("EndPos"):
            data_obj = EndPosData.from_msg(msg)
        elif msg_type_str.endswith("DriverPVT"):
            data_obj = DriverPVTData.from_msg(msg)
        else:
            data_obj = msg
        print(f"[{frame_count}] {topic}: {data_obj}")
        frame_count += 1


# ----------------------- 命令行 -----------------------
def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--bag", type=str, required=True, help="rosbag2 db3 文件路径")
    parser.add_argument("--topic", type=str, required=True, help="要读取的话题")
    parser.add_argument("--fps", type=float, default=30, help="播放帧率")
    parser.add_argument("--preview", action="store_true", help="是否显示图像窗口")
    args = parser.parse_args()

    read_bag_file(args.bag, args.topic, args.fps, args.preview)


if __name__ == "__main__":
    main()


"""
# 播放图像
python src/sampler_py/tools/read_bag.py --bag /home/wx/Downloads/LoongDataMiddleware_1.0.10/tmp/workspace/2025-09-28T2047.38/data/ --fps 30 --preview --topic "/head/head/color/image_rect_raw/compressed"

# 播放depth图像
python src/sampler_py/tools/read_bag.py --bag /home/wx/Downloads/LoongDataMiddleware_1.0.10/tmp/workspace/2025-09-28T2047.38/data/ --fps 30 --preview --topic "/head/head/depth/image_rect_raw" 


# 解析 EndPos
python src/sampler_py/tools/read_bag.py --bag /home/wx/Downloads/LoongDataMiddleware_1.0.10/tmp/workspace/2025-09-28T2047.38/data/ --topic /end_pos

# 解析 DriverPVT
python src/sampler_py/tools/read_bag.py --bag /home/wx/Downloads/LoongDataMiddleware_1.0.10/tmp/workspace/2025-09-28T2047.38/data/ --topic /driver_pvt
"""


"""
修改这个脚本，加一个 --output 的参数，用于保存路径：在 args.output下创建 这样的目录├── camera
│   └── head
│       ├── color
│       └── depth
└── record，camera可能会有多个，color存jpg depth存png
"""
