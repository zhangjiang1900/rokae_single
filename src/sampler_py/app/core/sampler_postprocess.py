#!/usr/bin/env python3
import argparse
import importlib
import logging
import os
import shutil
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Union

import cv2
import h5py
import numpy as np
import rosbag2_py
import toml
from cv_bridge import CvBridge
from pydantic import BaseModel
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Image
from tqdm import tqdm

# Setup logger
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

bridge = CvBridge()


from app.core.config import logger, opts, Settings
from app.storage_cfg.meta_info import JointConfig, SamplerMetaInfo, EndConfig
from app.storage_cfg.camera_param import CameraConfig
from datetime import datetime, timezone


# ----------------------- 数据类 -----------------------
@dataclass
class EndPosFrame:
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
class DriverPVTFrame:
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


def get_dir_size_kb(path: Path):
    p = Path(path)
    return sum(f.stat().st_size for f in p.rglob("*") if f.is_file()) / 1024


# ----------------------- 数据收集器类 -----------------------
class DataCollector:
    def __init__(self):
        """初始化数据收集器"""
        self.data = defaultdict(list)
        self.timestamps = defaultdict(list)

    def add_endpos(self, data: EndPosFrame, timestamp: int):
        """收集EndPos数据"""
        mapping = {
            "end_ori": ("state/end", "orientation"),
            "end_pos": ("state/end", "position"),
            "end_ori_exp": ("action/end", "orientation"),
            "end_pos_exp": ("action/end", "position"),
        }

        for field_name, (group, name) in mapping.items():
            values = getattr(data, field_name)
            if values:
                arr = np.array(values, dtype=np.float32).reshape(2, -1)
                self.data[f"{group}/{name}"].append(arr)

        # 记录时间戳
        for group in ["state/end", "action/end"]:
            self.timestamps[group].append(timestamp)

    def add_driverpvt(self, data: DriverPVTFrame, timestamp: int):
        """收集DriverPVT数据"""
        mapping = {
            "state_j_effort": ("state/joint", "effort"),
            "state_j_position": ("state/joint", "position"),
            "state_j_velocity": ("state/joint", "velocity"),
            "action_j_effort": ("action/joint", "effort"),
            "action_j_position": ("action/joint", "position"),
            "action_j_velocity": ("action/joint", "velocity"),
            "state_e_effort": ("state/effector", "force"),
            "state_e_position": ("state/effector", "position"),
            "action_e_effort": ("action/effector", "force"),
            "action_e_position": ("action/effector", "position"),
        }

        for field_name, (group, name) in mapping.items():
            values = getattr(data, field_name)
            if values:
                arr = np.array(values, dtype=np.float32)
                self.data[f"{group}/{name}"].append(arr)

        # 记录时间戳
        for group in ["state/joint", "state/effector", "action/joint", "action/effector"]:
            self.timestamps[group].append(timestamp)

    def save_to_h5(self, h5_path: Path):
        """将收集的数据保存到H5文件"""
        with h5py.File(h5_path, "w") as h5:
            # 保存数据
            for key, values in self.data.items():
                if not values:
                    continue

                # 转换为numpy数组
                arr = np.array(values)

                # 创建数据集
                group_path, dataset_name = key.rsplit("/", 1)
                if group_path not in h5:
                    h5.create_group(group_path)

                h5.create_dataset(
                    key,
                    data=arr,
                    chunks=(1,) + arr.shape[1:],
                    compression="gzip",
                    compression_opts=4,
                )
                logger.info(f"保存数据集 {key}: shape={arr.shape}, dtype={arr.dtype}")

            # 保存时间戳
            for group, timestamps in self.timestamps.items():
                if not timestamps:
                    continue

                ts_arr = np.array(timestamps, dtype=np.int64).reshape(-1, 1)

                if group not in h5:
                    h5.create_group(group)

                h5.create_dataset(
                    f"{group}/timestamp",
                    data=ts_arr,
                    chunks=(1,) + ts_arr.shape[1:],
                    compression="gzip",
                    compression_opts=4,
                )
                logger.info(f"保存时间戳 {group}/timestamp: {len(timestamps)} frames")

        logger.info(f"H5文件保存完成: {h5_path}")


# ----------------------- 图像保存器类 -----------------------
class ImageSaver:
    def __init__(self, output_dir: Path):
        """初始化图像保存器"""
        self.camera_dir = output_dir / "camera"
        self.camera_dir.mkdir(parents=True, exist_ok=True)

    def save_image(self, img: np.ndarray, camera_name: str, image_type: str, timestamp: int):
        """保存单张图像，使用时间戳命名"""
        # 创建相机目录
        cam_dir = self.camera_dir / camera_name / image_type
        cam_dir.mkdir(parents=True, exist_ok=True)

        # 使用时间戳作为文件名
        if image_type == "depth":
            # 深度图保存为16位PNG
            if img.dtype != np.uint16:
                img = (img * 1000).astype(np.uint16)  # 假设米转毫米
            img_path = cam_dir / f"{timestamp}.png"
            cv2.imwrite(str(img_path), img)
        else:
            # 彩色图像保存为JPEG
            img_path = cam_dir / f"{timestamp}.jpg"
            cv2.imwrite(str(img_path), img, [cv2.IMWRITE_JPEG_QUALITY, 95])

        return img_path


# ----------------------- 工具函数 -----------------------
def imgmsg_to_cv2(msg: Union[CompressedImage, Image]):
    """转换ROS图像消息为OpenCV格式"""
    if isinstance(msg, CompressedImage):
        cv_image = bridge.compressed_imgmsg_to_cv2(msg)
    else:
        cv_image = bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
    return cv_image


def import_message_type(type_str: str):
    """动态导入ROS2消息类型"""
    module_path, msg_name = type_str.rsplit("/", 1)
    module_path = module_path.replace("/", ".")
    module = importlib.import_module(module_path)
    return getattr(module, msg_name)


# ----------------------- Bag处理器 -----------------------
class BagProcessor:
    def __init__(self, bag_path: str, config: Settings, output_dir: str):
        self.bag_path = bag_path
        self.config = config
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)

        # h5保存路径
        h5_path = self.output_dir / "record" / "raw_joints.h5"
        h5_path.parent.mkdir(parents=True, exist_ok=True)
        self.h5_path = h5_path

        # 初始化组件
        self.data_collector = DataCollector()
        self.image_saver = ImageSaver(self.output_dir)

        # 打开bag文件
        self.reader = self._open_bag()

        # 获取话题类型映射
        self.type_map = self._get_topic_types()
        self.msg_types = self._initialize_message_types()

        # 统计信息
        self.driver_stats = defaultdict(int)
        self.camera_stats = defaultdict(int)
        self.total_messages = self._count_messages()

    def _open_bag(self) -> rosbag2_py.SequentialReader:
        """打开ROS bag文件"""
        storage_options = rosbag2_py.StorageOptions(uri=self.bag_path, storage_id="sqlite3")
        converter_options = rosbag2_py.ConverterOptions(input_serialization_format="cdr", output_serialization_format="cdr")
        reader = rosbag2_py.SequentialReader()
        reader.open(storage_options, converter_options)
        return reader

    def _get_topic_types(self) -> dict:
        """获取所有话题类型"""
        topic_types = self.reader.get_all_topics_and_types()
        return {t.name: t.type for t in topic_types}

    def _get_interested_topics(self) -> set:
        """获取需要处理的话题列表"""
        topics = set()

        # 相机话题
        for cam in self.config.cameras:
            topics.add(cam.color_topic)
            if cam.depth_enable:
                topics.add(cam.depth_topic)

        # 驱动器话题
        topics.add(self.config.driver.pvt_topic)
        topics.add(self.config.driver.end_pos_topic)

        return topics

    def _initialize_message_types(self) -> dict:
        """初始化消息类型映射"""
        msg_types = {}
        interested_topics = self._get_interested_topics()

        for topic in interested_topics:
            if topic in self.type_map:
                type_str = self.type_map[topic]
                msg_types[topic] = import_message_type(type_str)
                logger.info(f"话题 '{topic}' -> 类型 '{type_str}'")
            else:
                logger.warning(f"话题 '{topic}' 不在bag文件中")

        return msg_types

    def _count_messages(self) -> int:
        """计算需要处理的消息总数"""
        count = 0
        temp_reader = self._open_bag()
        interested_topics = self._get_interested_topics()

        while temp_reader.has_next():
            topic, _, _ = temp_reader.read_next()
            if topic in interested_topics:
                count += 1

        return count

    def process(self):
        """处理bag文件"""
        interested_topics = self._get_interested_topics()

        logger.info(f"\n开始处理 {self.total_messages} 条消息...")

        start_time = None
        end_time = None

        with tqdm(total=self.total_messages, desc="处理进度", unit="msg") as pbar:
            while self.reader.has_next():
                topic, data, timestamp = self.reader.read_next()

                if start_time is None:
                    start_time = timestamp
                end_time = timestamp

                if topic not in interested_topics:
                    continue

                if topic not in self.msg_types:
                    pbar.update(1)
                    continue

                # 反序列化消息
                msg = deserialize_message(data, self.msg_types[topic])

                # 根据话题类型处理消息
                self._process_message(topic, msg, timestamp)

                pbar.update(1)

        # 保存收集的数据到H5
        self._save_data()

        # 打印统计信息
        self._print_stats()

        if start_time is None or end_time is None:
            duration_sec = 0.0
        else:
            duration_sec = round((end_time - start_time) / 1e9, 6)

        self.save_MetaInfo(start_time, duration_sec, self.output_dir)
        self.save_camearParams(self.output_dir)

    def _process_message(self, topic: str, msg, timestamp: int):
        """处理单条消息"""
        if topic == self.config.driver.end_pos_topic:
            self._process_endpos(msg, timestamp)
        elif topic == self.config.driver.pvt_topic:
            self._process_driverpvt(msg, timestamp)
        else:
            # 处理相机消息
            for cam in self.config.cameras:
                if topic == cam.color_topic:
                    self._process_image(msg, cam.name, "color", timestamp)
                    break
                elif topic == cam.depth_topic and cam.depth_enable:
                    self._process_image(msg, cam.name, "depth", timestamp)
                    break

    def _process_endpos(self, msg, timestamp: int):
        """处理EndPos消息"""
        data = EndPosFrame.from_msg(msg)
        self.data_collector.add_endpos(data, timestamp)
        self.driver_stats["end_pos"] += 1

    def _process_driverpvt(self, msg, timestamp: int):
        """处理DriverPVT消息"""
        data = DriverPVTFrame.from_msg(msg)
        self.data_collector.add_driverpvt(data, timestamp)
        self.driver_stats["driver_pvt"] += 1

    def _process_image(self, msg, camera_name: str, image_type: str, timestamp: int):
        """处理并保存图像"""
        img = imgmsg_to_cv2(msg)
        self.image_saver.save_image(img, camera_name, image_type, timestamp)
        if image_type == "color":
            self.camera_stats[f"{camera_name}"] += 1

    def _save_data(self):
        self.data_collector.save_to_h5(self.h5_path)

    def _print_stats(self):
        """打印处理统计信息"""
        logger.info("\n=== 处理统计 ===")
        logger.info(f"输出目录: {self.output_dir}")
        logger.info(f"\n消息统计:")
        for key, count in sorted(self.driver_stats.items()):
            logger.info(f"  {key}: {count} frames")
        for key, count in sorted(self.camera_stats.items()):
            logger.info(f"  {key}: {count} frames")

        logger.info(f"\n文件输出:")
        logger.info(f"  H5数据: {self.output_dir / 'data.h5'}")
        logger.info(f"  图像目录: {self.output_dir / 'camera/'}")

    def save_MetaInfo(self, start_time, duration, storage_root):
        camera_fps = [round(count / duration, 2) for _, count in self.camera_stats.items()]
        sensor_type = ["rgbd" if camera.depth_enable else "rgb" for camera in opts.cameras]
        create_time = datetime.fromtimestamp(start_time / 1e9, tz=timezone.utc).astimezone().replace(microsecond=0)
        joint_fps = [JointConfig(name=i, fps=round(j / duration, 2)) for i, j in self.driver_stats.items()]
        recfg = EndConfig(
            category="continuous",
            type="hand" if opts.robot.dof.rhand != 1 else "omnipicker",
            unit="centimeter",
            name="right_hand",
        )
        lecfg = EndConfig(
            category="continuous",
            type="hand" if opts.robot.dof.lhand != 1 else "omnipicker",
            unit="centimeter",
            name="left_hand",
        )

        meta_info = SamplerMetaInfo(
            author=opts.robot.detail.author,
            robot_type=opts.robot.detail.type,
            SN=opts.robot.detail.SN,
            version=opts.robot.detail.version,
            ee_type=opts.robot.detail.ee_type,
            camera_list=[camera.name for camera in opts.cameras],
            camera_fps=camera_fps,
            sensor_type=sensor_type,
            joint=joint_fps,
            create_time=str(create_time),
            duration=duration,
            ee_list=[lecfg, recfg],
            file_size=get_dir_size_kb(storage_root),
        )
        meta_info.save_json(storage_root / "meta_info.json")

    def save_camearParams(self, storage_root: Path):
        save_dir = storage_root / "parameters" / "camera"
        save_dir.mkdir(parents=True, exist_ok=True)
        for camera in opts.cameras:
            ccfg = CameraConfig(
                manufacturer=camera.manufacturer,
                mode=camera.mode,
                SN=camera.sn,
                width=camera.width,
                height=camera.height,
                fps=camera.color_fps,
            )
            ccfg.save_json(save_dir / f"{camera.name}.json")


# ----------------------- 主函数 -----------------------
def main():
    parser = argparse.ArgumentParser(description="ROS Bag到H5转换器")
    parser.add_argument("--base_dir", type=str, required=True)
    parser.add_argument("--config", type=str, required=True)
    args = parser.parse_args()

    # 加载配置
    # with open(args.config, "r", encoding="utf-8") as f:
    #     config_dict = toml.load(f)
    # config = Config.model_validate(config_dict, strict=False)

    config = opts

    base_dir = args.base_dir
    subdirs = [os.path.join(base_dir, d) for d in os.listdir(base_dir) if os.path.isdir(os.path.join(base_dir, d))]

    subdirs.sort(key=lambda d: os.path.getmtime(d))
    for d in subdirs:
        try:
            data_dir = Path(d) / "data"
            record_dir1 = Path(d) / "data" / "record"
            record_dir2 = Path(d) / "data" / "bag"
            record_dir = record_dir2 if record_dir2.exists() else record_dir1
            assert data_dir.exists(), "data目录不存在"
            assert record_dir.exists(), "ros bag:data/record 目录不存在"
            processor = BagProcessor(f"{record_dir}", config, f"{data_dir}")
            processor.process()
        except Exception as e:
            logger.error(f"处理文件夹 {d} 时出错: {e}")


if __name__ == "__main__":
    # main()
    record_dir = "/home/wx/code/loong/sampler_postprocsess/LoongDataMiddleware/tmp/workspace/2025-10-30T1600.03/temp/bag"
    data_dir = "/home/wx/code/loong/sampler_postprocsess/LoongDataMiddleware/tmp/workspace/2025-10-30T1600.03/temp/data"
    processor = BagProcessor(str(record_dir), opts, str(data_dir))
    processor.process()

    # python src/sampler_py/app/core/sampler_postprocess.py
