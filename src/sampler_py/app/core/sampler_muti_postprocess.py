#!/usr/bin/env python3
import argparse
import importlib
import logging
import os
import shutil
from collections import defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import List, Union, Dict, Tuple
from multiprocessing import Process, Queue, Manager, cpu_count
from queue import Empty
import time

import cv2
import h5py
import numpy as np
import rosbag2_py
import toml
from cv_bridge import CvBridge
from pydantic import BaseModel
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import CompressedImage, Image

# Setup logger
logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)

from app.core.config import logger, opts, Settings
from app.storage_cfg.meta_info import JointConfig, SamplerMetaInfo, EndConfig
from app.storage_cfg.camera_param import CameraConfig
from datetime import datetime, timezone


# ======================= 数据类 =======================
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


def import_message_type(type_str: str):
    """动态导入ROS2消息类型"""
    module_path, msg_name = type_str.rsplit("/", 1)
    module_path = module_path.replace("/", ".")
    module = importlib.import_module(module_path)
    return getattr(module, msg_name)


# ======================= 图像处理工作进程 =======================
class ImageProcessWorker:
    """图像处理工作进程 - 负责解码、转换和保存图像"""

    @staticmethod
    def run(task_queue: Queue, result_queue: Queue, output_dir: Path, worker_id: int):
        """
        工作进程主循环
        Args:
            task_queue: 接收图像任务的队列
            result_queue: 发送处理结果的队列
            output_dir: 输出目录
            worker_id: 工作进程ID
        """
        bridge = CvBridge()
        camera_dir = output_dir / "camera"

        processed_count = 0
        # 预先导入消息类型缓存
        msg_type_cache = {}

        while True:
            try:
                task = task_queue.get(timeout=1)

                # 收到结束信号
                if task is None:
                    break

                # 解包任务
                msg_data, msg_type_str, camera_name, image_type, timestamp = task

                # 缓存消息类型以避免重复导入
                if msg_type_str not in msg_type_cache:
                    msg_type_cache[msg_type_str] = import_message_type(msg_type_str)
                msg_type = msg_type_cache[msg_type_str]

                # 反序列化消息
                msg = deserialize_message(msg_data, msg_type)

                # 转换为OpenCV格式
                if isinstance(msg, CompressedImage):
                    img = bridge.compressed_imgmsg_to_cv2(msg)
                else:
                    img = bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")

                # 保存图像
                cam_dir = camera_dir / camera_name / image_type
                cam_dir.mkdir(parents=True, exist_ok=True)

                if image_type == "depth":
                    if img.dtype != np.uint16:
                        img = (img * 1000).astype(np.uint16)
                    img_path = cam_dir / f"{timestamp}.png"
                    cv2.imwrite(str(img_path), img)
                else:
                    img_path = cam_dir / f"{timestamp}.jpg"
                    cv2.imwrite(str(img_path), img, [cv2.IMWRITE_JPEG_QUALITY, 60])

                # 发送处理结果
                result_queue.put((camera_name, image_type, 1))
                processed_count += 1

            except Empty:
                continue
            except Exception as e:
                logger.error(f"图像处理进程 {worker_id} 发生错误: {e}")
                result_queue.put((None, None, 0))

        logger.info(f"图像处理进程 {worker_id} 完成，共处理 {processed_count} 张图像")


# ======================= 关节数据收集器 =======================
class JointDataCollector:
    """关节数据收集器 - 在主进程中收集所有关节数据"""

    def __init__(self):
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

        for group in ["state/joint", "state/effector", "action/joint", "action/effector"]:
            self.timestamps[group].append(timestamp)

    def save_to_h5(self, h5_path: Path):
        """保存到H5文件"""
        with h5py.File(h5_path, "w") as h5:
            for key, values in self.data.items():
                if not values:
                    continue

                arr = np.array(values)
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
                # logger.info(f"保存数据集 {key}: shape={arr.shape}, dtype={arr.dtype}")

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
                # logger.info(f"保存时间戳 {group}/timestamp: {len(timestamps)} frames")

        # logger.info(f"H5文件保存完成: {h5_path}")


# ======================= 多进程Bag处理器 =======================
class MultiProcessBagProcessor:
    """多进程ROS Bag处理器 - 主进程读取bag，多个工作进程并行处理图像"""

    def __init__(self, bag_path: str, config: Settings, output_dir: str, num_workers: int = 4):
        self.bag_path = bag_path
        self.config = config
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)

        # 自动确定工作进程数量
        if num_workers is None:
            num_workers = min(cpu_count() - 1, len(config.cameras) * 2)
            num_workers = max(1, num_workers)
        self.num_workers = num_workers

        # H5保存路径
        h5_path = self.output_dir / "record" / "raw_joints.h5"
        h5_path.parent.mkdir(parents=True, exist_ok=True)
        self.h5_path = h5_path

        # 初始化组件
        self.joint_collector = JointDataCollector()

        # 打开bag文件
        self.reader = self._open_bag()
        self.type_map = self._get_topic_types()
        self.msg_types = self._initialize_message_types()

        # 统计信息
        self.driver_stats = defaultdict(int)
        self.camera_stats = defaultdict(int)

        mete_data = self.reader.get_metadata()
        self.create_time = (
            datetime.fromtimestamp(mete_data.starting_time.nanoseconds / 1e9, tz=timezone.utc)
            .astimezone()
            .replace(microsecond=0)
        )
        self.duration_sec = mete_data.duration.nanoseconds / 1e9
        self.total_messages = mete_data.message_count

        logger.info(f"初始化完成: {self.num_workers} 个图像处理进程")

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
        for cam in self.config.cameras:
            topics.add(cam.color_topic)
            if cam.depth_enable:
                topics.add(cam.depth_topic)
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
                # logger.info(f"话题 '{topic}' -> 类型 '{type_str}'")
            else:
                logger.warning(f"话题 '{topic}' 不在bag文件中")

        return msg_types

    def _start_workers(self, task_queue: Queue, result_queue: Queue) -> List[Process]:
        """启动所有工作进程"""
        workers = []
        for i in range(self.num_workers):
            worker = Process(target=ImageProcessWorker.run, args=(task_queue, result_queue, self.output_dir, i))
            worker.start()
            workers.append(worker)

        logger.info(f"已启动 {self.num_workers} 个图像处理进程")
        return workers

    def _stop_workers(self, task_queue: Queue, workers: List[Process]):
        """停止所有工作进程"""
        # 发送结束信号
        for _ in range(self.num_workers):
            task_queue.put(None)

        # 等待所有进程结束
        for worker in workers:
            worker.join()

        # logger.info("所有图像处理进程已结束")

    def _collect_results(self, result_queue: Queue):
        """收集工作进程的处理结果（非阻塞）"""
        while True:
            try:
                camera_name, image_type, count = result_queue.get_nowait()
                if camera_name and image_type == "color":
                    self.camera_stats[camera_name] += count
            except Empty:
                break

    def process(self):
        """处理bag文件"""
        # 创建进程间通信队列
        manager = Manager()
        task_queue = manager.Queue(maxsize=500)  # 减小队列大小，更快响应
        result_queue = manager.Queue()

        # 启动工作进程
        workers = self._start_workers(task_queue, result_queue)

        # 主进程读取bag并分发任务
        interested_topics = self._get_interested_topics()
        start_time = None
        end_time = None

        logger.info(f"\n开始处理 {self.total_messages} 条消息，使用 {self.num_workers} 个图像处理进程")

        # 不使用tqdm，直接简单打印
        processed = 0
        last_print = 0
        print_interval = max(self.total_messages // 20, 1)  # 每5%打印一次

        while self.reader.has_next():
            topic, data, timestamp = self.reader.read_next()

            if start_time is None:
                start_time = timestamp
            end_time = timestamp

            if topic not in interested_topics or topic not in self.msg_types:
                continue

            # 关节数据在主进程中处理（快速）
            if topic == self.config.driver.end_pos_topic:
                msg = deserialize_message(data, self.msg_types[topic])
                frame = EndPosFrame.from_msg(msg)
                self.joint_collector.add_endpos(frame, timestamp)
                self.driver_stats["end_pos"] += 1
                processed += 1

            elif topic == self.config.driver.pvt_topic:
                msg = deserialize_message(data, self.msg_types[topic])
                frame = DriverPVTFrame.from_msg(msg)
                self.joint_collector.add_driverpvt(frame, timestamp)
                self.driver_stats["driver_pvt"] += 1
                processed += 1

            # 图像数据分发到工作进程处理（耗时）
            else:
                for cam in self.config.cameras:
                    if topic == cam.color_topic:
                        task = (data, self.type_map[topic], cam.name, "color", timestamp)
                        task_queue.put(task)
                        processed += 1
                        break
                    elif topic == cam.depth_topic and cam.depth_enable:
                        task = (data, self.type_map[topic], cam.name, "depth", timestamp)
                        task_queue.put(task)
                        processed += 1
                        break
                    elif topic == cam.infra1_topic and cam.infra1_enable:
                        task = (data, self.type_map[topic], cam.name, "infra1", timestamp)
                        task_queue.put(task)
                        processed += 1
                        break
                    elif topic == cam.infra2_topic and cam.infra2_enable:
                        task = (data, self.type_map[topic], cam.name, "infra2", timestamp)
                        task_queue.put(task)
                        processed += 1
                        break

            # 定期打印进度和收集结果
            if processed - last_print >= print_interval:
                percent = (processed / self.total_messages) * 100
                logger.info(f"进度: {processed}/{self.total_messages} ({percent:.1f}%)")
                last_print = processed
                # 每次打印时收集一次结果
                self._collect_results(result_queue)
                yield percent

        logger.info(f"Bag读取完成: {processed}/{self.total_messages} (100.0%)")

        # 停止工作进程
        # logger.info("等待图像处理进程完成...")
        self._stop_workers(task_queue, workers)

        # 收集最后的处理结果
        self._collect_results(result_queue)

        # 保存关节数据
        logger.info("保存关节数据到H5文件...")
        self.joint_collector.save_to_h5(self.h5_path)

        # 保存元数据
        if start_time is None or end_time is None:
            duration_sec = 0.0
        else:
            duration_sec = round((end_time - start_time) / 1e9, 6)

        logger.info("保存元数据...")
        self._save_metadata(start_time, duration_sec)
        self._print_stats()

        yield 1.0

    def _save_metadata(self, start_time, duration):
        """保存元数据信息"""
        camera_fps = [round(count / duration, 2) for _, count in self.camera_stats.items()]
        sensor_type = ["rgbd" if camera.depth_enable else "rgb" for camera in self.config.cameras]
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
            file_size=get_dir_size_kb(self.output_dir),
        )
        meta_info.save_json(self.output_dir / "meta_info.json")

        # 保存相机参数
        save_dir = self.output_dir / "parameters" / "camera"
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

    def _print_stats(self):
        """打印处理统计信息"""
        logger.info("\n=== 处理统计 ===")
        logger.info(f"输出目录: {self.output_dir}")
        logger.info(f"工作进程数: {self.num_workers}")
        logger.info(f"\n消息统计:")
        for key, count in sorted(self.driver_stats.items()):
            logger.info(f"  {key}: {count} frames")
        for key, count in sorted(self.camera_stats.items()):
            logger.info(f"  {key}: {count} frames")
        logger.info(f"\n文件输出:")
        logger.info(f"  H5数据: {self.h5_path}")
        logger.info(f"  图像目录: {self.output_dir / 'camera/'}")


# ======================= 主函数 =======================
def main():
    parser = argparse.ArgumentParser(description="多进程ROS Bag到H5转换器")
    parser.add_argument("--base_dir", type=str, required=True, help="基础目录")
    parser.add_argument("--config", type=str, required=True, help="配置文件路径")
    parser.add_argument("--workers", type=int, default=None, help="图像处理进程数量（默认自动）")
    args = parser.parse_args()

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

            processor = MultiProcessBagProcessor(str(record_dir), config, str(data_dir), num_workers=args.workers)
            processor.process()

        except Exception as e:
            logger.error(f"处理文件夹 {d} 时出错: {e}")
            import traceback

            traceback.print_exc()


if __name__ == "__main__":
    # main()
    record_dir = "/home/wx/code/loong/sampler_postprocsess/LoongDataMiddleware/tmp/workspace/2025-10-30T1600.03/temp/bag"
    data_dir = "/home/wx/code/loong/sampler_postprocsess/LoongDataMiddleware/tmp/workspace/2025-10-30T1600.03/temp/data"
    processor = MultiProcessBagProcessor(str(record_dir), opts, str(data_dir), 4)
    processor.process()

    #  PYTHONPATH=src/sampler_py/app python src/sampler_py/app/core/sampler_muti_postprocess.py
