import asyncio
import base64
import threading
from collections import defaultdict
from functools import partial
from pathlib import Path
from typing import List, Optional, Tuple, Union

import cv2
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from app.core.config import logger, opts
from app.core.models import (
    CameraFramePayload,
    PostProgressPayload,
    Progress,
    ResponseCmd,
    ResponseModel,
    ResponseType,
    SamplerProgressPayload,
)
from app.core.sampler_bag_saver import TcpSamplerBagSaver as SamplerBagSaver
from app.core.sampler_muti_postprocess import MultiProcessBagProcessor as BagProcessor
from cv_bridge import CvBridge
from fastapi import WebSocket
from rclpy.node import Node
from sensor_msgs.msg import CompressedImage, Image

from driver_pvt.msg import DriverPVT as DriverPVTMsg
from end_pos.msg import EndPos as EndPosMsg

bridge = CvBridge()


def imgmsg_to_cv2(msg: Union[CompressedImage, Image]):
    if isinstance(msg, CompressedImage):
        return bridge.compressed_imgmsg_to_cv2(msg)
    return bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")


class SamplerBagNode(Node):

    def __init__(self):
        super().__init__("SamplerBagNode")

        # --- 状态标志位 ---
        self.is_recording = False  # ✅ 新增：录制状态开关
        self.preview_enabled = False

        # --- 数据统计 ---
        self.camera_frames = defaultdict(int)
        self.joint_frames = defaultdict(int)

        # --- 预览控制 ---
        self.preview_lock = threading.Lock()
        self.preview_counter = defaultdict(int)
        self.preview_cameras = set()

        # --- 外部模块 ---
        self.bag_saver = SamplerBagSaver()
        self.ws: Optional[WebSocket] = None
        self.loop: Optional[asyncio.AbstractEventLoop] = None

        # --- ROS 订阅者初始化 (只执行这一次) ---
        self.color_subscribers = []
        self.driver_subscribers = []

        # 1. 初始化相机订阅
        self._init_camera_subscribers()
        # 2. 初始化驱动订阅
        self._init_driver_subscribers()

        # --- 定时器 (可以保持常驻，回调里判断状态) ---
        self.progress_timer = self.create_timer(opts.general.progress_period, self._progress_cb)

        logger.info("SamplerBagNode initialized (Static Subscriptions Mode)")

    def _init_camera_subscribers(self):
        """构造函数中调用：一次性创建所有相机订阅"""
        # 用 BEST_EFFORT 匹配 rs_camera_node 发布者的 QoS
        camera_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=5,
        )
        for camera in opts.cameras:
            color_cb = partial(self._color_img_cb, camera.name)
            topic_type = CompressedImage if camera.color_compressed else Image
            sub = self.create_subscription(topic_type, camera.color_topic, color_cb, camera_qos)
            self.color_subscribers.append(sub)
            logger.info(f"Subscribed to camera: {camera.name} ({camera.color_topic})")

    def _init_driver_subscribers(self):
        """构造函数中调用：一次性创建所有驱动订阅"""
        # ✅ 创建后不再销毁
        self.driver_subscribers = [
            self.create_subscription(DriverPVTMsg, opts.driver.pvt_topic, self._driver_pvt_cb, 10),
            self.create_subscription(EndPosMsg, opts.driver.end_pos_topic, self._end_pos_cb, 10),
        ]
        logger.info("Subscribed to driver topics")

    # ------------------ Callbacks (核心修改：增加状态判断) ------------------

    def _color_img_cb(self, name: str, msg: Union[CompressedImage, Image]):
        """
        相机回调：一直都在接收数据，但只有在需要时才处理
        """
        # 1. 处理录制计数 (仅当正在录制时)
        if self.is_recording:
            self.camera_frames[name] += 1

        # 2. 处理预览 (仅当开启预览且该相机在列表中时)
        if self.preview_enabled and name in self.preview_cameras:
            should_preview = False
            with self.preview_lock:
                self.preview_counter[name] += 1
                if self.preview_counter[name] >= opts.general.preview_stride:
                    should_preview = True
                    self.preview_counter[name] = 0

            if should_preview:
                self._send_preview(name, msg)

    def _driver_pvt_cb(self, _: DriverPVTMsg):
        # ✅ 软开关：不录制时直接返回，开销极小
        if not self.is_recording:
            return
        self.joint_frames["driver_pvt"] += 1

    def _end_pos_cb(self, _: EndPosMsg):
        # ✅ 软开关
        if not self.is_recording:
            return
        self.joint_frames["end_pos"] += 1

    def _progress_cb(self):
        # ✅ 软开关：如果没连WS或者没在录制，就不发送进度
        if self.ws is None or not self.is_recording:
            return

        camera_frames = [Progress(name=k, count=v) for k, v in self.camera_frames.items()]
        joint_frames = [Progress(name=k, count=v) for k, v in self.joint_frames.items()]

        payload = SamplerProgressPayload(camera_frames=camera_frames, joint_frames=joint_frames)
        msg = ResponseModel(
            cmd=ResponseCmd.SEND_SAMPLER_PROCESS,
            mid=-1,
            type=ResponseType.SamplerProgressPayload,
            data=payload,
        )
        asyncio.run_coroutine_threadsafe(self.ws.send_json(msg.model_dump()), self.loop)

    # ------------------ Actions ------------------

    def _send_preview(self, name: str, msg: Union[CompressedImage, Image]):
        # ... (保持原有的预览发送逻辑不变) ...
        if self.ws is None:
            return

        try:
            cv_image = imgmsg_to_cv2(msg)
            success, buffer = cv2.imencode(".jpg", cv_image)
            if not success:
                logger.warning(f"Failed to encode {name}")
                return

            payload = CameraFramePayload(
                image=base64.b64encode(buffer).decode("utf-8"),
                image_type="BASE64_JPG",
                camera_name=name,
                dims=list(cv_image.shape),
            )
            frame = ResponseModel(
                cmd=ResponseCmd.SEND_CAMERA_FRAME,
                mid=-1,
                type=ResponseType.CameraFramePayload,
                data=payload,
            )
            asyncio.run_coroutine_threadsafe(self.ws.send_json(frame.model_dump()), self.loop)
        except Exception as e:
            logger.error(f"Error sending preview: {e}")

    def startPreview(self, camera_names: List[str]):
        """只修改标志位，不触碰订阅者"""
        with self.preview_lock:
            self.preview_enabled = True
            self.preview_cameras = set(camera_names)
            # 重置预览计数器
            self.preview_counter.clear()
            for name in camera_names:
                self.preview_counter[name] = 0

        logger.info(f"Preview enabled for: {camera_names}")

    def stopPreview(self):
        """只修改标志位"""
        with self.preview_lock:
            self.preview_enabled = False
            self.preview_cameras.clear()
            self.preview_counter.clear()
        logger.info("Preview disabled")

    def startStorage(self, bag_root: str) -> Tuple[bool, str]:
        # 1. 重置计数
        self.camera_frames.clear()
        self.joint_frames.clear()

        # 2. 开启内部录制状态 (开始计数)
        self.is_recording = True

        # 3. 自动开启所有相机的预览 (按需求)
        self.startPreview([cam.name for cam in opts.cameras])

        # 4. 调用外部 C++ bag saver
        bag_root = bag_root or opts.storage.root
        logger.info(f"Starting storage at {bag_root}")

        # 注意：这里调用的是外部的 bag_saver，它可能在另一个进程或通过TCP控制
        # Python 端的订阅者仅仅是为了 UI 计数和预览，不负责写文件，所以一直开着也没压力
        return self.bag_saver.startStorage(f"{bag_root}/bag")

    def stopStorage(self) -> Tuple[bool, str]:
        # 1. 关闭内部录制状态
        self.is_recording = False

        # 2. 停止预览
        self.stopPreview()

        # 3. 停止外部 bag saver
        logger.info("Stopping storage")
        return self.bag_saver.stopStorage()

    def postProcess(self, bag_root, storage_root):
        # ... (保持不变) ...
        processor = BagProcessor(f"{bag_root}/bag", opts, f"{storage_root}")
        for p in processor.process():
            pass

    def recover(self):
        """恢复状态"""
        self.is_recording = False
        self.stopPreview()
        self.bag_saver.stopStorage()
