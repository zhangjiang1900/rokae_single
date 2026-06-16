import json
import multiprocessing
import os
import signal
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path
from typing import List, Optional, Tuple


import rclpy
import rosbag2_py
from app.core.config import opts
from rclpy.node import Node
# 引入 QoS 相关库，用于解决录到旧帧的问题
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, HistoryPolicy

# ==============================================================================
# 1. 定义录制进程的工作函数 (必须在类外部定义，以便能够被序列化到子进程)
# ==============================================================================
def _record_worker(storage_root: str, topics: List[str]):
    """
    运行在独立子进程中的录制逻辑。
    拥有独立的 ROS Context，不会与主程序的 rclpy.init() 冲突。
    """
    # 再次导入以确保子进程环境完整 (某些环境需要)
    import rosbag2_py
    
    # --- QoS 配置: 强制只收最新数据，解决“录到上一帧”的问题 ---
    # DurabilityPolicy.VOLATILE 是关键
    qos_override = QoSProfile(
        depth=10,
        durability=DurabilityPolicy.VOLATILE,      # 不接收历史消息
        reliability=ReliabilityPolicy.BEST_EFFORT, # 兼容 Reliable 和 BestEffort 发布者
        history=HistoryPolicy.KEEP_LAST,
    )
    
    # 为所有要录制的 topic 生成 QoS 覆盖配置
    qos_map = {t: qos_override for t in topics}

    # --- 配置 Storage (存哪) ---
    storage_options = rosbag2_py.StorageOptions(
        uri=storage_root, 
        storage_id="sqlite3"
    )
    
    # --- 配置 Record (录啥) ---
    record_options = rosbag2_py.RecordOptions()
    record_options.topics = topics
    record_options.topic_qos_profile_overrides = qos_map # 应用 QoS 配置

    # --- 开始录制 (阻塞式) ---
    # 在这个新进程里，Recorder 会创建属于自己的 Context，不会报错
    recorder = rosbag2_py.Recorder()
    recorder.record(storage_options, record_options)


# ==============================================================================
# 2. 修改后的类结构
# ==============================================================================
class SamplerBagSaver:
    def __init__(self):
        # 移除 self.recorder，因为父进程不需要持有它，也无法跨进程持有
        # 移除 self.record_thread，改为 record_process
        self.record_process = None
        self._lock = threading.Lock()

    def _collect_topics(self) -> List[str]:
        """根据 opts.cameras 和 opts.driver 自动收集要录制的 topic"""
        # (保持你原有的逻辑完全不变)
        topics = []

        # 彩色相机
        for camera in opts.cameras:
            topics.append(camera.color_topic)

        # 深度相机
        for camera in opts.cameras:
            if camera.depth_enable:
                topics.append(camera.depth_topic)
            if camera.infra1_enable:
                topics.append(camera.infra1_topic)
            if camera.infra2_enable:
                topics.append(camera.infra2_topic)
            if camera.info_enable:
                topics.append(camera.info_topic)

        # 驱动器
        topics.append(opts.driver.pvt_topic)
        topics.append(opts.driver.end_pos_topic)

        # 底盘
        if opts.chassis.chassis_pose_topic != "":
            topics.append(opts.chassis.chassis_pose_topic)
        if opts.chassis.chassis_action_speed_topic != "":
            topics.append(opts.chassis.chassis_action_speed_topic)
        if opts.chassis.chassis_state_speed_topic != "":
            topics.append(opts.chassis.chassis_state_speed_topic)

        return topics

    def startStorage(self, storage_root: str) -> Tuple[bool, str]:
        """
        启动 ros2 bag record 录制 (多进程模式).
        """
        # with self._lock:
            # 1. 安全检查
        if self.record_process is not None and self.record_process.is_alive():
            return False, "Recording is already in progress"

        topics = self._collect_topics()
        if not topics:
            return False, "No topics to record"

        if os.path.exists(storage_root):
            return False, f"Directory {storage_root} already exists"

        # 2. 创建目录 (在父进程做，方便报错)
        try:
            os.makedirs(Path(storage_root).parent, exist_ok=True)
        except Exception as e:
            return False, f"Failed to create directory: {e}"

        # 3. 启动子进程
        # 将 路径 和 topic列表 传递给子进程
        self.record_process = multiprocessing.Process(
            target=_record_worker,
            args=(storage_root, topics),
            daemon=false
        )
        self.record_process.start()
        return True, f"Recording started in {storage_root}"

    def stopStorage(self) -> Tuple[bool, str]:
        """
        停止 ros2 bag record 录制.
        """
        # with self._lock:
        if self.record_process and self.record_process.is_alive():
            # 4. 终止子进程
            # terminate() 发送 SIGTERM 信号，rosbag2 底层通常能处理此信号并正确关闭文件
            self.record_process.terminate()
            
            # 等待进程退出
            self.record_process.join(timeout=2.0)
            
            # 如果超时还没退，强制杀掉
            if self.record_process.is_alive():
                self.record_process.kill()
            
            self.record_process = None
            return True, "Stopped recording"
        
        # 清理残留对象
        self.record_process = None
        
        return True, "No active recording found"



class RemoteRecorderClient:
    def __init__(self, host="127.0.0.1", port=19789):
        self.host = host
        self.port = port

    def _send_command(self, payload: dict) -> Tuple[bool, str]:
        """
        发送 TCP 请求并等待响应
        """
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(10.0)
                s.connect((self.host, self.port))

                # 发送 JSON
                s.sendall(json.dumps(payload).encode("utf-8"))

                # 接收响应
                data = s.recv(4096)
                if not data:
                    return False, "Empty response from server"

                resp = json.loads(data.decode("utf-8"))
                return resp.get("success", False), resp.get("message", "No message")

        except ConnectionRefusedError:
            return False, "Connection refused. Is the C++ recorder node running?"
        except socket.timeout:
            return False, "Request timed out (Maybe waiting for first frame took too long)"
        except Exception as e:
            return False, f"Socket error: {str(e)}"

    def startStorage(self, storage_root: str, topics: list = None) -> Tuple[bool, str]:
        payload = {"command": "startStorage", "storage_root": storage_root}
        if topics is not None:
            payload["topics"] = topics
        return self._send_command(payload)

    def stopStorage(self) -> Tuple[bool, str]:
        payload = {"command": "stopStorage"}
        return self._send_command(payload)


class TcpSamplerBagSaver:
    def __init__(self, host: str = "127.0.0.1", port: int = 19789):
        self.client = RemoteRecorderClient(host=host, port=port)
        self._lock = threading.Lock()
        
    def _collect_topics(self) -> List[str]:
        """根据 opts.cameras 和 opts.driver 自动收集要录制的 topic"""
        # (保持你原有的逻辑完全不变)
        topics = []

        # 彩色相机
        for camera in opts.cameras:
            topics.append(camera.color_topic)

        # 深度相机
        for camera in opts.cameras:
            if camera.depth_enable:
                topics.append(camera.depth_topic)
            if camera.infra1_enable:
                topics.append(camera.infra1_topic)
            if camera.infra2_enable:
                topics.append(camera.infra2_topic)
            if camera.info_enable:
                topics.append(camera.info_topic)

        # 驱动器
        topics.append(opts.driver.pvt_topic)
        topics.append(opts.driver.end_pos_topic)

        # 底盘
        if opts.chassis.chassis_pose_topic != "":
            topics.append(opts.chassis.chassis_pose_topic)
        if opts.chassis.chassis_action_speed_topic != "":
            topics.append(opts.chassis.chassis_action_speed_topic)
        if opts.chassis.chassis_state_speed_topic != "":
            topics.append(opts.chassis.chassis_state_speed_topic)

        return topics

    def startStorage(self, storage_root: str) -> Tuple[bool, str]:
        with self._lock:
            topics = self._collect_topics()
            if not topics:
                return False, "No topics to record"
            if os.path.exists(storage_root):
                return False, f"Directory {storage_root} already exists"
            return self.client.startStorage(storage_root, topics=topics)

    def stopStorage(self) -> Tuple[bool, str]:
        with self._lock:
            return self.client.stopStorage()


class ServiceRecorderClient:
    def __init__(self, node: Optional[Node] = None):
        """
        使用 ROS2 service 的客户端

        Args:
            node: 如果提供 node，则使用该 node；否则创建新的 node
        """
        self._own_node = node is None
        if node is None:
            self.node = Node("service_recorder_client")
        else:
            self.node = node

        try:
            from sampler_bag_server.srv import StartStorage, StopStorage

            self.StartStorage = StartStorage
            self.StopStorage = StopStorage
        except ImportError:
            raise ImportError(
                "Cannot import sampler_bag_server service types. " "Make sure sampler_bag_server package is built and sourced."
            )

        self.start_storage_client = self.node.create_client(self.StartStorage, "start_storage")
        self.stop_storage_client = self.node.create_client(self.StopStorage, "stop_storage")

        # 等待 service 可用
        if not self.start_storage_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("start_storage service not available")
        if not self.stop_storage_client.wait_for_service(timeout_sec=5.0):
            raise RuntimeError("stop_storage service not available")

    def close(self):
        """显式关闭客户端和清理资源"""
        if self._own_node and hasattr(self, "node"):
            self.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass

    def startStorage(self, storage_root: str, topics: Optional[List[str]] = None) -> Tuple[bool, str]:
        """
        调用 start_storage service

        Args:
            storage_root: 存储路径
            topics: 要录制的 topics 列表，如果为 None 则录制所有 topics

        Returns:
            (success, message) 元组
        """
        request = self.StartStorage.Request()
        request.storage_root = storage_root
        request.topics = topics if topics is not None else []

        future = self.start_storage_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=10.0)

        if future.done():
            response = future.result()
            return response.success, response.message
        else:
            return False, "Service call timed out"

    def stopStorage(self) -> Tuple[bool, str]:
        """
        调用 stop_storage service

        Returns:
            (success, message) 元组
        """
        request = self.StopStorage.Request()

        future = self.stop_storage_client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)

        if future.done():
            response = future.result()
            return response.success, response.message
        else:
            return False, "Service call timed out"


class ServiceSamplerBagSaver:
    def __init__(self, node: Optional[Node] = None):
        """
        使用 ROS2 service 的 SamplerBagSaver

        Args:
            node: 如果提供 node，则使用该 node；否则创建新的 node
        """
        self.client = ServiceRecorderClient(node=node)
        self._lock = threading.Lock()

    def _collect_topics(self) -> List[str]:
        """根据 opts.cameras 和 opts.driver 自动收集要录制的 topic"""
        topics = []

        # 彩色相机
        for camera in opts.cameras:
            topics.append(camera.color_topic)

        # 深度相机
        for camera in opts.cameras:
            if camera.depth_enable:
                topics.append(camera.depth_topic)

            if camera.infra1_enable:
                topics.append(camera.infra1_topic)
            if camera.infra2_enable:
                topics.append(camera.infra2_topic)
            if camera.info_enable:
                topics.append(camera.info_topic)

        # 驱动器
        topics.append(opts.driver.pvt_topic)
        topics.append(opts.driver.end_pos_topic)

        return topics

    def startStorage(self, storage_root: str) -> Tuple[bool, str]:
        with self._lock:
            topics = self._collect_topics()
            if not topics:
                return False, "No topics to record"
            if os.path.exists(storage_root):
                return False, f"Directory {storage_root} already exists"
            return self.client.startStorage(storage_root, topics=topics)

    def stopStorage(self) -> Tuple[bool, str]:
        with self._lock:
            return self.client.stopStorage()
