import rclpy
import threading, traceback
import os, time, socket, json
from typing import Dict, Any, List, Union
import numpy as np
from rclpy.node import Node
import rclpy.executors
from concurrent.futures import ThreadPoolExecutor
from ament_index_python.packages import get_package_share_directory

from .utils import logger, RateLimiter, convert_ndarray, safe_socket_operation
from .json_reader import JSONReader
from .vr_handler import VRHandler
from .servers.flask_server import SysB_Server_Flask
from .servers.qt_server import SysB_Server_QT
from .parser import Parser

from bridge_common.msg import BridgeInfo
from system_common.msg import SystemInfo
from sampler_common.msg import BagConvertProcess

from system_common.srv import SwCtrlMode, SwRunningMode, Enable, Reset, GripperCtrl, LoadTask
from remote_common.srv import RemoteReset, SetVrInitState
from sampler_common.srv import BagConvert



class ROS2Client(Node):
    def __init__(self):
        super().__init__('bridge_node')

        # 初始化状态管理
        self._initialize_state()
        
        # 创建线程安全的执行器
        self._initialize_executor()
        
        # 初始化发布者和订阅者
        self._initialize_pub_sub()
        
        # 初始化UDP广播
        self._initialize_udp()
        
        # 设置服务与请求
        self._setup_clients()
        self._setup_services()

        # 添加速率限制
        self.command_rate_limiter = RateLimiter(max_calls=50, time_window=1.0)
        
        self.is_online = True
        logger.info("ROS2Client initialized successfully")

    def _initialize_state(self):
        """初始化状态变量"""
        self.latest_info = None  
        self.sys_status_info = None
        self.topic_interval = 0.005 # 设置话题发布间隔为 0.5 秒
        self.broadcast_interval = 0.5 # 设置广播间隔为 0.5 秒
        
        # 使用线程安全的数据结构
        self.state_lock = threading.RLock()
        self.last_velocity = [0.0, 0.0]
        self.last_arm_left = [0.0] * 7
        self.last_arm_right = [0.0] * 7
        self.latest_left_joints = [0.0] * 7
        self.latest_right_joints = [0.0] * 7
        self.lastest_waist = [0.0, 0.0]
        self.bagConvert_process = 0
        self.ctrl_arm_mode = 0
        self.homing_event = threading.Event()
        
        # 时间戳管理
        self.last_command_time_c = self.get_clock().now()
        self.last_command_time_al = self.get_clock().now()
        self.last_command_time_ar = self.get_clock().now()
        self.timeout_duration = 0.5 # 超时时间，单位秒
        
        # 关闭控制
        self.is_shutdown = False

        # VR-初始化设置
        wheel_config_home = os.environ.get("WHEEL_CONFIG_HOME")
        if wheel_config_home is None or wheel_config_home == "":
            wheel_config_file = "~/rokae/src/config/bridge_config/vr_udp.json"
        else:
            wheel_config_file = os.path.join(wheel_config_home, "config/bridge_config/vr_udp.json")
        config_path = os.path.expanduser(wheel_config_file)
        
        self.config = JSONReader(config_path)
        self.vr = VRHandler(self.config)
        self.vr_thread = None
        self._handle_vr_mode()

        # task 列表
        self.task_list = self.fetch_task()

        # VR-数据保护锁
        self.data_vr_lock = threading.Lock()

        # 创建线程池
        self.thread_pool = ThreadPoolExecutor(
            max_workers=5, 
            thread_name_prefix="ServiceWorker"
        )

    def _initialize_executor(self):
        """初始化专用执行器"""
        try:
            self.service_executor = rclpy.executors.SingleThreadedExecutor()
            self.service_executor.add_node(self)
            self.service_thread = threading.Thread(
                target=self._safe_executor_spin, 
                daemon=True, 
                name="ServiceExecutor"
            )
            self.service_thread.start()
        except Exception as e:
            logger.error(f"Failed to initialize executor: {e}")
            raise

    def _safe_executor_spin(self):
        """安全的执行器循环"""
        try:
            while True:
                if self.is_shutdown:
                    break
                try:
                    self.service_executor.spin_once(timeout_sec=0.1)
                except Exception as e:
                    if not self.is_shutdown:
                        logger.error(f"Executor spin error: {e}")
                        logger.debug(traceback.format_exc())
                        time.sleep(0.1)
        except Exception as e:
            logger.error(f"Critical executor error: {e}")

    def _setup_clients(self):
        """初始化客户端"""
        try:
            self.clt_ctrl_mode = self.create_client(SwCtrlMode, '/system/set_ctrl_mode')
            self.clt_running_mode = self.create_client(SwRunningMode, '/system/set_running_mode')
            self.clt_enable = self.create_client(Enable, '/system/enable')
            self.clt_reset = self.create_client(Reset, '/system/reset')
            self.clt_gripper_ctrl = self.create_client(GripperCtrl, '/system/gripper_ctrl')
            self.clt_load_task = self.create_client(LoadTask,'/system/load_task')
            
            # self._wait_for_services()
        except Exception as e:
            logger.error(f"Failed to initialize service clients: {e}")
            raise

    def _setup_services(self):
        """设置服务端"""
        try:
            self.srv_init_vr = self.create_service(
                SetVrInitState, '/bridge/set_vr', self.set_vr_callback)
            self.srv_reset_vr = self.create_service(
                RemoteReset, '/bridge/reset_vr', self.reset_vr_callback)
        except Exception as e:
            self.get_logger().error(f"设置服务失败: {e}")
            raise

    def _initialize_pub_sub(self):
            """初始化发布者和订阅者"""
            try:
                # 创建发布者和定时器
                self.publisher = self.create_publisher(BridgeInfo, '/bridge/get_info', 10)
                self.timer = self.create_timer(self.topic_interval, self.timer_callback)
                
                # 创建订阅者
                self.subscription = self.create_subscription(
                    SystemInfo,
                    '/system/get_info',
                    self.system_info_callback,
                    10
                )

            except Exception as e:
                logger.error(f"Failed to initialize publishers/subscribers: {e}")
                raise

    def _initialize_udp(self):
        """初始化UDP广播"""
        try:
            self.udp_ip = "0.0.0.0"
            self.udp_port = 5003
            self.udp_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udp_socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            self.udp_socket.settimeout(1.0)

            self.broadcast_timer = self.create_timer(
                    self.broadcast_interval, 
                    self.broadcast_latest_info
                )
        except Exception as e:
            logger.error(f"Failed to initialize UDP: {e}")
            raise


    def _wait_for_services(self):
        """异步等待服务可用,增加重试机制"""
        services = [
                    (self.clt_ctrl_mode, 'sw_ctrl_mode'),
                    (self.clt_running_mode, 'sw_running_mode'),
                    (self.clt_enable, 'enable'),
                    (self.clt_reset, 'reset'),
                    (self.clt_gripper_ctrl, 'gripper_ctrl'),
                    (self.clt_load_task, 'load_task')
                ]
        
        service_wait_time = 2.0
        max_retries = 5
        
        for client, service_name in services:
            retry_count = 0
            while retry_count < max_retries:
                if client.wait_for_service(timeout_sec=service_wait_time):
                    logger.info(f"Service {service_name} is available")
                    break
                else:
                    retry_count += 1
                    logger.warning(f"Service {service_name} not available, retry {retry_count}/{max_retries}")
                    if retry_count >= max_retries:
                        logger.error(f"Service {service_name} failed to become available after {max_retries} retries")


    def send_to_ros(self, client, req):
        """发送ROS服务请求"""   
        if not self.command_rate_limiter.allow():
            logger.warning("Command rate limit exceeded")
            return {"status": "error", "message": "Rate limit exceeded"}
        
        try:
            # future = self.thread_pool.submit(self._send_service_request, client, req)
            # result = future.result(timeout=3.0)
            self.thread_pool.submit(self._send_service_request, client, req)
            return {"status": "ok", "message": "Service call successful"}
        except TimeoutError:
            logger.error("Service call timed out")
            return {"status": "error", "message": "Service call timed out"}
        except Exception as e:
            logger.error(f"Exception during service call: {str(e)}")
            return {"status": "error", "message": f"Internal error: {e}"}

    def _send_service_request(self, client, request):
        """通用的服务请求发送方法"""
        try:
            if not client.service_is_ready():
                logger.warning("Service is not ready")
                return {"status": "error", "message": "Service not ready"}
            
            future = client.call_async(request)
            rclpy.spin_until_future_complete(self, future, timeout_sec=2.0)
            
            if future.result() is not None:
                result = future.result()
                if result.success:
                    logger.info("Service call successful")
                    return {"status": "ok", "message": "Service call successful"}
                else:
                    logger.warning("Service call rejected")
                    return {"status": "error", "message": "Service rejected request"}
            else:
                logger.error("Service call failed - no result")
                return {"status": "error", "message": "Service call failed"}
        except Exception as e:
            logger.error(f"Exception during service call: {str(e)}")
            return {"status": "error", "message": f"Exception: {str(e)}"}

    def system_info_callback(self, msg):
        """回调函数：当收到 SystemInfo 消息时触发"""
        try:
            with self.state_lock:
                serializable_error_list = []
                for error_pair in msg.error_list:
                    error_dict = {
                        "error_code": int(error_pair.error_code), 
                        "error_msg": str(error_pair.error_msg)  
                    }
                    serializable_error_list.append(error_dict)

                # 构建系统状态信息
                self.sys_status_info = {
                    "info": "sys_status",
                    "sys": {
                        "step": int(msg.step),
                        "msg": msg.msg,
                        "running_mode": int(msg.running_mode),  # 1:启动， 2:暂停， 3:停止   //系统运行状态 task+自身
                        "ctrl_mode": int(msg.ctrl_mode), # 1:手动， 2:自动， 4：数采， 99:空闲
                        "error_list": serializable_error_list,
                        'enable': bool(msg.enable)
                    }
                }

                # 构建详细状态信息
                self.latest_info = self._build_latest_info(msg)

                # VR是否介入
                # if int(msg.ctrl_mode) == 4 and not self.vr_thread:
                #     self._handle_vr_mode()
                # elif int(msg.ctrl_mode) == 4 and not self.vr_thread.is_alive():
                #     self._handle_vr_mode()
                # elif int(msg.ctrl_mode) != 4 and not self.vr_thread:
                #     pass
                # elif int(msg.ctrl_mode) != 4 and self.vr_thread.is_alive():
                #     self.vr.exit()
                #     self.vr_thread.join(timeout=2.0)                    

            # 异步广播系统信息, 系统消息及时转发    
            self.thread_pool.submit(self.broadcast_system_info, self.sys_status_info)

        except Exception as e:
            logger.error(f"Error in system_info_callback: {e}")

    def _build_latest_info(self, msg):
        try:
            return{
                "info": "status",
                "arm":{
                    "arm_online": bool(msg.arm_online),
                    "arm_pose_left": msg.arm_pose_left.tolist(),
                    "arm_pose_left_exp": msg.arm_pose_left_exp.tolist(),
                    "arm_pose_right": msg.arm_pose_right.tolist(),
                    "arm_pose_right_exp": msg.arm_pose_right_exp.tolist(),
                    "arm_joints_left": msg.arm_joints_left.tolist(),
                    "arm_joints_left_exp": msg.arm_joints_left_exp.tolist(),
                    "arm_joints_right": msg.arm_joints_right.tolist(),
                    "arm_joints_right_exp": msg.arm_joints_right_exp.tolist(),
                },
                "waist":{
                    "waist": msg.waist.tolist(),
                    "waist_exp": msg.waist_exp.tolist()
                },
                "gripper": {
                    "online": [bool(x) for x in msg.gripper.online],
                    "cur_pose":[float(x) for x in msg.gripper.cur_pose],  # gripper[0]：左臂夹爪当前位置，gripper[1]：右臂夹爪当前位置  
                    "cur_state": [bool(x) for x in msg.gripper.cur_state],  # 当前开合状态
                    "error_code": [int(x) for x in msg.gripper.error_code],
                    "cur_mode": bool(msg.gripper.cur_mode) # 当前mode
                },
                "chassis": {
                    "online": bool(msg.chassis.online),
                    "speed": msg.chassis.speed.tolist(),
                    "pose": msg.chassis.pose.tolist(), # 0:角度 1:x 2:y
                    "cur_task": msg.chassis.cur_task,
                    "ctrl_mode": int(msg.chassis.ctrl_mode), # 1 -task; 2 -speed
                    "battery": int(msg.chassis.battery),
                    "error_code":int(msg.chassis.error_code)
                },
                "vision": {
                    "online": bool(msg.vision.online),
                    "error_code": int(msg.vision.error_code)
                },
                "io":{
                    "online": bool(msg.io.online),
                    "digital_input": [bool(x) for x in msg.io.digital_input],
                    "digital_output": [bool(x) for x in msg.io.digital_output],
                    "group_input": list(msg.io.group_input),
                    "group_output": list(msg.io.group_output),
                    "analog_input": msg.io.analog_input.tolist(),
                    "analog_output": msg.io.analog_output.tolist()
                },
                "task":{
                    "online": bool(msg.task.online),
                    "current_state": int(msg.task.current_state), # 1: 运行  2: 暂停  3: 停止  和·sys_info·中的running_mode是相同的
                    "current_step": int(msg.task.current_step),
                    "task_running": bool(msg.task.task_running), # 运行/未运行
                    "current_task":str(msg.task.current_task),
                    "task_list": self.task_list
                },
                "VR":{
                    "online" : bool(self.vr.is_online)
                },
                "camera":{
                    "head_online": bool(msg.camera_online[0]),
                    "left_online": bool(msg.camera_online[1]),
                    "right_online": bool(msg.camera_online[2])
                }
            }
        except Exception as e:
            logger.error(f"Error building latest info: {e}")
            return None  

    def broadcast_latest_info(self):
        """定时广播最新的系统状态"""
        try:
            with self.state_lock:
                if self.latest_info is not None:
                    self.thread_pool.submit(self.broadcast_system_info, self.latest_info)
        except Exception as e:
            logger.error(f"Error in broadcast_latest_info: {e}")

    def timer_callback(self):
        try:
            msg = BridgeInfo()
            current_time = self.get_clock().now()
            msg.online = True
            with self.data_vr_lock:
                pub_data_vr = self.vr.data
            msg.remote.online = self.vr.is_online
            msg.remote.frame_id = "world"
            msg.remote.data = pub_data_vr.tolist()


            with self.state_lock:
                if self.latest_info is None:
                    msg.set_left_cart = [0.0] * 7
                    msg.set_right_cart = [0.0] * 7
                    msg.chassis_move = [0.0, 0.0]
                    msg.set_left_joints = [0.0] * 7
                    msg.set_right_joints = [0.0] * 7
                    msg.arm_mode = 0

                else:
                    # 获取有效的控制值
                    msg.set_left_cart = self.last_arm_left
                    msg.set_right_cart = self.last_arm_right
                    msg.set_left_joints = self.latest_left_joints
                    msg.set_right_joints = self.latest_right_joints
                    msg.arm_mode = self.ctrl_arm_mode
                    msg.set_waist = self.lastest_waist
                    msg.chassis_move = self._get_effective_velocity(current_time)
                self.publisher.publish(msg)

        except Exception as e:
            logger.error(f"pub topic error:, {e}")

    def _get_effective_velocity(self, current_time):
        """获取有效速度值"""
        time_since_last_c = (current_time - self.last_command_time_c).nanoseconds / 1e9
        if time_since_last_c > self.timeout_duration:
            return [0.0, 0.0]
        else:
            return self.last_velocity
        
    def _get_effective_arm_left(self, current_time):
        """获取有效左臂位置"""
        time_since_last_al = (current_time - self.last_command_time_al).nanoseconds / 1e9
        if time_since_last_al > self.timeout_duration:
            return self.latest_info.get('arm', {}).get('arm_pose_left', [0.0] * 7)
        else:
            return self.last_arm_left
        
    def _get_effective_arm_right(self, current_time):
        """获取有效右臂位置"""
        time_since_last_ar = (current_time - self.last_command_time_ar).nanoseconds / 1e9
        if time_since_last_ar > self.timeout_duration:
            return self.latest_info.get('arm', {}).get('arm_pose_right', [0.0] * 7)
        else:
            return self.last_arm_right
        
    def _get_effective_arm_left_joint(self, current_time):
        """获取有效左臂关节"""
        if self.homing_event.is_set():
            return self.latest_left_joints
        else:
            time_since_last_al = (current_time - self.last_command_time_al).nanoseconds / 1e9
            if time_since_last_al > self.timeout_duration:
                return self.latest_info.get('arm', {}).get('arm_joints_left', [0.0] * 7)
            else:
                return self.latest_left_joints
            
    def _get_effective_arm_right_joint(self, current_time):
        """获取有效右臂关节"""
        if self.homing_event.is_set():
            return self.latest_right_joints
        else:
            time_since_last_ar = (current_time - self.last_command_time_ar).nanoseconds / 1e9
            if time_since_last_ar > self.timeout_duration:
                return self.latest_info.get('arm', {}).get('arm_joints_right', [0.0] * 7)
            else:
                return self.latest_right_joints
    
    def _get_current_arm(self):
        self.last_arm_left = self.latest_info.get('arm', {}).get('arm_pose_left', [0.0] * 7)
        self.last_arm_right = self.latest_info.get('arm', {}).get('arm_pose_right', [0.0] * 7)
        self.latest_left_joints = self.latest_info.get('arm', {}).get('arm_joints_left', [0.0] * 7)
        self.latest_right_joints = self.latest_info.get('arm', {}).get('arm_joints_right', [0.0] * 7)
        self.lastest_waist = self.latest_info.get("waist",{}).get("waist", [0.0]*2)

    def send_command(self, command: str, arg = None) -> Dict[str, Any]:
        try:
            if not isinstance(command, str) or not command.strip():
                return {"status": "error", "message": "Invalid command format"}
            
            command = command.strip()
            logger.info(f"Received command: {command}")

            if command in ["manual", "auto", "idle", "VR"]:
                return self._handle_mode_command(command)            
            elif command in ["start", "pause", "stop"]:
                return self._handle_running_command(command)            
            elif command in ["enable", "disable"]:
                return self._handle_enable_command(command)           
            elif command == "reset":
                return self._handle_reset_command()            
            elif command.startswith("gripper_"):
                return self._handle_gripper_command(command)
            elif command in self.task_list:
                return self._handle_load_task(command)
            elif command == "bag_convert":
                return self._handle_bag_convert(arg)            
            else:
                logger.warning(f"Unknown command: {command}")
                return {"status": "error", "message": "Unknown srv command"}
                
        except Exception as e:
            logger.error(f"Send command failed: {str(e)}")
            return {"status": "error", "message": f"Internal error: {str(e)}"}
    
    def _handle_mode_command(self, command: str) -> Dict[str, Any]:
        """处理模式切换命令"""
        mode_map = {"manual": 1, "auto": 2, "VR": 4, "idle": 99}           
        req = SwCtrlMode.Request()
        req.ctrl_mode = mode_map[command]
        
        if req.ctrl_mode == 1:
            self._get_current_arm()

        result1 = self.send_to_ros(self.clt_ctrl_mode, req)
        if result1.get("status") == "ok":
            req2 = SwRunningMode.Request()
            req2.running_mode = 3
            return self.send_to_ros(self.clt_running_mode, req2)
        else:
            logger.error('Mode switch failed')
            return result1
        
    def _handle_running_command(self, command: str) -> Dict[str, Any]:
        """处理运行状态命令"""
        mode_map = {"start": 1, "pause": 2, "stop": 3}
        req = SwRunningMode.Request()
        req.running_mode = mode_map[command]
        return self.send_to_ros(self.clt_running_mode, req)

    def _handle_enable_command(self, command: str) -> Dict[str, Any]:
        """处理使能命令"""
        req = Enable.Request()
        req.enable = (command == "enable")
        # self.homing_event.clear()
        self._get_current_arm()
        return self.send_to_ros(self.clt_enable, req)
            
    def _handle_reset_command(self) -> Dict[str, Any]:
        """处理重置命令"""
        req = Reset.Request()
        req.reset = True
        return self.send_to_ros(self.clt_reset, req)
    
    def _handle_gripper_command(self, command: str) -> Dict[str, Any]:
        """处理夹爪命令"""
        try:
            if self.latest_info is None:
                return {"status": "error", "message": "System info not available"}
                
            current_state = self.latest_info.get('gripper', {}).get('cur_state', [False, False])
            
            req = GripperCtrl.Request()
            
            if command == 'gripper_L_open':
                req.left_gripper = True
                req.right_gripper = bool(current_state[1])
            elif command == 'gripper_L_close':
                req.left_gripper = False
                req.right_gripper = bool(current_state[1])
            elif command == 'gripper_R_open':
                req.left_gripper = bool(current_state[0])
                req.right_gripper = True
            elif command == 'gripper_R_close':
                req.left_gripper = bool(current_state[0])
                req.right_gripper = False
            else:
                return {"status": "error", "message": "Unknown gripper command"}
                
            return self.send_to_ros(self.clt_gripper_ctrl, req)
            
        except Exception as e:
            logger.error(f"Gripper command error: {e}")
            return {"status": "error", "message": f"Gripper command error: {str(e)}"}
    
    def _handle_load_task(self, command: str):
        req = LoadTask.Request()
        req.task_name = command
        return self.send_to_ros(self.clt_load_task, req)
    
    def _handle_bag_convert(self, arg):
        logger.info("BAG CONVERT COMMAND IS INVAILD")
        return None

    
    def pub_command(self, command: str, arg: Any) -> Dict[str, Any]:
        try:
            logger.info(f"Received pub command: {command}")
            
            if command == 'move': 
                return self._handle_move_command(arg)
            elif command == "arm":
                return self._handle_arm_command(arg)
            elif command == "homing":
                return self._handle_homing_command(arg)
            else:
                return {"status": "error", "message": "Unknown pub command"}
        
        except Exception as e:
            logger.error(f"Send command failed: {str(e)}")
            return {"status": "error", "message": f"Internal error: {e}"}
    
    def _handle_move_command(self, arg: List[float]) -> Dict[str, Any]:
        try:
            if not isinstance(arg, (list, tuple)) or len(arg) != 2:
                return {"status": "error", "message": "Move command requires 2 parameters"}
            
            vel = float(arg[0])
            ang = float(arg[1])
            
            # 添加速度限制
            max_vel = 2.0
            max_ang = 2.0
            
            if abs(vel) > max_vel or abs(ang) > max_ang:
                return {"status": "error", "message": "Velocity exceeds safety limits"}
            
            with self.state_lock:
                self.last_velocity = [vel, ang]
                self.last_command_time_c = self.get_clock().now()
            
            logger.info(f"Move command: vel={[vel, ang]}")
            return {"status": "ok", "message": "Move command successful"}
        
        except (ValueError, TypeError) as e:
            return {"status": "error", "message": f"Invalid move parameters: {str(e)}"}

    def _handle_arm_command(self, arg: Dict[str, Any]) -> Dict[str, Any]:
        """处理机械臂命令"""
        try:
            if not isinstance(arg, dict):
                return {"status": "error", "message": "Arm command requires dict parameters"}
            
            side = arg.get("side")
            val = arg.get("val")
            
            if side not in ['L', 'R']:
                return {"status": "error", "message": "Invalid arm side"}
            
            if not isinstance(val, (list, tuple)) or len(val) != 6:
                return {"status": "error", "message": "Arm command requires 6 position values"}
            
            # 验证位置值范围

            # position_limits = [-3.14, 3.14]
            # for v in val:
            #     if not isinstance(v, (int, float)) or not (position_limits[0] <= v <= position_limits[1]):
            #         return {"status": "error", "message": "Position values out of range"}
            
            arm_val = list(val) + [0]  # 添加末端值
            
            with self.state_lock:
                if side == "L":
                    self.last_arm_left = arm_val
                    self.last_command_time_al = self.get_clock().now()
                else:
                    self.last_arm_right = arm_val
                    self.last_command_time_ar = self.get_clock().now()
            
            logger.info(f"Arm command: side={side}, val={arm_val}")
            return {"status": "ok", "message": "Arm command successful"}
            
        except Exception as e:
            return {"status": "error", "message": f"Invalid arm parameters: {str(e)}"}       
        
    def _handle_homing_command(self, arg: Dict[str, Any]) -> Dict[str, Any]:
        """处理机械臂命令"""
        try:
            if not isinstance(arg, dict):
                return {"status": "error", "message": "Arm command requires dict parameters"}
            self.latest_left_joints = [float(x) for x in arg.get("joints_left")]
            self.latest_right_joints = [float(x) for x in arg.get("joints_right")]
            self.ctrl_arm_mode = 2
            self.lastest_waist = [0.0, 0.0] if arg.get('waist') is None else [float(x) for x in arg.get("waist")]
            logger.info(f"waist command: val={self.lastest_waist}")
            self.homing_event.set()
            return {"status": "ok", "message": "Homing command pub successful"}
            
        except Exception as e:
            return {"status": "error", "message": f"Invalid arm parameters: {str(e)}"}      

    def _test_home(self):
        while True:
            self.homing_event.wait()
            real_joints_left = self.latest_info.get('arm', {}).get('arm_joints_left', [0.0] * 7)
            real_joints_right = self.latest_info.get('arm', {}).get('arm_joints_right', [0.0] * 7)
            if real_joints_left and real_joints_right:
                self.homing_event.clear()
            else:
                time.sleep(0.1)         

    
    def _handle_vr_mode(self):
        # 开启UDP-VR
        self.vr.exit_flag = False
        self.vr_thread = threading.Thread(target=self.vr.launch, daemon=True)
        self.vr_thread.start()

    
    def broadcast_system_info(self, data: Dict[str, Any]):
        try:
            if data is None:
                return
                
            clean_data = convert_ndarray(data)
            json_data = json.dumps(clean_data).encode('utf-8')
            
            # 检查数据大小
            if len(json_data) > 65507:  # UDP最大载荷
                logger.warning("Broadcast data too large, truncating")
                return
            
            with safe_socket_operation(self.udp_socket, "UDP broadcast"):
                self.udp_socket.sendto(json_data, (self.udp_ip, self.udp_port))
                logger.debug("UDP broadcast successful")
                
        except Exception as e:
            logger.warning(f"UDP broadcast failed: {e}")
    
    def set_vr_callback(self, request, response):
        try:
            self.vr.init_left_pos = request.left_pos_xyz
            self.vr.init_left_ZYXeuler = request.left_pos_zyx
            self.vr.init_right_pos = request.right_pos_xyz
            self.vr.init_right_ZYXeuler = request.right_pos_zyx
            response.success = True
        except Exception as e:
            self.get_logger().error(f"初始化VR异常: {e}")
            response.success = False
        return response
    
    def reset_vr_callback(self, request, response):
        try:
            if request.reset == True:
                logger.info("开始重置VR")
                self.vr._initialize_state()
                response.success = True
        except Exception as e:
            self.get_logger().error(f"重置VR异常: {e}")
            response.success = False
        return response
    
    def fetch_task(self):
        
        # TODO: [min.wu] 先移到配置文件，保证启动不报错，但config下的task可能会有PYTHONPATH问题，后续有需要再优化
        wheel_config_home = os.environ.get("WHEEL_CONFIG_HOME")
        if wheel_config_home is None or wheel_config_home == "":
            wheel_config_path = "~/rokae/src/config/task_config/task"
        else:
            wheel_config_path = os.path.join(wheel_config_home, "config/task_config/task")
        
        folder_path = os.path.expanduser(wheel_config_path)
        file_list = [
            os.path.splitext(f)[0]  # 去除扩展名部分
            for f in os.listdir(folder_path)
            if os.path.isfile(os.path.join(folder_path, f))  # 只保留文件
            and not f.startswith('__')  # 过滤掉 __init__.py 这类文件
        ]
        return file_list

    
    def destroy_node(self):
        """安全清理资源"""
        logger.info("Starting node cleanup...")
        self.is_shutdown = True
        
        try:
            self.vr.exit()
            # 停止定时器
            if hasattr(self, 'timer'):
                self.destroy_timer(self.timer)
            if hasattr(self, 'broadcast_timer'):
                self.destroy_timer(self.broadcast_timer)
            
            # 关闭执行器
            if hasattr(self, 'service_executor'):
                self.service_executor.shutdown()
            
            # 等待服务线程结束
            if hasattr(self, 'service_thread') and self.service_thread.is_alive():
                self.service_thread.join(timeout=2.0)
            
            # 关闭线程池
            if hasattr(self, 'thread_pool'):
                self.thread_pool.shutdown(wait=False)
            
            # 关闭UDP socket
            if hasattr(self, 'udp_socket'):
                self.udp_socket.close()
            
            super().destroy_node()
            logger.info("Node cleanup completed successfully")
            
        except Exception as e:
            logger.error(f"Error during cleanup: {str(e)}")


def main():
    rclpy.init()
    ros_node = ROS2Client()
    parser = Parser(ros_node)

    flask_server = SysB_Server_Flask()
    qt_server = SysB_Server_QT()

    flask_server.parser = parser
    qt_server.parser = parser

    flask_server.run()
    qt_server.start()
    logger.info("sysbridge started, waiting for client connections...")

    try:
        rclpy.spin(ros_node)
    except KeyboardInterrupt:
        logger.error("Shutting down sysbridge...")
    finally:
        try:
            flask_server.stop(); qt_server.stop()
            flask_server.join(timeout=2.0); qt_server.join(timeout=2.0)
        except Exception:
            pass
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
