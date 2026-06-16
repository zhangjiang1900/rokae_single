# =================================================================
# ===         完整且可执行的 bofang.py (改进版，含打印 & 平滑)     ===
# =================================================================
print("!!! BOFANG.py (改进版) LOADED - 2025 !!!")

import rclpy
from rclpy.node import Node
import time
import numpy as np
import threading
import socket
import struct
import os
from cv_bridge import CvBridge

# 用于键盘监听
import sys
import select
import tty
import termios

# 策略服务器客户端与图像工具（按你项目结构）
import image_tools, websocket_client_policy

# ROS 消息
from sensor_msgs.msg import CompressedImage
from system_common.msg import SystemInfo  # type: ignore
#/home/zj/Butler_3.0/butler_cloud_ws/src/common/src/system_common/msg

# ----------------- 配置区（可按需修改或通过环境变量覆盖） -----------------
SERVER_HOST = os.getenv("SERVER_HOST", "192.168.114.224")
SERVER_PORT = int(os.getenv("SERVER_PORT", "8000"))
ROBOT_IP = os.getenv("ROBOT_IP", "192.168.1.255")
PORT_UDP = int(os.getenv("PORT_UDP", "3334"))
STATE_DIM = int(os.getenv("STATE_DIM", "14"))

# 相机Topic配置 (与Sampler云端数据采集保持一致)
# - head相机(头部/顶部): /camera/color/image_raw/compressed -> observation/images/top -> base_0_rgb
# - left_hand相机(左手): /camera_left/color/image_raw/compressed -> observation/images/left -> left_wrist_0_rgb
# - right_hand相机(右手): /camera_right/color/image_raw/compressed -> observation/images/right -> right_wrist_0_rgb
LEFT_CAM_TOPIC = os.getenv("LEFT_CAM_TOPIC", "/camera_left/color/image_raw/compressed")  # 左手相机 (Sampler: left_hand)
TOP_CAM_TOPIC = os.getenv("TOP_CAM_TOPIC", "/camera/color/image_raw/compressed")  # 头部相机 (Sampler: head)
RIGHT_CAM_TOPIC = os.getenv("RIGHT_CAM_TOPIC", "/camera_right/color/image_raw/compressed")  # 右手相机 (Sampler: right_hand)

ROBOT_STATE_TOPIC = os.getenv("ROBOT_STATE_TOPIC", "/system/get_info")

# UDP 发送频率 (可通过环境变量覆盖)
UDP_SEND_HZ = float(os.getenv("UDP_SEND_HZ", "30.0"))

# ----------------- 全局急停 -----------------
emergency_stop_triggered = False

def trigger_emergency_stop():
    global emergency_stop_triggered
    if not emergency_stop_triggered:
        emergency_stop_triggered = True
        print("\n" + "="*50)
        print("!!! Emergency STOP triggered (q or Ctrl+C) !!!")
        print("="*50)

def keyboard_listener_thread():
    """后台监听 'q' 键触发急停（在交互式终端有效）"""
    old_settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        print("提示：运行期间按 'q' 触发急停。")
        while not emergency_stop_triggered and rclpy.ok():
            if select.select([sys.stdin], [], [], 0.1) == ([sys.stdin], [], []):
                char = sys.stdin.read(1)
                if char.lower() == 'q':
                    trigger_emergency_stop()
                    break
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

# ----------------- RobotPolicyClient Node -----------------
class RobotPolicyClient(Node):
    def __init__(self):
        super().__init__('robot_policy_client')
        # 数据 & 锁
        self.latest_left_image = None
        self.latest_right_image = None
        self.latest_robot_state = None
        
        self.data_lock = threading.Lock()
        self.bridge = CvBridge()

        # 状态
        self.robot_is_enabling = False
        self.robot_ready_for_ai = False
        # self.enable_pulsed = False  # 不再使用脉冲策略，改为全程保持 enable=1
        # 初始化阶段控制 (模拟interface.py的按1、按2流程)
        # interface.py: enable和start都是脉冲信号，只发一帧=1，然后变回0
        self._init_phase = 0  # 0=未开始, 1=发enable脉冲, 2=发start脉冲, 3=等待到位
        self._enable_pulse_sent = False
        self._start_pulse_sent = False
        
        # 夹爪检测：左右夹爪连续20帧>0.9时，停止AI推理，回到初始位置
        self._gripper_close_count = 0  # 连续满足条件的帧数
        self._gripper_threshold = 0.9
        self._gripper_trigger_frames = 20
        self._returning_to_init = False  # 是否正在回初始位置

        # 动作序列控制变量（参考LeKiwi实现）
        self.last_actions = None  # 存储模型预测的动作序列
        self.action_index = 0     # 当前执行的动作索引
        self.actions_to_execute = 5  # 每次预测执行多少个动作（可配置）

        # 网络/UDP
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.robot_addr = (ROBOT_IP, PORT_UDP)
        self.initial_pose_data = self._get_initial_pose()

        # 控制数据
        self.current_command_data = self.initial_pose_data.copy()

        # 节流打印
        self.print_counter = 0

        # 初始化关节角度记录文件
        self.data_dir = "/home/robot/Butler_3.0/butler_vla/openpi-client/src/data"
        os.makedirs(self.data_dir, exist_ok=True)
        timestamp = time.strftime("%Y%m%d_%H%M%S")
        self.joint_angles_file = os.path.join(self.data_dir, f"joint_angles_{timestamp}.txt")
        self.joint_angles_fp = open(self.joint_angles_file, "w")
        # 写入CSV头部（列标题）
        header = "left_joint_1,left_joint_2,left_joint_3,left_joint_4,left_joint_5,left_joint_6," \
                 "right_joint_1,right_joint_2,right_joint_3,right_joint_4,right_joint_5,right_joint_6," \
                 "left_gripper,right_gripper\n"
        self.joint_angles_fp.write(header)
        self.joint_angles_fp.flush()
        self.get_logger().info(f"📝 Joint angles will be saved to: {self.joint_angles_file}")

        # 建立策略客户端
        self.get_logger().info(f"--- Connecting to policy server {SERVER_HOST}:{SERVER_PORT} ---")
        try:
            self.policy_client = websocket_client_policy.WebsocketClientPolicy(host=SERVER_HOST, port=SERVER_PORT)
            self.get_logger().info("✅ Policy client initialized.")
        except Exception as e:
            self.get_logger().error(f"❌ Failed to connect policy server: {e}")
            rclpy.shutdown(); exit()

        # 初始化相机缓存
        self.latest_top_image = None
        
        # 订阅所有相机
        self.create_subscription(CompressedImage, LEFT_CAM_TOPIC, self.left_cam_callback, 30)
        self.create_subscription(CompressedImage, TOP_CAM_TOPIC, self.top_cam_callback, 30)
        self.create_subscription(CompressedImage, RIGHT_CAM_TOPIC, self.right_cam_callback, 30)
        self.create_subscription(SystemInfo, ROBOT_STATE_TOPIC, self.robot_state_callback, 30)
        self.get_logger().info(f"ROS subscriptions created: LEFT={LEFT_CAM_TOPIC}, TOP={TOP_CAM_TOPIC}, RIGHT={RIGHT_CAM_TOPIC}, STATE={ROBOT_STATE_TOPIC}.")

        # 计时器 & 启动线程
        self.udp_send_timer = self.create_timer(1.0/UDP_SEND_HZ, self.udp_send_loop)
        self.init_thread = threading.Thread(target=self._initialize_robot, daemon=True)
        self.init_thread.start()

    def _get_initial_pose(self):
        # 保持你的初始字典结构（可按需修改）
        # 注意：switch_enable_disable 初始为 0，第一次通过 udp_send_loop 发送时再打脉冲=1
        return {
            "head": 0xAA,
            "mode": 0,
            "base_vel": [0.0] * 3,
            "arm_pos_exp_l_h": [0.0, 0.0, 0.0],
            "euler_left_deg_h": [0.0, 0.0, 0.0],
            "arm_q_exp_l": [0.32, 0.26, 2.32, 1.02, 0, 0, 0],
            "cap_l": 0.0,
            "arm_pos_exp_r_h": [0.0, 0.0, 0.0],
            "euler_right_deg_h": [0.0, 0.0, 0.0],
            "arm_q_exp_r": [0.32, 0.26, 2.32, 1.02, 0, 0, 0],
            "cap_r": 0.0,
            "waist_exp": 0.0,
            "head_exp": [0.0] * 3,
            "flt_rate": 1.0,
            "switch_enable_disable": 0,
            "switch_start_stop": 0,
            "car_translation": 0.0,
            "car_rotation": 0.0,
        }

    def _initialize_robot(self):
        """
        初始化机器人，完全模拟interface.py的按1、按2流程：
        - enable脉冲: 只发一帧=1，然后变回0
        - start脉冲: 只发一帧=1，然后变回0
        - 之后所有帧: enable=0, start=0
        """
        self.get_logger().info("--- Robot init sequence start ---")

        # 阶段1: 发送使能脉冲 (相当于按键'1'，只发一帧)
        self.get_logger().info(" - Phase 1: Sending enable pulse...")
        self._init_phase = 1
        time.sleep(0.1)  # 等100ms，确保至少1帧发出
        self._init_phase = 3

        # 等待使能生效（固定延时，模拟人类按1后的等待）
        self.get_logger().info("   waiting for enable to take effect...")
        time.sleep(1.0)

        # 阶段2: 发送启动脉冲 (相当于按键'2'，只发一帧)
        self.get_logger().info(" - Phase 2: Sending start pulse...")
        self._init_phase = 2
        time.sleep(0.1)  # 等100ms，确保至少1帧发出
        self._init_phase = 3

        # 阶段3: 等待机器人到达初始位置
        self.get_logger().info(" - Phase 3: Waiting for initial pose...")
        target_l = np.array(self.initial_pose_data["arm_q_exp_l"][:6])
        target_r = np.array(self.initial_pose_data["arm_q_exp_r"][:6])

        position_threshold = 0.15  # 弧度，约8.6度
        max_wait_time = 10.0
        check_interval = 0.3

        start_time = time.time()
        reached = False

        while time.time() - start_time < max_wait_time:
            with self.data_lock:
                robot_state = self.latest_robot_state

            if robot_state is not None:
                current_l = np.array(list(robot_state.arm_joints_left[:6]))
                current_r = np.array(list(robot_state.arm_joints_right[:6]))

                error_l = np.max(np.abs(current_l - target_l))
                error_r = np.max(np.abs(current_r - target_r))

                elapsed = time.time() - start_time
                self.get_logger().info(f"   [{elapsed:.1f}s] error L:{error_l:.3f} R:{error_r:.3f} rad")

                if error_l < position_threshold and error_r < position_threshold:
                    self.get_logger().info(f"✅ Reached initial pose in {elapsed:.1f}s")
                    reached = True
                    break
            else:
                self.get_logger().warn("   Waiting for robot state...")

            time.sleep(check_interval)

        if not reached:
            self.get_logger().warn(f"⚠️ Timeout ({max_wait_time}s). Starting AI anyway...")

        self.get_logger().info("✅ Robot init complete. Switching to AI control.")
        self.robot_ready_for_ai = True
        self.ai_timer = self.create_timer(1.0/30, self.ai_control_loop)

    def _send_udp_data(self, udp_data):
        """将 current_command_data / initial_pose_data 打包并通过 UDP 发送"""
        try:
            # 头两个字段 head / mode 使用单字节无符号整数
            head_byte = int(udp_data["head"]) & 0xFF
            mode_byte = int(udp_data["mode"]) & 0xFF

            data = struct.pack(
                "<2B 3f 3f 3f 7f f 3f 3f 7f f f 3f f i i f f",
                head_byte,
                mode_byte,
                *udp_data["base_vel"],
                *udp_data["arm_pos_exp_l_h"],
                *udp_data["euler_left_deg_h"],
                *udp_data["arm_q_exp_l"],
                float(udp_data["cap_l"]),
                *udp_data["arm_pos_exp_r_h"],
                *udp_data["euler_right_deg_h"],
                *udp_data["arm_q_exp_r"],
                float(udp_data["cap_r"]),
                float(udp_data["waist_exp"]),
                *udp_data["head_exp"],
                float(udp_data["flt_rate"]),
                int(udp_data["switch_enable_disable"]),
                int(udp_data["switch_start_stop"]),
                float(udp_data["car_translation"]),
                float(udp_data["car_rotation"]),
            )
            self.sock.sendto(data, self.robot_addr)
        except Exception as e:
            self.get_logger().error(f"UDP pack/send error: {e}")

    # ROS callbacks
    def left_cam_callback(self, msg):
        with self.data_lock:
            self.latest_left_image = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        try:
            if not hasattr(self, "_left_logged"):
                self._left_logged = True
                self.get_logger().info("Left camera image received (first frame)")
        except Exception:
            pass

    def top_cam_callback(self, msg):
        with self.data_lock:
            self.latest_top_image = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        try:
            if not hasattr(self, "_top_logged"):
                self._top_logged = True
                self.get_logger().info("Top camera image received (first frame)")
        except Exception:
            pass

    def right_cam_callback(self, msg):
        with self.data_lock:
            self.latest_right_image = self.bridge.compressed_imgmsg_to_cv2(msg, "bgr8")
        try:
            if not hasattr(self, "_right_logged"):
                self._right_logged = True
                self.get_logger().info("Right camera image received (first frame)")
        except Exception:
            pass

    def robot_state_callback(self, msg):
        with self.data_lock:
            self.latest_robot_state = msg
        try:
            if not hasattr(self, "_state_logged"):
                self._state_logged = True
                self.get_logger().info("Robot state received (first message)")
        except Exception:
            pass

    def get_observation_from_ros(self):
        with self.data_lock:
            top_img = self.latest_top_image
            left_img = self.latest_left_image
            right_img = self.latest_right_image
            robot_state_msg = self.latest_robot_state
        if top_img is None or left_img is None or right_img is None or robot_state_msg is None:
            # 详细缺失项日志（限流）
            try:
                if not hasattr(self, "_missing_log_counter"):
                    self._missing_log_counter = 0
                self._missing_log_counter += 1
                if self._missing_log_counter % 60 == 0:  # 约每2秒（30Hz调用）打印一次
                    missing = []
                    if top_img is None:
                        missing.append("TOP_IMAGE")
                    if left_img is None:
                        missing.append("LEFT_IMAGE")
                    if right_img is None:
                        missing.append("RIGHT_IMAGE")
                    if robot_state_msg is None:
                        missing.append("ROBOT_STATE")
                    self.get_logger().warn(f"Missing inputs: {', '.join(missing)}")
            except Exception:
                pass
            return None
        try:
            # 提取关节角度 (与训练数据保持一致)
            # SystemInfo: arm_joints_left[7] 和 arm_joints_right[7] 单位是 rad
            left_arm_q = list(robot_state_msg.arm_joints_left[:6])  # 左臂6关节
            right_arm_q = list(robot_state_msg.arm_joints_right[:6])  # 右臂6关节
            # SystemInfo: gripper_left_exp 和 gripper_right_exp 单位是 0~1
            left_gripper_q = [robot_state_msg.gripper_left_exp]  # 左夹爪
            right_gripper_q = [robot_state_msg.gripper_right_exp]  # 右夹爪
            # state (14维): [左臂6关节, 右臂6关节, 左夹爪, 右夹爪] (与action顺序一致)
            state_vector = np.array(left_arm_q + right_arm_q + left_gripper_q + right_gripper_q, dtype=np.float32)
            if state_vector.shape[0] != STATE_DIM:
                self.get_logger().error(f"State dim mismatch: got {state_vector.shape[0]} expected {STATE_DIM}")
                return None
        except Exception as e:
            self.get_logger().error(f"Failed to parse robot_state: {e}")
            return None
        # PI0期望三相机输入：cam_high (base), cam_left_wrist, cam_right_wrist
        top_img_resized = image_tools.convert_to_uint8(image_tools.resize_with_pad(top_img, 224, 224))
        left_img_resized = image_tools.convert_to_uint8(image_tools.resize_with_pad(left_img, 224, 224))
        right_img_resized = image_tools.convert_to_uint8(image_tools.resize_with_pad(right_img, 224, 224))
        # 使用BulterPolicy期望的键名
        payload = {
            "observation/state": state_vector,
            "observation/images/top": top_img_resized,        # Top相机
            "observation/images/left": left_img_resized,      # Left相机
            "observation/images/right": right_img_resized,    # 右相机
            "prompt": "Grab the water with right arm"
        }
        return payload

    def udp_send_loop(self):
        global emergency_stop_triggered
        if emergency_stop_triggered:
            # 急停时再次打一个 switch_enable_disable=1 的脉冲，下使能
            self.get_logger().info("Emergency STOP: sending disable pulse (switch_enable_disable=1)...")
            self.current_command_data["switch_enable_disable"] = 1
            # cancel timers
            try:
                self.udp_send_timer.cancel()
            except Exception:
                pass
            if hasattr(self, 'ai_timer'):
                try:
                    self.ai_timer.cancel()
                except Exception:
                    pass
            self._send_udp_data(self.current_command_data)
            
            # 记录急停时的关节角度
            try:
                left_arm = self.current_command_data["arm_q_exp_l"][:6]
                right_arm = self.current_command_data["arm_q_exp_r"][:6]
                left_gripper = self.current_command_data["cap_l"]
                right_gripper = self.current_command_data["cap_r"]
                
                joint_values = list(left_arm) + list(right_arm) + [left_gripper, right_gripper]
                # 使用逗号分隔，CSV格式，便于Excel打开对齐
                line = ",".join(f"{val:.6f}" for val in joint_values) + "\n"
                self.joint_angles_fp.write(line)
                self.joint_angles_fp.flush()
            except Exception as e:
                self.get_logger().error(f"Failed to write joint angles (emergency): {e}")
            
            return

        if not self.robot_ready_for_ai:
            # 初始化阶段：模拟interface.py的按1、按2流程
            # interface.py: enable和start都是脉冲信号，只发一帧=1
            command_to_send = self.initial_pose_data.copy()

            if self._init_phase == 0:
                # 还未开始初始化
                command_to_send["switch_enable_disable"] = 0
                command_to_send["switch_start_stop"] = 0
            elif self._init_phase == 1:
                # 发送使能脉冲 (只发一帧)
                if not self._enable_pulse_sent:
                    command_to_send["switch_enable_disable"] = 1
                    command_to_send["switch_start_stop"] = 0
                    self._enable_pulse_sent = True
                    self.get_logger().info("   >> enable pulse sent")
                else:
                    command_to_send["switch_enable_disable"] = 0
                    command_to_send["switch_start_stop"] = 0
            elif self._init_phase == 2:
                # 发送启动脉冲 (只发一帧)
                if not self._start_pulse_sent:
                    command_to_send["switch_enable_disable"] = 0
                    command_to_send["switch_start_stop"] = 1
                    self._start_pulse_sent = True
                    self.get_logger().info("   >> start pulse sent")
                else:
                    command_to_send["switch_enable_disable"] = 0
                    command_to_send["switch_start_stop"] = 0
            elif self._init_phase == 3:
                # 等待到位阶段，保持发送目标位置
                command_to_send["switch_enable_disable"] = 0
                command_to_send["switch_start_stop"] = 0

            self._send_udp_data(command_to_send)
            
            # 记录初始化阶段的关节角度
            try:
                left_arm = command_to_send["arm_q_exp_l"][:6]
                right_arm = command_to_send["arm_q_exp_r"][:6]
                left_gripper = command_to_send["cap_l"]
                right_gripper = command_to_send["cap_r"]
                
                joint_values = list(left_arm) + list(right_arm) + [left_gripper, right_gripper]
                # 使用逗号分隔，CSV格式，便于Excel打开对齐
                line = ",".join(f"{val:.6f}" for val in joint_values) + "\n"
                self.joint_angles_fp.write(line)
                self.joint_angles_fp.flush()
            except Exception as e:
                self.get_logger().error(f"Failed to write joint angles (init): {e}")
            
            return

        # 夹爪检测：左右夹爪连续20帧>0.9 → 停止AI，回初始位置
        cap_l = float(self.current_command_data.get("cap_l", 0))
        cap_r = float(self.current_command_data.get("cap_r", 0))

        if cap_l > self._gripper_threshold and cap_r > self._gripper_threshold:
            self._gripper_close_count += 1
        else:
            self._gripper_close_count = 0

        if not self._returning_to_init and self._gripper_close_count >= self._gripper_trigger_frames:
            self.get_logger().warn(
                f"⚠️ Gripper trigger: L={cap_l:.3f} R={cap_r:.3f} > {self._gripper_threshold} "
                f"for {self._gripper_trigger_frames} frames. Returning to initial pose...")
            # 停止AI推理
            if hasattr(self, 'ai_timer'):
                self.ai_timer.cancel()
            self.last_actions = None
            self.action_index = 0
            # 重置关节角度为初始位置（夹爪值保持不变）
            init = self._get_initial_pose()
            self.current_command_data["arm_q_exp_l"] = init["arm_q_exp_l"]
            self.current_command_data["arm_q_exp_r"] = init["arm_q_exp_r"]
            self._returning_to_init = True

        # 进入AI控制后：与interface.py保持一致
        # interface.py在按完'2'后，所有后续帧 enable=0, start=0
        self.current_command_data["mode"] = 0
        self.current_command_data["switch_enable_disable"] = 0
        self.current_command_data["switch_start_stop"] = 0

        # 打印发送角度
        self.print_counter += 1
        if self.print_counter % int(max(1, UDP_SEND_HZ // 2)) == 0:  # 每约0.5s打印一次
            left_angles = np.array(self.current_command_data["arm_q_exp_l"][:6], dtype=float)
            right_angles = np.array(self.current_command_data["arm_q_exp_r"][:6], dtype=float)
            status = " [RETURNING]" if self._returning_to_init else ""
            self.get_logger().info(f"SENT_ANGLES{status} -> L: [{', '.join(f'{q:.3f}' for q in left_angles)}] | R: [{', '.join(f'{q:.3f}' for q in right_angles)}] | grip L:{cap_l:.2f} R:{cap_r:.2f}")

        # 发送udp
        self._send_udp_data(self.current_command_data)
        
        # 记录关节角度到文件（14维：左臂6关节 + 右臂6关节 + 左夹爪 + 右夹爪）
        try:
            left_arm = self.current_command_data["arm_q_exp_l"][:6]  # 左臂6关节
            right_arm = self.current_command_data["arm_q_exp_r"][:6]  # 右臂6关节
            left_gripper = self.current_command_data["cap_l"]  # 左夹爪
            right_gripper = self.current_command_data["cap_r"]  # 右夹爪
            
            # 格式：每行14个值，用逗号分隔（CSV格式，便于Excel打开对齐）
            joint_values = list(left_arm) + list(right_arm) + [left_gripper, right_gripper]
            line = ",".join(f"{val:.6f}" for val in joint_values) + "\n"
            self.joint_angles_fp.write(line)
            self.joint_angles_fp.flush()  # 立即写入磁盘
        except Exception as e:
            self.get_logger().error(f"Failed to write joint angles: {e}")
        
        # 按要求每次发送后休眠 0.2s（约5Hz）
        #time.sleep(0.2)

    def ai_control_loop(self):
        """AI 推理（30Hz），参考LeKiwi实现：预测动作序列，逐个执行并手动确认"""
        if self._returning_to_init:
            return  # 夹爪触发回归，停止推理

        observation = self.get_observation_from_ros()
        if observation is None:
            self.get_logger().warn("Waiting for data... skip inference", throttle_duration_sec=2.0)
            return

        try:
            # 参考LeKiwi：只在需要新动作时才运行预测
            if self.last_actions is None or self.action_index >= min(self.actions_to_execute, len(self.last_actions)):
                self.get_logger().info("Running policy inference...")
                result = self.policy_client.infer(observation)
                action_chunk = result.get("actions", None)
                
                if action_chunk is None:
                    self.get_logger().error("Policy response missing 'actions'.")
                    return

                # 存储预测的整个动作序列
                self.last_actions = action_chunk
                self.action_index = 0
                
                self.get_logger().info(f"✓ Predicted {len(self.last_actions)} actions, will execute {min(self.actions_to_execute, len(self.last_actions))}")

            # 从序列中获取当前动作（参考LeKiwi的实现方式）
            action = self.last_actions[self.action_index]
            first_action = np.array(action, dtype=float)
            
            self.get_logger().info(f"Executing action {self.action_index + 1}/{min(self.actions_to_execute, len(self.last_actions))} from sequence")

            # 打印原始动作向量（14维）
            self.get_logger().info(f" - Raw action vector: {np.array2string(first_action, precision=4, separator=', ')}")

            # 检查长度/NaN/Inf
            if first_action.size != 14 or np.any(np.isnan(first_action)) or np.any(np.isinf(first_action)):
                self.get_logger().error("Invalid action vector from policy (size/NaN/Inf).")
                return

            # 机器人控制器期望的是度数，不需要转换
            # 模型输出的值已经在度数范围内（如15度、133度等），直接使用

            # 直接更新 current_command_data（不做插值）
            # action (14维): [左臂6关节(0:6), 右臂6关节(6:12), 左夹爪(12), 右夹爪(13)]
            try:
                self.current_command_data["arm_q_exp_l"][:6] = first_action[0:6].tolist()  # 左臂6个关节角度
                self.current_command_data["arm_q_exp_r"][:6] = first_action[6:12].tolist()  # 右臂6个关节角度
                # 直接使用模型的夹爪输出值（连续控制，不做二值化）
                self.current_command_data["cap_l"] = float(first_action[12])  # 左夹爪 (连续值)
                self.current_command_data["cap_r"] = float(first_action[13])  # 右夹爪 (连续值)
                # 使用关节角度模式（0）
                self.current_command_data["mode"] = 0
                self.get_logger().info(f" - Direct control updated (grippers L:{self.current_command_data['cap_l']:.3f} R:{self.current_command_data['cap_r']:.3f})")
                
                # 增加索引，准备执行下一个动作
                self.action_index += 1
                
            except Exception as e:
                self.get_logger().error(f"Failed to update current_command_data: {e}")

        except Exception as e:
            self.get_logger().error(f"Inference error: {e}")

def main(args=None):
    # 启动键盘监听线程
    kbd_thread = threading.Thread(target=keyboard_listener_thread, daemon=True)
    kbd_thread.start()

    rclpy.init(args=args)
    node = RobotPolicyClient()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        trigger_emergency_stop()
        print("\nCtrl+C pressed -> emergency stop triggered.")
        time.sleep(0.2)
    finally:
        print("\nShutting down...")
        if not emergency_stop_triggered:
            trigger_emergency_stop()
            time.sleep(0.2)
        try:
            # 关闭关节角度记录文件
            if hasattr(node, 'joint_angles_fp') and node.joint_angles_fp:
                node.joint_angles_fp.close()
                print(f"✅ Joint angles saved to: {node.joint_angles_file}")
        except Exception as e:
            print(f"⚠️ Failed to close joint angles file: {e}")
        
        try:
            node.sock.close()
        except Exception:
            pass
        try:
            node.destroy_node()
        except Exception:
            pass
        if rclpy.ok():
            rclpy.shutdown()
        print("Exited.")

if __name__ == "__main__":
    main()

