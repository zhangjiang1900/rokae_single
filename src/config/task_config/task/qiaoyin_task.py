import time
import math
import numpy as np
import yaml
import transforms3d.euler as t3d_euler
import transforms3d.quaternions as t3d_quat
from transforms3d import utils as t3d_utils
from .task import TaskBase
from rclpy.node import Node
import os

# ---------------------- 工具函数 ----------------------
def getEuler2Matrix(c_pos: list[float] | np.ndarray, order: str) -> np.ndarray:
    trans = np.array(c_pos[:3], dtype=np.float64)
    if order == "XYZ":
        rx, ry, rz = c_pos[3], c_pos[4], c_pos[5]
        rot_mat = t3d_euler.euler2mat(rx, ry, rz, axes="sxyz")
    elif order == "ZYX":
        rz, ry, rx = c_pos[3], c_pos[4], c_pos[5]
        rot_mat = t3d_euler.euler2mat(rz, ry, rx, axes="szyx")
    else:
        raise ValueError(f"不支持的旋转顺序: {order}，仅支持'XYZ'或'ZYX'")
    mat = np.eye(4, dtype=np.float64)
    mat[:3, :3] = rot_mat
    mat[:3, 3] = trans
    return mat

def getMatrix2Euler(mat: np.ndarray, order: str) -> list[float]:
    c_pos = [mat[0, 3], mat[1, 3], mat[2, 3]]
    rot_mat = mat[:3, :3]
    if order == "XYZ":
        rx = math.atan2(rot_mat[2, 1], rot_mat[2, 2])
        ry = math.atan2(-rot_mat[2, 0], math.sqrt(rot_mat[2, 1]**2 + rot_mat[2, 2]**2))
        rz = math.atan2(rot_mat[1, 0], rot_mat[0, 0])
        if abs(ry) > (math.pi / 2 - 1e-3):
            rz = 0.0  
    elif order == "ZYX":
        rz = math.atan2(rot_mat[1, 0], rot_mat[0, 0])
        ry = math.asin(-rot_mat[2, 0])
        rx = math.atan2(rot_mat[2, 1], rot_mat[2, 2])
        if abs(ry) > (math.pi / 2 - 1e-3):
            rz = 0.0
    else:
        raise ValueError(f"不支持的旋转顺序: {order}，仅支持'XYZ'或'ZYX'")
    c_pos.extend([rx, ry, rz])
    return c_pos

def quaternion_normalize(quat):
    # 计算四元数模长（sqrt(w² + x² + y² + z²)）
    norm = np.linalg.norm(quat)
    # 若模长接近0，直接返回原四元数（防止除以零错误）
    if norm < 1e-6:
        return quat
    # 每个分量除以模长，实现归一化
    return quat / norm

def Quat2Matrix(cPos):
    mat = np.eye(4)
    quat = [cPos[3], cPos[4], cPos[5], cPos[6]]
    quat_normalized = quaternion_normalize(quat)
    mat[:3, :3] = t3d_quat.quat2mat(quat_normalized)
    mat[:3, 3] = cPos[:3]
    return mat

def project_to_2d(transform):
    rz_rad = math.atan2(-transform[0][1], transform[1][1])
    # 弧度转角度，并规范到0-360度范围
    rz_deg = math.degrees(rz_rad)
    if rz_deg < 0:
        rz_deg += 360.0
    
    # 提取X、Y平移分量
    x_trans = transform[0][3]
    y_trans = transform[1][3]
    
    return np.array([rz_deg, x_trans, y_trans])

def load_yaml_config(file_path):
    """加载YAML配置文件"""
    with open(file_path, 'r') as f:
        return yaml.safe_load(f)
    
# ---------------------- QiaoyinTask类 ----------------------
class QiaoyinTask(TaskBase):
    def __init__(self, node: Node):
        super().__init__(node) 
        self.node = node
        self.map_name = "gcf2v3"  # 实例变量定义
        # # 初始化机械臂位姿参数
        # self._init_arm_poses()
        # # 初始化坐标系变换矩阵
        # self._init_transform_matrices()
        
        wheel_config_home = os.environ.get("WHEEL_CONFIG_HOME")
        if wheel_config_home is None or wheel_config_home == "":
            system_yaml_file = "~/q_wheel/src/config/system_config/system.yaml"
        else:
            system_yaml_file = os.path.join(wheel_config_home, "config/system_config/system.yaml")
        system_yaml_path = os.path.expanduser(system_yaml_file)
        
        

        # ---------------------- 加载arm_pose.yaml ----------------------
        # TODO: [min.wu] config下没有维护这个文件，后续由相关人员将配置文件移到config/目录下再修改
        arm_pose_yaml_path = "/home/user/q_wheel/src/task/task/task/qiaoyin_config/arm_pose.yaml"
        arm_yaml_data = load_yaml_config(arm_pose_yaml_path)
        # 加载关节角数据
        self.captureJ_l_pick1 = arm_yaml_data["joint_poses"]["captureJ_l_pick1"]
        self.captureJ_r_pick1 = arm_yaml_data["joint_poses"]["captureJ_r_pick1"]
        self.adjustPoseJ_l_pick1 = arm_yaml_data["joint_poses"]["adjustPoseJ_l_pick1"]
        self.adjustPoseJ_r_pick1 = arm_yaml_data["joint_poses"]["adjustPoseJ_r_pick1"]
        self.captureJ_l_prepick2 = arm_yaml_data["joint_poses"]["captureJ_l_prepick2"]
        self.captureJ_r_prepick2 = arm_yaml_data["joint_poses"]["captureJ_r_prepick2"]
        self.p1_l = arm_yaml_data["joint_poses"]["p1_l"]
        self.p1_r = arm_yaml_data["joint_poses"]["p1_r"]
        # 加载关节角速度和加速度
        self.vel_cart = arm_yaml_data["set_arm_speed"]["vel_cart"]
        self.acc_cart = arm_yaml_data["set_arm_speed"]["acc_cart"]
        self.vel_joint = arm_yaml_data["set_arm_speed"]["vel_joint"]
        self.acc_joint = arm_yaml_data["set_arm_speed"]["acc_joint"]
        # 加载笛卡尔数据
        self.pick2_l = arm_yaml_data["cartesian_poses"]["pick2_l"]
        self.pick2_r = arm_yaml_data["cartesian_poses"]["pick2_r"]
        self.pick3_l = arm_yaml_data["cartesian_poses"]["pick3_l"]
        self.pick3_r = arm_yaml_data["cartesian_poses"]["pick3_r"]
        self.place_car_l = arm_yaml_data["cartesian_poses"]["place_car_l"]
        self.place_car_r = arm_yaml_data["cartesian_poses"]["place_car_r"]
        self.place1_l = arm_yaml_data["cartesian_poses"]["place1_l"]
        self.place1_r = arm_yaml_data["cartesian_poses"]["place1_r"]
        self.place2_car_l = arm_yaml_data["cartesian_poses"]["place2_car_l"]
        self.place2_car_r = arm_yaml_data["cartesian_poses"]["place2_car_r"]
        self.place3_car_l = arm_yaml_data["cartesian_poses"]["place3_car_l"]
        self.place3_car_r = arm_yaml_data["cartesian_poses"]["place3_car_r"]
        self.place_trash1_l = arm_yaml_data["cartesian_poses"]["place_trash1_l"]
        self.place_trash1_r = arm_yaml_data["cartesian_poses"]["place_trash1_r"]
        self.place2_trash1_l = arm_yaml_data["cartesian_poses"]["place2_trash1_l"]
        self.place2_trash1_r = arm_yaml_data["cartesian_poses"]["place2_trash1_r"]
        self.place2_move_away_l = arm_yaml_data["cartesian_poses"]["place2_move_away_l"]
        self.place2_move_away_r = arm_yaml_data["cartesian_poses"]["place2_move_away_r"]
        # ---------------------- 加载system.yaml ----------------------
        yaml_data = load_yaml_config(system_yaml_path)
        coord_trans = yaml_data["coordinate_transformat"]
        # 转换为numpy数组（4x4矩阵）
        self.tf_body_chassis = np.array(coord_trans["tf_body_chassis"], dtype=np.float64)
        self.tf_body_head = np.array(coord_trans["tf_body_head"], dtype=np.float64)
        self.tf_body_handR_capture_pick1 = np.array(coord_trans["tf_body_handR_capture_pick1"], dtype=np.float64)
        self.tf_armR_cameraR = np.array(coord_trans["tf_armR_cameraR"], dtype=np.float64)
        
        # ---------------------- 加载qiaoyin_system.yaml ----------------------
        # TODO: [min.wu] config下没有这个文件，后续由相关人员将配置文件移到config/目录下再修改
        qiaoyin_yaml_path = "/home/user/q_wheel/src/task/task/task/qiaoyin_config/system.yaml"
        qiaoyin_yaml_data = load_yaml_config(qiaoyin_yaml_path)
        qiaoyin_yaml_coord_trans = qiaoyin_yaml_data["coordinate_transformat"]
        # 转换为numpy数组（4x4矩阵）
        self.tf_chassis_markPlace_trash1 = np.array(qiaoyin_yaml_coord_trans["tf_chassis_markPlace_trash1"], dtype=np.float64)
        self.tf_chassis_markPlace_trash2 = np.array(qiaoyin_yaml_coord_trans["tf_chassis_markPlace_trash2"], dtype=np.float64)
        self.tf_chassis_markPick_trash1 = np.array(qiaoyin_yaml_coord_trans["tf_chassis_markPick_trash1"], dtype=np.float64)
        self.tf_chassis_markPick_trash2 = np.array(qiaoyin_yaml_coord_trans["tf_chassis_markPick_trash2"], dtype=np.float64)
        self.tf_hand_mark_pick1_left = np.array(qiaoyin_yaml_coord_trans["tf_hand_mark_pick1_left"], dtype=np.float64)
        self.tf_hand_mark_pick1_right = np.array(qiaoyin_yaml_coord_trans["tf_hand_mark_pick1_right"], dtype=np.float64)
        self.tf_hand_mark_pick2_left = np.array(qiaoyin_yaml_coord_trans["tf_hand_mark_pick2_left"], dtype=np.float64)
        self.tf_hand_mark_pick2_right = np.array(qiaoyin_yaml_coord_trans["tf_hand_mark_pick2_right"], dtype=np.float64)
        self.tf_hand_mark_pick3_left = np.array(qiaoyin_yaml_coord_trans["tf_hand_mark_pick3_left"], dtype=np.float64)
        self.tf_hand_mark_pick3_right = np.array(qiaoyin_yaml_coord_trans["tf_hand_mark_pick3_right"], dtype=np.float64)
        self.tf_hand_mark_pick3_right = np.array(qiaoyin_yaml_coord_trans["tf_hand_mark_pick3_right"], dtype=np.float64)
        # self.node.get_logger().info("QiaoyinTask 初始化成功")


    def get_tf_chassis_mark(self, mark_name):
        # 调用VisionGetMark服务（head相机）
        res = self.cmd.vision_getmark(camera_name="head")
        pose = next((m['pose'] for m in res if m['marker_name'] == mark_name), None)
        if not pose:
            raise ValueError(f"未找到mark_name={mark_name}的标记")
        tf_head_mark = Quat2Matrix(pose)
        tf_chassis_trashMarker = np.linalg.inv(self.tf_body_chassis) @ self.tf_body_head @ tf_head_mark
        return tf_chassis_trashMarker

    def get_tf_handR_trashMarker(self, mark_name):
        # 调用VisionGetMark服务（right_hand相机）
        res = self.cmd.vision_getmark(camera_name="right_hand")
        pose = next((m['pose'] for m in res if m['marker_name'] == mark_name), None)
        if not pose:
            raise ValueError(f"未找到mark_name={mark_name}的标记")
        tf_handR_trashMarker = Quat2Matrix(pose)
        return tf_handR_trashMarker

    def get_tf_head_trashMarker(self, mark_name):
        # 调用VisionGetMark服务（head相机）
        res = self.cmd.vision_getmark(camera_name="head")
        pose = next((m['pose'] for m in res if m['marker_name'] == mark_name), None)
        if not pose:
            raise ValueError(f"未找到mark_name={mark_name}的标记")
        tf_head_trashMarker = Quat2Matrix(pose)
        return tf_head_trashMarker
    
    def wait_until(self, k, v, time_out=10):
        # 顶升机构
        start = time.time()
        while 1:
            if time_out > 0 and time.time()-start > time_out:
                return True
            res = self.cmd.get_io("digital_input")
            if res[k] == v:
                return True

## -------------------------------------------------------- 任务步骤实现 --------------------------------------------------------
# --------------------------------------- STEP1 : home_to_car ---------------------------------------
    def home_to_car(self):
        """从初始位置移动到垃圾车位置"""
        self.node.get_logger().info("STEP1 : home_to_car")
        # 底盘移动到垃圾车位置
        self.cmd.move_task(self.map_name, "home_carLeft", 0)

        # 获取底盘当前姿态
        rob_pose_cur = self.cmd.chassis_info("pose")
        euler_map_chassis = [rob_pose_cur[1], rob_pose_cur[2], 0, 0, 0, math.radians(rob_pose_cur[0])]

        # 将euler_map_chassis转换为变换矩阵tf_map_chassis
        tf_map_chassis = getEuler2Matrix(euler_map_chassis,'XYZ')
        # 打印tf_map_chassis矩阵（保留4位小数，抑制科学计数法）
        self.node.get_logger().info(f"tf_map_chassis (map→chassis 变换矩阵):\n{np.array2string(tf_map_chassis, precision=4, suppress_small=True)}")
        time.sleep(3)
        # 拍摄二维码：获取放置trash1和trash2时的底盘到mark100的矩阵
        tf_chassis_Marker = self.get_tf_chassis_mark(100)
        # 打印tf_chassis_Marker矩阵
        self.node.get_logger().info(f"tf_chassis_Marker (chassis→mark100 变换矩阵):\n{np.array2string(tf_chassis_Marker, precision=4, suppress_small=True)}")
        # 计算 trash1 最终移动的期望点
        tf_map_markPlace_trash1 = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPlace_trash1)
        # 计算 trash2 最终移动的期望点
        tf_map_markPlace_trash2 = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPlace_trash2)
        # 2D 投影
        chassis_pos_trash1 = project_to_2d(tf_map_markPlace_trash1)
        chassis_pos_trash2 = project_to_2d(tf_map_markPlace_trash2)
        self.node.get_logger().info("2D 投影")
        # 2. 创建4x4单位矩阵
        tf_waypoint_diff_trash1 = np.eye(4)
        tf_waypoint_diff_trash2 = np.eye(4)

        # 在X方向（平移分量）加上800mm
        tf_waypoint_diff_trash1[0, 3] += 800.0
        tf_waypoint_diff_trash2[0, 3] += 800.0

        tf_map_waypointPlace_trash1 = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPlace_trash1) @ tf_waypoint_diff_trash1
        tf_map_waypointPlace_trash2 = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPlace_trash2) @ tf_waypoint_diff_trash2

        chassis_waypointPlace_pos_trash1 = project_to_2d(tf_map_waypointPlace_trash1)
        chassis_waypointPlace_pos_trash2 = project_to_2d(tf_map_waypointPlace_trash2)

        self.cmd.set_point(self.map_name, "place1_trash1_waypoint", 1, [chassis_waypointPlace_pos_trash1[0], chassis_waypointPlace_pos_trash1[1], chassis_waypointPlace_pos_trash1[2]], True)
        self.cmd.set_point(self.map_name, "place1_trash2_waypoint", 1, [chassis_waypointPlace_pos_trash2[0], chassis_waypointPlace_pos_trash2[1], chassis_waypointPlace_pos_trash2[2]], True)
        self.cmd.set_point(self.map_name, "place1_trash1", 2, [chassis_pos_trash1[0], chassis_pos_trash1[1], chassis_pos_trash1[2]], True)
        self.cmd.set_point(self.map_name, "place1_trash2", 2, [chassis_pos_trash2[0], chassis_pos_trash2[1], chassis_pos_trash2[2]], True)
# --------------------------------------- STEP2 : car_to_trash1_pick ---------------------------------------
    def car_to_trash1_pick(self):
        self.node.get_logger().info("STEP2 : car_to_trash1_pick")
        # 底盘移动
        self.cmd.move_task(self.map_name, "carLeft_trash1_pick", 0) # 机器人底盘移动到粗定位位置
        # 获取底盘当前在地图上的位置
        rob_pose_cur = self.cmd.chassis_info("pose")
        euler_map_chassis = [rob_pose_cur[1], rob_pose_cur[2], 0, 0, 0, math.radians(rob_pose_cur[0])]
        tf_map_chassis = getEuler2Matrix(euler_map_chassis,'XYZ')
        self.node.get_logger().info(f"tf_map_chassis:\n{np.array2string(tf_map_chassis, precision=4, suppress_small=True)}")
        # 拍摄二维码：获取底盘到mark1的矩阵
        time.sleep(3)
        # 拍摄二维码
        self.node.get_logger().info("头部相机拍摄trash1二维码")
        tf_chassis_Marker = self.get_tf_chassis_mark(1)
        # 计算最终移动的期望点
        tf_map_markPick = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPick_trash1)
        # 2D投影
        chassis_pos = project_to_2d(tf_map_markPick)

        tf_waypoint_diff = np.eye(4)
        # 在X方向（平移分量）加上800
        tf_waypoint_diff[0, 3] += 800.0

        tf_map_waypoint = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPick_trash1) @ tf_waypoint_diff # 过渡点矩阵

        chassis_waypoint_pos = project_to_2d(tf_map_waypoint)

        # 打印pick1_trash1_waypoint和pick1_trash1的值
        self.node.get_logger().info(f"pick1_trash1_waypoint: [角度={chassis_waypoint_pos[0]}, X={chassis_waypoint_pos[1]}, Y={chassis_waypoint_pos[2]}]")
        self.node.get_logger().info(f"pick1_trash1: [角度={chassis_pos[0]}, X={chassis_pos[1]}, Y={chassis_pos[2]}]")

        self.cmd.set_point(self.map_name, "pick1_trash1_waypoint", 1, [chassis_waypoint_pos[0], chassis_waypoint_pos[1], chassis_waypoint_pos[2]], True)
        self.cmd.set_point(self.map_name, "pick1_trash1", 2, [chassis_pos[0], chassis_pos[1], chassis_pos[2]], True)
        self.cmd.move_point(self.map_name, "pick1_trash1_waypoint", 0)
        self.cmd.move_point(self.map_name, "pick1_trash1", 0)
# --------------------------------------- STEP3 : pick1_trash1 ---------------------------------------
    def pick1_trash1(self):
        self.node.get_logger().info("STEP3 : pick1_trash1")
        self.node.get_logger().info("顶升机构开始上升")
        self.cmd.set_go(0, 128) # 上升顶升机构
        self.wait_until(1, 0) # 等待顶升机构上升到位 
        self.cmd.set_go(0, 0) # 关闭电机
        
        self.cmd.movej(self.captureJ_l_pick1, self.captureJ_r_pick1, 0) # 关节运动移动到拍照位

        self.node.get_logger().info("右手相机拍照（二维码id:1）")
        # 拍摄二维码：获取右手相机到mark1的矩阵
        time.sleep(2)
        tf_handR_mark_pick1 = self.get_tf_handR_trashMarker(1)
        tf_body_mark_pick1 = self.tf_body_handR_capture_pick1 @ self.tf_armR_cameraR @ tf_handR_mark_pick1
        # 计算左手抓取时的姿态
        tf_body_handL_pick1 = tf_body_mark_pick1 @ np.linalg.inv(self.tf_hand_mark_pick1_left)
        # 计算右手抓取时的姿态
        tf_body_handR_pick1 = tf_body_mark_pick1 @ np.linalg.inv(self.tf_hand_mark_pick1_right)

        # body_handL_pick1：左臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handL_pick1 = getMatrix2Euler(tf_body_handL_pick1, order="XYZ")
        # body_handR_pick1：右臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handR_pick1 = getMatrix2Euler(tf_body_handR_pick1, order="XYZ")
        # pick1过渡点偏移量
        waypoint_transform_pick1 = [0.0, 0.0, -40.0, 0.0, 0.0, 0.0]
        tf_waypoint_transform_pick1 = getEuler2Matrix(waypoint_transform_pick1, "ZYX")

        #  计算左臂过渡点
        tf_body_waypointL_pick1 = tf_body_handL_pick1 @ tf_waypoint_transform_pick1
        #  计算右臂过渡点
        tf_body_waypointR_pick1 = tf_body_handR_pick1 @ tf_waypoint_transform_pick1

        waypoint_pick1_l = getMatrix2Euler(tf_body_waypointL_pick1, order="XYZ")
        waypoint_pick1_r = getMatrix2Euler(tf_body_waypointR_pick1, order="XYZ")

        #  夹爪打开
        self.cmd.gripper(True, True)
        #  调整抓取前的手臂姿态
        self.cmd.movej(self.adjustPoseJ_l_pick1, self.adjustPoseJ_r_pick1, 0)
        #  手臂移动到 pick1 预抓取位置waypint
        self.cmd.movel(waypoint_pick1_l, waypoint_pick1_r, 0)
        #  手臂移动到 pick1 抓取点
        self.cmd.movel(body_handL_pick1, body_handR_pick1, 0)
        #  夹爪闭合
        self.cmd.gripper(False, False)
        #  往面前拽垃圾箱
        self.cmd.movec(self.pick3_l, self.pick2_l, self.pick3_r, self.pick2_r, 0)

# --------------------------------------- STEP4 : trash1_to_car_place ---------------------------------------
# 底盘从trash1移动到car：place1 搬运trash1
    def trash1_to_car_place(self):
        self.node.get_logger().info("STEP4 : trash1_to_car_place")
        # 底盘移动：trash1 → car
        self.cmd.move_point(self.map_name, "place1_trash1_waypoint", 0) # STEP 1 计算得到place_trash1_waypoint
        self.cmd.move_point(self.map_name, "place1_trash1", 0) # STEP 1 计算得到place1_trash1

        #  place1：把trash1放在挂齿上
        self.cmd.movec(self.place_car_l, self.place1_l, self.place_car_r, self.place1_r, 0) # 固定轨迹示教
        #  夹爪打开
        self.cmd.gripper(True, True)
        # 挪开机械臂
        self.cmd.movel(self.place2_car_l, self.place2_car_r, 0)
        #  降顶升机构
        self.node.get_logger().info("顶升机构开始下降")
        self.cmd.set_go(0, 64) # 下降顶升机构
        self.wait_until(2, 0) # 等待顶升机构下降到位 
        self.cmd.set_go(0, 0) # 关闭电机
        #  挪开手臂 防止遮挡视野
        self.cmd.movel(self.place3_car_l, self.place3_car_r, 0)

# --------------------------------------- STEP5 : car_to_trash2_pick ---------------------------------------
# 底盘从car移动到trash2：拍摄mark2
    def car_to_trash2_pick(self):
        self.node.get_logger().info("STEP5 : car_to_trash2_pick")
        self.cmd.move_task(self.map_name, "carLeft_trash2_pick", 0) # 机器人底盘移动到粗定位位置
        # 调取垃圾桶粗定位
        rob_pose_cur = self.cmd.chassis_info("pose")
        euler_map_chassis = [rob_pose_cur[1], rob_pose_cur[2], 0, 0, 0, math.radians(rob_pose_cur[0])]
        tf_map_chassis = getEuler2Matrix(euler_map_chassis,'XYZ')
        # 拍摄二维码：获取底盘到mark2的矩阵
        time.sleep(3)
        # 拍摄二维码
        tf_chassis_Marker = self.get_tf_chassis_mark(2)
        # 计算最终移动的期望点
        tf_map_markPick = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPick_trash2)
        # 2D投影
        chassis_pos = project_to_2d(tf_map_markPick)
        tf_waypoint_diff = np.eye(4)
        # 在X方向（平移分量）加上800
        tf_waypoint_diff[0, 3] += 800.0
        tf_map_waypoint = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPick_trash2) @ tf_waypoint_diff # 过渡点矩阵
        chassis_waypoint_pos = project_to_2d(tf_map_waypoint)

        self.cmd.set_point(self.map_name, "pick1_trash2_waypoint", 1, [chassis_waypoint_pos[0], chassis_waypoint_pos[1], chassis_waypoint_pos[2]], True)
        self.cmd.set_point(self.map_name, "pick1_trash2", 2, [chassis_pos[0], chassis_pos[1], chassis_pos[2]], True)
        self.cmd.move_point(self.map_name, "pick1_trash2_waypoint", 0) # 底盘移动到pick1_waypoint
        self.cmd.move_point(self.map_name, "pick1_trash2", 0) # 底盘移动到pick1_point

# --------------------------------------- STEP6 : pick1_trash2 ---------------------------------------
    def pick1_trash2(self):
        self.node.get_logger().info("STEP6 : pick1_trash2")
        self.node.get_logger().info("顶升机构开始上升")
        self.cmd.set_go(0, 128) # 上升顶升机构
        self.wait_until(1, 0) # 等待顶升机构上升到位 
        self.cmd.set_go(0, 0) # 关闭电机
        # 关节运动移动到拍照位
        self.cmd.movej(self.captureJ_l_pick1, self.captureJ_r_pick1, 0)
        self.node.get_logger().info("右手相机拍照（二维码id:2）")
        # 拍摄二维码：获取右手相机到mark2的矩阵
        time.sleep(2)

        tf_handR_mark_pick1 = self.get_tf_handR_trashMarker(2)
        tf_body_mark_pick1 = self.tf_body_handR_capture_pick1 @ self.tf_armR_cameraR @ tf_handR_mark_pick1
        # tf_hand_mark_pick1_left 和 tf_hand_mark_pick1_right是固定变换，存放在system.yaml
        tf_body_handL_pick1 = tf_body_mark_pick1 @ np.linalg.inv(self.tf_hand_mark_pick1_left) # 计算左手抓取时的姿态
        tf_body_handR_pick1 = tf_body_mark_pick1 @ np.linalg.inv(self.tf_hand_mark_pick1_right) # 计算右手抓取时的姿态

        # body_handL_pick1：左臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handL_pick1 = getMatrix2Euler(tf_body_handL_pick1, order="XYZ")
        # body_handR_pick1：右臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handR_pick1 = getMatrix2Euler(tf_body_handR_pick1, order="XYZ")
        # pick1过渡点偏移量
        waypoint_transform_pick1 = [0.0, 0.0, -40.0, 0.0, 0.0, 0.0]
        tf_waypoint_transform_pick1 = getEuler2Matrix(waypoint_transform_pick1, "ZYX")
        tf_body_waypointL_pick1 = tf_body_handL_pick1 @ tf_waypoint_transform_pick1 #  计算左臂过渡点
        tf_body_waypointR_pick1 = tf_body_handR_pick1 @ tf_waypoint_transform_pick1 #  计算右臂过渡点

        waypoint_pick1_l = getMatrix2Euler(tf_body_waypointL_pick1, order="XYZ")
        waypoint_pick1_r = getMatrix2Euler(tf_body_waypointR_pick1, order="XYZ")

        #  夹爪打开
        self.cmd.gripper(True, True)
        #  调整抓取前的手臂姿态
        self.cmd.movej(self.adjustPoseJ_l_pick1, self.adjustPoseJ_r_pick1, 0)
        #  手臂移动到 pick1 预抓取位置waypint
        self.cmd.movel(waypoint_pick1_l, waypoint_pick1_r, 0)
        #  手臂移动到 pick1 抓取点
        self.cmd.movel(body_handL_pick1, body_handR_pick1, 0)
        #  夹爪闭合
        self.cmd.gripper(False, False)
        #  往面前拽垃圾箱
        self.cmd.movec(self.pick3_l, self.pick2_l, self.pick3_r, self.pick2_r, 0)

# --------------------------------------- STEP7 : trash2_to_car_place ---------------------------------------
# 底盘从trash2移动到car：place1 搬运trash2
    def trash2_to_car_place(self):
        self.node.get_logger().info("STEP7 : trash2_to_car_place")
        # 底盘移动：trash2 → car
        self.cmd.move_point(self.map_name, "place1_trash2_waypoint", 0) # STEP 1 计算得到place_trash2_waypoint
        self.cmd.move_point(self.map_name, "place1_trash2", 0) # STEP 1 计算得到place1_trash2
        #  place1：把trash2放在挂齿上
        self.cmd.movec(self.place_car_l, self.place1_l, self.place_car_r, self.place1_r, 0) # 固定轨迹示教
        #  夹爪打开
        self.cmd.gripper(True, True)
        # 挪开机械臂
        self.cmd.movel(self.place2_car_l, self.place2_car_r, 0)
        #  降顶升机构
        self.node.get_logger().info("顶升机构开始下降")
        self.cmd.set_go(0, 64) # 下降顶升机构
        self.wait_until(2, 0) # 等待顶升机构下降到位 
        self.cmd.set_go(0, 0) # 关闭电机
        #  挪开手臂 防止遮挡视野
        self.cmd.movel(self.place3_car_l, self.place3_car_r, 0)

# --------------------------------------- STEP8 : pick2_trash2 ---------------------------------------
    def pick2_trash2(self):
        # 当前底盘位置：place1_trash2
        rob_pose_detectArUco_pick2_trash2 = self.cmd.chassis_info("pose") # 获取底盘在地图上的位置
        euler_map_chassis_detectArUco_pick2_trash2 = [rob_pose_detectArUco_pick2_trash2[1], rob_pose_detectArUco_pick2_trash2[2], 0, 0, 0, math.radians(rob_pose_detectArUco_pick2_trash2[0])]
        tf_map_chassis_detectArUco_pick2_trash2 = getEuler2Matrix(euler_map_chassis_detectArUco_pick2_trash2,'XYZ')
        # 拍摄二维码：获取底盘到mark2的矩阵
        time.sleep(2)
        tf_chassis_Marker_detectArUco_pick2_trash2 = self.get_tf_chassis_mark(2)
        # 计算最终移动的期望点
        tf_map_chasis_pick2_trash2 = tf_map_chassis_detectArUco_pick2_trash2 @ tf_chassis_Marker_detectArUco_pick2_trash2 @ np.linalg.inv(self.tf_chassis_markPick_trash2)
        # 2D投影
        chassis_pick2_trash2_pos = project_to_2d(tf_map_chasis_pick2_trash2)

        tf_waypoint_diff = np.eye(4)
        tf_waypoint_diff_pullback = np.eye(4)
        tf_waypoint_diff[0, 3] += 800.0 # 在X方向（平移分量）加上800
        tf_waypoint_diff_pullback[0, 3] += 600.0 # 拉着垃圾箱后退0.6米

        tf_map_waypoint_pick2_trash2 = tf_map_chassis_detectArUco_pick2_trash2 @ tf_chassis_Marker_detectArUco_pick2_trash2 @ np.linalg.inv(self.tf_chassis_markPick_trash2) @ tf_waypoint_diff # 过渡点矩阵
        tf_map_waypoint_pullback_pick2_trash2 = tf_map_chassis_detectArUco_pick2_trash2 @ tf_chassis_Marker_detectArUco_pick2_trash2 @ np.linalg.inv(self.tf_chassis_markPick_trash2) @ tf_waypoint_diff_pullback # 过渡点矩阵
        chassis_waypoint_pick2_trash2_pos = project_to_2d(tf_map_waypoint_pick2_trash2)
        chassis_waypoint_pullback_pick2_trash2_pos = project_to_2d(tf_map_waypoint_pullback_pick2_trash2)

        self.cmd.set_point(self.map_name, "pick2_trash2_waypoint", 1, [chassis_waypoint_pick2_trash2_pos[0], chassis_waypoint_pick2_trash2_pos[1], chassis_waypoint_pick2_trash2_pos[2]], True)
        self.cmd.set_point(self.map_name, "pick2_trash2_waypoint_pullback", 1, [chassis_waypoint_pullback_pick2_trash2_pos[0], chassis_waypoint_pullback_pick2_trash2_pos[1], chassis_waypoint_pullback_pick2_trash2_pos[2]], True)
        self.cmd.set_point(self.map_name, "pick2_trash2", 2, [chassis_pick2_trash2_pos[0], chassis_pick2_trash2_pos[1], chassis_pick2_trash2_pos[2]], True)
        self.cmd.move_point(self.map_name, "pick2_trash2_waypoint", 0) # 移动到pick2_trash2_waypoint
        self.cmd.move_point(self.map_name, "pick2_trash2", 0) # 移动到pick2_trash2

        self.node.get_logger().info("头部相机拍照（二维码id:2）")
        # 拍摄二维码：获取头部相机到mark2的矩阵
        time.sleep(2)
        tf_head_mark_pick2 = self.get_tf_head_trashMarker(2)
        tf_body_handL_pick2 = self.tf_body_head @ tf_head_mark_pick2 @ np.linalg.inv(self.tf_hand_mark_pick2_left) # 计算左手抓取时的姿态
        tf_body_handR_pick2 = self.tf_body_head @ tf_head_mark_pick2 @ np.linalg.inv(self.tf_hand_mark_pick2_right) # 计算右手抓取时的姿态

        # body_handL_pick2：左臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handL_pick2 = getMatrix2Euler(tf_body_handL_pick2, order="XYZ")
        # body_handR_pick2：右臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handR_pick2 = getMatrix2Euler(tf_body_handR_pick2, order="XYZ")
        waypoint_transform_pick2 = [0.0, 0.0, -50.0, 0.0, 0.0, 0.0] # pick2过渡点偏移量
        tf_waypoint_transform_pick2 = getEuler2Matrix(waypoint_transform_pick2, "ZYX")
        tf_body_waypointL_pick2 = tf_body_handL_pick2 @ tf_waypoint_transform_pick2 #  计算左臂过渡点
        tf_body_waypointR_pick2 = tf_body_handR_pick2 @ tf_waypoint_transform_pick2 #  计算右臂过渡点
        waypoint_pick2_l = getMatrix2Euler(tf_body_waypointL_pick2, order="XYZ")
        waypoint_pick2_r = getMatrix2Euler(tf_body_waypointR_pick2, order="XYZ")

        self.cmd.gripper(True, True) #  夹爪打开
        self.cmd.movej(self.captureJ_l_prepick2, self.captureJ_r_prepick2, 0) # 调整抓取前的手臂姿态
        self.cmd.movel(waypoint_pick2_l, waypoint_pick2_r, 0) # 手臂移动到 pick2 预抓取位置waypoint
        self.cmd.movel(body_handL_pick2, body_handR_pick2, 0) # 手臂移动到 pick2 抓取点
        self.cmd.gripper(False, False) # 夹爪闭合

        # 抓着2号垃圾桶后退1米
        self.cmd.move_point(self.map_name, "pick2_trash2_waypoint_pullback", 0) # 从pick2_trash2后退1米到pick2_trash2_waypoint_pullback
        self.cmd.gripper(True, True) #  夹爪打开
        self.cmd.movel(waypoint_pick2_l, waypoint_pick2_r, 0) # 手臂移动到 pick2 预抓取位置waypoint

# --------------------------------------- STEP9 : pick3_trash2 ---------------------------------------
    def pick3_trash2(self):
        self.node.get_logger().info("STEP9 : pick3_trash2")
        self.cmd.movel(self.place3_car_l, self.place3_car_r, 0) # 调整手臂姿态（防止遮挡二维码）
        rob_pose_cur = self.cmd.chassis_info("pose") # 获取底盘当前姿态
        euler_map_chassis = [rob_pose_cur[1], rob_pose_cur[2], 0, 0, 0, math.radians(rob_pose_cur[0])] # 将底盘位置转换成矩阵
        tf_map_chassis = getEuler2Matrix(euler_map_chassis,'XYZ')
        # 获取底盘到markPick的矩阵
        self.node.get_logger().info("头部相机拍照（二维码id:2）")
        # 拍摄二维码：获取底盘到mark2的矩阵
        time.sleep(2)
        tf_chassis_Marker = self.get_tf_chassis_mark(2)
        # 计算最终移动的期望点
        tf_map_markPlace = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPick_trash2)
        chassis_pos = project_to_2d(tf_map_markPlace) # 2D投影
        tf_waypoint_diff = np.eye(4)
        tf_waypoint_diff[0, 3] += 800.0 # 在X方向（平移分量）加上800
        tf_map_waypoint = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPick_trash2) @ tf_waypoint_diff # 过渡点矩阵
        chassis_waypoint_pos = project_to_2d(tf_map_waypoint)
        self.cmd.set_point(self.map_name, "pick3_trash2_waypoint", 1, [chassis_waypoint_pos[0], chassis_waypoint_pos[1], chassis_waypoint_pos[2]], True)
        self.cmd.set_point(self.map_name, "pick3_trash2", 2, [chassis_pos[0], chassis_pos[1], chassis_pos[2]], True)
        self.cmd.move_point(self.map_name, "pick3_trash2_waypoint", 0) # 移动到pick3_trash2_waypoint
        self.cmd.move_point(self.map_name, "pick3_trash2", 0) # 移动到pick3_trash2

        self.node.get_logger().info("顶升机构开始上升")
        self.cmd.set_go(0, 128) # 上升顶升机构
        self.wait_until(1, 0) # 等待顶升机构上升到位 
        self.cmd.set_go(0, 0) # 关闭电机
        self.cmd.movej(self.captureJ_l_pick1, self.captureJ_r_pick1, 0) # 关节运动移动到拍照位

        self.node.get_logger().info("右手相机拍照（二维码id:2）")
        # 拍摄二维码：获取右手相机到mark2的矩阵
        time.sleep(2)
        tf_handR_mark_pick3 = self.get_tf_handR_trashMarker(2)
        tf_body_mark_pick3 = self.tf_body_handR_capture_pick1 @ self.tf_armR_cameraR @ tf_handR_mark_pick3
        # tf_hand_mark_pick1_left 和 tf_hand_mark_pick1_right是固定变换，存放在system.yaml
        tf_body_handL_pick3 = tf_body_mark_pick3 @ np.linalg.inv(self.tf_hand_mark_pick3_left) # 计算左手抓取时的姿态
        tf_body_handR_pick3 = tf_body_mark_pick3 @ np.linalg.inv(self.tf_hand_mark_pick3_right) # 计算右手抓取时的姿态
        # body_handL_pick1：左臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handL_pick3 = getMatrix2Euler(tf_body_handL_pick3, order="XYZ")
        # body_handR_pick1：右臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handR_pick3 = getMatrix2Euler(tf_body_handR_pick3, order="XYZ")
        waypoint_transform_pick3 = [0.0, 0.0, -50.0, 0.0, 0.0, 0.0] # pick3过渡点偏移量
        tf_waypoint_transform_pick3 = getEuler2Matrix(waypoint_transform_pick3, "ZYX")
        tf_body_waypointL_pick3 = tf_body_handL_pick3 @ tf_waypoint_transform_pick3 #  计算左臂过渡点
        tf_body_waypointR_pick3 = tf_body_handR_pick3 @ tf_waypoint_transform_pick3 #  计算右臂过渡点
        waypoint_pick3_l = getMatrix2Euler(tf_body_waypointL_pick3, order="XYZ")
        waypoint_pick3_r = getMatrix2Euler(tf_body_waypointR_pick3, order="XYZ")
        
        self.cmd.gripper(True, True) # 夹爪打开
        self.cmd.movej(self.adjustPoseJ_l_pick1, self.adjustPoseJ_r_pick1, 0) # 调整抓取前的手臂姿态
        self.cmd.movel(waypoint_pick3_l, waypoint_pick3_r, 0) # 手臂移动到 pick3 预抓取位置waypint
        self.cmd.movel(body_handL_pick3, body_handR_pick3, 0) # 手臂移动到 pick3 抓取点
        self.cmd.gripper(False, False) # 夹爪闭合
        self.cmd.movec(self.pick3_l, self.pick2_l, self.pick3_r, self.pick2_r, 0) # 往面前拽垃圾箱

# --------------------------------------- STEP10 : car_to_trash2_place ---------------------------------------
# 底盘从car移动到trash1：搬回trash1
    def car_to_trash2_place(self):
        self.node.get_logger().info("STEP10 : car_to_trash2_place")
        # 底盘移动：car → trash2
        self.cmd.move_point(self.map_name, "pick1_trash2_waypoint", 0) # 移动到pick1_trash2_waypoint
        self.cmd.move_point(self.map_name, "pick1_trash2", 0) # 移动到pick1_trash2
        # place2：把trash放在垃圾箱摆放处（固定轨迹示教，与trash1相同）
        self.cmd.movec(self.place_trash1_l, self.place2_trash1_l, self.place_trash1_r, self.place2_trash1_r, 0)
        self.cmd.gripper(True, True) # 夹爪打开
        self.cmd.movel(self.place2_move_away_l, self.place2_move_away_r, 0) # 挪开机械臂
        self.node.get_logger().info("顶升机构开始下降")
        self.cmd.set_go(0, 64) # 下降顶升机构
        self.wait_until(2, 0) # 等待顶升机构下降到位 
        self.cmd.set_go(0, 0) # 关闭电机
        self.cmd.movel(self.place3_car_l, self.place3_car_r, 0)

# --------------------------------------- STEP11 : pick2_trash1 ---------------------------------------
    def pick2_trash1(self):
        self.node.get_logger().info("STEP11 : pick2_trash1")
        self.cmd.move_point(self.map_name, "place1_trash1_waypoint", 0) # STEP 1 计算得到place_trash1_waypoint
        self.cmd.move_point(self.map_name, "place1_trash1", 0) # STEP 1 计算得到place1_trash1
        rob_pose_detectArUco_pick2_trash1 = self.cmd.chassis_info("pose") # 获取底盘在地图上的位置


        euler_map_chassis_detectArUco_pick2_trash1 = [rob_pose_detectArUco_pick2_trash1[1], rob_pose_detectArUco_pick2_trash1[2], 0, 0, 0, math.radians(rob_pose_detectArUco_pick2_trash1[0])]
        tf_map_chassis_detectArUco_pick2_trash1 = getEuler2Matrix(euler_map_chassis_detectArUco_pick2_trash1,'XYZ')
        # 拍摄二维码：获取底盘到mark1的矩阵
        time.sleep(2)
        tf_chassis_Marker_detectArUco_pick2_trash1 = self.get_tf_chassis_mark(1)
        # 计算最终移动的期望点
        tf_map_chasis_pick2_trash1 = tf_map_chassis_detectArUco_pick2_trash1 @ tf_chassis_Marker_detectArUco_pick2_trash1 @ np.linalg.inv(self.tf_chassis_markPick_trash1)
        # 2D投影
        chassis_pick2_trash1_pos = project_to_2d(tf_map_chasis_pick2_trash1)

        tf_waypoint_diff = np.eye(4)
        tf_waypoint_diff_pullback = np.eye(4)
        tf_waypoint_diff[0, 3] += 800.0 # 在X方向（平移分量）加上0.8米
        tf_waypoint_diff_pullback[0, 3] += 500.0 # 拉着垃圾箱后退0.5米

        tf_map_waypoint_pick2_trash1 = tf_map_chassis_detectArUco_pick2_trash1 @ tf_chassis_Marker_detectArUco_pick2_trash1 @ np.linalg.inv(self.tf_chassis_markPick_trash1) @ tf_waypoint_diff # 过渡点矩阵
        tf_map_waypoint_pullback_pick2_trash1 = tf_map_chassis_detectArUco_pick2_trash1 @ tf_chassis_Marker_detectArUco_pick2_trash1 @ np.linalg.inv(self.tf_chassis_markPick_trash1) @ tf_waypoint_diff_pullback # 过渡点矩阵
        chassis_waypoint_pick2_trash1_pos = project_to_2d(tf_map_waypoint_pick2_trash1)
        chassis_waypoint_pullback_pick2_trash1_pos = project_to_2d(tf_map_waypoint_pullback_pick2_trash1)

        self.cmd.set_point(self.map_name, "pick2_trash1_waypoint", 1, [chassis_waypoint_pick2_trash1_pos[0], chassis_waypoint_pick2_trash1_pos[1], chassis_waypoint_pick2_trash1_pos[2]], True)
        self.cmd.set_point(self.map_name, "pick2_trash1_waypoint_pullback", 1, [chassis_waypoint_pullback_pick2_trash1_pos[0], chassis_waypoint_pullback_pick2_trash1_pos[1], chassis_waypoint_pullback_pick2_trash1_pos[2]], True)
        self.cmd.set_point(self.map_name, "pick2_trash1", 2, [chassis_pick2_trash1_pos[0], chassis_pick2_trash1_pos[1], chassis_pick2_trash1_pos[2]], True)
        self.cmd.move_point(self.map_name, "pick2_trash1_waypoint", 0) # 移动到pick2_trash1_waypoint
        self.cmd.move_point(self.map_name, "pick2_trash1", 0) # 移动到pick2_trash1


        self.node.get_logger().info("头部相机拍照（二维码id:1）")
        # 拍摄二维码：获取头部相机到mark1的矩阵
        time.sleep(2)
        tf_head_mark_pick2 = self.get_tf_head_trashMarker(1)
        tf_body_handL_pick2 = self.tf_body_head @ tf_head_mark_pick2 @ np.linalg.inv(self.tf_hand_mark_pick2_left) # 计算左手抓取时的姿态
        tf_body_handR_pick2 = self.tf_body_head @ tf_head_mark_pick2 @ np.linalg.inv(self.tf_hand_mark_pick2_right) # 计算右手抓取时的姿态

        # body_handL_pick2：左臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handL_pick2 = getMatrix2Euler(tf_body_handL_pick2, order="XYZ")
        # body_handR_pick2：右臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handR_pick2 = getMatrix2Euler(tf_body_handR_pick2, order="XYZ")
        waypoint_transform_pick2 = [0.0, 0.0, -50.0, 0.0, 0.0, 0.0] # pick2过渡点偏移量
        tf_waypoint_transform_pick2 = getEuler2Matrix(waypoint_transform_pick2, "ZYX")
        tf_body_waypointL_pick2 = tf_body_handL_pick2 @ tf_waypoint_transform_pick2 #  计算左臂过渡点
        tf_body_waypointR_pick2 = tf_body_handR_pick2 @ tf_waypoint_transform_pick2 #  计算右臂过渡点
        waypoint_pick2_l = getMatrix2Euler(tf_body_waypointL_pick2, order="XYZ")
        waypoint_pick2_r = getMatrix2Euler(tf_body_waypointR_pick2, order="XYZ")

        self.cmd.gripper(True, True) #  夹爪打开
        self.cmd.movej(self.captureJ_l_prepick2, self.captureJ_r_prepick2, 0) # 调整抓取前的手臂姿态
        self.cmd.movel(waypoint_pick2_l, waypoint_pick2_r, 0) # 手臂移动到 pick2 预抓取位置waypoint
        self.cmd.movel(body_handL_pick2, body_handR_pick2, 0) # 手臂移动到 pick2 抓取点
        self.cmd.gripper(False, False) # 夹爪闭合

        # 抓着1号垃圾桶后退1米
        self.cmd.move_point(self.map_name, "pick2_trash1_waypoint_pullback", 0) # 从pick2_trash1后退1米到pick2_trash1_waypoint_pullback
        self.cmd.gripper(True, True) #  夹爪打开
        self.cmd.movel(waypoint_pick2_l, waypoint_pick2_r, 0) # 挪开手臂，手臂移动到 pick2 预抓取位置waypoint

# --------------------------------------- STEP12 : pick3_trash1 ---------------------------------------
    def pick3_trash1(self):
        self.node.get_logger().info("STEP12 : pick3_trash1")
        self.cmd.movel(self.place3_car_l, self.place3_car_r, 0) # 调整手臂姿态（防止遮挡二维码）
        rob_pose_cur = self.cmd.chassis_info("pose") # 获取底盘当前姿态
        euler_map_chassis = [rob_pose_cur[1], rob_pose_cur[2], 0, 0, 0, math.radians(rob_pose_cur[0])] # 将底盘位置转换成矩阵
        tf_map_chassis = getEuler2Matrix(euler_map_chassis,'XYZ')
        # 获取底盘到markPick的矩阵
        self.node.get_logger().info("头部相机拍照（二维码id:1）")
        # 拍摄二维码：获取底盘到mark1的矩阵
        time.sleep(2)
        tf_chassis_Marker = self.get_tf_chassis_mark(1)
        # 计算最终移动的期望点
        tf_map_markPlace = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPick_trash1)
        chassis_pos = project_to_2d(tf_map_markPlace) # 2D投影
        tf_waypoint_diff = np.eye(4)
        tf_waypoint_diff[0, 3] += 800.0 # 在X方向（平移分量）加上800
        tf_map_waypoint = tf_map_chassis @ tf_chassis_Marker @ np.linalg.inv(self.tf_chassis_markPick_trash1) @ tf_waypoint_diff # 过渡点矩阵
        chassis_waypoint_pos = project_to_2d(tf_map_waypoint)
        self.cmd.set_point(self.map_name, "pick3_trash1_waypoint", 1, [chassis_waypoint_pos[0], chassis_waypoint_pos[1], chassis_waypoint_pos[2]], True)
        self.cmd.set_point(self.map_name, "pick3_trash1", 2, [chassis_pos[0], chassis_pos[1], chassis_pos[2]], True)
        self.cmd.move_point(self.map_name, "pick3_trash1_waypoint", 0) # 移动到pick3_trash1_waypoint
        self.cmd.move_point(self.map_name, "pick3_trash1", 0) # 移动到pick3_trash1

        self.node.get_logger().info("顶升机构开始上升")
        self.cmd.set_go(0, 128) # 上升顶升机构
        self.wait_until(1, 0) # 等待顶升机构上升到位 
        self.cmd.set_go(0, 0) # 关闭电机
        self.cmd.movej(self.captureJ_l_pick1, self.captureJ_r_pick1, 0) # 关节运动移动到拍照位

        self.node.get_logger().info("右手相机拍照（二维码id:1）")
        # 拍摄二维码：获取右手相机到mark1的矩阵
        time.sleep(2)
        tf_handR_mark_pick3 = self.get_tf_handR_trashMarker(1)
        tf_body_mark_pick3 = self.tf_body_handR_capture_pick1 @ self.tf_armR_cameraR @ tf_handR_mark_pick3
        # tf_hand_mark_pick1_left 和 tf_hand_mark_pick1_right是固定变换，存放在system.yaml
        tf_body_handL_pick3 = tf_body_mark_pick3 @ np.linalg.inv(self.tf_hand_mark_pick3_left) # 计算左手抓取时的姿态
        tf_body_handR_pick3 = tf_body_mark_pick3 @ np.linalg.inv(self.tf_hand_mark_pick3_right) # 计算右手抓取时的姿态
        # body_handL_pick1：左臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handL_pick3 = getMatrix2Euler(tf_body_handL_pick3, order="XYZ")
        # body_handR_pick1：右臂位姿（body坐标系下），格式 [x, y, z, rx, ry, rz]
        body_handR_pick3 = getMatrix2Euler(tf_body_handR_pick3, order="XYZ")
        waypoint_transform_pick3 = [0.0, 0.0, -50.0, 0.0, 0.0, 0.0] # pick3过渡点偏移量
        tf_waypoint_transform_pick3 = getEuler2Matrix(waypoint_transform_pick3, "ZYX")
        tf_body_waypointL_pick3 = tf_body_handL_pick3 @ tf_waypoint_transform_pick3 #  计算左臂过渡点
        tf_body_waypointR_pick3 = tf_body_handR_pick3 @ tf_waypoint_transform_pick3 #  计算右臂过渡点
        waypoint_pick3_l = getMatrix2Euler(tf_body_waypointL_pick3, order="XYZ")
        waypoint_pick3_r = getMatrix2Euler(tf_body_waypointR_pick3, order="XYZ")
        
        self.cmd.gripper(True, True) # 夹爪打开
        self.cmd.movej(self.adjustPoseJ_l_pick1, self.adjustPoseJ_r_pick1, 0) # 调整抓取前的手臂姿态
        self.cmd.movel(waypoint_pick3_l, waypoint_pick3_r, 0) # 手臂移动到 pick3 预抓取位置waypint
        self.cmd.movel(body_handL_pick3, body_handR_pick3, 0) # 手臂移动到 pick3 抓取点
        self.cmd.gripper(False, False) # 夹爪闭合
        self.cmd.movec(self.pick3_l, self.pick2_l, self.pick3_r, self.pick2_r, 0) # 往面前拽垃圾箱

# --------------------------------------- STEP13 : car_to_trash1_place ---------------------------------------
# 底盘从car移动到trash1：搬回trash1
    def car_to_trash1_place(self):
        self.node.get_logger().info("STEP13 : car_to_trash1_place")
        # 底盘移动：car → trash1
        self.cmd.move_point(self.map_name, "pick1_trash1_waypoint", 0)
        self.cmd.move_point(self.map_name, "pick1_trash1", 0)
        # place2：把trash放在垃圾箱摆放处（固定轨迹示教，与trash1相同）
        self.cmd.movec(self.place_trash1_l, self.place2_trash1_l, self.place_trash1_r, self.place2_trash1_r, 0) # 固定轨迹示教
        #  夹爪打开
        self.cmd.gripper(True, True)
        # 挪开机械臂
        self.cmd.movel(self.place2_move_away_l, self.place2_move_away_r, 0)

        self.node.get_logger().info("顶升机构开始下降")
        self.cmd.set_go(0, 64) # 下降顶升机构
        self.wait_until(2, 0) # 等待顶升机构下降到位 
        self.cmd.set_go(0, 0) # 关闭电机

        self.cmd.movel(self.place3_car_l, self.place3_car_r, 0) #  挪开手臂 防止遮挡视野

# --------------------------------------- STEP14 : trash1_to_home ---------------------------------------
# 底盘从car移动到trash1：搬回trash1
    def trash1_to_home(self):
        self.node.get_logger().info("STEP14 : trash1_to_home")
        # 底盘移动：home → trash1
        self.cmd.move_point(self.map_name, "pick1_trash1_waypoint", 0) # 移动到pick1_waypoint
        self.cmd.move_task(self.map_name, "trash1_home", 0)
        self.cmd.movej(self.p1_l, self.p1_r, 0) # 初始手臂姿态


    def run(self):
        self.node.get_logger().info("[Task] 执行 'qiaoyin' 任务...")
        self.cmd.arm_enable(True) # 机械臂使能
        self.cmd.set_speed( self.vel_cart, self.acc_cart, self.vel_joint, self.acc_joint) # 设置机械臂速度

        self.node.get_logger().info("qiaoyin task started: 开始单次任务执行")
        self.node.get_logger().info("reset: 重置机械臂与顶升机构状态")

        # 1. 移动到初始手臂姿态
        self.cmd.movej(self.p1_l, self.p1_r, 0)
        
        # 2. 下降顶升机构
        self.node.get_logger().info("顶升机构开始下降")
        self.cmd.set_go(0, 64) # 下降顶升机构
        self.wait_until(2, 0) # 等待顶升机构下降到位 
        self.cmd.set_go(0, 0) # 关闭电机

        # 3. 执行任务
        self.home_to_car()
        self.car_to_trash1_pick()
        self.pick1_trash1()
        self.trash1_to_car_place()
        self.car_to_trash2_pick()
        self.pick1_trash2()
        self.trash2_to_car_place()
        self.pick2_trash2()
        self.pick3_trash2()
        self.car_to_trash2_place()
        self.pick2_trash1()
        self.pick3_trash1()
        self.car_to_trash1_place()
        self.trash1_to_home()

        # 4. 任务执行完毕
        self.node.get_logger().info("[Task] 'qiaoyin' 任务单次执行完成")
