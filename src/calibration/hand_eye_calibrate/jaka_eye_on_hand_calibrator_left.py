# Date:25/07/15
"""
Jaka 左臂
手眼标定脚本（眼在手上）
功能：按 'c' 键保存数据并在样本 ≥3 时执行标定，按'q' 键退出。
标定结果按组保存为4x4矩阵的JSON文件。
"""

import os
import rclpy
import cv2
import numpy as np
import math
import json
from rclpy.node import Node
from sensor_msgs.msg import Image
from arm_common.msg import ArmInfo
from cv_bridge import CvBridge

np.set_printoptions(precision=10, suppress=True)
# ------------- 保存路径到指定目录 ------------- #
BASE_SAVE_PATH = "/home/user/q_wheel/src/calibration/data_jaka_left/"  # 根目录,根据实际进行修改
CALIB_IMAGES_PATH = os.path.join(BASE_SAVE_PATH, "calib_images")  # 图像保存路径
POSES_FILE_PATH = os.path.join(BASE_SAVE_PATH, "poses.json")       # 位姿保存路径
# CAMERA_INTRINSICS_PATH = os.path.join(BASE_SAVE_PATH, "camera_intrinsics.json")  # 相机内参
CALIBRATION_RESULTS_PATH = os.path.join(BASE_SAVE_PATH, "calibration_results.json")  # 标定结果路径
os.makedirs(CALIB_IMAGES_PATH, exist_ok=True)
# 确保JSON文件存在并初始化为空列表
for path in [POSES_FILE_PATH, CALIBRATION_RESULTS_PATH]:
    if not os.path.exists(path):
        with open(path, 'w') as f:
            json.dump([], f)

# 棋盘参数
XX = 11       # 内角点行数
YY = 8       # 内角点列数
L  = 0.03    # 格子尺寸(m)


def euler_angles_to_rotation_matrix(rx, ry, rz):
    """欧拉角转旋转矩阵（Z–Y–X）"""
    Rx = np.array([[1, 0, 0],
                   [0, np.cos(rx), -np.sin(rx)],
                   [0, np.sin(rx),  np.cos(rx)]])
    Ry = np.array([[ np.cos(ry), 0, np.sin(ry)],
                   [0,           1,          0],
                   [-np.sin(ry), 0, np.cos(ry)]])
    Rz = np.array([[np.cos(rz), -np.sin(rz), 0],
                   [np.sin(rz),  np.cos(rz), 0],
                   [0,           0,          1]])
    return Rz @ Ry @ Rx


def pose_to_homogeneous_matrix(pose):
    """位姿列表 [x,y,z,rx,ry,rz] → (R, t)"""
    x, y, z, rx, ry, rz = pose
    R = euler_angles_to_rotation_matrix(rx, ry, rz)
    t = np.array([x, y, z], dtype=float).reshape(3, 1)
    return R, t

class OnlineHandEyeCalibrator(Node):
    def __init__(self):
        super().__init__('online_hand_eye_calibrator')

        self.bridge = CvBridge()
        self.current_image = None
        self.current_pose = None       # [x(mm),y(mm),z(mm),rx(deg),ry(deg),rz(deg)]
        self.sample_count = 0          # 已保存的样本数（从1开始计数）
        self.detected_corners = None   # 存储当前检测到的角点

        # —— 订阅相机图像 —— #
        self.create_subscription(
            Image,
            '/camera/camera/color/image_rect_raw',  # D405
            # '/camera/camera/color/image_raw',  # D435
            self.image_callback,
            10)

        # —— 订阅机械臂关节信息 —— #
        self.create_subscription(
            ArmInfo,
            '/arm/get_info',
            self.arm_callback,
            10)

        self.get_logger().info("手眼标定-左手-节点启动")
        self.get_logger().info("按 'c' 保存图像并标定，'q' 退出")

    def image_callback(self, msg):
        """显示实时图像并响应按键"""
        self.current_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        display = self.current_image.copy()
        # 检测棋盘格角点
        gray = cv2.cvtColor(display, cv2.COLOR_BGR2GRAY)
        ret, corners = cv2.findChessboardCorners(gray, (XX, YY), None)
        # 如果检测到角点，进行亚像素优化并存储
        if ret:
            criteria = (cv2.TERM_CRITERIA_MAX_ITER | cv2.TERM_CRITERIA_EPS, 30, 0.001)
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            self.detected_corners = corners2

            # 在图像上绘制检测到的角点
            cv2.drawChessboardCorners(display, (XX, YY), corners2, ret)
            self.get_logger().debug(f"{len(corners2)} corner points")
        else:
            self.detected_corners = None
            self.get_logger().debug("No corner point")

        cv2.putText(display, f'Saved Samples: {self.sample_count}', (20, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0,255,0), 2)
        cv2.putText(display, "'c': Save/Calibrate | 'q': Quit", (20, 80),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255,255,0), 2)

        # 显示角点检测状态
        if self.detected_corners is not None:
            cv2.putText(display, f"{len(corners2)} corner points", (20, 120),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,255,0), 2)
        else:
            cv2.putText(display, "No corner point", (20, 120),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0,0,255), 2)

        cv2.imshow("Live Camera", display)
        key = cv2.waitKey(1)

        if key == ord('c'):
            self.handle_c_key()
        elif key == ord('q'):
            rclpy.shutdown()

    def handle_c_key(self):
        """保存数据并在样本≥3时执行标定"""
        if self.current_image is None or self.current_pose is None:
            self.get_logger().warn("数据不完整，无法保存样本")
            return

        if self.detected_corners is None:
            self.get_logger().warn("未检测到棋盘格角点，无法保存样本")
            return

        self.save_sample()

        if self.sample_count >= 3:
            self.perform_calibration()

    def arm_callback(self, msg: ArmInfo):
        """提取pose_left作为末端位姿"""
        if not hasattr(msg, 'pose_left') or len(msg.pose_left) != 6:
            self.get_logger().warn("未找到有效的pose_left或格式不正确，跳过")
            return

        # pose_left格式: [x(mm), y(mm), z(mm), rx(rad), ry(rad), rz(rad)]
        self.current_pose = msg.pose_left.copy()
        self.get_logger().debug(f"获取到左臂末端位姿: {[round(p, 4) for p in self.current_pose]}")

    def save_sample(self):
        """保存当前图像和位姿"""
        img_name = f"{self.sample_count+1:02d}_Color.png"
        img_path = os.path.join(CALIB_IMAGES_PATH, img_name)
        cv2.imwrite(img_path, self.current_image)
        self.get_logger().info(f"已保存图像: {img_path}")

        pose_data = {
            "image_name": img_name,
            "pose": self.current_pose.tolist()
        }

        with open(POSES_FILE_PATH, 'r+') as f:
            try:
                data = json.load(f)
            except json.JSONDecodeError:
                data = []
            data.append(pose_data)
            f.seek(0)
            json.dump(data, f, indent=4)

        self.get_logger().info(f"已保存位姿: {self.current_pose}")
        self.sample_count += 1
        self.get_logger().info(f"总样本数: {self.sample_count}")

    def perform_calibration(self):
        """执行相机标定和手眼标定计算，并保存4x4矩阵结果"""
        self.get_logger().info(f"++++++++++开始处理第{self.sample_count}组数据++++++++++++++")

        # 相机标定参数
        criteria = (cv2.TERM_CRITERIA_MAX_ITER | cv2.TERM_CRITERIA_EPS, 30, 0.001)
        objp = np.zeros((XX * YY, 3), np.float32)
        objp[:, :2] = np.mgrid[0:XX, 0:YY].T.reshape(-1, 2) * L  # 世界坐标系下的棋盘格点（Z=0）

        obj_points = []  # 存储3D点（世界坐标系）
        img_points = []  # 存储2D点（图像坐标系）

        # 读取并处理所有保存的图像，提取角点
        image_list = sorted(
            [f for f in os.listdir(CALIB_IMAGES_PATH) if f.endswith('_Color.png')],
            key=lambda x: int(x.split('_')[0])  # 按文件名数字排序（与位姿顺序一致）
        )

        for i, image_name in enumerate(image_list):
            image_path = os.path.join(CALIB_IMAGES_PATH, image_name)
            img = cv2.imread(image_path)
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)

            ret, corners = cv2.findChessboardCorners(gray, (XX, YY), None)

            if ret:
                corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
                obj_points.append(objp)
                img_points.append(corners2)
            else:
                self.get_logger().error(f"未在图片 {image_name} 中找到棋盘格角点，终止标定")
                return

        # 相机内参标定
        ret, mtx, dist, _, _ = cv2.calibrateCamera(obj_points, img_points, gray.shape[::-1], None, None)
        if not ret:
            self.get_logger().error("相机标定失败")
            return

        # 计算棋盘格在相机坐标系下的位姿
        rvecs_cam = []
        tvecs_cam = []
        for corners2 in img_points:
            ret, rvec, tvec = cv2.solvePnP(objp, corners2, mtx, dist)
            if not ret:
                self.get_logger().error("solvePnP失败，无法获取棋盘格位姿")
                return
            rvecs_cam.append(rvec)
            tvecs_cam.append(tvec)

        # 读取机械臂位姿数据
        R_arm, t_arm = self.load_arm_poses()
        if not R_arm:
            return

        # 执行手眼标定
        try:
            R_cam2gripper, t_cam2gripper = cv2.calibrateHandEye(
                R_arm, t_arm, rvecs_cam, tvecs_cam, method=cv2.CALIB_HAND_EYE_TSAI
            )
        except Exception as e:
            self.get_logger().error(f"手眼标定失败: {str(e)}")
            return

        # 构建4x4齐次变换矩阵（相机→机械臂末端）
        homogeneous_matrix = np.eye(4)
        homogeneous_matrix[:3, :3] = R_cam2gripper
        homogeneous_matrix[:3, 3] = t_cam2gripper.flatten()

        # 保存标定结果（group从1开始计数）
        group_number = self.sample_count - 2  # 第3次保存时group=1，第4次group=2，依此类推
        result_entry = {
            "group": group_number,
            "hand_eye_result": homogeneous_matrix.tolist()  # 4x4矩阵列表
        }

        # # ------------- 保存相机内参 ------------- #
        # camera_params_path = os.path.join(BASE_SAVE_PATH, "camera_intrinsics.json")
        # camera_params = {
        #     "group": group_number,
        #     "image_size": (gray.shape[1], gray.shape[0]),  # (width, height)
        #     "intrinsic_matrix": mtx.tolist(),  # 相机内参矩阵
        #     "distortion_coefficients": dist.tolist(),  # 畸变系数
        #     "calibration_error": ret  # 标定误差
        # }

        # with open(camera_params_path, 'w', encoding='utf-8') as f:
        #     json.dump(camera_params, f, indent=4)

        # self.get_logger().info(f"相机内参已保存至: {camera_params_path}")

        # ------------- 优化JSON排版 ------------- #
        try:
            with open(CALIBRATION_RESULTS_PATH, 'r', encoding='utf-8') as f:
                existing_results = json.load(f)
        except (json.JSONDecodeError, FileNotFoundError):
            existing_results = []

        existing_results.append(result_entry)

        # 以自定义格式重新写入文件
        with open(CALIBRATION_RESULTS_PATH, 'w', encoding='utf-8') as f:
            f.write('[\n')
            for idx, entry in enumerate(existing_results):
                group = entry['group']
                matrix = entry['hand_eye_result']
                f.write('    {\n')
                f.write(f'        "group": {group},\n')
                f.write('        "hand_eye_result":\n')
                f.write('        [\n')
                for i, row in enumerate(matrix):
                    # 将行元素拼成字符串，中间以逗号和空格分隔
                    row_str = ', '.join([str(v) for v in row])
                    comma = ',' if i < len(matrix) - 1 else ''
                    f.write(f'            [{row_str}]{comma}\n')
                f.write('        ]\n')
                f.write('    }')
                if idx < len(existing_results) - 1:
                    f.write(',\n')
                else:
                    f.write('\n')
            f.write(']\n')

        self.get_logger().info(f"++++++++++第{group_number}组标定完成++++++++++++++")
        self.get_logger().info("相机→机械臂末端齐次变换矩阵:\n" + str(homogeneous_matrix))
        self.get_logger().info(f"相机内参矩阵:\n{mtx}")
        self.get_logger().info(f"畸变系数:\n{dist}")
        self.get_logger().info(f"结果已保存至: {CALIBRATION_RESULTS_PATH}")

    def load_arm_poses(self):
        """加载机械臂位姿并转换为齐次矩阵列表"""
        try:
            with open(POSES_FILE_PATH, 'r') as f:
                poses = json.load(f)
                if len(poses) != self.sample_count:
                    self.get_logger().error(f"位姿数量({len(poses)})与样本数({self.sample_count})不匹配")
                    return [], []

                R_list = []
                t_list = []
                for pose_entry in poses:
                    pose = pose_entry["pose"]
                    # 单位转换：毫米→米，角度→弧度
                    x, y, z = [p / 1000.0 for p in pose[:3]]  # mm->m
                    rx, ry, rz = pose[3:]  # 使用弧度值
                    R, t = pose_to_homogeneous_matrix([x, y, z, rx, ry, rz])
                    R_list.append(R)
                    t_list.append(t)
                return R_list, t_list
        except Exception as e:
            self.get_logger().error(f"加载位姿数据失败: {str(e)}")
            return [], []

def main(args=None):
    rclpy.init(args=args)
    node = OnlineHandEyeCalibrator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("用户中断，退出节点")
    finally:
        node.destroy_node()
        rclpy.shutdown()
        cv2.destroyAllWindows()

if __name__ == '__main__':
    main()