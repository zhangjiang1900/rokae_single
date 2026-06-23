# Rokae AR5 单臂 · 眼在手上(eye-in-hand)手眼标定
# 基于 q_wheel 的 jaka_eye_on_hand_calibrator_left.py 适配到 Rokae。
#
# 与 JAKA 版的差异（已适配）:
#   1) 机械臂位姿来源仍是 /arm/get_info (arm_common/ArmInfo) 的 pose_left，但 Rokae 的
#      pose_left = [x_mm, y_mm, z_mm, rx_DEG, ry_DEG, rz_DEG]  (见 rokae_ar5_07.cpp getMotorActual:
#      trans*1000 -> mm, rad2deg(rpy) -> 度)。JAKA 版把角度当弧度，这里改成 度->弧度。
#      xyz 仍是 mm，所以 /1000 -> m 不变。欧拉角是“静态 xyz” = Rz·Ry·Rx，与本脚本一致。
#   2) 单臂，只用 pose_left；相机用 D405 (/camera/camera/color/image_rect_raw)。
#   3) 保存路径指向 rokae_single。
#
# 前提:
#   - D405 刚性固定在机械臂法兰/末端上(随臂运动) —— 这才是 eye-in-hand。若 D405 是固定俯视的，
#     应改用 eye-to-hand 脚本。
#   - 标定板静止放在工作区内。棋盘格 内角点 11x8、格子 30mm —— 必须与实物一致(否则结果全错)。
#
# 用法: 移动机械臂到多个能看全棋盘的位姿，每个位姿按 'c' 采样并(>=3 张后)标定，'q' 退出。

import os
import math
import json
import time
from collections import deque

import rclpy
import cv2
import numpy as np
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, CompressedImage
from arm_common.msg import ArmInfo
from cv_bridge import CvBridge

np.set_printoptions(precision=10, suppress=True)

# ------------- 保存路径 ------------- #
BASE_SAVE_PATH = "/home/zj/rokae_single/src/calibration/data_rokae_head/"
CALIB_IMAGES_PATH = os.path.join(BASE_SAVE_PATH, "calib_images")
POSES_FILE_PATH = os.path.join(BASE_SAVE_PATH, "poses.json")
CALIBRATION_RESULTS_PATH = os.path.join(BASE_SAVE_PATH, "calibration_results.json")
os.makedirs(CALIB_IMAGES_PATH, exist_ok=True)
for path in [POSES_FILE_PATH, CALIBRATION_RESULTS_PATH]:
    if not os.path.exists(path):
        with open(path, 'w') as f:
            json.dump([], f)

# ------------- 话题 ------------- #
# 本机没装 realsense2_camera ROS 驱动;D405 由 sampler 的相机节点(rs_camera_node)以
# 压缩图(JPEG)发布在 /head/color/image_raw/compressed,QoS=BEST_EFFORT。直接订阅它即可。
CAMERA_TOPIC = '/head/color/image_raw/compressed'      # D405 head, sensor_msgs/CompressedImage
CAMERA_COMPRESSED = True                               # True=CompressedImage(默认); False=原始 Image
ARM_INFO_TOPIC = '/arm/get_info'                       # arm_common/ArmInfo, 用 pose_left

# ------------- 棋盘参数(必须与实物一致) ------------- #
# 实物标定板型号 Q12-200-15 = 12x9 方格、板 200mm、格子 15mm。
# 12x9 方格 -> 内角点 (12-1)x(9-1) = 11x8;格子 15mm = 0.015m。
# 若 findChessboardCorners 检测不到,把 (XX,YY) 对调成 (8,11) 再试(取决于板在画面里的朝向)。
XX = 11       # 内角点列数(=长边方格数12-1)
YY = 8        # 内角点行数(=短边方格数9-1)
L = 0.015     # 格子边长(m), Q12-200-15 = 15mm

# ------------- 采样护栏阈值(决定红绿灯 + 是否允许按 c 保存) ------------- #
STATIC_WINDOW_SEC = 0.5    # 用最近这段时间的关节历史判断"是否停稳"
STATIC_JOINT_DEG = 0.05    # 窗口内任一关节变化 < 此值 -> STATIC 绿(防运动模糊/位姿不一致)
ARM_FRESH_SEC = 0.3        # /arm/get_info 距今 < 此值才算"在线"
SHARP_MIN = 80.0           # 图像清晰度(Laplacian 方差)> 此值 -> SHARP 绿(板要对焦清楚)
FILL_MIN_FRAC = 0.08       # 棋盘外接框面积 / 整图 > 此比例 -> FILL 绿(板别太小)
ALLOW_FORCE_SAVE = False   # True: 按 'f' 可无视红灯强制保存(标记 valid=false, 计算时不用)
RESET_ON_START = False      # True: 每次启动把上一轮数据归档到 backup_<时间>/ 再从空开始(重新标定)
                           #       想接着上一轮继续采就设 False
# ------------- 标定自检/离群剔除 ------------- #
OUTLIER_REJECT_MM = 10.0   # 某样本"板在基座系"偏离中位数 > max(此值, 3×中位偏差) -> 判离群, 自动不参与手眼
PASS_TRANS_STD_MM = 3.0    # 平移自洽 std(3D) < 此 -> 合格
PASS_REPROJ_PX = 1.0       # 相机重投影 < 此 -> 合格


def euler_angles_to_rotation_matrix(rx, ry, rz):
    """静态(extrinsic) xyz 欧拉角 -> 旋转矩阵, R = Rz·Ry·Rx (与 Rokae getMotorActual 一致)。"""
    Rx = np.array([[1, 0, 0],
                   [0, np.cos(rx), -np.sin(rx)],
                   [0, np.sin(rx),  np.cos(rx)]])
    Ry = np.array([[np.cos(ry), 0, np.sin(ry)],
                   [0,          1,          0],
                   [-np.sin(ry), 0, np.cos(ry)]])
    Rz = np.array([[np.cos(rz), -np.sin(rz), 0],
                   [np.sin(rz),  np.cos(rz), 0],
                   [0,           0,          1]])
    return Rz @ Ry @ Rx


def pose_to_homogeneous_matrix(pose):
    x, y, z, rx, ry, rz = pose
    R = euler_angles_to_rotation_matrix(rx, ry, rz)
    t = np.array([x, y, z], dtype=float).reshape(3, 1)
    return R, t


class RokaeEyeOnHandCalibrator(Node):
    def __init__(self):
        super().__init__('rokae_eye_on_hand_calibrator')

        self.bridge = CvBridge()
        self.current_image = None
        self.current_pose = None       # [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]  (Rokae pose_left)
        self.sample_count = 0
        self.detected_corners = None
        # 关节历史(度) 用于判断"停稳",以及位姿/图像新鲜度
        self.joint_hist = deque()      # (t, joints_deg np(7))
        self.last_arm_t = 0.0
        self.last_status = {}          # name -> (ok, detail)

        # 相机发布是 BEST_EFFORT,订阅必须匹配,否则一帧都收不到
        cam_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST, depth=2)
        cam_type = CompressedImage if CAMERA_COMPRESSED else Image
        self.create_subscription(cam_type, CAMERA_TOPIC, self.image_callback, cam_qos)
        self.create_subscription(ArmInfo, ARM_INFO_TOPIC, self.arm_callback, 10)

        self.get_logger().info("Rokae 眼在手上(eye-in-hand)手眼标定节点启动")
        self.get_logger().info(f"相机: {CAMERA_TOPIC}  机械臂: {ARM_INFO_TOPIC}")
        self.get_logger().info("全部灯绿了再按 'c' 采样; 'r' 重算+自检; 'q' 退出" +
                               ("; 'f' 强制保存" if ALLOW_FORCE_SAVE else ""))

    # ---- 关节稳定性: 最近 STATIC_WINDOW_SEC 内任一关节的极差(度) ----
    def _joint_range_deg(self):
        now = time.monotonic()
        hist = [j for (t, j) in self.joint_hist if now - t <= STATIC_WINDOW_SEC]
        if len(hist) < 3:
            return None  # 历史不够,无法判断
        arr = np.array(hist)
        return float(np.max(arr.max(0) - arr.min(0)))

    # ---- 汇总所有红绿灯状态: name -> (ok, detail) ----
    def compute_status(self):
        # 注意: cv2.putText 不支持中文, HUD 文字一律用 ASCII。中文只在终端日志。
        now = time.monotonic()
        st = {}
        st["CAM"] = (self.current_image is not None,
                     "ok" if self.current_image is not None else "no-img")
        arm_fresh = (now - self.last_arm_t) < ARM_FRESH_SEC and self.current_pose is not None
        st["ARM"] = (arm_fresh, "online" if arm_fresh else "no-topic")
        npts = 0 if self.detected_corners is None else len(self.detected_corners)
        st["CORNERS"] = (self.detected_corners is not None, f"{npts}/{XX*YY}")
        jr = self._joint_range_deg()
        static_ok = (jr is not None) and (jr < STATIC_JOINT_DEG)
        st["STATIC"] = (static_ok, "wait-hist" if jr is None else f"d{jr:.3f}deg")
        sharp = getattr(self, "_last_sharp", 0.0)
        st["SHARP"] = (sharp > SHARP_MIN, f"{sharp:.0f}>{SHARP_MIN:.0f}")
        fill = getattr(self, "_last_fill", 0.0)
        st["FILL"] = (fill > FILL_MIN_FRAC, f"{fill*100:.0f}%>{FILL_MIN_FRAC*100:.0f}%")
        self.last_status = st
        return st

    # 是否满足保存条件(硬性: 这几盏必须绿)
    @staticmethod
    def _ready(st):
        hard = ["CAM", "ARM", "CORNERS", "STATIC", "SHARP", "FILL"]
        return all(st[k][0] for k in hard), [k for k in hard if not st[k][0]]

    def _draw_hud(self, display, st, ready):
        cv2.putText(display, f'Saved: {self.sample_count}', (15, 35),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.0, (0, 255, 0), 2)
        y = 70
        for name, (ok, detail) in st.items():
            col = (0, 220, 0) if ok else (0, 0, 255)
            cv2.circle(display, (25, y - 6), 8, col, -1)
            cv2.putText(display, f"{name}: {detail}", (42, y),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.6, col, 2)
            y += 30
        if ready:
            cv2.putText(display, "READY - press 'c'", (15, y + 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 220, 0), 2)
        else:
            cv2.putText(display, "WAIT (red above)", (15, y + 10),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.9, (0, 0, 255), 2)

    def image_callback(self, msg):
        if CAMERA_COMPRESSED:
            self.current_image = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_COLOR)
        else:
            self.current_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        if self.current_image is None:
            return
        display = self.current_image.copy()
        gray = cv2.cvtColor(display, cv2.COLOR_BGR2GRAY)

        # 清晰度(Laplacian 方差): 越大越锐, 模糊会骤降
        self._last_sharp = float(cv2.Laplacian(gray, cv2.CV_64F).var())

        ret, corners = cv2.findChessboardCorners(gray, (XX, YY), None)
        if ret:
            criteria = (cv2.TERM_CRITERIA_MAX_ITER | cv2.TERM_CRITERIA_EPS, 30, 0.001)
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            self.detected_corners = corners2
            cv2.drawChessboardCorners(display, (XX, YY), corners2, ret)
            # 棋盘外接框面积占比
            _, _, w, h = cv2.boundingRect(corners2.astype(np.float32))
            self._last_fill = (w * h) / float(gray.shape[0] * gray.shape[1])
        else:
            self.detected_corners = None
            self._last_fill = 0.0

        st = self.compute_status()
        ready, _ = self._ready(st)
        self._draw_hud(display, st, ready)

        cv2.imshow("Live Camera", display)
        key = cv2.waitKey(1)
        if key == ord('c'):
            self.handle_c_key(force=False)
        elif key == ord('r'):                 # 不采新样本, 仅用现有 valid 样本重算+打印自检
            self.perform_calibration()
        elif key == ord('f') and ALLOW_FORCE_SAVE:
            self.handle_c_key(force=True)
        elif key == ord('q'):
            rclpy.shutdown()

    def handle_c_key(self, force=False):
        st = self.compute_status()
        ready, bad = self._ready(st)
        if not ready and not force:
            self.get_logger().warn(f"未满足条件, 拒绝保存。红灯: {', '.join(bad)}")
            return
        if force and not ready:
            self.get_logger().warn(f"强制保存(无视红灯 {','.join(bad)}) — 标记 valid=false, 计算时不用")
        # 全绿 -> valid=true; 强制保存红灯 -> valid=false(不参与计算)
        self.save_sample(valid=ready, bad=bad)
        if ready:                        # 只有又添了一个有效样本才重算
            self.perform_calibration()

    def arm_callback(self, msg: ArmInfo):
        if not hasattr(msg, 'pose_left') or len(msg.pose_left) != 6:
            return
        # Rokae pose_left = [x_mm, y_mm, z_mm, rx_deg, ry_deg, rz_deg]
        self.current_pose = list(msg.pose_left)
        self.last_arm_t = time.monotonic()
        # 关节(rad)->度, 入历史用于"停稳"判断
        if hasattr(msg, 'joints_left') and len(msg.joints_left) >= 7:
            jd = np.degrees(np.array(msg.joints_left[:7], dtype=float))
            self.joint_hist.append((self.last_arm_t, jd))
            cutoff = self.last_arm_t - 2 * STATIC_WINDOW_SEC
            while self.joint_hist and self.joint_hist[0][0] < cutoff:
                self.joint_hist.popleft()

    def save_sample(self, valid=True, bad=None):
        img_name = f"{self.sample_count + 1:02d}_Color.png"
        img_path = os.path.join(CALIB_IMAGES_PATH, img_name)
        cv2.imwrite(img_path, self.current_image)

        entry = {"image_name": img_name, "pose": list(self.current_pose),
                 "valid": bool(valid), "bad": list(bad or [])}
        with open(POSES_FILE_PATH, 'r+') as f:
            try:
                data = json.load(f)
            except json.JSONDecodeError:
                data = []
            data.append(entry)
            f.seek(0)
            f.truncate()
            json.dump(data, f, indent=4)

        self.sample_count += 1
        tag = "valid" if valid else f"INVALID({','.join(bad or [])})"
        self.get_logger().info(f"已保存样本 {self.sample_count} [{tag}]: {img_path}")

    def perform_calibration(self):
        criteria = (cv2.TERM_CRITERIA_MAX_ITER | cv2.TERM_CRITERIA_EPS, 30, 0.001)
        objp = np.zeros((XX * YY, 3), np.float32)
        objp[:, :2] = np.mgrid[0:XX, 0:YY].T.reshape(-1, 2) * L

        with open(POSES_FILE_PATH) as f:
            poses = json.load(f)
        valid = [e for e in poses if e.get("valid", True)]   # 只用 valid 的样本
        if len(valid) < 3:
            self.get_logger().warn(f"有效(valid)样本不足 {len(valid)}<3, 跳过标定")
            return

        names, obj_pts, img_pts, M_pose = [], [], [], []   # M_pose = T_base_flange(每个样本)
        gray = None
        for e in valid:
            img = cv2.imread(os.path.join(CALIB_IMAGES_PATH, e["image_name"]))
            if img is None:
                self.get_logger().warn(f"{e['image_name']} 读取失败, 跳过"); continue
            gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
            ret, corners = cv2.findChessboardCorners(gray, (XX, YY), None)
            if not ret:
                self.get_logger().warn(f"{e['image_name']} 角点丢失, 跳过"); continue
            corners2 = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), criteria)
            x, y, z = [p / 1000.0 for p in e["pose"][:3]]            # mm -> m
            rx, ry, rz = [math.radians(a) for a in e["pose"][3:]]    # deg -> rad
            R, _ = pose_to_homogeneous_matrix([x, y, z, rx, ry, rz])
            P = np.eye(4); P[:3, :3] = R; P[:3, 3] = [x, y, z]
            names.append(e["image_name"]); obj_pts.append(objp); img_pts.append(corners2); M_pose.append(P)
        n = len(obj_pts)
        if n < 3:
            self.get_logger().warn("可用样本 <3, 跳过标定"); return

        reproj, mtx, dist, _, _ = cv2.calibrateCamera(obj_pts, img_pts, gray.shape[::-1], None, None)

        # 每张: 板相对相机 target2cam
        R_t2c, t_t2c, T_ct = [], [], []
        for op, ip in zip(obj_pts, img_pts):
            ok, rv, tv = cv2.solvePnP(op, ip, mtx, dist)
            Rm = cv2.Rodrigues(rv)[0]
            M = np.eye(4); M[:3, :3] = Rm; M[:3, 3] = tv.flatten()
            R_t2c.append(Rm); t_t2c.append(tv); T_ct.append(M)

        def solve(idx):
            Rc, tc = cv2.calibrateHandEye([M_pose[i][:3, :3] for i in idx], [M_pose[i][:3, 3] for i in idx],
                                          [R_t2c[i] for i in idx], [t_t2c[i] for i in idx],
                                          method=cv2.CALIB_HAND_EYE_PARK)
            X = np.eye(4); X[:3, :3] = Rc; X[:3, 3] = tc.flatten(); return X

        def board(idx, X):
            return np.array([(M_pose[i] @ X @ T_ct[i])[:3, 3] for i in idx])

        # 1) 全样本初解 -> 2) 按"板在基座系"偏差剔离群 -> 3) 用内点重解
        idx_all = list(range(n))
        try:
            X0 = solve(idx_all)
        except Exception as e:  # noqa: BLE001
            self.get_logger().error(f"手眼标定失败: {e}"); return
        tb0 = board(idx_all, X0)
        dev = np.linalg.norm(tb0 - np.median(tb0, 0), axis=1) * 1000.0   # mm
        thr = max(OUTLIER_REJECT_MM, 3.0 * np.median(dev))
        inliers = [i for i in idx_all if dev[i] <= thr]
        dropped = [i for i in idx_all if dev[i] > thr]
        X = solve(inliers) if (dropped and len(inliers) >= 3) else X0
        if not (dropped and len(inliers) >= 3):
            inliers = idx_all

        # 内点自洽度
        tb = board(inliers, X)
        tstd = tb.std(0) * 1000.0
        trans3d = float(np.linalg.norm(tstd))
        ref = (M_pose[inliers[len(inliers) // 2]] @ X @ T_ct[inliers[len(inliers) // 2]])[:3, :3]
        def angdeg(A, B):
            return np.degrees(np.arccos(np.clip((np.trace(A.T @ B) - 1) / 2, -1, 1)))
        rstd = float(np.std([angdeg(ref, (M_pose[i] @ X @ T_ct[i])[:3, :3]) for i in inliers]))

        ok = (reproj < PASS_REPROJ_PX) and (trans3d < PASS_TRANS_STD_MM)
        mark = lambda c: "OK " if c else "BAD"

        # 每样本偏差(剔除的标 *离群*)
        lines = []
        for i in idx_all:
            tag = " <== 离群(已剔除)" if i in dropped else ""
            lines.append(f"    {names[i]}  dev={dev[i]:6.1f}mm{tag}")

        banner = (
            "\n============== 手眼标定自检 ==============\n"
            f"  样本        : 用 {len(inliers)}/{n}" + (f"  (剔除离群 {len(dropped)})" if dropped else "") + "\n"
            f"  相机重投影  : {reproj:5.2f} px   [{mark(reproj < PASS_REPROJ_PX)}]  (<{PASS_REPROJ_PX})\n"
            f"  平移自洽std : {trans3d:5.2f} mm   [{mark(trans3d < PASS_TRANS_STD_MM)}]  (<{PASS_TRANS_STD_MM})\n"
            f"  旋转自洽std : {rstd:5.2f} deg\n"
            + "\n".join(lines) + "\n"
            "  cam2gripper(相机->法兰):\n  " + str(np.round(X, 4)).replace("\n", "\n  ") + "\n"
            + (f"  >>> ✓✓✓ 合格! 可以停了, 用这个 cam2gripper。\n" if ok else
               f"  >>> ✗ 还不行: {'重投影高' if reproj>=PASS_REPROJ_PX else ''} "
               f"{'平移自洽>%.0fmm(继续采多样化姿态)'%PASS_TRANS_STD_MM if trans3d>=PASS_TRANS_STD_MM else ''}\n")
            + "=========================================="
        )
        self.get_logger().info(banner)

        result_entry = {"group": len(inliers), "n_total": n, "dropped": [names[i] for i in dropped],
                        "reproj_px": float(reproj), "trans_std_mm": trans3d, "rot_std_deg": rstd,
                        "pass": bool(ok), "hand_eye_result": X.tolist()}
        try:
            with open(CALIBRATION_RESULTS_PATH, 'r', encoding='utf-8') as f:
                existing = json.load(f)
        except (json.JSONDecodeError, FileNotFoundError):
            existing = []
        existing.append(result_entry)
        with open(CALIBRATION_RESULTS_PATH, 'w', encoding='utf-8') as f:
            json.dump(existing, f, indent=4)


def archive_old_data():
    """重新标定: 把上一轮的图+poses+结果挪到 backup_<时间>/, 再从空开始。
    只有上一轮确实存过样本时才归档(避免空启动也建 backup)。返回 backup 路径或 None。"""
    import shutil
    import datetime
    has_imgs = os.path.isdir(CALIB_IMAGES_PATH) and any(
        f.endswith("_Color.png") for f in os.listdir(CALIB_IMAGES_PATH))
    try:
        has_poses = len(json.load(open(POSES_FILE_PATH))) > 0
    except Exception:
        has_poses = False
    if not (has_imgs or has_poses):
        return None
    ts = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
    backup = os.path.join(BASE_SAVE_PATH, f"backup_{ts}")
    os.makedirs(backup, exist_ok=True)
    for name in ("poses.json", "calibration_results.json"):
        p = os.path.join(BASE_SAVE_PATH, name)
        if os.path.exists(p):
            shutil.move(p, os.path.join(backup, name))
    if os.path.isdir(CALIB_IMAGES_PATH):
        shutil.move(CALIB_IMAGES_PATH, os.path.join(backup, "calib_images"))
    os.makedirs(CALIB_IMAGES_PATH, exist_ok=True)
    for p in (POSES_FILE_PATH, CALIBRATION_RESULTS_PATH):
        with open(p, "w") as f:
            json.dump([], f)
    return backup


def main(args=None):
    rclpy.init(args=args)
    backup = archive_old_data() if RESET_ON_START else None
    node = RokaeEyeOnHandCalibrator()
    if backup:
        node.get_logger().info(f"已归档上一轮数据到 {backup}, 从空开始重新标定")
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("用户中断, 退出")
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        cv2.destroyAllWindows()


if __name__ == '__main__':
    main()
