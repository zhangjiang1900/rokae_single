#!/usr/bin/env python3
"""
眼在手上(eye-in-hand)手眼标定 验证/诊断脚本(离线, 不连机器人)。

核心精度指标: 标定板在工作区是固定的, 所以对每个样本算出的
    T_base_target = T_base_flange · T_flange_cam(=X) · T_cam_target
应该完全一致。各样本之间的离散度(平移 mm / 旋转 deg)就是手眼标定精度。
spread 越小越准; 还能直接抓出离群样本(某张图/某个位姿采坏了)。

同时对比 [欧拉约定] × [calibrateHandEye 方法], 找出最自洽的组合 —— 用来诊断
到底是“约定错了”还是“数据脏”。
"""
import json
import os
import numpy as np
import cv2

BASE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data_rokae_head")
IMG_DIR = os.path.join(BASE, "calib_images")
POSES = os.path.join(BASE, "poses.json")
XX, YY, L = 11, 8, 0.015   # Q12-200-15: 11x8 内角点, 15mm

METHODS = {
    "TSAI": cv2.CALIB_HAND_EYE_TSAI,
    "PARK": cv2.CALIB_HAND_EYE_PARK,
    "HORAUD": cv2.CALIB_HAND_EYE_HORAUD,
    "ANDREFF": cv2.CALIB_HAND_EYE_ANDREFF,
    "DANIILIDIS": cv2.CALIB_HAND_EYE_DANIILIDIS,
}


def Rx(a): return np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
def Ry(a): return np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
def Rz(a): return np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])


def euler_to_R(rx, ry, rz, order):
    if order == "zyx":   # R = Rz·Ry·Rx  (标定脚本现用的约定 / 标准 RPY)
        return Rz(rz) @ Ry(ry) @ Rx(rx)
    if order == "xyz":   # R = Rx·Ry·Rz
        return Rx(rx) @ Ry(ry) @ Rz(rz)
    raise ValueError(order)


def T(R, t):
    M = np.eye(4); M[:3, :3] = R; M[:3, 3] = np.asarray(t).flatten(); return M


def rot_angle_deg(Ra, Rb):
    c = (np.trace(Ra.T @ Rb) - 1.0) / 2.0
    return np.degrees(np.arccos(np.clip(c, -1.0, 1.0)))


def main():
    poses = [e for e in json.load(open(POSES)) if e.get("valid", True)]  # 只验 valid 样本
    # ---- 1) 角点 + 相机内参 ----
    objp = np.zeros((XX * YY, 3), np.float32)
    objp[:, :2] = np.mgrid[0:XX, 0:YY].T.reshape(-1, 2) * L
    crit = (cv2.TERM_CRITERIA_MAX_ITER | cv2.TERM_CRITERIA_EPS, 30, 0.001)

    obj_pts, img_pts, gray_shape, used = [], [], None, []
    for p in poses:
        img = cv2.imread(os.path.join(IMG_DIR, p["image_name"]))
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        gray_shape = gray.shape[::-1]
        ok, corners = cv2.findChessboardCorners(gray, (XX, YY), None)
        if not ok:
            print(f"[skip] {p['image_name']} 未检测到角点"); continue
        corners = cv2.cornerSubPix(gray, corners, (11, 11), (-1, -1), crit)
        obj_pts.append(objp); img_pts.append(corners); used.append(p)
    n = len(used)
    print(f"有效样本: {n}/{len(poses)}")

    rms, mtx, dist, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, gray_shape, None, None)
    print(f"相机内参重投影 RMS: {rms:.3f} px   (健康 < ~0.5, 可用 < ~1.0)")
    print("各图重投影误差(px), >1 的有问题:")
    for i, p in enumerate(used):
        proj, _ = cv2.projectPoints(obj_pts[i], rvecs[i], tvecs[i], mtx, dist)
        err = cv2.norm(img_pts[i], proj, cv2.NORM_L2) / np.sqrt(len(proj))  # per-view RMS px
        print(f"  {p['image_name']}  {err:6.3f}{'   <== 差' if err > 1.0 else ''}")

    # ---- 2) 每张 solvePnP -> target2cam ----
    R_t2c, t_t2c = [], []
    for op, ip in zip(obj_pts, img_pts):
        ok, rvec, tvec = cv2.solvePnP(op, ip, mtx, dist)
        R_t2c.append(cv2.Rodrigues(rvec)[0]); t_t2c.append(tvec)

    # ---- 3) 各 [约定 x 方法] 评估自洽度 ----
    print("\n约定  方法        板在基座系离散度: 平移std(mm)  旋转std(deg)   |X|平移(mm)")
    best = None
    for order in ("zyx", "xyz"):
        R_g2b, t_g2b, M_pose = [], [], []
        for p in used:
            x, y, z = [v / 1000.0 for v in p["pose"][:3]]
            rx, ry, rz = [np.radians(v) for v in p["pose"][3:]]
            R = euler_to_R(rx, ry, rz, order)
            t = np.array([x, y, z], dtype=np.float64).reshape(3, 1)
            R_g2b.append(R); t_g2b.append(t); M_pose.append(T(R, t))
        for mname, mflag in METHODS.items():
            try:
                Rx2g, tx2g = cv2.calibrateHandEye(R_g2b, t_g2b, R_t2c, t_t2c, method=mflag)
            except Exception as e:
                print(f"{order}  {mname:10s} FAILED {e}"); continue
            X = T(Rx2g, tx2g)
            # 板在基座系
            Tb = [M_pose[i] @ X @ T(R_t2c[i], t_t2c[i]) for i in range(n)]
            tb = np.array([m[:3, 3] for m in Tb])
            tstd = tb.std(0) * 1000.0
            ref = Tb[n // 2][:3, :3]
            astd = np.std([rot_angle_deg(ref, m[:3, :3]) for m in Tb])
            score = np.linalg.norm(tstd)
            print(f"{order}  {mname:10s}   {tstd[0]:5.1f} {tstd[1]:5.1f} {tstd[2]:5.1f}      "
                  f"{astd:5.2f}        {np.linalg.norm(tx2g)*1000:6.1f}")
            if best is None or score < best[0]:
                best = (score, order, mname, X, tb)

    score, order, mname, X, tb = best
    print(f"\n>>> 最自洽: 约定={order} 方法={mname}  平移离散 {score:.1f}mm")
    print("X = T_flange_cam (相机在法兰系):\n", np.round(X, 4))
    # ---- 4) 抓离群样本: 各样本板在基座系的位置 ----
    c = np.median(tb, 0)
    print("\n各样本 板在基座系位置(mm) 及 与中位数偏差(mm):")
    for i, p in enumerate(used):
        d = np.linalg.norm(tb[i] - c) * 1000
        flag = "  <== 离群" if d > 3 * np.median(np.linalg.norm(tb - c, axis=1) * 1000) + 5 else ""
        print(f"  {p['image_name']}  [{tb[i,0]*1000:7.1f} {tb[i,1]*1000:7.1f} {tb[i,2]*1000:7.1f}]  dev={d:6.1f}{flag}")


if __name__ == "__main__":
    main()
