"""Rokae AR5 left-arm FK and small-step IK helpers for HIL-SERL.

The FK mirrors `src/system/src/motion/rokae_kinematic_solver.cpp:vfa7_fk_tool(q, false)`.
Positions returned by public helpers are meters. Internal transforms use millimeters to match the
system solver.
"""

from __future__ import annotations

import numpy as np

ARM_DOF = 7


def _rotz(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]], dtype=np.float64)


def _rotx(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[1.0, 0.0, 0.0], [0.0, c, -s], [0.0, s, c]], dtype=np.float64)


def _roty(th):
    c, s = np.cos(th), np.sin(th)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]], dtype=np.float64)


def _urdf_rpy_rotation(roll, pitch, yaw):
    return _rotz(yaw) @ _roty(pitch) @ _rotx(roll)


def _matrix_to_wxyz(r):
    tr = float(np.trace(r))
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        w = 0.25 * s
        x = (r[2, 1] - r[1, 2]) / s
        y = (r[0, 2] - r[2, 0]) / s
        z = (r[1, 0] - r[0, 1]) / s
    elif r[0, 0] > r[1, 1] and r[0, 0] > r[2, 2]:
        s = np.sqrt(1.0 + r[0, 0] - r[1, 1] - r[2, 2]) * 2.0
        w = (r[2, 1] - r[1, 2]) / s
        x = 0.25 * s
        y = (r[0, 1] + r[1, 0]) / s
        z = (r[0, 2] + r[2, 0]) / s
    elif r[1, 1] > r[2, 2]:
        s = np.sqrt(1.0 + r[1, 1] - r[0, 0] - r[2, 2]) * 2.0
        w = (r[0, 2] - r[2, 0]) / s
        x = (r[0, 1] + r[1, 0]) / s
        y = 0.25 * s
        z = (r[1, 2] + r[2, 1]) / s
    else:
        s = np.sqrt(1.0 + r[2, 2] - r[0, 0] - r[1, 1]) * 2.0
        w = (r[1, 0] - r[0, 1]) / s
        x = (r[0, 2] + r[2, 0]) / s
        y = (r[1, 2] + r[2, 1]) / s
        z = 0.25 * s
    q = np.array([w, x, y, z], dtype=np.float64)
    norm = np.linalg.norm(q)
    if norm <= 0.0:
        return np.array([1.0, 0.0, 0.0, 0.0], dtype=np.float64)
    return q / norm


def fk_virtual_left_matrix_mm(q):
    q = np.asarray(q, dtype=np.float64).reshape(ARM_DOF)
    d1, d3, d5 = 174.5, 314.0, 272.0
    a4, a5 = 10.0, -10.0
    pi = np.pi
    xyz = [
        np.array([0.0, 0.0, d1], dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.array([0.0, 0.0, d3], dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.array([0.0, 0.0, d5], dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
    ]
    xyz_a = [
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.array([a4, 0.0, 0.0], dtype=np.float64),
        np.array([a5, 0.0, 0.0], dtype=np.float64),
        np.zeros(3, dtype=np.float64),
        np.zeros(3, dtype=np.float64),
    ]
    theta_offset = np.array([0.0, 0.0, 0.0, 0.0, 0.0, -pi / 2.0, pi / 2.0])
    origin_rot = [
        np.eye(3, dtype=np.float64),
        _urdf_rpy_rotation(-pi / 2.0, 0.0, 0.0),
        _urdf_rpy_rotation(pi / 2.0, 0.0, 0.0),
        _urdf_rpy_rotation(-pi / 2.0, 0.0, 0.0),
        _urdf_rpy_rotation(pi / 2.0, 0.0, 0.0),
        _urdf_rpy_rotation(-pi / 2.0, 0.0, 0.0),
        _urdf_rpy_rotation(-pi / 2.0, 0.0, 0.0),
    ]
    r = np.eye(3, dtype=np.float64)
    p = np.zeros(3, dtype=np.float64)
    for i in range(ARM_DOF):
        r = r @ origin_rot[i]
        p += r @ xyz_a[i]
        r = r @ _rotz(float(q[i]) + theta_offset[i])
        p += r @ xyz[i]
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = r
    t[:3, 3] = p
    return t


def virtual_to_tool_matrix_mm():
    r = _rotx(np.pi / 2.0) @ _rotz(np.pi / 2.0)
    p = r @ np.array([0.0, 0.0, 97.0], dtype=np.float64)
    t = np.eye(4, dtype=np.float64)
    t[:3, :3] = r
    t[:3, 3] = p
    return t


def fk_tool_matrix_mm(q):
    return fk_virtual_left_matrix_mm(q) @ virtual_to_tool_matrix_mm()


def fk_tool_pose_from_joints(q):
    q = np.asarray(q, dtype=np.float64)
    single = q.ndim == 1
    q_batch = q.reshape(1, ARM_DOF) if single else q.reshape(-1, ARM_DOF)
    pos, quat = [], []
    for row in q_batch:
        t = fk_tool_matrix_mm(row)
        pos.append(t[:3, 3] * 0.001)
        quat.append(_matrix_to_wxyz(t[:3, :3]))
    pos = np.asarray(pos, dtype=np.float64)
    quat = np.asarray(quat, dtype=np.float64)
    if single:
        return pos[0], quat[0]
    return pos.astype(np.float32), quat.astype(np.float32)


def tool_position_jacobian(q, fd_step=1e-5):
    q = np.asarray(q, dtype=np.float64).reshape(ARM_DOF)
    p0, _ = fk_tool_pose_from_joints(q)
    jac = np.zeros((3, ARM_DOF), dtype=np.float64)
    for i in range(ARM_DOF):
        qh = q.copy()
        qh[i] += fd_step
        ph, _ = fk_tool_pose_from_joints(qh)
        jac[:, i] = (ph - p0) / fd_step
    return jac


def solve_ik_tool_position(
    target_pos_m,
    q_seed,
    *,
    joint_low=None,
    joint_high=None,
    max_iterations=24,
    damping=1e-3,
    pos_tol=3e-4,
    max_joint_step=0.12,
):
    target = np.asarray(target_pos_m, dtype=np.float64).reshape(3)
    q = np.asarray(q_seed, dtype=np.float64).reshape(ARM_DOF).copy()
    if joint_low is not None:
        joint_low = np.asarray(joint_low, dtype=np.float64).reshape(ARM_DOF)
    if joint_high is not None:
        joint_high = np.asarray(joint_high, dtype=np.float64).reshape(ARM_DOF)

    err_norm = float("inf")
    for _ in range(int(max_iterations)):
        pos, _ = fk_tool_pose_from_joints(q)
        err = target - pos
        err_norm = float(np.linalg.norm(err))
        if err_norm <= pos_tol:
            return q, True, err_norm

        jac = tool_position_jacobian(q)
        lhs = jac @ jac.T + (damping ** 2) * np.eye(3)
        dq = jac.T @ np.linalg.solve(lhs, err)
        step_norm = float(np.linalg.norm(dq))
        if step_norm > max_joint_step:
            dq *= max_joint_step / step_norm
        q += dq
        if joint_low is not None and joint_high is not None:
            q = np.clip(q, joint_low, joint_high)

    pos, _ = fk_tool_pose_from_joints(q)
    err_norm = float(np.linalg.norm(target - pos))
    return q, err_norm <= pos_tol, err_norm
