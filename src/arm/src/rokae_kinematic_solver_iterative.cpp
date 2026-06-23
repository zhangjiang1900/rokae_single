// Copyright 2026 Ronggang Shen shenronggang@openloong.net
//
// 迭代法 IK 求解器实现 —— 移植自 third/mink 的 differential IK（单 FrameTask）。
// 详见 rokae_kinematic_solver_iterative.hpp 顶部说明。

#include "rokae_kinematic_solver_iterative.hpp"

#include <cmath>

namespace
{
constexpr double kPi = 3.14159265358979323846;

// 对应 mink utils.get_epsilon(float64)。小角度泰勒展开的切换阈值。
constexpr double kEps = 1e-10;

// 齐次变换求逆（旋转部分正交，平移单独处理，避免直接 4x4 求逆的数值误差）。
Eigen::Matrix4d homogeneous_inverse(const Eigen::Matrix4d & t)
{
  const Eigen::Matrix3d r = t.block<3, 3>(0, 0);
  const Eigen::Vector3d p = t.block<3, 1>(0, 3);
  Eigen::Matrix4d ti = Eigen::Matrix4d::Identity();
  ti.block<3, 3>(0, 0) = r.transpose();
  ti.block<3, 1>(0, 3) = -r.transpose() * p;
  return ti;
}

// 把几何法 FK（平移单位 mm）转换为 mink 约定（平移单位 m），其余不变。
Eigen::Matrix4d to_meters(const Eigen::Matrix4d & t_mm, double scale)
{
  Eigen::Matrix4d t_m = t_mm;
  t_m.block<3, 1>(0, 3) = t_mm.block<3, 1>(0, 3) * scale;
  return t_m;
}
}  // namespace

// ============================ SE3 / SO3 李代数（mink 端口）============================

Eigen::Matrix3d vfa7_iter_skew(const Eigen::Vector3d & w)
{
  Eigen::Matrix3d s;
  s << 0.0, -w(2), w(1),
    w(2), 0.0, -w(0),
    -w(1), w(0), 0.0;
  return s;
}

// 对应 SO3.log（Eq. 133）：返回 omega = angle * axis，angle ∈ [0, pi]。
Eigen::Vector3d vfa7_iter_so3_log(const Eigen::Matrix3d & r)
{
  // 与 mink 等价：mink 走 quat -> 2*atan2(|v|,w)*v_unit，结果同样落在 [0, pi]。
  // 这里用 Eigen::AngleAxis，对接近 0 / pi 的退化情况更稳健。
  Eigen::AngleAxisd aa(r);
  double angle = aa.angle();
  if (!std::isfinite(angle) || std::abs(angle) < kEps) {
    return Eigen::Vector3d::Zero();
  }
  return aa.axis() * angle;
}

// 对应 SE3.log（se3.py）。输入齐次矩阵平移单位为米，返回 (v, omega)。
Vector6d vfa7_iter_se3_log(const Eigen::Matrix4d & t_m)
{
  const Eigen::Matrix3d r = t_m.block<3, 3>(0, 0);
  const Eigen::Vector3d t = t_m.block<3, 1>(0, 3);

  const Eigen::Vector3d omega = vfa7_iter_so3_log(r);
  const double theta = omega.norm();
  const double t2 = theta * theta;

  const Eigen::Matrix3d s = vfa7_iter_skew(omega);
  const Eigen::Matrix3d s2 = s * s;
  const Eigen::Matrix3d eye = Eigen::Matrix3d::Identity();

  Eigen::Matrix3d vinv;
  if (t2 < kEps) {
    vinv = eye - 0.5 * s + s2 / 12.0;
  } else {
    const double half_theta = 0.5 * theta;
    const double coeff =
      (1.0 - 0.5 * theta * std::cos(half_theta) / std::sin(half_theta)) / t2;
    vinv = eye - 0.5 * s + coeff * s2;
  }

  Vector6d tangent;
  tangent.head<3>() = vinv * t;
  tangent.tail<3>() = omega;
  return tangent;
}

// 对应 SO3.ljacinv（so3.py）。
Eigen::Matrix3d vfa7_iter_so3_ljacinv(const Eigen::Vector3d & w)
{
  const double theta = w.norm();
  const double t2 = theta * theta;

  double beta;
  if (theta < kEps) {
    beta = (1.0 / 12.0) *
      (1.0 + t2 / 60.0 * (1.0 + t2 / 42.0 * (1.0 + t2 / 40.0)));
  } else {
    beta = (1.0 / t2) *
      (1.0 - (theta * std::sin(theta) / (2.0 * (1.0 - std::cos(theta)))));
  }

  const Eigen::Matrix3d s = vfa7_iter_skew(w);
  return Eigen::Matrix3d::Identity() - 0.5 * s + beta * (s * s);
}

// 对应 se3.py 的 _getQ（Eqn. 180）。c = (v, omega)。
Eigen::Matrix3d vfa7_iter_getQ(const Vector6d & c)
{
  const Eigen::Vector3d v = c.head<3>();
  const Eigen::Vector3d w = c.tail<3>();

  const double theta = w.norm();
  const double t2 = theta * theta;

  const double A = 0.5;
  double B, C, D;
  if (t2 < kEps) {
    B = (1.0 / 6.0) + (1.0 / 120.0) * t2;
    C = -(1.0 / 24.0) + (1.0 / 720.0) * t2;
    D = -(1.0 / 60.0);
  } else {
    const double t4 = t2 * t2;
    const double sin_theta = std::sin(theta);
    const double cos_theta = std::cos(theta);
    B = (theta - sin_theta) / (t2 * theta);
    C = (1.0 - 0.5 * t2 - cos_theta) / t4;
    D = (2.0 * theta - 3.0 * sin_theta + theta * cos_theta) / (2.0 * t4 * theta);
  }

  const Eigen::Matrix3d V = vfa7_iter_skew(v);
  const Eigen::Matrix3d W = vfa7_iter_skew(w);
  const Eigen::Matrix3d VW = V * W;
  const Eigen::Matrix3d WV = VW.transpose();  // (V W)^T = W V
  const Eigen::Matrix3d WVW = WV * W;
  const Eigen::Matrix3d VWW = VW * W;

  return A * V
         + B * (WV + VW + WVW)
         - C * (VWW - VWW.transpose() - 3.0 * WVW)
         + D * (WVW * W + W * WVW);
}

// 对应 SE3.ljacinv（se3.py，Eqn. 179 b）。
Eigen::Matrix<double, 6, 6> vfa7_iter_se3_ljacinv(const Vector6d & tangent)
{
  Eigen::Matrix<double, 6, 6> m = Eigen::Matrix<double, 6, 6>::Identity();

  const Eigen::Vector3d w = tangent.tail<3>();
  const double t2 = w.squaredNorm();
  if (t2 < kEps) {
    return m;
  }

  const Eigen::Matrix3d q = vfa7_iter_getQ(tangent);
  const Eigen::Matrix3d jinv = vfa7_iter_so3_ljacinv(w);

  m.setZero();
  m.block<3, 3>(0, 0) = jinv;
  m.block<3, 3>(0, 3) = -jinv * q * jinv;
  m.block<3, 3>(3, 3) = jinv;
  return m;
}

// ============================ 正运动学（复用几何法）============================

Eigen::Matrix4d vfa7_iter_fk(const Vector7d & q, bool right_arm, VFA7IterFrame frame)
{
  // 直接复用几何法【已验证正确】的 FK（含安装角补偿、工具偏置）。
  // 几何法 FK 接收的是“用户/驱动关节角”，与迭代法工作空间一致。
  if (frame == VFA7IterFrame::kTool) {
    return vfa7_fk_tool(q, right_arm);
  }
  return vfa7_fk_virtual(q, right_arm);
}

// ============================ 微分逆解核心 ============================

Eigen::Matrix<double, 6, 7> vfa7_iter_body_jacobian(
  const Vector7d & q, bool right_arm, VFA7IterFrame frame, const VFA7IterConfig & cfg)
{
  // body 雅可比：局部坐标系 twist 关于关节角的导数。
  // 用有限差分 J.col(i) = log_SE3( T(q)^{-1} * T(q+h e_i) ) / h，
  // 这与 mujoco 的 body jacobian 等价，且只依赖 FK，因此可以直接复用几何法 FK。
  const double h = cfg.fd_step;
  const double scale = cfg.length_scale_mm_to_m;

  const Eigen::Matrix4d t0_m = to_meters(vfa7_iter_fk(q, right_arm, frame), scale);
  const Eigen::Matrix4d t0_inv = homogeneous_inverse(t0_m);

  Eigen::Matrix<double, 6, 7> j = Eigen::Matrix<double, 6, 7>::Zero();
  for (int i = 0; i < 7; ++i) {
    Vector7d qh = q;
    qh(i) += h;
    const Eigen::Matrix4d th_m = to_meters(vfa7_iter_fk(qh, right_arm, frame), scale);
    const Eigen::Matrix4d t_rel = t0_inv * th_m;
    j.col(i) = vfa7_iter_se3_log(t_rel) / h;
  }
  return j;
}

Vector7d vfa7_iter_solve_ik_step(
  const Eigen::Matrix4d & target, const Vector7d & q,
  bool right_arm, VFA7IterFrame frame, const VFA7IterConfig & cfg)
{
  const double scale = cfg.length_scale_mm_to_m;

  const Eigen::Matrix4d t_cur_m = to_meters(vfa7_iter_fk(q, right_arm, frame), scale);
  const Eigen::Matrix4d t_tgt_m = to_meters(target, scale);

  // FrameTask.compute_error: e = target ⊖ frame = log_SE3( T_cur^{-1} * T_target )。
  const Vector6d error = vfa7_iter_se3_log(homogeneous_inverse(t_cur_m) * t_tgt_m);

  // FrameTask.compute_jacobian: J_task = -ljacinv_SE3(e) * J_body （= de/dq）。
  const Eigen::Matrix<double, 6, 7> j_body =
    vfa7_iter_body_jacobian(q, right_arm, frame, cfg);
  const Eigen::Matrix<double, 6, 7> j_task =
    -vfa7_iter_se3_ljacinv(error) * j_body;

  // FrameTask 的 6 维代价权重（位置 / 姿态）。
  Vector6d cost;
  cost << cfg.position_cost, cfg.position_cost, cfg.position_cost,
    cfg.orientation_cost, cfg.orientation_cost, cfg.orientation_cost;

  // _assemble_qp：
  //   weighted_error    = cost ⊙ (-gain · e)
  //   weighted_jacobian = diag(cost) · J_task
  //   mu = lm_damping · (weighted_error · weighted_error)
  //   H  = weighted_jacobianᵀ weighted_jacobian + (mu + damping) I
  //   c  = -weighted_jacobianᵀ weighted_error
  const Vector6d weighted_error = (-cfg.gain) * (cost.array() * error.array()).matrix();
  const Eigen::Matrix<double, 6, 7> weighted_jacobian =
    cost.asDiagonal() * j_task;

  const double mu = cfg.lm_damping * weighted_error.dot(weighted_error);

  Eigen::Matrix<double, 7, 7> h =
    weighted_jacobian.transpose() * weighted_jacobian;
  h += (mu + cfg.damping) * Eigen::Matrix<double, 7, 7>::Identity();

  // 无关节限位不等式约束时，QP 最优解：dq = -H^{-1} c = H^{-1} (Jwᵀ · weighted_error)。
  const Vector7d rhs = weighted_jacobian.transpose() * weighted_error;
  // H 含 +damping·I 必可逆；用 partialPivLu（不依赖 SPD，且兼容旧 Eigen 在 C++20 下编译）。
  const Vector7d dq = h.partialPivLu().solve(rhs);

  // v = dq / dt，再积分 q += v · dt，dt 抵消 —— 故 step 即为 dq。
  return dq;
}

VFA7IterIKSolution vfa7_iter_ik(
  const Eigen::Matrix4d & target, const Vector7d & q_prev,
  bool right_arm, VFA7IterFrame frame, const VFA7IterConfig & cfg)
{
  const VFA7Geom geom = get_vfa7_geom();
  VFA7IterIKSolution sol;

  Vector7d q = q_prev;

  for (int iter = 0; iter < cfg.max_iterations; ++iter) {
    // 当前位姿误差（位置 mm、姿态 rad），单位与几何法保持一致。
    const Eigen::Matrix4d t_cur = vfa7_iter_fk(q, right_arm, frame);
    const double pos_err =
      (target.block<3, 1>(0, 3) - t_cur.block<3, 1>(0, 3)).norm();
    const double rot_err =
      vfa7_rotation_error(t_cur.block<3, 3>(0, 0), target.block<3, 3>(0, 0));

    sol.iterations = iter;
    sol.pos_err = pos_err;
    sol.rot_err = rot_err;

    if (pos_err <= cfg.pos_tol && rot_err <= cfg.rot_tol) {
      sol.q_end = q;
      sol.ik_success = true;
      sol.err_msg = "mink-iterative converged";
      return sol;
    }

    const Vector7d dq = vfa7_iter_solve_ik_step(target, q, right_arm, frame, cfg);
    if (!dq.allFinite()) {
      sol.q_end = q_prev;
      sol.err_msg = "mink-iterative produced non-finite step";
      return sol;
    }

    q += dq;
    if (cfg.clamp_to_limits) {
      vfa7_clamp_joint_limits(q, geom);
    }
  }

  // 用最后一帧再评估一次误差。
  const Eigen::Matrix4d t_end = vfa7_iter_fk(q, right_arm, frame);
  sol.pos_err = (target.block<3, 1>(0, 3) - t_end.block<3, 1>(0, 3)).norm();
  sol.rot_err = vfa7_rotation_error(t_end.block<3, 3>(0, 0), target.block<3, 3>(0, 0));
  sol.iterations = cfg.max_iterations;

  if (sol.pos_err <= cfg.pos_tol && sol.rot_err <= cfg.rot_tol) {
    sol.q_end = q;
    sol.ik_success = true;
    sol.err_msg = "mink-iterative converged at terminal iterate";
    return sol;
  }

  sol.q_end = q_prev;
  sol.ik_success = false;
  sol.err_msg = "mink-iterative did not converge within max_iterations";
  return sol;
}

// ============================ 对外 API（对齐几何法 vfa7_ik_*）============================

VFA7IterIKSolution vfa7_iter_ik_virtual(
  const Eigen::Matrix4d & t07, const Vector7d & q_prev,
  bool right_arm, const VFA7IterConfig & cfg)
{
  return vfa7_iter_ik(t07, q_prev, right_arm, VFA7IterFrame::kVirtual, cfg);
}

VFA7IterIKSolution vfa7_iter_ik_tool(
  const Eigen::Matrix4d & t_tool, const Vector7d & q_prev,
  bool right_arm, const VFA7IterConfig & cfg)
{
  // 几何法工具 IK 是先 t_tool * tool_to_virtual 再解虚拟末端；
  // 迭代法直接对工具 FK（vfa7_fk_tool）做差分，等价且更直接。
  (void)kPi;
  return vfa7_iter_ik(t_tool, q_prev, right_arm, VFA7IterFrame::kTool, cfg);
}
