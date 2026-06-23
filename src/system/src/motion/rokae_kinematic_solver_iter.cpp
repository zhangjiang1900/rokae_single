// Copyright 2026 Ronggang Shen shenronggang@openloong.net
//
// 迭代法 IK 实现（mink 端口）。详见 rokae_kinematic_solver_iter.hpp 顶部说明。
// 本文件只定义 vfa7_iter_ik_* 与其内部数值工具（匿名命名空间），
// FK / 类型 / 关节限位等全部复用几何法 rokae_kinematic_solver.cpp 提供的符号。

#include "rokae_kinematic_solver_iter.hpp"

#include <cmath>
#include <string>

namespace
{
// 对应 mink utils.get_epsilon(float64)：小角度泰勒展开切换阈值。
constexpr double kEps = 1e-10;

// ---- 迭代法数值配置（语义对齐 mink solve_ik / FrameTask）----
struct IterCfg
{
  double position_cost = 1.0;     // FrameTask 位置权重
  double orientation_cost = 1.0;  // FrameTask 姿态权重
  double gain = 1.0;              // 任务增益 alpha ∈ [0,1]
  double lm_damping = 1e-3;       // Levenberg-Marquardt 阻尼（误差大时显著）
  double damping = 1e-12;         // build_ik 全局阻尼（保证 H 正定）
  int max_iterations = 16;        // 遥操作通常1~2步收敛；封顶避免边界处不收敛时算力尖峰
  double fd_step = 1e-6;          // body 雅可比有限差分步长（rad）
  double pos_tol = 1e-4;          // 位置收敛阈值（mm）
  double rot_tol = 1e-5;          // 姿态收敛阈值（rad）
  bool clamp_to_limits = true;    // 每步裁剪到关节限位
  double mm_to_m = 1e-3;          // 几何法 FK 为 mm；李代数运算前换算到 m（与 mink 行为一致）
};

const IterCfg g_cfg;  // 单例默认配置；如需在线调参可改为可设置项

enum class Frame { kVirtual, kTool };

Eigen::Matrix4d fk(const Vector7d & q, bool right_arm, Frame frame)
{
  // 直接复用几何法【已验证正确】的 FK（含 mount / 工具偏置 / 左右臂）。
  return (frame == Frame::kTool) ? vfa7_fk_tool(q, right_arm)
                                 : vfa7_fk_virtual(q, right_arm);
}

Eigen::Matrix4d homogeneous_inverse(const Eigen::Matrix4d & t)
{
  const Eigen::Matrix3d r = t.block<3, 3>(0, 0);
  const Eigen::Vector3d p = t.block<3, 1>(0, 3);
  Eigen::Matrix4d ti = Eigen::Matrix4d::Identity();
  ti.block<3, 3>(0, 0) = r.transpose();
  ti.block<3, 1>(0, 3) = -r.transpose() * p;
  return ti;
}

Eigen::Matrix4d to_meters(const Eigen::Matrix4d & t_mm)
{
  Eigen::Matrix4d t_m = t_mm;
  t_m.block<3, 1>(0, 3) = t_mm.block<3, 1>(0, 3) * g_cfg.mm_to_m;
  return t_m;
}

Eigen::Matrix3d skew(const Eigen::Vector3d & w)
{
  Eigen::Matrix3d s;
  s << 0.0, -w(2), w(1),
    w(2), 0.0, -w(0),
    -w(1), w(0), 0.0;
  return s;
}

// SO3.log：旋转矩阵 -> 轴角向量（角度 ∈ [0, pi]）。
Eigen::Vector3d so3_log(const Eigen::Matrix3d & r)
{
  Eigen::AngleAxisd aa(r);
  const double angle = aa.angle();
  if (!std::isfinite(angle) || std::abs(angle) < kEps) {
    return Eigen::Vector3d::Zero();
  }
  return aa.axis() * angle;
}

// SE3.log：齐次矩阵（平移单位 m）-> 6 维 twist（平移在前，旋转在后）。
Vector6d se3_log(const Eigen::Matrix4d & t_m)
{
  const Eigen::Matrix3d r = t_m.block<3, 3>(0, 0);
  const Eigen::Vector3d t = t_m.block<3, 1>(0, 3);

  const Eigen::Vector3d omega = so3_log(r);
  const double theta = omega.norm();
  const double t2 = theta * theta;

  const Eigen::Matrix3d s = skew(omega);
  const Eigen::Matrix3d s2 = s * s;
  const Eigen::Matrix3d eye = Eigen::Matrix3d::Identity();

  Eigen::Matrix3d vinv;
  if (t2 < kEps) {
    vinv = eye - 0.5 * s + s2 / 12.0;
  } else {
    const double half = 0.5 * theta;
    const double coeff = (1.0 - 0.5 * theta * std::cos(half) / std::sin(half)) / t2;
    vinv = eye - 0.5 * s + coeff * s2;
  }

  Vector6d tangent;
  tangent.head<3>() = vinv * t;
  tangent.tail<3>() = omega;
  return tangent;
}

// SO3.ljacinv。
Eigen::Matrix3d so3_ljacinv(const Eigen::Vector3d & w)
{
  const double theta = w.norm();
  const double t2 = theta * theta;

  double beta;
  if (theta < kEps) {
    beta = (1.0 / 12.0) * (1.0 + t2 / 60.0 * (1.0 + t2 / 42.0 * (1.0 + t2 / 40.0)));
  } else {
    beta = (1.0 / t2) * (1.0 - (theta * std::sin(theta) / (2.0 * (1.0 - std::cos(theta)))));
  }

  const Eigen::Matrix3d s = skew(w);
  return Eigen::Matrix3d::Identity() - 0.5 * s + beta * (s * s);
}

// SE3 左雅可比平移耦合块 Q（mink _getQ）。c = (v, omega)。
Eigen::Matrix3d getQ(const Vector6d & c)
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
    const double st = std::sin(theta);
    const double ct = std::cos(theta);
    B = (theta - st) / (t2 * theta);
    C = (1.0 - 0.5 * t2 - ct) / t4;
    D = (2.0 * theta - 3.0 * st + theta * ct) / (2.0 * t4 * theta);
  }

  const Eigen::Matrix3d V = skew(v);
  const Eigen::Matrix3d W = skew(w);
  const Eigen::Matrix3d VW = V * W;
  const Eigen::Matrix3d WV = VW.transpose();
  const Eigen::Matrix3d WVW = WV * W;
  const Eigen::Matrix3d VWW = VW * W;

  return A * V
         + B * (WV + VW + WVW)
         - C * (VWW - VWW.transpose() - 3.0 * WVW)
         + D * (WVW * W + W * WVW);
}

// SE3.ljacinv（6x6）。
Eigen::Matrix<double, 6, 6> se3_ljacinv(const Vector6d & tangent)
{
  Eigen::Matrix<double, 6, 6> m = Eigen::Matrix<double, 6, 6>::Identity();
  const Eigen::Vector3d w = tangent.tail<3>();
  if (w.squaredNorm() < kEps) {
    return m;
  }
  const Eigen::Matrix3d q = getQ(tangent);
  const Eigen::Matrix3d jinv = so3_ljacinv(w);

  m.setZero();
  m.block<3, 3>(0, 0) = jinv;
  m.block<3, 3>(0, 3) = -jinv * q * jinv;
  m.block<3, 3>(3, 3) = jinv;
  return m;
}

// body 雅可比（局部坐标系 twist，平移单位 m），有限差分。
Eigen::Matrix<double, 6, 7> body_jacobian(const Vector7d & q, bool right_arm, Frame frame)
{
  const double h = g_cfg.fd_step;
  const Eigen::Matrix4d t0 = to_meters(fk(q, right_arm, frame));
  const Eigen::Matrix4d t0_inv = homogeneous_inverse(t0);

  Eigen::Matrix<double, 6, 7> j = Eigen::Matrix<double, 6, 7>::Zero();
  for (int i = 0; i < 7; ++i) {
    Vector7d qh = q;
    qh(i) += h;
    const Eigen::Matrix4d th = to_meters(fk(qh, right_arm, frame));
    j.col(i) = se3_log(t0_inv * th) / h;
  }
  return j;
}

// 单步微分逆解（对齐 mink solve_ik），返回关节增量 dq。
Vector7d solve_step(const Eigen::Matrix4d & target, const Vector7d & q, bool right_arm, Frame frame)
{
  const Eigen::Matrix4d t_cur = to_meters(fk(q, right_arm, frame));
  const Eigen::Matrix4d t_tgt = to_meters(target);

  const Vector6d error = se3_log(homogeneous_inverse(t_cur) * t_tgt);

  const Eigen::Matrix<double, 6, 7> j_body = body_jacobian(q, right_arm, frame);
  const Eigen::Matrix<double, 6, 7> j_task = -se3_ljacinv(error) * j_body;

  Vector6d cost;
  cost << g_cfg.position_cost, g_cfg.position_cost, g_cfg.position_cost,
    g_cfg.orientation_cost, g_cfg.orientation_cost, g_cfg.orientation_cost;

  const Vector6d weighted_error = (-g_cfg.gain) * (cost.array() * error.array()).matrix();
  const Eigen::Matrix<double, 6, 7> weighted_jac = cost.asDiagonal() * j_task;

  const double mu = g_cfg.lm_damping * weighted_error.dot(weighted_error);

  Eigen::Matrix<double, 7, 7> h = weighted_jac.transpose() * weighted_jac;
  h += (mu + g_cfg.damping) * Eigen::Matrix<double, 7, 7>::Identity();

  const Vector7d rhs = weighted_jac.transpose() * weighted_error;
  // H 含 +damping·I 必可逆；用 partialPivLu（不依赖 SPD、且兼容系统自带旧 Eigen 在 C++20 下
  // 编译，LDLT.h 在该组合下无法编译）。dq = -H^{-1}c。
  return h.partialPivLu().solve(rhs);
}

VFA7IKSolution run(const Eigen::Matrix4d & target, const Vector7d & q_prev, bool right_arm, Frame frame)
{
  const VFA7Geom geom = get_vfa7_geom();
  VFA7IKSolution sol;
  sol.solve_source = "mink-iterative";

  Vector7d q = q_prev;

  for (int iter = 0; iter < g_cfg.max_iterations; ++iter) {
    const Eigen::Matrix4d t_cur = fk(q, right_arm, frame);
    const double pos_err = (target.block<3, 1>(0, 3) - t_cur.block<3, 1>(0, 3)).norm();
    const double rot_err = vfa7_rotation_error(t_cur.block<3, 3>(0, 0), target.block<3, 3>(0, 0));

    if (pos_err <= g_cfg.pos_tol && rot_err <= g_cfg.rot_tol) {
      sol.q_end = q;
      sol.q_all = {q};
      sol.ik_success = true;
      sol.err_msg = "mink-iterative converged";
      sol.solve_stage = "iter=" + std::to_string(iter);
      return sol;
    }

    const Vector7d dq = solve_step(target, q, right_arm, frame);
    if (!dq.allFinite()) {
      sol.q_end = q_prev;
      sol.err_msg = "mink-iterative produced non-finite step";
      sol.solve_stage = "non-finite";
      return sol;
    }

    q += dq;
    if (g_cfg.clamp_to_limits) {
      vfa7_clamp_joint_limits(q, geom);
    }
  }

  const Eigen::Matrix4d t_end = fk(q, right_arm, frame);
  const double pos_err = (target.block<3, 1>(0, 3) - t_end.block<3, 1>(0, 3)).norm();
  const double rot_err = vfa7_rotation_error(t_end.block<3, 3>(0, 0), target.block<3, 3>(0, 0));
  if (pos_err <= g_cfg.pos_tol && rot_err <= g_cfg.rot_tol) {
    sol.q_end = q;
    sol.q_all = {q};
    sol.ik_success = true;
    sol.err_msg = "mink-iterative converged at terminal iterate";
    return sol;
  }

  sol.q_end = q_prev;
  sol.ik_success = false;
  sol.err_msg = "mink-iterative did not converge within max_iterations";
  sol.solve_stage = "max-iter";
  return sol;
}
}  // namespace

VFA7IKSolution vfa7_iter_ik_tool(
  const Eigen::Matrix4d & t_tool, const Vector7d & q_prev, bool right_arm)
{
  return run(t_tool, q_prev, right_arm, Frame::kTool);
}

VFA7IKSolution vfa7_iter_ik_virtual(
  const Eigen::Matrix4d & t07, const Vector7d & q_prev, bool right_arm)
{
  return run(t07, q_prev, right_arm, Frame::kVirtual);
}
