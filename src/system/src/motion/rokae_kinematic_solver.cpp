/*
* Copyright (c) WheelLoong - All Rights Reserved
* Unauthorized copying of this file, via any medium is strictly prohibited
* Proprietary and confidential
* Author: 沈荣港 Ronggang Shen <shenronggang@openloong.net>, 2026/03/31
*/

#include "rokae_kinematic_solver.hpp"


#include <algorithm>
#include <limits>
#include <mutex>
#include <stdexcept>

namespace
{
constexpr double kPi = 3.14159265358979323846;

struct MountConfig
{
  bool enabled = false;
  VFA7ArmMountRPYDeg left_rpy_deg{0.0, 0.0, 0.0};
  VFA7ArmMountRPYDeg right_rpy_deg{90.0, 0.0, 0.0};
};

MountConfig g_mount_config;
std::mutex g_mount_mtx;

struct IKDispatchContext
{
  Eigen::Matrix4d target = Eigen::Matrix4d::Identity();
  Vector7d q_prev_solver = Vector7d::Zero();
  Vector7d q_prev_user = Vector7d::Zero();
  bool right_arm = false;
  bool prev_within_limits = false;
};

enum class SingularType
{
  kNone,
  kElbow
};

double clamp_scalar(double x, double lo, double hi)
{
  return std::max(lo, std::min(x, hi));
}

std::vector<Vector7d> unique_rows_stable(const std::vector<Vector7d> & mat, double tol)
{
  std::vector<Vector7d> unique_mat;
  std::vector<Vector7d> keys;

  for (const auto & row : mat) {
    Vector7d key = row / tol;
    for (int i = 0; i < 7; ++i) {
      key(i) = std::round(key(i));
    }
    key *= tol;

    bool exists = false;
    for (const auto & k : keys) {
      if ((key - k).norm() < 1e-12) {
        exists = true;
        break;
      }
    }
    if (!exists) {
      unique_mat.push_back(row);
      keys.push_back(key);
    }
  }

  return unique_mat;
}

bool all_joints_within_limits(const Vector7d & q, const VFA7Geom & geom, double tol = 1e-9)
{
  for (int i = 0; i < 7; ++i) {
    if (std::isnan(q(i)) || std::isinf(q(i))) {
      return false;
    }
    if (q(i) < geom.joint_min(i) - tol || q(i) > geom.joint_max(i) + tol) {
      return false;
    }
  }
  return true;
}

Eigen::Vector3d rotation_log_vector(const Eigen::Matrix3d & r_err)
{
  Eigen::AngleAxisd aa(r_err);
  if (!std::isfinite(aa.angle()) || std::abs(aa.angle()) < 1e-12) {
    return Eigen::Vector3d::Zero();
  }
  return aa.axis() * aa.angle();
}

bool pose_close(
  const Eigen::Matrix4d & target, const Eigen::Matrix4d & current, double pos_tol,
  double rot_tol)
{
  const double pos_err = (target.block<3, 1>(0, 3) - current.block<3, 1>(0, 3)).norm();
  const double rot_err = vfa7_rotation_error(target.block<3, 3>(0, 0), current.block<3, 3>(0, 0));
  return pos_err <= pos_tol && rot_err <= rot_tol;
}

Eigen::Matrix<double, 6, 1> pose_error_twist(
  const Eigen::Matrix4d & target,
  const Eigen::Matrix4d & current)
{
  Eigen::Matrix<double, 6, 1> err = Eigen::Matrix<double, 6, 1>::Zero();
  err.head<3>() = target.block<3, 1>(0, 3) - current.block<3, 1>(0, 3);
  const Eigen::Matrix3d r_err = target.block<3, 3>(0, 0) * current.block<3, 3>(0, 0).transpose();
  err.tail<3>() = rotation_log_vector(r_err);
  return err;
}

Eigen::Matrix<double, 6, 1> weighted_pose_error_twist(
  const Eigen::Matrix4d & target,
  const Eigen::Matrix4d & current,
  const VFA7Geom & geom)
{
  Eigen::Matrix<double, 6, 1> err = pose_error_twist(target, current);
  err.head<3>() *= geom.fallback_pos_weight;
  err.tail<3>() *= geom.fallback_rot_weight;
  return err;
}

double deg_to_rad(double deg)
{
  return deg * kPi / 180.0;
}

Eigen::Matrix3d rpy_deg_to_rotation(const VFA7ArmMountRPYDeg & rpy_deg)
{
  const double rx = deg_to_rad(rpy_deg.rx);
  const double ry = deg_to_rad(rpy_deg.ry);
  const double rz = deg_to_rad(rpy_deg.rz);
  return vfa7_rotz(rz) * vfa7_roty(ry) * vfa7_rotx(rx);
}

Eigen::Matrix3d get_mount_rotation(bool right_arm)
{
  std::lock_guard<std::mutex> lock(g_mount_mtx);
  if (!g_mount_config.enabled) {
    return Eigen::Matrix3d::Identity();
  }
  return right_arm ? rpy_deg_to_rotation(g_mount_config.right_rpy_deg) :
         rpy_deg_to_rotation(g_mount_config.left_rpy_deg);
}

Eigen::Matrix4d apply_mount_rotation(const Eigen::Matrix4d & t_solver, bool right_arm)
{
  Eigen::Matrix4d t_out = t_solver;
  const Eigen::Matrix3d r_mount = get_mount_rotation(right_arm);
  t_out.block<3, 3>(0, 0) = r_mount * t_solver.block<3, 3>(0, 0);
  t_out.block<3, 1>(0, 3) = r_mount * t_solver.block<3, 1>(0, 3);
  return t_out;
}

Eigen::Matrix4d remove_mount_rotation(const Eigen::Matrix4d & t_user, bool right_arm)
{
  Eigen::Matrix4d t_solver = t_user;
  const Eigen::Matrix3d r_mount = get_mount_rotation(right_arm); //装配的旋转矩阵
  const Eigen::Matrix3d r_mount_inv = r_mount.transpose();
  t_solver.block<3, 3>(0, 0) = r_mount_inv * t_user.block<3, 3>(0, 0);
  t_solver.block<3, 1>(0, 3) = r_mount_inv * t_user.block<3, 1>(0, 3);
  return t_solver;
}

Eigen::Matrix3d urdf_rpy_rotation(double roll, double pitch, double yaw)
{
  return vfa7_rotz(yaw) * vfa7_roty(pitch) * vfa7_rotx(roll);
}

Eigen::Matrix4d fk_virtual_left_user_no_mount(const Vector7d & q_user)
{
  const VFA7Geom geom = get_vfa7_geom();
  const std::array<Eigen::Vector3d, 7> xyz = { //DH参数中的d
    Eigen::Vector3d(0.0, 0.0, geom.d1), //1
    Eigen::Vector3d(0.0, 0.0, 0.0),//2
    Eigen::Vector3d(0.0, 0.0, geom.d3),//3
    Eigen::Vector3d(0.0, 0.0, 0.0),//4
    Eigen::Vector3d(0.0, 0.0, geom.d5),//5
    Eigen::Vector3d(0.0, 0.0, 0.0),//6
    Eigen::Vector3d(0.0, 0.0, 0.0)};//7

  const std::array<Eigen::Vector3d, 7> xyz_a = { //DH参数中的a
    Eigen::Vector3d(0.0, 0.0, 0.0), //1
    Eigen::Vector3d(0.0, 0.0, 0.0),//2
    Eigen::Vector3d(0.0, 0.0, 0.0),//3
    Eigen::Vector3d(geom.a4, 0.0, 0.0),//4
    Eigen::Vector3d(geom.a5, 0.0, 0.0),//5
    Eigen::Vector3d(0.0, 0.0, 0.0),//6
    Eigen::Vector3d(0.0, 0.0, 0.0)};//7

  const std::array<double, 7> theta_offset = {
    0.0,
    0.0,
    0.0,
    0.0,
    0.0,
    -kPi / 2.0,  // joint 6 DH theta offset
    kPi / 2.0   // joint 7 DH theta offset
  };


  const std::array<Eigen::Matrix3d, 7> origin_rot = { //DH参数中的alpha
    Eigen::Matrix3d::Identity(),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0)};

  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();

  for (int i = 0; i < 7; ++i) {
    // p += r * xyz[i];
    // r = r * origin_rot[i] * vfa7_rotz(q_user(i));
    r = r * origin_rot[i];
    p += r*xyz_a[i];
    r = r*vfa7_rotz(q_user(i)+ theta_offset[i]);
    p += r*xyz[i];
  }

  Eigen::Matrix4d t = Eigen::Matrix4d::Identity();
  t.block<3, 3>(0, 0) = r;
  t.block<3, 1>(0, 3) = p;
  return t;
}

Eigen::Matrix4d fk_virtual_right_user_no_mount(const Vector7d & q_user)
{
  const VFA7Geom geom = get_vfa7_geom();
  const std::array<Eigen::Vector3d, 7> xyz = {
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, geom.d1),
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, geom.d3),
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, geom.d5),
    Eigen::Vector3d(0.0, 0.0, 0.0)};
  const std::array<Eigen::Matrix3d, 7> origin_rot = {
    Eigen::Matrix3d::Identity(),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, kPi),
    urdf_rpy_rotation(kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, -kPi),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, -kPi / 2.0)};

  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();

  for (int i = 0; i < 7; ++i) {
    p += r * xyz[i];
    r = r * origin_rot[i] * vfa7_rotz(q_user(i));
  }

  Eigen::Matrix4d t = Eigen::Matrix4d::Identity();
  t.block<3, 3>(0, 0) = r;
  t.block<3, 1>(0, 3) = p;
  return t;
}

Eigen::Matrix4d fk_virtual_user_no_mount(const Vector7d & q_user, bool right_arm)
{
  if (!right_arm) {
    return fk_virtual_left_user_no_mount(q_user);
  }
  return fk_virtual_right_user_no_mount(q_user);
}

Vector7d right_user_to_analytic_joints(const Vector7d & q_user)
{
  Vector7d q = q_user; //right分析
  q(0) += kPi; //
  q(4) -= kPi;
  return vfa7_wrap_to_pi(q);
}

Vector7d analytic_to_right_user_joints(const Vector7d & q_analytic)
{
  Vector7d q = q_analytic;
  q(0) -= kPi;
  q(4) += kPi;
  return vfa7_wrap_to_pi(q);
}

Vector7d user_to_analytic_joints(const Vector7d & q_user, bool right_arm)
{
  if (!right_arm) {
    return q_user; //不是right 就直接返回
  }
  return right_user_to_analytic_joints(q_user);
}

Vector7d analytic_to_user_joints(const Vector7d & q_analytic, bool right_arm)
{
  if (!right_arm) {
    return q_analytic;
  }
  return analytic_to_right_user_joints(q_analytic);
}

bool is_vfa7_analytic_failure(const VFA7IKSolution & sol)
{
  return !sol.ik_success;
}

bool is_singularity_error(const std::string & err_msg)
{
  return err_msg.find("singularity") != std::string::npos ||
         err_msg.find("Singularity") != std::string::npos;
}

// SingularType classify_target_singularity(const Eigen::Matrix4d & t07, const VFA7Geom & geom)
// {
//   // 基于肩-腕几何关系估计肘部圆半径。
//   // 半径接近 0 代表肘部奇异（手臂接近拉直或折叠极限）。
//   /*
//   p07      = 虚拟末端/腕部目标点的位置，三维坐标
//   shoulder = 肩关节点的位置，三维坐标
//   sw       = 从肩指向腕的向量
//   l        = sw 的长度，也就是肩到腕的直线距离


//   base 原点
//    |
//    | d1 = 174.5 mm
//    |
//   肩关节中心
//     |
//     | d3
//     |
//   肘关节
//     |
//     | d5
//     |
//   腕/虚拟末端
//   */
//   const Eigen::Vector3d p07 = t07.block<3, 1>(0, 3); //x y z
//   const Eigen::Vector3d shoulder(0.0, 0.0, geom.d1);//base-1-2 肩关节中心在基坐标系里的位置 = (0, 0, d1)
//   const Eigen::Vector3d sw = p07 - shoulder;
//   const double l = sw.norm(); //肩点 -> 腕点 的直线距离 l = sqrt((x2 - x1)^2 + (y2 - y1)^2 + (z2 - z1)^2)
//   if (l < 1e-12) {
//     return SingularType::kElbow; //kElbow：目标位姿落在肘部奇异附近
//   }
//   /*
//         E
//      /|
//  d3 / | radius
//    /  |
//   S---C---------W
//     ell

//   S 到 E = d3
// E 到 W = d5
// S 到 W = l
// S 到 C = ell
// C 到 E = radius

// d5^2 = d3^2 + l^2 - 2 * d3 * l * cos(angle)
// ell = d3 * cos(angle)


// SE^2 = SC^2 + CE^2
// d3^2 = ell^2 + radius^2
// radius^2 = d3^2 - ell^2
// radius = sqrt(d3^2 - ell^2)

// ell 算的是：从肩点 S 沿着肩腕连线走到圆心 C 的距离。
// radius 算的是：肘点 E 围绕肩腕连线那一圈的半径。
//   */
//   const double ell = (geom.d3 * geom.d3 - geom.d5 * geom.d5 + l * l) / (2.0 * l);
//   const double r2 = geom.d3 * geom.d3 - ell * ell;
//   const double radius = std::sqrt(std::max(r2, 0.0));
//   if (radius < geom.elbow_sing_thresh) {
//     return SingularType::kElbow;
//   }
//   return SingularType::kNone;
// }
SingularType classify_target_singularity(const Eigen::Matrix4d & t07, const VFA7Geom & geom)
{
  const Eigen::Vector3d p07 = t07.block<3, 1>(0, 3);
  const Eigen::Vector3d shoulder(0.0, 0.0, geom.d1);

  const Eigen::Vector3d sw = p07 - shoulder;
  const double l = sw.norm();

  if (l < 1e-12) {
    return SingularType::kElbow;
  }

  // 当前 FK/IK 的真实几何：
  //
  // W - S = A(q4) * z3 + B(q4) * x3
  //
  // A(q4) = d3 - a5*sin(q4) + d5*cos(q4)
  // B(q4) = a4 + a5*cos(q4) + d5*sin(q4)
  //
  // l^2 = A^2 + B^2
  //
  // 展开：
  // M*cos(q4) + N*sin(q4) = K

  const double d3 = geom.d3;
  const double d5 = geom.d5;
  const double a4 = geom.a4;
  const double a5 = geom.a5;

  const double M = 2.0 * (d3 * d5 + a4 * a5);
  const double N = 2.0 * (a4 * d5 - d3 * a5);
  const double C = d3 * d3 + d5 * d5 + a4 * a4 + a5 * a5;
  const double K = l * l - C;

  const double R = std::hypot(M, N);
  if (R < 1e-12) {
    return SingularType::kElbow;
  }

  const double ratio_raw = K / R;

  // 超出真实几何可达范围。
  // 这里 enum 里没有 kOutOfWorkspace，所以暂时返回 kElbow，
  // 让 pipeline 走 DLS/fallback。
  if (ratio_raw > 1.0 + 1e-9 || ratio_raw < -1.0 - 1e-9) {
    return SingularType::kElbow;
  }

  const double ratio = clamp_scalar(ratio_raw, -1.0, 1.0);
  const double delta = std::atan2(N, M);
  const double beta = std::acos(ratio);

  const double q4_a = vfa7_wrap_to_pi(delta + beta);
  const double q4_b = vfa7_wrap_to_pi(delta - beta);

  bool has_non_singular_branch = false;

  for (const double q4 : {q4_a, q4_b}) {
    const double c4 = std::cos(q4);
    const double s4 = std::sin(q4);

    const double B = a4 + a5 * c4 + d5 * s4;

    // E 点到 S-W 轴线的半径：
    // E - S = d3 * z3
    // z3 = (A/l)*usw + (B/l)*u_elbow
    // 所以 radius = d3 * |B| / l
    const double radius = std::abs(d3 * B / l);

    if (radius >= geom.elbow_sing_thresh) {
      has_non_singular_branch = true;
      break;
    }
  }

  if (!has_non_singular_branch) {
    return SingularType::kElbow;
  }

  return SingularType::kNone;
}

VFA7IKSolution solve_elbow_singularity(const IKDispatchContext & ctx)
{
  // 肘部奇异优先策略：
  // 1) 若上一帧关节已能满足目标位姿，直接沿用上一帧（最连续）。
  // 2) 否则尝试零位姿的规范解。
  // 3) 再失败时交由上层数值 fallback 处理。
  VFA7IKSolution result;
  result.q_end = ctx.q_prev_user;

  if (!std::isnan(ctx.q_prev_solver(0)) &&
    pose_close(ctx.target, fk_virtual_user_no_mount(ctx.q_prev_user, ctx.right_arm), 1e-6, 1e-6))
  {
    result.q_end = ctx.q_prev_user;
    result.q_all = {ctx.q_prev_user};
    result.ik_success = true;
    result.err_msg = "Elbow singularity handled by previous state projection";
    result.solve_source = "singular";
    result.solve_stage = "previous-state-projection";
    return result;
  }

  const Vector7d q_zero = Vector7d::Zero();
  if (pose_close(ctx.target, fk_virtual_user_no_mount(q_zero, ctx.right_arm), 1e-6, 1e-6)) {
    result.q_end = q_zero;
    result.q_all = {q_zero};
    result.ik_success = true;
    result.err_msg = "Elbow singularity handled by canonical zero solution";
    result.solve_source = "singular";
    result.solve_stage = "canonical-zero";
    return result;
  }

  result.err_msg = "Elbow singularity";
  result.solve_source = "singular";
  result.solve_stage = "elbow-unresolved";
  return result;
}

VFA7IKSolution solve_singular_region(const IKDispatchContext & ctx, SingularType type)
{
  // 奇异区分发入口。当前仅对肘部奇异做特化处理。
  switch (type) {
    case SingularType::kElbow:
      return solve_elbow_singularity(ctx);
    case SingularType::kNone:
    default:
      break;
  }

  VFA7IKSolution result;
  result.q_end = ctx.q_prev_user;
  result.err_msg = "Unhandled singularity";
  result.solve_source = "singular";
  result.solve_stage = "unhandled";
  return result;
}

Vector7d limit_joint_step(const Vector7d & dq, const VFA7Geom & geom)
{
  Vector7d dq_limited = dq;
  for (int i = 0; i < 7; ++i) {
    const double max_step = std::max(0.0, geom.fallback_max_joint_step(i));
    dq_limited(i) = clamp_scalar(dq_limited(i), -max_step, max_step);
  }
  return dq_limited;
}

Vector7d enforce_continuity_step(
  const Vector7d & q_candidate, const Vector7d & q_prev, const VFA7Geom & geom, double step_scale)
{
  // 连续性约束：
  // - 先按 q_prev 对候选解做 2pi 展开，避免角度跳变
  // - 再按每轴最大步长限幅，抑制单周期突变
  // - 最后裁剪到关节限位
  Vector7d q_cont = q_candidate;
  vfa7_vector_unwrapping(q_cont, q_prev);
  Vector7d dq = q_cont - q_prev;

  for (int i = 0; i < 7; ++i) {
    const double base = std::max(0.0, geom.fallback_max_joint_step(i));
    const double max_step = std::max(1e-6, step_scale * base);
    dq(i) = clamp_scalar(dq(i), -max_step, max_step);
  }

  q_cont = q_prev + dq;
  vfa7_clamp_joint_limits(q_cont, geom);
  return q_cont;
}

VFA7IKSolution apply_continuity_constraints_to_solution(
  const VFA7IKSolution & input, const IKDispatchContext & ctx, double step_scale,
  const std::string & tag)
{
  // 对已成功的 IK 结果追加“运动连续性”后处理。
  // 仅在上一帧有效时启用，避免对首次求解造成不必要干预。
  VFA7IKSolution out = input;
  if (!out.ik_success || !ctx.prev_within_limits) {
    return out;
  }

  const VFA7Geom geom = get_vfa7_geom();
  out.q_end = enforce_continuity_step(out.q_end, ctx.q_prev_user, geom, step_scale);
  out.q_all = {out.q_end};
  if (!tag.empty()) {
    if (!out.err_msg.empty()) {
      out.err_msg += " | ";
    }
    out.err_msg += tag;
  }
  if (out.solve_stage.empty()) {
    out.solve_stage = tag;
  } else if (!tag.empty()) {
    out.solve_stage += " | " + tag;
  }
  return out;
}

VFA7IKSolution postprocess_common_to_user_solution(
  const VFA7IKSolution & sol_common,
  const IKDispatchContext & ctx)
{
  VFA7IKSolution sol_user = sol_common;
  if (!sol_common.ik_success) {
    sol_user.q_end = ctx.q_prev_user;
    if (sol_user.solve_source.empty()) {
      sol_user.solve_source = "analytic";
    }
    if (sol_user.solve_stage.empty()) {
      sol_user.solve_stage = "analytic-failed";
    }
    return sol_user;
  }
  if (sol_user.solve_source.empty()) {
    sol_user.solve_source = "analytic";
  }
  if (sol_user.solve_stage.empty()) {
    sol_user.solve_stage = "postprocess";
  }

  sol_user.q_all.clear();
  for (const auto & q_analytic : sol_common.q_all) {
    Vector7d q_user = analytic_to_user_joints(q_analytic, ctx.right_arm);
    if (ctx.prev_within_limits) {
      vfa7_vector_unwrapping(q_user, ctx.q_prev_user);
    }
    sol_user.q_all.push_back(q_user);
  }

  sol_user.q_end = analytic_to_user_joints(sol_common.q_end, ctx.right_arm);
  if (ctx.prev_within_limits) {
    vfa7_vector_unwrapping(sol_user.q_end, ctx.q_prev_user);
  }

  if (ctx.prev_within_limits &&
    vfa7_joint_movement_distance(sol_user.q_end, ctx.q_prev_user) >= kPi)
  {
    sol_user.q_end = ctx.q_prev_user;
    sol_user.ik_success = false;
    sol_user.err_msg = "Best IK branch exceeds motion continuity threshold";
    sol_user.solve_source = "analytic";
    sol_user.solve_stage = "continuity-reject";
  }
  return sol_user;
}
}  // namespace

VFA7Geom get_vfa7_geom()
{
  return VFA7Geom{};
}

void vfa7_set_mount_enabled(bool enabled)
{
  std::lock_guard<std::mutex> lock(g_mount_mtx);
  g_mount_config.enabled = enabled;
}

bool vfa7_is_mount_enabled()
{
  std::lock_guard<std::mutex> lock(g_mount_mtx);
  return g_mount_config.enabled;
}

void vfa7_set_mount_rpy_deg(bool right_arm, double rx_deg, double ry_deg, double rz_deg)
{
  std::lock_guard<std::mutex> lock(g_mount_mtx);
  VFA7ArmMountRPYDeg & rpy = right_arm ? g_mount_config.right_rpy_deg : g_mount_config.left_rpy_deg;
  rpy.rx = rx_deg;
  rpy.ry = ry_deg;
  rpy.rz = rz_deg;
}

VFA7ArmMountRPYDeg vfa7_get_mount_rpy_deg(bool right_arm)
{
  std::lock_guard<std::mutex> lock(g_mount_mtx);
  return right_arm ? g_mount_config.right_rpy_deg : g_mount_config.left_rpy_deg;
}

void vfa7_set_known_mount_rpy_deg()
{
  std::lock_guard<std::mutex> lock(g_mount_mtx);
  g_mount_config.left_rpy_deg = VFA7ArmMountRPYDeg{90.0, 0.0, 180.0};
  g_mount_config.right_rpy_deg = VFA7ArmMountRPYDeg{90.0, 0.0, 0.0};
}

double vfa7_wrap_to_pi(double a)
{
  return std::atan2(std::sin(a), std::cos(a));
}

Eigen::Vector3d vfa7_wrap_to_pi(const Eigen::Vector3d & v)
{
  Eigen::Vector3d r = v;
  for (int i = 0; i < 3; ++i) {
    r(i) = vfa7_wrap_to_pi(r(i));
  }
  return r;
}

Vector7d vfa7_wrap_to_pi(const Vector7d & v)
{
  Vector7d r = v;
  for (int i = 0; i < 7; ++i) {
    r(i) = vfa7_wrap_to_pi(r(i));
  }
  return r;
}

double vfa7_rotation_error(const Eigen::Matrix3d & ra, const Eigen::Matrix3d & rb)
{
  Eigen::Matrix3d r = ra.transpose() * rb;
  double c = clamp_scalar((r.trace() - 1.0) * 0.5, -1.0, 1.0);
  return std::acos(c);
}

double vfa7_joint_distance(const Vector7d & q, const Vector7d & q_prev)
{
  Vector7d dq = vfa7_wrap_to_pi(Vector7d(q - q_prev));
  return dq.squaredNorm();
}

double vfa7_joint_movement_distance(const Vector7d & q, const Vector7d & q_prev)
{
  double distance = 0.0;
  for (int i = 0; i < 7; ++i) {
    double diff = q(i) - q_prev(i);
    if (diff > kPi) {
      diff -= 2.0 * kPi;
    } else if (diff < -kPi) {
      diff += 2.0 * kPi;
    }
    distance += std::abs(diff);
  }
  return distance;
}

void vfa7_vector_unwrapping(Vector7d & q_end, const Vector7d & q_now)
{
  for (int i = 0; i < 7; ++i) {
    double diff = q_end(i) - q_now(i);
    while (diff > kPi) {
      diff -= 2.0 * kPi;
      q_end(i) -= 2.0 * kPi;
    }
    while (diff < -kPi) {
      diff += 2.0 * kPi;
      q_end(i) += 2.0 * kPi;
    }
  }
}

void vfa7_clamp_joint_limits(Vector7d & q, const VFA7Geom & geom)
{
  for (int i = 0; i < 7; ++i) {
    q(i) = clamp_scalar(q(i), geom.joint_min(i), geom.joint_max(i));
  }
}

Eigen::Matrix3d vfa7_rotz(double th)
{
  const double c = std::cos(th);
  const double s = std::sin(th);
  Eigen::Matrix3d r;
  r << c, -s, 0.0,
    s, c, 0.0,
    0.0, 0.0, 1.0;
  return r;
}

Eigen::Matrix3d vfa7_rotx(double th)
{
  const double c = std::cos(th);
  const double s = std::sin(th);
  Eigen::Matrix3d r;
  r << 1.0, 0.0, 0.0,
    0.0, c, -s,
    0.0, s, c;
  return r;
}

Eigen::Matrix3d vfa7_roty(double th)
{
  const double c = std::cos(th);
  const double s = std::sin(th);
  Eigen::Matrix3d r;
  r << c, 0.0, s,
    0.0, 1.0, 0.0,
    -s, 0.0, c;
  return r;
}

Eigen::Matrix3d vfa7_rotz_rotx_fast(double theta, int alpha_code)
{
  if (alpha_code == 0) {
    return vfa7_rotz(theta);
  }
  if (alpha_code > 0) {
    return vfa7_rotz(theta) * vfa7_rotx(kPi / 2.0);
  }
  return vfa7_rotz(theta) * vfa7_rotx(-kPi / 2.0);
}

Eigen::Matrix4d vfa7_fk_virtual(const double q[7])
{
  return vfa7_fk_virtual(Eigen::Map<const Vector7d>(q));
}

Eigen::Matrix4d vfa7_fk_virtual(const Vector7d & q)
{
  return fk_virtual_left_user_no_mount(q);
}

Eigen::Matrix4d vfa7_fk_virtual(const Vector7d & q, bool right_arm)
{
  const Eigen::Matrix4d t_solver = fk_virtual_user_no_mount(q, right_arm);
  return apply_mount_rotation(t_solver, right_arm);
}

// Eigen::Matrix4d vfa7_virtual_to_tool()
// {
//   const VFA7Geom geom = get_vfa7_geom();
//   Eigen::Matrix4d t = Eigen::Matrix4d::Identity();
//   // Match URDF fixed joint Joint_lt:
//   // xyz = (0.118, 0, 0) m, rpy = (0, -pi/2, pi) rad.
//   // Solver uses mm, so translation is +geom.tool_z on local X.
//   t.block<3, 3>(0, 0) = vfa7_rotz(kPi) * vfa7_roty(kPi / 2.0);
//   t.block<3, 3>(0, 0) <<
//   0.0,  -1.0, 0.0,
//   0.0, 0.0,  1.0,
//  1.0,  0.0,  0.0;

//   t(2, 3) = geom.tool_z;
//   return t;
// }

Eigen::Matrix4d vfa7_virtual_to_tool()
{
  const VFA7Geom geom = get_vfa7_geom();

  // 第 8 行改进 DH:
  // alpha = +90 deg
  // a     = 0
  // theta = +90 deg
  // d     = geom.tool_z = 97 mm
  //
  // Modified DH:
  // T_8 = Rx(alpha) * Tx(a) * Rz(theta) * Tz(d)

  const double alpha = kPi / 2.0;
  const double theta = kPi / 2.0;
  const double a = 0.0;
  const double d = geom.tool_z;

  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();

  // 1. Rx(alpha)
  r = r * vfa7_rotx(alpha);

  // 2. Tx(a)
  p += r * Eigen::Vector3d(a, 0.0, 0.0);

  // 3. Rz(theta)
  r = r * vfa7_rotz(theta);

  // 4. Tz(d)
  p += r * Eigen::Vector3d(0.0, 0.0, d);

  Eigen::Matrix4d t = Eigen::Matrix4d::Identity();
  t.block<3, 3>(0, 0) = r;
  t.block<3, 1>(0, 3) = p;
  return t;
}
// Eigen::Matrix4d vfa7_virtual_to_tool()
// {
//   const VFA7Geom geom = get_vfa7_geom();

//   Eigen::Matrix4d t = Eigen::Matrix4d::Identity();

//   // Current virtual frame at q=0:
//   // R07 = diag(1, -1, -1)
//   //
//   // Desired tool frame at q=0:
//   // R0_tool = Identity
//   //
//   // Therefore:
//   // R7_tool = R07^T * R0_tool = diag(1, -1, -1)
//   t.block<3, 3>(0, 0) <<
//     1.0,  0.0,  0.0,
//     0.0, -1.0,  0.0,
//     0.0,  0.0, -1.0;

//   // Current virtual origin at q=0:
//   // p07 = [0, 0, 760.5]
//   //
//   // Desired tool origin at q=0:
//   // p0_tool = [0, 0, 857.5]
//   //
//   // World displacement is [0, 0, +97].
//   // Since z7 points to world -Z, this is [0, 0, -97] in frame 7.
//   t.block<3, 1>(0, 3) <<
//     0.0,
//     0.0,
//    -geom.tool_z;

//   return t;
// }
// Eigen::Matrix4d vfa7_virtual_to_tool()
// {
//   const VFA7Geom geom = get_vfa7_geom();

//   Eigen::Matrix4d t = Eigen::Matrix4d::Identity();

//   // frame7 -> frame8/tool 的固定旋转
//   // 按当前 FK/DH 风格：
//   // r = r * Rx(alpha)
//   // r = r * Rz(theta)
//   const Eigen::Matrix3d R =
//     vfa7_rotx(kPi / 2.0) * vfa7_rotz(kPi / 2.0);

//   t.block<3, 3>(0, 0) = R;

//   // 沿“旋转后的新 z 轴”移动 +tool_z。
//   // 注意：p 必须用 frame7 表达，所以要乘 R。
//   t.block<3, 1>(0, 3) =
//     R * Eigen::Vector3d(0.0, 0.0, geom.tool_z);

//   return t;
// }

// Eigen::Matrix4d vfa7_virtual_to_tool()
// {
//   const VFA7Geom geom = get_vfa7_geom();

//   Eigen::Matrix4d t = Eigen::Matrix4d::Identity();

//   // URDF fixed joint:
//   // xyz is expressed in parent frame.
//   // rpy uses Rz(yaw) * Ry(pitch) * Rx(roll).
//   t.block<3, 3>(0, 0) =
//     urdf_rpy_rotation(0.0, -kPi / 2.0, kPi);

//   // 注意：如果 URDF 是 0.118m，这里应该是 118.0，不是 97.0。
//   t.block<3, 1>(0, 3) =
//     Eigen::Vector3d(geom.tool_z, 0.0, 0.0);

//   return t;
// }

Eigen::Matrix4d vfa7_tool_to_virtual()
{
  return vfa7_virtual_to_tool().inverse();
}

Eigen::Matrix4d vfa7_fk_tool(const Vector7d & q)
{
  return vfa7_fk_virtual(q) * vfa7_virtual_to_tool();
}

Eigen::Matrix4d vfa7_fk_tool(const Vector7d & q, bool right_arm)
{
  return vfa7_fk_virtual(q, right_arm) * vfa7_virtual_to_tool();
}

Eigen::Matrix<double, 6, 7> numerical_jacobian(
  const Vector7d & q, bool right_arm,
  const VFA7Geom & geom)
{
  const double h = geom.fallback_fd_step;
  Eigen::Matrix<double, 6, 7> j = Eigen::Matrix<double, 6, 7>::Zero();
  const Eigen::Matrix4d t0 = fk_virtual_user_no_mount(q, right_arm);
  for (int i = 0; i < 7; ++i) {
    Vector7d qh = q;
    qh(i) += h;
    const Eigen::Matrix4d th = fk_virtual_user_no_mount(qh, right_arm);
    j.col(i) = weighted_pose_error_twist(th, t0, geom) / h;
  }
  return j;
}

VFA7IKSolution numerical_ik_fallback(
  const Eigen::Matrix4d & target, const Vector7d & q_init,
  bool right_arm, const std::string & reason)
{
  // DLS（阻尼最小二乘）数值兜底：
  // 在解析 IK 失败或进入奇异区域时，迭代逼近目标位姿。
  // 通过阻尼项和步长限制提升稳定性，避免奇异处发散。
  const VFA7Geom geom = get_vfa7_geom();

  Vector7d q = q_init;//初始joint
  VFA7IKSolution sol;

  for (int iter = 0; iter < geom.fallback_max_iterations; ++iter) {
    const Eigen::Matrix4d t_cur = fk_virtual_user_no_mount(q, right_arm); //初始位置算下来的 笛卡尔
    const Eigen::Matrix<double, 6, 1> raw_err = pose_error_twist(target, t_cur);
    const Eigen::Matrix<double, 6, 1> err = weighted_pose_error_twist(target, t_cur, geom); //err 是加权后的误差 用来真正参与 DLS 迭代计算。
    if (raw_err.head<3>().norm() <= geom.fallback_accept_pos_tol &&
      raw_err.tail<3>().norm() <= geom.fallback_accept_rot_tol)
    {
      sol.ik_success = true;
      sol.q_end = q;
      sol.q_all = {q};
      sol.err_msg = reason + " -> numerical fallback converged";
      return sol;
    }

    const Eigen::Matrix<double, 6, 7> j = numerical_jacobian(q, right_arm, geom);
    const Eigen::Matrix<double, 7, 6> jt = j.transpose();
    // DLS 核心：dq = J^T (J J^T + λ²I)^-1 e
    const Eigen::Matrix<double, 6, 6> h =
      j * jt + geom.fallback_lambda * geom.fallback_lambda *
      Eigen::Matrix<double, 6, 6>::Identity();
    const Vector7d dq =
      limit_joint_step(geom.fallback_step_scale * jt * h.fullPivLu().solve(err), geom);
    q += dq;
    q = vfa7_wrap_to_pi(q);

    for (int i = 0; i < 7; ++i) {
      q(i) = clamp_scalar(q(i), geom.joint_min(i), geom.joint_max(i));
    }
  }

  const Eigen::Matrix4d t_end = fk_virtual_user_no_mount(q, right_arm);
  if (pose_close(target, t_end, geom.fallback_accept_pos_tol, geom.fallback_accept_rot_tol)) {
    sol.ik_success = true;
    sol.q_end = q;
    sol.q_all = {q};
    sol.err_msg = reason + " -> numerical fallback accepted terminal iterate";
    return sol;
  }

  sol.ik_success = false;
  sol.q_end = q_init;
  sol.err_msg = reason + " -> numerical fallback failed";
  return sol;
}

bool should_trigger_numerical_fallback(const VFA7IKSolution & sol)
{
  // 仅在典型“可由数值法挽救”的失败类型下触发 fallback。
  if (sol.ik_success) {
    return false;
  }
  return sol.err_msg.find("singularity") != std::string::npos ||
         sol.err_msg.find("Singularity") != std::string::npos ||
         sol.err_msg.find("workspace") != std::string::npos ||
         sol.err_msg.find("No IK solution") != std::string::npos;
}

std::pair<Eigen::Matrix3d, Eigen::Vector3d> vfa7_R03_p03_fast(
  double th1, double th2, double th3,
  const VFA7Geom & geom)
{
  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();

  // r = r * vfa7_rotz(th1);
  // p += r.col(2) * geom.d1;
  // r = r * vfa7_rotx(0.0) * vfa7_rotz(th2);
  // r = r * vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th3);
  // p += r.col(2) * geom.d3;

  // link 1:
  // origin_rot[0] = I
  // a1 = 0
  // theta1 = th1
  // d1 = geom.d1
  r = r * vfa7_rotz(th1);
  p += r * Eigen::Vector3d(0.0, 0.0, geom.d1);

  // link 2:
  // origin_rot[1] = Rx(-90)
  // theta2 = th2
  r = r * vfa7_rotx(-kPi / 2.0);
  r = r * vfa7_rotz(th2);

  // link 3:
  // origin_rot[2] = Rx(+90)
  // theta3 = th3
  // d3 = geom.d3
  r = r * vfa7_rotx(kPi / 2.0);
  r = r * vfa7_rotz(th3);
  p += r * Eigen::Vector3d(0.0, 0.0, geom.d3);

  
  return {r, p};
}

double vfa7_compute_arm_angle_from_q(const Vector7d & q)//从上一帧关节角里，提取一个“冗余参数 phi”
{
  /*
    base-S-E-W
      d1 d3  d5
      SE =d3
      EW =d5
  */
  const VFA7Geom geom = get_vfa7_geom();

  auto [r03, e] = vfa7_R03_p03_fast(q(0), q(1), q(2), geom);
  (void)r03;

  Eigen::Matrix4d t07 = fk_virtual_left_user_no_mount(q);
  Eigen::Matrix3d r07 = t07.block<3, 3>(0, 0);
  Eigen::Vector3d p07 = t07.block<3, 1>(0, 3);
  Eigen::Vector3d z7 = r07.col(2);

  // S: shoulder point
  Eigen::Vector3d s(0.0, 0.0, geom.d1);

  Eigen::Vector3d w = p07;
  Eigen::Vector3d sw = w - s;
  const double l = sw.norm();
  if (l < 1e-12) {
    return 0.0;
  }
  /*
          E
     /|
 d3 / | radius 
   /  |
  S---C---------W
    ell

    CE 是u1,u1t
    usw 是usw
    u2垂直与u1和usw
     u_phi 从C指向e的单位向量
  */
  // Eigen::Vector3d usw = sw / l; //肩到腕的单位向量
  // const double ell = (geom.d3 * geom.d3 - geom.d5 * geom.d5 + l * l) / (2.0 * l);
  // const double r2 = geom.d3 * geom.d3 - ell * ell;
  // const double radius = std::sqrt(std::max(r2, 0.0));
  // if (radius < 1e-10) {
  //   return 0.0;
  // }

  // Eigen::Vector3d c = s + ell * usw;

  // Eigen::Vector3d u1t(1.0, 0.0, 0.0);
  // u1t -= (u1t.dot(usw)) * usw; // Gram-Schmidt 正交化：得到与usw垂直的向量 u1t
  // if (u1t.norm() < 1e-9) {
  //   u1t = Eigen::Vector3d(0.0, 1.0, 0.0);
  //   u1t -= (u1t.dot(usw)) * usw;
  //   if (u1t.norm() < 1e-9) {
  //     u1t = Eigen::Vector3d(0.0, 0.0, 1.0);
  //     u1t -= (u1t.dot(usw)) * usw;
  //   }
  // }

  // Eigen::Vector3d u1 = u1t.normalized(); //垂直单位向量 u1，指向肩腕连线所在平面内的某个方向。
  // Eigen::Vector3d u2 = usw.cross(u1); //叉乘，让u2垂直于u1和usw，形成一个右手坐标系 (u1, u2, usw)，其中u1和u2在肩腕连线所在的平面内，usw垂直于该平面。
  // Eigen::Vector3d u_phi = (e - c) / radius; //从圆心 c 指向肘点 e 的单位方向向量,e是通过FK算出来的肘部位置，c是肩到腕的连线上一个点，radius是肘部绕肩腕连线旋转的半径。u_phi 描述了肘部在肩腕连线所在平面内的位置。

  // const double cph = clamp_scalar(u_phi.dot(u1), -1.0, 1.0); //肘部位置在 u1 方向上的投影，代表了冗余参数 phi 的余弦值。通过 atan2(sph, cph) 可以得到 phi 的值，其中 sph 是肘部位置在 u2 方向上的投影，代表了 phi 的正弦值。
  // const double sph = clamp_scalar(u_phi.dot(u2), -1.0, 1.0); //肘部位置在 u2 方向上的投影，代表了冗余参数 phi 的正弦值。
  // (void)z7;
  // return std::atan2(sph, cph); //最后在u1-u2平面内，计算肘部位置相对于u1轴的角度，作为冗余参数 phi 的值返回。
  Eigen::Vector3d usw = sw / l; // 肩到腕的单位向量

  // 用真实 E 点投影，而不是旧 d3/d5 余弦定理。
  const double ell = (e - s).dot(usw);
  Eigen::Vector3d c = s + ell * usw;

  Eigen::Vector3d ce = e - c;
  const double radius = ce.norm();
  if (radius < 1e-10) {
    return 0.0;
  }

  Eigen::Vector3d u1t(1.0, 0.0, 0.0);
  u1t -= (u1t.dot(usw)) * usw;

  if (u1t.norm() < 1e-9) {
    u1t = Eigen::Vector3d(0.0, 1.0, 0.0);
    u1t -= (u1t.dot(usw)) * usw;
    if (u1t.norm() < 1e-9) {
      u1t = Eigen::Vector3d(0.0, 0.0, 1.0);
      u1t -= (u1t.dot(usw)) * usw;
    }
  }

  Eigen::Vector3d u1 = u1t.normalized();

  Eigen::Vector3d u2 = usw.cross(u1);
  if (u2.norm() < 1e-12) {
    return 0.0;
  }
  u2.normalize();

  Eigen::Vector3d u_phi = ce / radius;

  const double cph = clamp_scalar(u_phi.dot(u1), -1.0, 1.0);
  const double sph = clamp_scalar(u_phi.dot(u2), -1.0, 1.0);

  (void)z7;
  return std::atan2(sph, cph);
}

std::vector<Eigen::Vector3d> vfa7_solve_shoulder_two_branches(const Eigen::Matrix3d & r03_des)
{
  const Eigen::Vector3d z3 = r03_des.col(2);
  if (z3.norm() < 1e-12) {
    return {};
  }
  const Eigen::Vector3d z3n = z3.normalized();

  const double th1 = std::atan2(z3n(1), z3n(0));
  const double th2 = std::atan2(std::hypot(z3n(0), z3n(1)), z3n(2));
  const double s2 = std::sin(th2);
  const double th3 = (std::abs(s2) < 1e-12) ? 0.0 :
    std::atan2(r03_des(2, 1) / s2, -r03_des(2, 0) / s2);

  Eigen::Vector3d sol1, sol2;
  sol1 << th1, th2, th3;
  sol2 << th1 + kPi, -th2, th3 + kPi;
  return {vfa7_wrap_to_pi(sol1), vfa7_wrap_to_pi(sol2)};
}

double vfa7_compute_shoulder_psi_from_R03(const Eigen::Matrix3d & r03_des, int c2_sign)
{
  Eigen::Vector3d x3 = r03_des.col(0);
  double psi_sh = 0.0;
  if (c2_sign >= 0) {
    psi_sh = std::atan2(x3(1), x3(0));
  } else {
    psi_sh = std::atan2(-x3(1), -x3(0));
  }
  return vfa7_wrap_to_pi(psi_sh);
}

Eigen::Vector3d vfa7_shoulder_project_from_prev(
  double psi_sh, int c2_sign,
  const Eigen::Vector3d & q_prev_sh, double th2_fixed)
{
  const double th1_prev = vfa7_wrap_to_pi(q_prev_sh(0));
  const double th3_prev = vfa7_wrap_to_pi(q_prev_sh(2));
  psi_sh = vfa7_wrap_to_pi(psi_sh);

  double th1 = 0.0;
  double th3 = 0.0;
  if (c2_sign >= 0) {
    th1 = 0.5 * (th1_prev + psi_sh - th3_prev);
    th3 = psi_sh - th1;
  } else {
    th1 = 0.5 * (th1_prev + th3_prev + psi_sh);
    th3 = th1 - psi_sh;
  }

  Eigen::Vector3d q_sh;
  q_sh << th1, th2_fixed, th3;
  return vfa7_wrap_to_pi(q_sh);
}

// VFA7WristSolutions vfa7_solve_wrist_all(const Eigen::Matrix3d & r47, double sing_thresh)
// {
//   VFA7WristSolutions res;
//   const double s6 = clamp_scalar(r47(1, 2), -1.0, 1.0);
//   const double c6_abs = std::hypot(r47(1, 0), r47(1, 1));

//   if (c6_abs > sing_thresh) {
//     res.is_sing = false;
//     const double th6a = std::atan2(s6, c6_abs);
//     const double th6b = std::atan2(s6, -c6_abs);
//     const double c6a = std::cos(th6a);
//     const double c6b = std::cos(th6b);

//     Eigen::Vector3d sol1, sol2;
//     sol1 << std::atan2(r47(2, 2), r47(0, 2)),
//       th6a,
//       std::atan2(r47(1, 1) / c6a, -r47(1, 0) / c6a);
//     sol2 << std::atan2(-r47(2, 2), -r47(0, 2)),
//       th6b,
//       std::atan2(r47(1, 1) / c6b, -r47(1, 0) / c6b);
//     res.sols = {vfa7_wrap_to_pi(sol1), vfa7_wrap_to_pi(sol2)};
//   } else {
//     res.is_sing = true;
//     if (s6 >= 0.0) {
//       res.th6_sing = kPi / 2.0;
//       res.psi = std::atan2(r47(0, 0), r47(2, 0));
//     } else {
//       res.th6_sing = -kPi / 2.0;
//       res.psi = std::atan2(-r47(0, 0), -r47(2, 0));
//     }
//     res.psi = vfa7_wrap_to_pi(res.psi);

//     Eigen::Vector3d sol1, sol2;
//     sol1 << res.psi, res.th6_sing, 0.0;
//     sol2 << 0.0, res.th6_sing, res.psi;
//     res.sols = {vfa7_wrap_to_pi(sol1), vfa7_wrap_to_pi(sol2)};
//   }

//   return res;
// }
// VFA7WristSolutions vfa7_solve_wrist_all(const Eigen::Matrix3d & r47, double sing_thresh)
// {
//   VFA7WristSolutions res;

//   // 当前 FK 第5/6/7轴旋转链：
//   //
//   // R47 =
//   //   Rx(+90) * Rz(q5) *
//   //   Rx(-90) * Rz(q6) *
//   //   Rx(-90) * Rz(q7)
//   //
//   // 展开后关键元素：
//   //
//   // R47(0,2) = -sin(q6) * cos(q5)
//   // R47(1,2) =  cos(q6)
//   // R47(2,2) = -sin(q5) * sin(q6)
//   //
//   // R47(1,0) =  sin(q6) * cos(q7)
//   // R47(1,1) = -sin(q6) * sin(q7)

//   const double c6 = clamp_scalar(r47(1, 2), -1.0, 1.0);
//   const double s6_abs = std::hypot(r47(0, 2), r47(2, 2));

//   if (s6_abs > sing_thresh) {
//     res.is_sing = false;

//     const double s6_a = s6_abs;
//     const double s6_b = -s6_abs;

//     {
//       const double th6 = std::atan2(s6_a, c6);

//       const double th5 = std::atan2(
//         -r47(2, 2) / s6_a,
//         -r47(0, 2) / s6_a);

//       const double th7 = std::atan2(
//         -r47(1, 1) / s6_a,
//          r47(1, 0) / s6_a);

//       Eigen::Vector3d sol;
//       sol << th5, th6, th7;
//       res.sols.push_back(vfa7_wrap_to_pi(sol));
//     }

//     {
//       const double th6 = std::atan2(s6_b, c6);

//       const double th5 = std::atan2(
//         -r47(2, 2) / s6_b,
//         -r47(0, 2) / s6_b);

//       const double th7 = std::atan2(
//         -r47(1, 1) / s6_b,
//          r47(1, 0) / s6_b);

//       Eigen::Vector3d sol;
//       sol << th5, th6, th7;
//       res.sols.push_back(vfa7_wrap_to_pi(sol));
//     }

//     return res;
//   }

//   // wrist singular: sin(q6) ~= 0
//   res.is_sing = true;

//   if (c6 >= 0.0) {
//     // q6 ~= 0
//     //
//     // R47(q6=0):
//     //   R47(0,0) = cos(q5 - q7)
//     //   R47(2,0) = sin(q5 - q7)
//     //
//     // 所以 psi = q5 - q7
//     res.th6_sing = 0.0;
//     res.psi = std::atan2(r47(2, 0), r47(0, 0));
//   } else {
//     // q6 ~= pi
//     //
//     // 这个分支理论上存在，但你的 q6 关节限位是 [-60°, 60°]，
//     // 后面 all_joints_within_limits() 通常会把它过滤掉。
//     //
//     // R47(q6=pi):
//     //   R47(0,0) = -cos(q5 + q7)
//     //   R47(2,0) = -sin(q5 + q7)
//     //
//     // 所以 psi = q5 + q7
//     res.th6_sing = kPi;
//     res.psi = std::atan2(-r47(2, 0), -r47(0, 0));
//   }

//   res.psi = vfa7_wrap_to_pi(res.psi);

//   Eigen::Vector3d sol;
//   sol << res.psi, res.th6_sing, 0.0;
//   res.sols.push_back(vfa7_wrap_to_pi(sol));

//   return res;
// }

VFA7WristSolutions vfa7_solve_wrist_all(
  const Eigen::Matrix3d & r47,
  double sing_thresh){
  VFA7WristSolutions res;

  // FK 中已经加入 theta offset:
  //
  //   theta6_DH = q6_user - pi/2
  //   theta7_DH = q7_user + pi/2
  //
  // 因此真实 wrist 链为:
  //
  // R47 =
  //   Rx(+90) * Rz(q5) *
  //   Rx(-90) * Rz(q6 - pi/2) *
  //   Rx(-90) * Rz(q7 + pi/2)
  //
  // 展开后，用用户关节角 q5/q6/q7 表达：
  //
  //   R47(0,2) = cos(q5) * cos(q6)
  //   R47(1,2) = sin(q6)
  //   R47(2,2) = sin(q5) * cos(q6)
  //
  //   R47(1,0) = sin(q7) * cos(q6)
  //   R47(1,1) = cos(q7) * cos(q6)

  const double s6 = clamp_scalar(r47(1, 2), -1.0, 1.0);

  // cos(q6) 的绝对值。
  // 用 R47(0,2), R47(2,2) 算更稳定。
  const double c6_abs = std::hypot(r47(0, 2), r47(2, 2));

  if (c6_abs > sing_thresh) {
    res.is_sing = false;

    // VFA7 的 q6 机械限位大约是 [-55°, +55°]，
    // 所以 cos(q6) 应该始终为正。
    // 因此这里选 q6 = atan2(sin(q6), +|cos(q6)|)。
    const double q6 = std::atan2(s6, c6_abs);

    const double q5 = std::atan2(
      r47(2, 2),
      r47(0, 2));

    const double q7 = std::atan2(
      r47(1, 0),
      r47(1, 1));

    Eigen::Vector3d sol;
    sol << q5, q6, q7;

    // 注意：这里返回的是用户关节角，不是 DH theta。
    res.sols.push_back(vfa7_wrap_to_pi(sol));
    return res;
  }

  // 理论 wrist singular:
  // cos(q6) ~= 0，也就是 q6 ~= +/-90°。
  // 但你的 q6 限位是约 +/-55°，正常情况下不会进入这里。
  res.is_sing = true;

  if (s6 >= 0.0) {
    // q6 ~= +pi/2
    //
    // 此时 R47 只依赖 psi = q5 - q7。
    //
    // R47(0,0) = sin(psi)
    // R47(0,1) = -cos(psi)
    res.th6_sing = kPi / 2.0;
    res.psi = std::atan2(r47(0, 0), -r47(0, 1));
  } else {
    // q6 ~= -pi/2
    //
    // 此时 R47 只依赖 psi = q5 + q7。
    //
    // R47(0,0) = sin(psi)
    // R47(0,1) = cos(psi)
    res.th6_sing = -kPi / 2.0;
    res.psi = std::atan2(r47(0, 0), r47(0, 1));
  }

  res.psi = vfa7_wrap_to_pi(res.psi);

  Eigen::Vector3d sol;
  sol << res.psi, res.th6_sing, 0.0;

  res.sols.push_back(vfa7_wrap_to_pi(sol));
  return res;
}

// Eigen::Vector3d vfa7_wrist_project_from_prev(
//   double psi, double th6_sing,
//   const Eigen::Vector3d & q_prev_wrist)
// {
//   const double th5_prev = vfa7_wrap_to_pi(q_prev_wrist(0));
//   const double th7_prev = vfa7_wrap_to_pi(q_prev_wrist(2));
//   psi = vfa7_wrap_to_pi(psi);

//   const double th5 = 0.5 * (th5_prev + psi - th7_prev);
//   const double th7 = psi - th5;

//   Eigen::Vector3d q_wrist;
//   q_wrist << th5, th6_sing, th7;
//   return vfa7_wrap_to_pi(q_wrist);
// }
// Eigen::Vector3d vfa7_wrist_project_from_prev(
//   double psi, double th6_sing,
//   const Eigen::Vector3d & q_prev_wrist)
// {
//   const double th5_prev = vfa7_wrap_to_pi(q_prev_wrist(0));
//   const double th7_prev = vfa7_wrap_to_pi(q_prev_wrist(2));
//   psi = vfa7_wrap_to_pi(psi);

//   double th5 = 0.0;
//   double th7 = 0.0;

//   if (std::abs(vfa7_wrap_to_pi(th6_sing)) < 1e-6) {
//     // q6 = 0:
//     //   psi = q5 - q7
//     //
//     // 在满足 q5 - q7 = psi 的所有解里面，
//     // 选择离上一帧 th5_prev/th7_prev 最近的投影。
//     th5 = 0.5 * (th5_prev + th7_prev + psi);
//     th7 = 0.5 * (th5_prev + th7_prev - psi);
//   } else {
//     // q6 = pi:
//     //   psi = q5 + q7
//     //
//     // 这个分支一般会因为 q6 限位被过滤掉，
//     // 但公式保留完整。
//     th5 = 0.5 * (th5_prev - th7_prev + psi);
//     th7 = 0.5 * (-th5_prev + th7_prev + psi);
//   }

//   Eigen::Vector3d q_wrist;
//   q_wrist << th5, th6_sing, th7;
//   return vfa7_wrap_to_pi(q_wrist);
// }
Eigen::Vector3d vfa7_wrist_project_from_prev(
  double psi,
  double th6_sing,
  const Eigen::Vector3d & q_prev_wrist)
{
  const double q5_prev = vfa7_wrap_to_pi(q_prev_wrist(0));
  const double q7_prev = vfa7_wrap_to_pi(q_prev_wrist(2));

  psi = vfa7_wrap_to_pi(psi);

  double q5 = 0.0;
  double q7 = 0.0;

  if (th6_sing >= 0.0) {
    // q6 = +pi/2:
    //
    //   psi = q5 - q7
    //
    // 在满足 q5 - q7 = psi 的所有解里，
    // 选离上一帧 q5_prev/q7_prev 最近的投影。
    q5 = 0.5 * (q5_prev + q7_prev + psi);
    q7 = 0.5 * (q5_prev + q7_prev - psi);
  } else {
    // q6 = -pi/2:
    //
    //   psi = q5 + q7
    //
    // 在满足 q5 + q7 = psi 的所有解里，
    // 选离上一帧 q5_prev/q7_prev 最近的投影。
    q5 = 0.5 * (q5_prev - q7_prev + psi);
    q7 = 0.5 * (-q5_prev + q7_prev + psi);
  }

  Eigen::Vector3d q_wrist;
  q_wrist << q5, th6_sing, q7;

  return vfa7_wrap_to_pi(q_wrist);
}


VFA7IKSolution vfa7_ik_virtual_analytic_continuous(
  const Eigen::Matrix4d & t07, double phi,
  const Vector7d & q_prev)
{
  VFA7IKSolution result;
  const VFA7Geom geom = get_vfa7_geom();

  Eigen::Matrix3d r07 = t07.block<3, 3>(0, 0);
  Eigen::Vector3d p07 = t07.block<3, 1>(0, 3);

  Eigen::Vector3d s(0.0, 0.0, geom.d1);
  Eigen::Vector3d w = p07;
  Eigen::Vector3d sw = w - s;
  double l = sw.norm(); //肩到腕的距离

  if (l < 1e-12) {
    result.err_msg = "Wrist center is too close to shoulder";
    result.q_end = q_prev;
    return result;
  }

  // if (l > (geom.d3 + geom.d5) + 1e-9 || l < std::abs(geom.d3 - geom.d5) - 1e-9) {
  //   result.err_msg = "Target is out of workspace";
  //   result.q_end = q_prev;
  //   return result;
  // }
  const double d3 = geom.d3;
  const double d5 = geom.d5;
  const double a4 = geom.a4;
  const double a5 = geom.a5;

  const double M = 2.0 * (d3 * d5 + a4 * a5);
  const double N = 2.0 * (a4 * d5 - d3 * a5);
  const double C = d3 * d3 + d5 * d5 + a4 * a4 + a5 * a5;
  const double R = std::hypot(M, N);

  if (R < 1e-12) {
    result.err_msg = "Invalid VFA7 geometry for q4 solving";
    result.q_end = q_prev;
    return result;
  }

  const double l_min = std::sqrt(std::max(0.0, C - R));
  const double l_max = std::sqrt(std::max(0.0, C + R));

  if (l > l_max + 1e-9 || l < l_min - 1e-9) {
    result.err_msg = "Target is out of workspace";
    result.q_end = q_prev;
    return result;
  }
    /*
          E
     /|
 d3 / | radius 
   /  |
  S---C---------W
    ell

    CE 是u1,u1t
    usw 是usw
    u2垂直与u1和usw
     u_phi 从C指向e的单位向量
  */

  Eigen::Vector3d usw = sw / l;
  // const double ell = (geom.d3 * geom.d3 - geom.d5 * geom.d5 + l * l) / (2.0 * l);
  // const double r2 = geom.d3 * geom.d3 - ell * ell;
  // const double radius = std::sqrt(std::max(r2, 0.0));
  // Eigen::Vector3d c = s + ell * usw;

  // if (radius < geom.elbow_sing_thresh) {
  //   result.err_msg = "Elbow singularity";
  //   result.q_end = q_prev;
  //   return result;
  // }

  Eigen::Vector3d u1t(1.0, 0.0, 0.0);
  u1t -= (u1t.dot(usw)) * usw;
  if (u1t.norm() < 1e-9) {
    u1t = Eigen::Vector3d(0.0, 1.0, 0.0);
    u1t -= (u1t.dot(usw)) * usw;
    if (u1t.norm() < 1e-9) {
      u1t = Eigen::Vector3d(0.0, 0.0, 1.0);
      u1t -= (u1t.dot(usw)) * usw;
    }
  }
  const Eigen::Vector3d u1 = u1t.normalized();//肩腕连线 所在平面内的单位向量 u1，指向某个特定方向（例如水平向前）。
  Eigen::Vector3d u2 = usw.cross(u1);
  if (u2.norm() < 1e-12) {
  result.err_msg = "Invalid arm-angle basis";
  result.q_end = q_prev;
  return result;
  }
  u2.normalize();

  const Eigen::Vector3d u_phi = std::cos(phi) * u1 + std::sin(phi) * u2;
  // -----------------------------------------------------------------------------
  // 关键修改：
  // 旧逻辑把 S-E-W 当成纯 d3/d5 二连杆：
  //   l^2 = d3^2 + d5^2 + 2*d3*d5*cos(q4_like)
  //
  // 但当前 FK 里 E->W 段实际包含：
  //   a4, a5, d5
  //
  // 在 frame3 下：
  //   W - S = A(q4) * z3 + B(q4) * x3
  //
  // 其中：
  //   A(q4) = d3 - a5*sin(q4) + d5*cos(q4)
  //   B(q4) = a4 + a5*cos(q4) + d5*sin(q4)
  //
  // 所以：
  //   l^2 = A^2 + B^2
  //
  // 展开：
  //   M*cos(q4) + N*sin(q4) = K
  // -----------------------------------------------------------------------------

  // const double d3 = geom.d3;
  // const double d5 = geom.d5;
  // const double a4 = geom.a4;
  // const double a5 = geom.a5;

  // const double M = 2.0 * (d3 * d5 + a4 * a5);
  // const double N = 2.0 * (a4 * d5 - d3 * a5);
  // const double C = d3 * d3 + d5 * d5 + a4 * a4 + a5 * a5;
  const double K = l * l - C;
  if (R < 1e-12) {
    result.err_msg = "Invalid VFA7 geometry for q4 solving";
    result.q_end = q_prev;
    return result;
  }
  const double ratio_raw = K / R;
  if (ratio_raw > 1.0 + 1e-9 || ratio_raw < -1.0 - 1e-9) {
    result.err_msg = "Target is out of workspace";
    result.q_end = q_prev;
    return result;
  }

  const double ratio = clamp_scalar(ratio_raw, -1.0, 1.0);
  const double delta = std::atan2(N, M);
  const double beta = std::acos(ratio);

  std::vector<double> q4_candidates;
  const double q4_a = vfa7_wrap_to_pi(delta + beta);
  const double q4_b = vfa7_wrap_to_pi(delta - beta);

  q4_candidates.push_back(q4_a);
  if (std::abs(vfa7_wrap_to_pi(q4_b - q4_a)) > 1e-9) {
    q4_candidates.push_back(q4_b);
  }

  if (q4_candidates.empty()) {
    result.err_msg = "No q4 candidate from wrist distance";
    result.q_end = q_prev;
    return result;
  }

  //std::vector<Eigen::Vector3d> e_candidates = {c + radius * u_phi, c - radius * u_phi};//2个值
  //e_candidates 是以C为原点，u1,u2,usw为坐标轴的 坐标
  
  // for (const auto & e : e_candidates) {
  //   const Eigen::Vector3d z3_base = (e - s) / geom.d3; //肩部坐标系下的肘部位置向量，单位化后就是肩部旋转轴 z3 的方向。
  //   //e 也是先在 base 下算出来的点

  //   if (z3_base.norm() < 1e-12) {
  //     continue;
  //   }
  //   const double rho = std::hypot(z3_base(0), z3_base(1)); //rho = sqrt(x*x + y*y)
  //   std::vector<std::pair<double, double>> shoulder_pairs;
  //   if (rho < geom.shoulder_sing_thresh) {
  //     const double th2 = std::atan2(rho, z3_base(2)); //求的是这个向量相对 z轴 的夹角。
  //     const double th1 = std::isnan(q_prev(0)) ? 0.0 : q_prev(0);
  //     shoulder_pairs.push_back({th1, th2});
  //   } else {
  //     //注意 theta在DH里面是绕 z轴转的，而这个 atan2 求出来的 th1a 是肩部旋转轴 z3 在 x-y 平面上的投影与 x 轴的夹角。这个 th1a 就是肩部第一个关节的候选解，因为肩部第一个关节就是绕 z轴转的，而 z3 的方向决定了肩部旋转轴在空间中的朝向。
  //     const double th1a = std::atan2(z3_base(1), z3_base(0)); //求的是这个向量在 x-y 平面上的投影与 x 轴的夹角，作为肩部第一个关节的候选解。
  //     const double th2a = std::atan2(rho, z3_base(2));
  //     shoulder_pairs.push_back({th1a, th2a});
  //     shoulder_pairs.push_back({th1a + kPi, -th2a});
  //   }

  //   const Eigen::Vector3d z5_base = (w - e) / geom.d5; //这里也是向量，肘部（E）到腕部（W）的向量，单位化后就是手腕旋转轴 z5 的方向。
  //   if (z5_base.norm() < 1e-12) {
  //     continue;
  //   }

  //   for (const auto & sh : shoulder_pairs) {
  //     const double th1 = vfa7_wrap_to_pi(sh.first);
  //     const double th2 = vfa7_wrap_to_pi(sh.second);
  //     const Eigen::Matrix3d r02 =
  //       vfa7_rotz(th1) * vfa7_rotx(0.0) * vfa7_rotz(th2) * vfa7_rotx(-kPi / 2.0);
  //     const Eigen::Vector3d z5_2 = r02.transpose() * z5_base;// 将手腕旋转轴 z5 从基坐标系转换到肩部坐标系下，得到 z5_2。这个 z5_2 的方向决定了肘部和手腕的相对位置关系，从而影响肘部和肩部的解的选择。
  //     const double s4_abs = std::hypot(z5_2(0), z5_2(1));

  //     std::vector<Eigen::Vector2d> q34_candidates;
  //     if (s4_abs < geom.wrist_sing_thresh) {
  //       const double th3 = std::isnan(q_prev(0)) ? 0.0 : q_prev(2);
  //       const double th4 = (z5_2(2) >= 0.0) ? 0.0 : kPi;
  //       q34_candidates.push_back(Eigen::Vector2d(th3, th4));
  //     } else {
  //       const double th3a = std::atan2(z5_2(1), z5_2(0));
  //       const double th4a = std::atan2(s4_abs, z5_2(2));
  //       q34_candidates.push_back(Eigen::Vector2d(th3a, th4a));
  //       q34_candidates.push_back(Eigen::Vector2d(th3a + kPi, -th4a));
  //     }

  //     for (const auto & q34 : q34_candidates) {
  //       const double th3 = vfa7_wrap_to_pi(q34(0));
  //       const double th4 = vfa7_wrap_to_pi(q34(1));
  //       auto [r03, p03] = vfa7_R03_p03_fast(th1, th2, th3, geom);
  //       if ((p03 - e).norm() > 1e-5) {
  //         continue;
  //       }

  //       Eigen::Matrix3d r34 = vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th4);
  //       Eigen::Matrix3d r04 = r03 * r34;
  //       Eigen::Matrix3d r47 = r04.transpose() * r07;

  //       VFA7WristSolutions wrist_sol = vfa7_solve_wrist_all(r47, geom.wrist_sing_thresh);

  //       if (!wrist_sol.is_sing) {
  //         for (const auto & ws : wrist_sol.sols) {
  //           Vector7d q_sol;
  //           q_sol << th1, th2, th3, th4, ws(0), ws(1), ws(2);
  //           q_sol = vfa7_wrap_to_pi(q_sol);
  //           result.q_all.push_back(q_sol);
  //         }
  //       } else {
  //         Eigen::Vector3d q_wrist;
  //         if (!std::isnan(q_prev(0))) {
  //           q_wrist = vfa7_wrist_project_from_prev(
  //             wrist_sol.psi, wrist_sol.th6_sing,
  //             q_prev.tail<3>());
  //         } else {
  //           q_wrist << wrist_sol.psi, wrist_sol.th6_sing, 0.0;
  //           q_wrist = vfa7_wrap_to_pi(q_wrist);
  //         }

  //         Vector7d q_sol;
  //         q_sol << th1, th2, th3, th4, q_wrist(0), q_wrist(1), q_wrist(2);
  //         q_sol = vfa7_wrap_to_pi(q_sol);
  //         result.q_all.push_back(q_sol);
  //       }
  //     }
  //   }
  // }
  for (const double th4_raw : q4_candidates) {
      const double th4 = vfa7_wrap_to_pi(th4_raw);

      const double c4 = std::cos(th4);
      const double s4 = std::sin(th4);

      // 当前 FK 下，frame3 中 W-S 的两个分量：
      //   W - S = A * z3 + B * x3
      const double A = geom.d3 - geom.a5 * s4 + geom.d5 * c4;
      const double B = geom.a4 + geom.a5 * c4 + geom.d5 * s4;

      // 数值保护：理论上 A^2 + B^2 应该等于 l^2。
      const double len_check = A * A + B * B;
      if (std::abs(len_check - l * l) > 1e-4) {
        continue;
      }

      // 保留原来 e_candidates 的思想：
      // 原来是 c + radius*u_phi 和 c - radius*u_phi 两个肘部分支。
      // 现在改成 side = +1 / -1 两个肘部分支。
      for (const double side : {1.0, -1.0}) {
        const Eigen::Vector3d u_elbow = side * u_phi;

        // 由：
        //   usw = (A/l) * z3 + (B/l) * x3
        //
        // 构造：
        //   z3 = (A/l)*usw + (B/l)*u_elbow
        //   x3 = (B/l)*usw - (A/l)*u_elbow
        Eigen::Vector3d z3_base = (A / l) * usw + (B / l) * u_elbow;
        Eigen::Vector3d x3_base = (B / l) * usw - (A / l) * u_elbow;

        if (z3_base.norm() < 1e-12 || x3_base.norm() < 1e-12) {
          continue;
        }

        z3_base.normalize();

        // 保证 x3 和 z3 严格正交，避免数值误差。
        x3_base -= z3_base * x3_base.dot(z3_base);
        if (x3_base.norm() < 1e-12) {
          continue;
        }
        x3_base.normalize();

        // 构造右手系：x × y = z，所以 y = z × x
        Eigen::Vector3d y3_base = z3_base.cross(x3_base);
        if (y3_base.norm() < 1e-12) {
          continue;
        }
        y3_base.normalize();

        Eigen::Matrix3d r03_des;
        r03_des.col(0) = x3_base;
        r03_des.col(1) = y3_base;
        r03_des.col(2) = z3_base;

        // 检查这个 R03 是否能产生目标 W 方向。
        const Eigen::Vector3d w_check =
          s + A * z3_base + B * x3_base;

        if ((w_check - w).norm() > 1e-5) {
          continue;
        }

        // 这里复用你原来的肩部分解函数。
        std::vector<Eigen::Vector3d> shoulder_sols =
          vfa7_solve_shoulder_two_branches(r03_des);

        for (const auto & sh : shoulder_sols) {
          const double th1 = vfa7_wrap_to_pi(sh(0));
          const double th2 = vfa7_wrap_to_pi(sh(1));
          const double th3 = vfa7_wrap_to_pi(sh(2));

          // 这里继续用你手写的 R03/p03。
          // 前提是你已经把 vfa7_R03_p03_fast() 改成和 FK 一致。
          auto [r03, p03] = vfa7_R03_p03_fast(th1, th2, th3, geom);
          (void)p03;

          // 当前 FK 第4轴：
          // link4 origin_rot = Rx(-90)
          // then Rz(th4)
          const Eigen::Matrix3d r04 =
            r03 * vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th4);

          const Eigen::Matrix3d r47 =
            r04.transpose() * r07;

          VFA7WristSolutions wrist_sol =
            vfa7_solve_wrist_all(r47, geom.wrist_sing_thresh);

          if (!wrist_sol.is_sing) {
            for (const auto & ws : wrist_sol.sols) {
              Vector7d q_sol;
              q_sol << th1, th2, th3, th4, ws(0), ws(1), ws(2);
              q_sol = vfa7_wrap_to_pi(q_sol);
              result.q_all.push_back(q_sol);
            }
          } else {
            Eigen::Vector3d q_wrist;
            if (!std::isnan(q_prev(0))) {
              q_wrist = vfa7_wrist_project_from_prev(
                wrist_sol.psi, wrist_sol.th6_sing,
                q_prev.tail<3>());
            } else {
              q_wrist << wrist_sol.psi, wrist_sol.th6_sing, 0.0;
              q_wrist = vfa7_wrap_to_pi(q_wrist);
            }

            Vector7d q_sol;
            q_sol << th1, th2, th3, th4,
              q_wrist(0), q_wrist(1), q_wrist(2);

            q_sol = vfa7_wrap_to_pi(q_sol);
            result.q_all.push_back(q_sol);
          }
        }
      }
  }
  /*
  原来
  构造候选几何分支
  -> 求 shoulder q1/q2/q3
  -> 求 q4
  -> 求 r47
  -> 解 wrist q5/q6/q7
  -> push q_sol
  e_candidates -> z3_base -> z5_base -> q34_candidates
  现在：
  q4_candidates -> R03_des -> shoulder_sols -> wrist_sols
  
  
  */
  std::vector<Vector7d> q_unique = unique_rows_stable(result.q_all, geom.unique_tol);
  std::vector<Vector7d> q_valid;
  for (const auto & q : q_unique) {
    if (all_joints_within_limits(q, geom)) {
      q_valid.push_back(q);
    }
  }

  if (q_unique.empty()) {
    result.err_msg = "No IK solution";
    result.q_end = q_prev;
    result.ik_success = false;
    return result;
  }

  if (q_valid.empty()) {
    result.err_msg = "IK branches exist but all violate VFA7 joint limits";
    result.q_all = q_unique;
    result.q_end = q_prev;
    result.ik_success = false;
    return result;
  }

  double min_cost = std::numeric_limits<double>::infinity();
  int best_idx = 0;
  for (int i = 0; i < static_cast<int>(q_valid.size()); ++i) {
    const double cost = std::isnan(q_prev(0)) ? 0.0 : vfa7_joint_distance(q_valid[i], q_prev);
    if (cost < min_cost) {
      min_cost = cost;
      best_idx = i;
    }
  }

  // 分支迟滞：抑制相邻帧在两支之间来回横跳(抖动本质)，但不阻碍单支内的正常运动。
  // 延续支 = 最接近上一帧选择(s_hyst_last)的候选；仅当原始最优支比延续支在 joint_distance 上
  // 好出 margin 以上时才切换，否则保持延续支。带外/单支内：延续支==最优支，无任何影响。
  // 注：单臂系统，静态状态足够；arm 越界(home/复位)时延续支代价会变大而自动切回最优支。
  static Vector7d s_hyst_last = Vector7d::Zero();
  static bool s_hyst_valid = false;
  if (geom.branch_hysteresis_enabled && s_hyst_valid) {
    int i_cont = 0;
    double dmin = std::numeric_limits<double>::infinity();
    for (int i = 0; i < static_cast<int>(q_valid.size()); ++i) {
      const double d = vfa7_joint_distance(q_valid[i], s_hyst_last);
      if (d < dmin) {
        dmin = d;
        i_cont = i;
      }
    }
    const double cont_cost = std::isnan(q_prev(0)) ? 0.0 : vfa7_joint_distance(q_valid[i_cont], q_prev);
    if (cont_cost <= min_cost + geom.branch_hysteresis_margin) {
      best_idx = i_cont;   // 差距在迟滞带内 -> 留在延续支
    }
  }

  result.q_all = q_valid;
  result.q_end = q_valid[best_idx];
  s_hyst_last = q_valid[best_idx];
  s_hyst_valid = true;
  result.ik_success = true;
  return result;
}

VFA7IKSolution solve_ik_pipeline(const IKDispatchContext & ctx)
{
  // IK 主流程：
  // 1) 目标落在奇异区：直接强制 DLS + 连续性约束
  // 2) 否则优先走解析连续 IK
  // 3) 解析失败再按条件进入数值 fallback
  const VFA7Geom geom = get_vfa7_geom();

  const SingularType target_singularity = classify_target_singularity(ctx.target, geom);
  if (target_singularity != SingularType::kNone) { //如果肘部奇异kElbow，走这个分支，这个数值IK
    // 奇异区强制 DLS：优先保证“可持续运动”，再施加连续性约束。
    VFA7IKSolution dls = numerical_ik_fallback( //数值迭代。
      ctx.target,
      ctx.q_prev_user,//初始关节角度，迭代到 ctx.target
      ctx.right_arm,
      "Forced DLS in singular region");
    dls = apply_continuity_constraints_to_solution(
      dls, ctx, 0.8, "continuity constrained (singular region)");
    if (dls.ik_success) {
      return dls;
    }
    dls.q_end = ctx.q_prev_user;
    return dls;
  }

  const Eigen::Matrix4d t_target_analytic = ctx.target;
  VFA7IKSolution analytic_common = vfa7_ik_virtual_analytic_continuous(
    t_target_analytic,
    vfa7_compute_arm_angle_from_q(ctx.q_prev_solver), //7轴臂逆解不唯一，所以要从上一帧姿态里提取一个“手肘绕肩腕轴的姿态角” phi，尽量保持和上一帧一样。
    ctx.q_prev_solver);
  VFA7IKSolution analytic_user = postprocess_common_to_user_solution(analytic_common, ctx);
  if (!is_vfa7_analytic_failure(analytic_user)) {
    return analytic_user;
  }

  if (is_singularity_error(analytic_user.err_msg)) {
    VFA7IKSolution singular_sol = solve_singular_region(ctx, SingularType::kElbow);
    if (singular_sol.ik_success) {
      return singular_sol;
    }
  }

  if (should_trigger_numerical_fallback(analytic_user)) {
    // 解析法失败且命中兜底条件时，进入数值 fallback。
    VFA7IKSolution fallback = numerical_ik_fallback(
      ctx.target,
      ctx.q_prev_user,
      ctx.right_arm,
      analytic_user.err_msg);
    fallback = apply_continuity_constraints_to_solution(
      fallback, ctx, 1.0, "continuity constrained (numerical fallback)");
    if (fallback.ik_success) {
      return fallback;
    }
  }

  analytic_user.q_end = ctx.q_prev_user;
  return analytic_user;
}

VFA7IKSolution vfa7_ik_virtual(const Eigen::Matrix4d & t07, const Vector7d & q_prev)
{
  return vfa7_ik_virtual(t07, q_prev, false);//默认右臂 right
}

VFA7IKSolution vfa7_ik_tool(const Eigen::Matrix4d & t_tool, const Vector7d & q_prev) ///ik with tool target, assuming right arm
{
  return vfa7_ik_virtual(t_tool * vfa7_tool_to_virtual(), q_prev); //从这里 走上面的函数。 right=false 所以是左臂left
}

VFA7IKSolution vfa7_ik_virtual(const Eigen::Matrix4d & t07, const Vector7d & q_prev, bool right_arm)
{
  IKDispatchContext ctx;
  ctx.target = remove_mount_rotation(t07, right_arm);//去除安装的旋转
  ctx.q_prev_solver = user_to_analytic_joints(q_prev, right_arm);//用在解析 IK 内部，上一个角度的分析？因为我们使用left推导，所以right需要转换，q_prev_solver = 解析 IK 内部使用的关节角
  ctx.q_prev_user = q_prev; //q_prev_user   = 外部/用户/驱动看到的关节角
  ctx.right_arm = right_arm;
  ctx.prev_within_limits = all_joints_within_limits(q_prev, get_vfa7_geom());
  return solve_ik_pipeline(ctx);
}

VFA7IKSolution vfa7_ik_tool(const Eigen::Matrix4d & t_tool, const Vector7d & q_prev, bool right_arm)
{
  return vfa7_ik_virtual(t_tool * vfa7_tool_to_virtual(), q_prev, right_arm);
}
