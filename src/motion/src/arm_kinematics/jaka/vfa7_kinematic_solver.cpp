/*
* Copyright (c) WheelLoong - All Rights Reserved
* Unauthorized copying of this file, via any medium is strictly prohibited
* Proprietary and confidential
* Author: 沈荣港 Ronggang Shen <shenronggang@openloong.net>, 2026/03/31
*/

#include "vfa7_kinematic_solver.hpp"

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
  VFA7ArmMountRPYDeg left_rpy_deg{90.0, 0.0, 180.0};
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

enum class SingularType { kNone, kElbow };

double clamp_scalar(double x, double lo, double hi) {return std::max(lo, std::min(x, hi));}

double rad_to_deg(double rad) {return rad * 180.0 / kPi;}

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

double dynamic_joint7_limit_deg(double joint6_rad)
{
  const double pos_6 = std::abs(rad_to_deg(joint6_rad));
  if (pos_6 < 8.0) {
    return 90.0;
  }
  if (pos_6 < 54.0) {
    return -pos_6 + 98.0;
  }
  return 44.0;
}

double dynamic_joint6_limit_deg(double joint7_rad)
{
  const double pos_7 = std::abs(rad_to_deg(joint7_rad));
  if (pos_7 < 44.0) {
    return 60.0;
  }
  if (pos_7 < 90.0) {
    return -pos_7 + 98.0;
  }
  return 8.0;
}

bool all_joints_within_dynamic_limits(const Vector7d & q, const VFA7Geom & geom, double tol = 1e-9)
{
  if (!all_joints_within_limits(q, geom, tol)) {
    return false;
  }

  const double joint7_limit = dynamic_joint7_limit_deg(q(5)) * kPi / 180.0;
  if (q(6) < -joint7_limit - tol || q(6) > joint7_limit + tol) {
    return false;
  }

  const double joint6_limit = dynamic_joint6_limit_deg(q(6)) * kPi / 180.0;
  return q(5) >= -joint6_limit - tol && q(5) <= joint6_limit + tol;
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
  const Eigen::Matrix4d & target, const Eigen::Matrix4d & current, double pos_tol, double rot_tol)
{
  const double pos_err = (target.block<3, 1>(0, 3) - current.block<3, 1>(0, 3)).norm();
  const double rot_err = vfa7_rotation_error(target.block<3, 3>(0, 0), current.block<3, 3>(0, 0));
  return pos_err <= pos_tol && rot_err <= rot_tol;
}

Eigen::Matrix<double, 6, 1> pose_error_twist(
  const Eigen::Matrix4d & target, const Eigen::Matrix4d & current)
{
  Eigen::Matrix<double, 6, 1> err = Eigen::Matrix<double, 6, 1>::Zero();
  err.head<3>() = target.block<3, 1>(0, 3) - current.block<3, 1>(0, 3);
  const Eigen::Matrix3d r_err = target.block<3, 3>(0, 0) * current.block<3, 3>(0, 0).transpose();
  err.tail<3>() = rotation_log_vector(r_err);
  return err;
}

Eigen::Matrix<double, 6, 1> weighted_pose_error_twist(
  const Eigen::Matrix4d & target, const Eigen::Matrix4d & current, const VFA7Geom & geom)
{
  Eigen::Matrix<double, 6, 1> err = pose_error_twist(target, current);
  err.head<3>() *= geom.fallback_pos_weight;
  err.tail<3>() *= geom.fallback_rot_weight;
  return err;
}

double deg_to_rad(double deg) {return deg * kPi / 180.0;}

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
  const Eigen::Matrix3d r_mount = get_mount_rotation(right_arm);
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
  const std::array<Eigen::Vector3d, 7> xyz = {
    Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, geom.d1),
    Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, geom.d3),
    Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, geom.d5),
    Eigen::Vector3d(0.0, 0.0, 0.0)};
  const std::array<Eigen::Matrix3d, 7> origin_rot = {
    Eigen::Matrix3d::Identity(),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0),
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

Eigen::Matrix4d fk_virtual_right_user_no_mount(const Vector7d & q_user)
{
  const VFA7Geom geom = get_vfa7_geom();
  const std::array<Eigen::Vector3d, 7> xyz = {
    Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, geom.d1),
    Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, geom.d3),
    Eigen::Vector3d(0.0, 0.0, 0.0), Eigen::Vector3d(0.0, 0.0, geom.d5),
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
  Vector7d q = q_user;
  q(0) += kPi;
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
    return q_user;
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

bool is_vfa7_analytic_failure(const VFA7IKSolution & sol) {return !sol.ik_success;}

bool is_singularity_error(const std::string & err_msg)
{
  return err_msg.find("singularity") != std::string::npos ||
         err_msg.find("Singularity") != std::string::npos;
}

SingularType classify_target_singularity(const Eigen::Matrix4d & t07, const VFA7Geom & geom)
{
  // 基于肩-腕几何关系估计肘部圆半径。
  // 半径接近 0 代表肘部奇异（手臂接近拉直或折叠极限）。
  const Eigen::Vector3d p07 = t07.block<3, 1>(0, 3);
  const Eigen::Vector3d shoulder(0.0, 0.0, geom.d1);
  const Eigen::Vector3d sw = p07 - shoulder;
  const double l = sw.norm();
  if (l < 1e-12) {
    return SingularType::kElbow;
  }

  const double ell = (geom.d3 * geom.d3 - geom.d5 * geom.d5 + l * l) / (2.0 * l);
  const double r2 = geom.d3 * geom.d3 - ell * ell;
  const double radius = std::sqrt(std::max(r2, 0.0));
  if (radius < geom.elbow_sing_thresh) {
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

  if (
    !std::isnan(ctx.q_prev_solver(0)) &&
    pose_close(ctx.target, fk_virtual_user_no_mount(ctx.q_prev_user, ctx.right_arm), 1e-6, 1e-6))
  {
    result.q_end = ctx.q_prev_user;
    result.q_all = {ctx.q_prev_user};
    result.ik_success = true;
    result.err_msg = "Elbow singularity handled by previous state projection";
    return result;
  }

  const Vector7d q_zero = Vector7d::Zero();
  if (pose_close(ctx.target, fk_virtual_user_no_mount(q_zero, ctx.right_arm), 1e-6, 1e-6)) {
    result.q_end = q_zero;
    result.q_all = {q_zero};
    result.ik_success = true;
    result.err_msg = "Elbow singularity handled by canonical zero solution";
    return result;
  }

  result.err_msg = "Elbow singularity";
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
  vfa7_clamp_dynamic_wrist_limits(q_cont, geom);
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
  return out;
}

VFA7IKSolution postprocess_common_to_user_solution(
  const VFA7IKSolution & sol_common, const IKDispatchContext & ctx)
{
  VFA7IKSolution sol_user = sol_common;
  if (!sol_common.ik_success) {
    sol_user.q_end = ctx.q_prev_user;
    return sol_user;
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

  if (
    ctx.prev_within_limits &&
    vfa7_joint_movement_distance(sol_user.q_end, ctx.q_prev_user) >= kPi)
  {
    sol_user.q_end = ctx.q_prev_user;
    sol_user.ik_success = false;
    sol_user.err_msg = "Best IK branch exceeds motion continuity threshold";
  }
  return sol_user;
}
}  // namespace

VFA7Geom get_vfa7_geom() {return VFA7Geom{};}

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

double vfa7_wrap_to_pi(double a) {return std::atan2(std::sin(a), std::cos(a));}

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

void vfa7_clamp_dynamic_wrist_limits(Vector7d & q, const VFA7Geom & geom)
{
  vfa7_clamp_joint_limits(q, geom);

  const double joint7_limit = dynamic_joint7_limit_deg(q(5)) * kPi / 180.0;
  q(6) = clamp_scalar(q(6), -joint7_limit, joint7_limit);

  const double joint6_limit = dynamic_joint6_limit_deg(q(6)) * kPi / 180.0;
  q(5) = clamp_scalar(q(5), -joint6_limit, joint6_limit);
}

Eigen::Matrix3d vfa7_rotz(double th)
{
  const double c = std::cos(th);
  const double s = std::sin(th);
  Eigen::Matrix3d r;
  r << c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0;
  return r;
}

Eigen::Matrix3d vfa7_rotx(double th)
{
  const double c = std::cos(th);
  const double s = std::sin(th);
  Eigen::Matrix3d r;
  r << 1.0, 0.0, 0.0, 0.0, c, -s, 0.0, s, c;
  return r;
}

Eigen::Matrix3d vfa7_roty(double th)
{
  const double c = std::cos(th);
  const double s = std::sin(th);
  Eigen::Matrix3d r;
  r << c, 0.0, s, 0.0, 1.0, 0.0, -s, 0.0, c;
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

Eigen::Matrix4d vfa7_fk_virtual(const Vector7d & q) {return fk_virtual_left_user_no_mount(q);}

Eigen::Matrix4d vfa7_fk_virtual(const Vector7d & q, bool right_arm)
{
  const Eigen::Matrix4d t_solver = fk_virtual_user_no_mount(q, right_arm);
  return apply_mount_rotation(t_solver, right_arm);
}

Eigen::Matrix4d vfa7_virtual_to_tool()
{
  const VFA7Geom geom = get_vfa7_geom();
  Eigen::Matrix4d t = Eigen::Matrix4d::Identity();
  // Match URDF fixed joint Joint_lt:
  // xyz = (0.118, 0, 0) m, rpy = (0, -pi/2, pi) rad.
  // Solver uses mm, so translation is +geom.tool_z on local X.
  t.block<3, 3>(0, 0) = vfa7_rotz(kPi) * vfa7_roty(-kPi / 2.0);
  t(0, 3) = geom.tool_z;
  return t;
}

Eigen::Matrix4d vfa7_tool_to_virtual() {return vfa7_virtual_to_tool().inverse();}

Eigen::Matrix4d vfa7_fk_tool(const Vector7d & q)
{
  return vfa7_fk_virtual(q) * vfa7_virtual_to_tool();
}

Eigen::Matrix4d vfa7_fk_tool(const Vector7d & q, bool right_arm)
{
  return vfa7_fk_virtual(q, right_arm) * vfa7_virtual_to_tool();
}

Eigen::Matrix<double, 6, 7> numerical_jacobian(
  const Vector7d & q, bool right_arm, const VFA7Geom & geom)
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
  const Eigen::Matrix4d & target, const Vector7d & q_init, bool right_arm,
  const std::string & reason)
{
  // DLS（阻尼最小二乘）数值兜底：
  // 在解析 IK 失败或进入奇异区域时，迭代逼近目标位姿。
  // 通过阻尼项和步长限制提升稳定性，避免奇异处发散。
  const VFA7Geom geom = get_vfa7_geom();

  Vector7d q = q_init;
  VFA7IKSolution sol;

  for (int iter = 0; iter < geom.fallback_max_iterations; ++iter) {
    const Eigen::Matrix4d t_cur = fk_virtual_user_no_mount(q, right_arm);
    const Eigen::Matrix<double, 6, 1> raw_err = pose_error_twist(target, t_cur);
    const Eigen::Matrix<double, 6, 1> err = weighted_pose_error_twist(target, t_cur, geom);
    if (
      raw_err.head<3>().norm() <= geom.fallback_accept_pos_tol &&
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
    const Eigen::Matrix<double, 6, 6> h = j * jt + geom.fallback_lambda * geom.fallback_lambda *
      Eigen::Matrix<double, 6, 6>::Identity();
    const Vector7d dq = limit_joint_step(geom.fallback_step_scale * jt * h.ldlt().solve(err), geom);
    q += dq;
    q = vfa7_wrap_to_pi(q);
    vfa7_clamp_dynamic_wrist_limits(q, geom);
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
  double th1, double th2, double th3, const VFA7Geom & geom)
{
  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();

  r = r * vfa7_rotz(th1);
  p += r.col(2) * geom.d1;
  r = r * vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th2);
  r = r * vfa7_rotx(kPi / 2.0) * vfa7_rotz(th3);
  p += r.col(2) * geom.d3;

  return {r, p};
}

double vfa7_compute_arm_angle_from_q(const Vector7d & q)
{
  const VFA7Geom geom = get_vfa7_geom();
  auto [r03, e] = vfa7_R03_p03_fast(q(0), q(1), q(2), geom);
  (void)r03;

  Eigen::Matrix4d t07 = fk_virtual_left_user_no_mount(q);
  Eigen::Matrix3d r07 = t07.block<3, 3>(0, 0);
  Eigen::Vector3d p07 = t07.block<3, 1>(0, 3);
  Eigen::Vector3d z7 = r07.col(2);

  Eigen::Vector3d s(0.0, 0.0, geom.d1);
  Eigen::Vector3d w = p07;
  Eigen::Vector3d sw = w - s;
  const double l = sw.norm();
  if (l < 1e-12) {
    return 0.0;
  }

  Eigen::Vector3d usw = sw / l;
  const double ell = (geom.d3 * geom.d3 - geom.d5 * geom.d5 + l * l) / (2.0 * l);
  const double r2 = geom.d3 * geom.d3 - ell * ell;
  const double radius = std::sqrt(std::max(r2, 0.0));
  if (radius < 1e-10) {
    return 0.0;
  }

  Eigen::Vector3d c = s + ell * usw;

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
  Eigen::Vector3d u_phi = (e - c) / radius;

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
  const double th3 =
    (std::abs(s2) < 1e-12) ? 0.0 : std::atan2(r03_des(2, 1) / s2, -r03_des(2, 0) / s2);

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
  double psi_sh, int c2_sign, const Eigen::Vector3d & q_prev_sh, double th2_fixed)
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

VFA7WristSolutions vfa7_solve_wrist_all(const Eigen::Matrix3d & r47, double sing_thresh)
{
  VFA7WristSolutions res;
  const double s6 = clamp_scalar(r47(1, 2), -1.0, 1.0);
  const double c6_abs = std::hypot(r47(1, 0), r47(1, 1));

  if (c6_abs > sing_thresh) {
    res.is_sing = false;
    const double th6a = std::atan2(s6, c6_abs);
    const double th6b = std::atan2(s6, -c6_abs);
    const double c6a = std::cos(th6a);
    const double c6b = std::cos(th6b);

    Eigen::Vector3d sol1, sol2;
    sol1 << std::atan2(r47(2, 2), r47(0, 2)), th6a, std::atan2(r47(1, 1) / c6a, -r47(1, 0) / c6a);
    sol2 << std::atan2(-r47(2, 2), -r47(0, 2)), th6b, std::atan2(r47(1, 1) / c6b, -r47(1, 0) / c6b);
    res.sols = {vfa7_wrap_to_pi(sol1), vfa7_wrap_to_pi(sol2)};
  } else {
    res.is_sing = true;
    if (s6 >= 0.0) {
      res.th6_sing = kPi / 2.0;
      res.psi = std::atan2(r47(0, 0), r47(2, 0));
    } else {
      res.th6_sing = -kPi / 2.0;
      res.psi = std::atan2(-r47(0, 0), -r47(2, 0));
    }
    res.psi = vfa7_wrap_to_pi(res.psi);

    Eigen::Vector3d sol1, sol2;
    sol1 << res.psi, res.th6_sing, 0.0;
    sol2 << 0.0, res.th6_sing, res.psi;
    res.sols = {vfa7_wrap_to_pi(sol1), vfa7_wrap_to_pi(sol2)};
  }

  return res;
}

Eigen::Vector3d vfa7_wrist_project_from_prev(
  double psi, double th6_sing, const Eigen::Vector3d & q_prev_wrist)
{
  const double th5_prev = vfa7_wrap_to_pi(q_prev_wrist(0));
  const double th7_prev = vfa7_wrap_to_pi(q_prev_wrist(2));
  psi = vfa7_wrap_to_pi(psi);

  const double th5 = 0.5 * (th5_prev + psi - th7_prev);
  const double th7 = psi - th5;

  Eigen::Vector3d q_wrist;
  q_wrist << th5, th6_sing, th7;
  return vfa7_wrap_to_pi(q_wrist);
}

VFA7IKSolution vfa7_ik_virtual_analytic_continuous(
  const Eigen::Matrix4d & t07, double phi, const Vector7d & q_prev)
{
  VFA7IKSolution result;
  const VFA7Geom geom = get_vfa7_geom();

  Eigen::Matrix3d r07 = t07.block<3, 3>(0, 0);
  Eigen::Vector3d p07 = t07.block<3, 1>(0, 3);

  Eigen::Vector3d s(0.0, 0.0, geom.d1);
  Eigen::Vector3d w = p07;
  Eigen::Vector3d sw = w - s;
  double l = sw.norm();

  if (l < 1e-12) {
    result.err_msg = "Wrist center is too close to shoulder";
    result.q_end = q_prev;
    return result;
  }

  if (l > (geom.d3 + geom.d5) + 1e-9 || l < std::abs(geom.d3 - geom.d5) - 1e-9) {
    result.err_msg = "Target is out of workspace";
    result.q_end = q_prev;
    return result;
  }

  Eigen::Vector3d usw = sw / l;
  const double ell = (geom.d3 * geom.d3 - geom.d5 * geom.d5 + l * l) / (2.0 * l);
  const double r2 = geom.d3 * geom.d3 - ell * ell;
  const double radius = std::sqrt(std::max(r2, 0.0));
  Eigen::Vector3d c = s + ell * usw;

  if (radius < geom.elbow_sing_thresh) {
    result.err_msg = "Elbow singularity";
    result.q_end = q_prev;
    return result;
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
  const Eigen::Vector3d u1 = u1t.normalized();
  const Eigen::Vector3d u2 = usw.cross(u1);
  const Eigen::Vector3d u_phi = std::cos(phi) * u1 + std::sin(phi) * u2;

  std::vector<Eigen::Vector3d> e_candidates = {c + radius * u_phi, c - radius * u_phi};

  for (const auto & e : e_candidates) {
    const Eigen::Vector3d z3_base = (e - s) / geom.d3;
    if (z3_base.norm() < 1e-12) {
      continue;
    }
    const double rho = std::hypot(z3_base(0), z3_base(1));
    std::vector<std::pair<double, double>> shoulder_pairs;
    if (rho < geom.shoulder_sing_thresh) {
      const double th2 = std::atan2(rho, z3_base(2));
      const double th1 = std::isnan(q_prev(0)) ? 0.0 : q_prev(0);
      shoulder_pairs.push_back({th1, th2});
    } else {
      const double th1a = std::atan2(z3_base(1), z3_base(0));
      const double th2a = std::atan2(rho, z3_base(2));
      shoulder_pairs.push_back({th1a, th2a});
      shoulder_pairs.push_back({th1a + kPi, -th2a});
    }

    const Eigen::Vector3d z5_base = (w - e) / geom.d5;
    if (z5_base.norm() < 1e-12) {
      continue;
    }

    for (const auto & sh : shoulder_pairs) {
      const double th1 = vfa7_wrap_to_pi(sh.first);
      const double th2 = vfa7_wrap_to_pi(sh.second);
      const Eigen::Matrix3d r02 =
        vfa7_rotz(th1) * vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th2) * vfa7_rotx(kPi / 2.0);
      const Eigen::Vector3d z5_2 = r02.transpose() * z5_base;
      const double s4_abs = std::hypot(z5_2(0), z5_2(1));

      std::vector<Eigen::Vector2d> q34_candidates;
      if (s4_abs < geom.wrist_sing_thresh) {
        const double th3 = std::isnan(q_prev(0)) ? 0.0 : q_prev(2);
        const double th4 = (z5_2(2) >= 0.0) ? 0.0 : kPi;
        q34_candidates.push_back(Eigen::Vector2d(th3, th4));
      } else {
        const double th3a = std::atan2(z5_2(1), z5_2(0));
        const double th4a = std::atan2(s4_abs, z5_2(2));
        q34_candidates.push_back(Eigen::Vector2d(th3a, th4a));
        q34_candidates.push_back(Eigen::Vector2d(th3a + kPi, -th4a));
      }

      for (const auto & q34 : q34_candidates) {
        const double th3 = vfa7_wrap_to_pi(q34(0));
        const double th4 = vfa7_wrap_to_pi(q34(1));
        auto [r03, p03] = vfa7_R03_p03_fast(th1, th2, th3, geom);
        if ((p03 - e).norm() > 1e-5) {
          continue;
        }

        Eigen::Matrix3d r34 = vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th4);
        Eigen::Matrix3d r04 = r03 * r34;
        Eigen::Matrix3d r47 = r04.transpose() * r07;

        VFA7WristSolutions wrist_sol = vfa7_solve_wrist_all(r47, geom.wrist_sing_thresh);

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
            q_wrist =
              vfa7_wrist_project_from_prev(wrist_sol.psi, wrist_sol.th6_sing, q_prev.tail<3>());
          } else {
            q_wrist << wrist_sol.psi, wrist_sol.th6_sing, 0.0;
            q_wrist = vfa7_wrap_to_pi(q_wrist);
          }

          Vector7d q_sol;
          q_sol << th1, th2, th3, th4, q_wrist(0), q_wrist(1), q_wrist(2);
          q_sol = vfa7_wrap_to_pi(q_sol);
          result.q_all.push_back(q_sol);
        }
      }
    }
  }

  std::vector<Vector7d> q_unique = unique_rows_stable(result.q_all, geom.unique_tol);
  std::vector<Vector7d> q_valid;
  for (const auto & q : q_unique) {
    if (all_joints_within_dynamic_limits(q, geom)) {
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
    result.err_msg = "IK branches exist but all violate VFA7 joint or dynamic wrist limits";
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

  result.q_all = q_valid;
  result.q_end = q_valid[best_idx];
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
  if (target_singularity != SingularType::kNone) {
    // 奇异区强制 DLS：优先保证“可持续运动”，再施加连续性约束。
    VFA7IKSolution dls = numerical_ik_fallback(
      ctx.target, ctx.q_prev_user, ctx.right_arm, "Forced DLS in singular region");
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
    t_target_analytic, vfa7_compute_arm_angle_from_q(ctx.q_prev_solver), ctx.q_prev_solver);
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
    VFA7IKSolution fallback =
      numerical_ik_fallback(ctx.target, ctx.q_prev_user, ctx.right_arm, analytic_user.err_msg);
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
  return vfa7_ik_virtual(t07, q_prev, false);
}

VFA7IKSolution vfa7_ik_tool(const Eigen::Matrix4d & t_tool, const Vector7d & q_prev)
{
  return vfa7_ik_virtual(t_tool * vfa7_tool_to_virtual(), q_prev);
}

VFA7IKSolution vfa7_ik_virtual(const Eigen::Matrix4d & t07, const Vector7d & q_prev, bool right_arm)
{
  IKDispatchContext ctx;
  ctx.target = remove_mount_rotation(t07, right_arm);
  ctx.q_prev_solver = user_to_analytic_joints(q_prev, right_arm);
  ctx.q_prev_user = q_prev;
  ctx.right_arm = right_arm;
  ctx.prev_within_limits = all_joints_within_dynamic_limits(q_prev, get_vfa7_geom());
  return solve_ik_pipeline(ctx);
}

VFA7IKSolution vfa7_ik_tool(const Eigen::Matrix4d & t_tool, const Vector7d & q_prev, bool right_arm)
{
  return vfa7_ik_virtual(t_tool * vfa7_tool_to_virtual(), q_prev, right_arm);
}
