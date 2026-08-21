#include <Eigen/Dense>

#include <array>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>

#include "../system/src/motion/rokae_kinematic_solver_iter.hpp"
#include "rokae/utility.h"

namespace
{
constexpr double kPi = 3.14159265358979323846;

double deg_to_rad(double deg)
{
  return deg * kPi / 180.0;
}

double rad_to_deg(double rad)
{
  return rad * 180.0 / kPi;
}

Eigen::Matrix3d urdf_rpy_rotation(double roll, double pitch, double yaw)
{
  return vfa7_rotz(yaw) * vfa7_roty(pitch) * vfa7_rotx(roll);
}

std::array<double, 3> rotation_to_abc_sdk(const Eigen::Matrix4d & t)
{
  std::array<double, 16> tf_array{};
  for (int i = 0; i < 16; ++i) {
    tf_array[i] = t(i / 4, i % 4);
  }

  std::array<double, 6> xyz_abc{};
  rokae::Utils::transArrayToPosture(tf_array, xyz_abc);
  return {xyz_abc[3], xyz_abc[4], xyz_abc[5]};
}

struct JointFkStep
{
  Eigen::Vector3d axis_origin_mm = Eigen::Vector3d::Zero();
  Eigen::Vector3d axis_dir_base = Eigen::Vector3d::UnitZ();
  Eigen::Matrix4d frame_after = Eigen::Matrix4d::Identity();
};

std::array<JointFkStep, 7> fk_virtual_left_joint_steps(const Vector7d & q_user)
{
  const VFA7Geom geom = get_vfa7_geom();
  const std::array<Eigen::Vector3d, 7> xyz = {
    Eigen::Vector3d(0.0, 0.0, geom.d1),
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, geom.d3),
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, geom.d5),
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, 0.0)};

  const std::array<Eigen::Vector3d, 7> xyz_a = {
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(geom.a4, 0.0, 0.0),
    Eigen::Vector3d(geom.a5, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, 0.0),
    Eigen::Vector3d(0.0, 0.0, 0.0)};

  const std::array<Eigen::Matrix3d, 7> origin_rot = {
    Eigen::Matrix3d::Identity(),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0),
    urdf_rpy_rotation(-kPi / 2.0, 0.0, 0.0)};

  std::array<JointFkStep, 7> steps{};
  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();

  for (int i = 0; i < 7; ++i) {
    r = r * origin_rot[i];
    p += r * xyz_a[i];

    steps[i].axis_origin_mm = p;
    steps[i].axis_dir_base = r * Eigen::Vector3d::UnitZ();

    r = r * vfa7_rotz(q_user(i));
    p += r * xyz[i];

    steps[i].frame_after = Eigen::Matrix4d::Identity();
    steps[i].frame_after.block<3, 3>(0, 0) = r;
    steps[i].frame_after.block<3, 1>(0, 3) = p;
  }

  return steps;
}

void print_per_joint_fk_steps(const Vector7d & q_user, bool verbose)
{
  const auto steps = fk_virtual_left_joint_steps(q_user);
  std::cout << "Per-Joint FK (virtual / no tool):\n";
  for (int i = 0; i < 7; ++i) {
    const Eigen::Vector3d & o = steps[i].axis_origin_mm;
    const Eigen::Vector3d & z = steps[i].axis_dir_base;
    const Eigen::Vector3d p = steps[i].frame_after.block<3, 1>(0, 3);
    std::cout << "  J" << (i + 1)
              << " axis_origin(mm)=[" << o.transpose() << "]"
              << " axis_dir(base)=[" << z.transpose() << "]"
              << " frame_p(mm)=[" << p.transpose() << "]\n";
    if (verbose) {
      std::cout << "  J" << (i + 1) << " T_after =\n" << steps[i].frame_after << "\n";
    }
  }
  std::cout << "\n";
}

void print_vector_deg(const char * name, const Vector7d & q_rad)
{
  std::cout << name << " (deg): " << (q_rad * 180.0 / kPi).transpose() << "\n";
}

std::string format_joint_list_deg(const Vector7d & q_deg, int precision = 3)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision) << "[";
  for (int i = 0; i < 7; ++i) {
    if (i > 0) {
      oss << ", ";
    }
    oss << q_deg(i);
  }
  oss << "]";
  return oss.str();
}

void print_ros2_set_joint_call(const Vector7d & q_deg)
{
  const std::string joints_left = format_joint_list_deg(q_deg, 3);
  const std::string joints_right = format_joint_list_deg(Vector7d::Zero(), 1);
  std::cout << "ros2 service call /arm/set_joint arm_common/srv/SetJoints "
            << "\"{key: 0, start: true, joints_left: " << joints_left
            << ", joints_right: " << joints_right
            << ", zone: 0.0}\"\n\n";
}

std::string format_pose_list_mm_rad(const std::array<double, 6> & pose, int precision = 6)
{
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(precision) << "[";
  for (int i = 0; i < 6; ++i) {
    if (i > 0) {
      oss << ", ";
    }
    oss << pose[i];
  }
  oss << "]";
  return oss.str();
}

Eigen::Matrix4d pose_to_tf_mm_rad(const std::array<double, 6> & pose)
{
  Eigen::Matrix4d t = Eigen::Matrix4d::Identity();
  t.block<3, 3>(0, 0) = urdf_rpy_rotation(pose[3], pose[4], pose[5]);
  t(0, 3) = pose[0];
  t(1, 3) = pose[1];
  t(2, 3) = pose[2];
  return t;
}

Eigen::Matrix4d pose_to_tf_mm_quat(
  const std::array<double, 3> & pos_mm,
  const Eigen::Quaterniond & quat)
{
  Eigen::Matrix4d t = Eigen::Matrix4d::Identity();
  t.block<3, 3>(0, 0) = quat.normalized().toRotationMatrix();
  t(0, 3) = pos_mm[0];
  t(1, 3) = pos_mm[1];
  t(2, 3) = pos_mm[2];
  return t;
}

bool joint_within_limits(const Vector7d & q_rad, const VFA7Geom & geom)
{
  for (int i = 0; i < 7; ++i) {
    if (q_rad(i) < geom.joint_min(i) || q_rad(i) > geom.joint_max(i)) {
      return false;
    }
  }
  return true;
}

Eigen::Matrix3d fk_front3_r02_reference(double th1, double th2)
{
  return vfa7_rotz(th1) * vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th2);
}

std::pair<Eigen::Matrix3d, Eigen::Vector3d> fk_front3_reference(
  double th1, double th2, double th3, const VFA7Geom & geom)
{
  Eigen::Matrix3d r = Eigen::Matrix3d::Identity();
  Eigen::Vector3d p = Eigen::Vector3d::Zero();

  r = r * Eigen::Matrix3d::Identity();
  r = r * vfa7_rotz(th1);
  p += r * Eigen::Vector3d(0.0, 0.0, geom.d1);

  r = r * vfa7_rotx(-kPi / 2.0);
  r = r * vfa7_rotz(th2);

  r = r * vfa7_rotx(kPi / 2.0);
  r = r * vfa7_rotz(th3);
  p += r * Eigen::Vector3d(0.0, 0.0, geom.d3);

  return {r, p};
}

Eigen::Matrix3d ik_r02_fk_aligned(double th1, double th2)
{
  return vfa7_rotz(th1) * vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th2);
}

Eigen::Matrix3d ik_r03_fk_aligned(double th1, double th2, double th3)
{
  return ik_r02_fk_aligned(th1, th2) * vfa7_rotx(kPi / 2.0) * vfa7_rotz(th3);
}

Eigen::Matrix3d ik_r34_fk_aligned(double th4)
{
  return vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th4);
}

void print_front3_formula_reference()
{
  std::cout << "Front-3 Formula Compare (FK-aligned):\n";
  std::cout << "  R02 = Rz(q1) * Rx(-pi/2) * Rz(q2)\n";
  std::cout << "  R03 = R02 * Rx(+pi/2) * Rz(q3)\n";
  std::cout << "  p03 = Rz(q1)*[0,0,d1] + R03*[0,0,d3]\n";
  std::cout << "  IK inner chain should use the same R02/R03 and r34 = Rx(-pi/2) * Rz(q4)\n";
}

void print_front3_numeric_compare(
  const char * label,
  double th1, double th2, double th3, double th4,
  const VFA7Geom & geom,
  const Eigen::Vector3d * e_target = nullptr)
{
  const Eigen::Matrix3d r02_fk = fk_front3_r02_reference(th1, th2);
  const auto [r03_fk, p03_fk] = fk_front3_reference(th1, th2, th3, geom);
  const Eigen::Matrix3d r02_ik = ik_r02_fk_aligned(th1, th2);
  const Eigen::Matrix3d r03_ik = ik_r03_fk_aligned(th1, th2, th3);
  const auto [r03_fast, p03_fast] = vfa7_R03_p03_fast(th1, th2, th3, geom);
  const Eigen::Matrix3d r34_ik = ik_r34_fk_aligned(th4);

  std::cout << label << "\n";
  std::cout << "  q123(rad) = [" << th1 << ", " << th2 << ", " << th3 << "]\n";
  std::cout << "  q123(deg) = [" << rad_to_deg(th1) << ", " << rad_to_deg(th2)
            << ", " << rad_to_deg(th3) << "]\n";
  std::cout << "  R02_fk_expected = \n" << r02_fk << "\n";
  std::cout << "  R02_ik_current = \n" << r02_ik << "\n";
  std::cout << "  rot_err(R02_fk, R02_ik) = "
            << vfa7_rotation_error(r02_fk, r02_ik) << "\n";
  std::cout << "  R03_fk_expected = \n" << r03_fk << "\n";
  std::cout << "  R03_fast = \n" << r03_fast << "\n";
  std::cout << "  R03_from_current_r02 = \n" << r03_ik << "\n";
  std::cout << "  rot_err(R03_fk, R03_fast) = "
            << vfa7_rotation_error(r03_fk, r03_fast) << "\n";
  std::cout << "  rot_err(R03_fk, R03_from_current_r02) = "
            << vfa7_rotation_error(r03_fk, r03_ik) << "\n";
  std::cout << "  p03_fk_expected = [" << p03_fk.transpose() << "]\n";
  std::cout << "  p03_fast = [" << p03_fast.transpose() << "]\n";
  std::cout << "  |p03_fk - p03_fast| = " << (p03_fk - p03_fast).norm() << "\n";
  if (e_target != nullptr) {
    std::cout << "  e_target = [" << e_target->transpose() << "]\n";
    std::cout << "  |p03_fk - e_target| = " << (p03_fk - *e_target).norm() << "\n";
    std::cout << "  |p03_fast - e_target| = " << (p03_fast - *e_target).norm() << "\n";
  }
  std::cout << "  r34_current(th4=" << th4 << " rad, " << rad_to_deg(th4) << " deg) = \n"
            << r34_ik << "\n";
}

enum class DebugSingularType
{
  kNone,
  kElbow
};

Eigen::Matrix3d rpy_deg_to_rotation(double rx_deg, double ry_deg, double rz_deg)
{
  return urdf_rpy_rotation(deg_to_rad(rx_deg), deg_to_rad(ry_deg), deg_to_rad(rz_deg));
}

Eigen::Matrix3d get_mount_rotation_debug(bool right_arm)
{
  if (!vfa7_is_mount_enabled()) {
    return Eigen::Matrix3d::Identity();
  }
  const VFA7ArmMountRPYDeg rpy = vfa7_get_mount_rpy_deg(right_arm);
  return rpy_deg_to_rotation(rpy.rx, rpy.ry, rpy.rz);
}

Eigen::Matrix4d remove_mount_rotation_debug(const Eigen::Matrix4d & t_user, bool right_arm)
{
  Eigen::Matrix4d t = t_user;
  const Eigen::Matrix3d r_mount = get_mount_rotation_debug(right_arm);
  t.block<3, 3>(0, 0) = r_mount.transpose() * t.block<3, 3>(0, 0);
  t.block<3, 1>(0, 3) = r_mount.transpose() * t.block<3, 1>(0, 3);
  return t;
}

Vector7d right_user_to_analytic_joints_debug(const Vector7d & q_user)
{
  Vector7d q = q_user;
  q(0) += kPi;
  q(4) -= kPi;
  return vfa7_wrap_to_pi(q);
}

Vector7d user_to_analytic_joints_debug(const Vector7d & q_user, bool right_arm)
{
  if (!right_arm) {
    return q_user;
  }
  return right_user_to_analytic_joints_debug(q_user);
}

DebugSingularType classify_target_singularity_debug(const Eigen::Matrix4d & t07, const VFA7Geom & geom)
{
  const Eigen::Vector3d p07 = t07.block<3, 1>(0, 3);
  const Eigen::Vector3d shoulder(0.0, 0.0, geom.d1);
  const Eigen::Vector3d sw = p07 - shoulder;
  const double l = sw.norm();
  if (l < 1e-12) {
    return DebugSingularType::kElbow;
  }

  const double ell = (geom.d3 * geom.d3 - geom.d5 * geom.d5 + l * l) / (2.0 * l);
  const double r2 = geom.d3 * geom.d3 - ell * ell;
  const double radius = std::sqrt(std::max(r2, 0.0));
  if (radius < geom.elbow_sing_thresh) {
    return DebugSingularType::kElbow;
  }
  return DebugSingularType::kNone;
}

Vector7d wrapped_joint_delta(const Vector7d & q, const Vector7d & q_prev)
{
  Vector7d dq = q - q_prev;
  for (int i = 0; i < 7; ++i) {
    if (dq(i) > kPi) {
      dq(i) -= 2.0 * kPi;
    } else if (dq(i) < -kPi) {
      dq(i) += 2.0 * kPi;
    }
  }
  return dq;
}

void print_continuity_delta(const char * label, const Vector7d & q, const Vector7d & q_prev)
{
  const Vector7d dq = wrapped_joint_delta(q, q_prev);
  const double total = vfa7_joint_movement_distance(q, q_prev);
  const double max_abs_deg = (dq.cwiseAbs() * 180.0 / kPi).maxCoeff();
  std::cout << label << "\n";
  std::cout << "  wrapped Delta q (deg): " << (dq * 180.0 / kPi).transpose() << "\n";
  std::cout << "  sum |Delta q| (rad) = " << total << "\n";
  std::cout << "  sum |Delta q| (deg) = " << rad_to_deg(total) << "\n";
  std::cout << "  max |Delta q| (deg) = " << max_abs_deg << "\n";
}

const char * singular_type_to_cstr(DebugSingularType type)
{
  switch (type) {
    case DebugSingularType::kElbow:
      return "kElbow";
    case DebugSingularType::kNone:
    default:
      return "kNone";
  }
}

void print_solver_dispatch_debug(
  const Eigen::Matrix4d & t07_user,
  const Vector7d & q_prev_user,
  bool right_arm)
{
  const VFA7Geom geom = get_vfa7_geom();
  const Eigen::Matrix4d ctx_target = remove_mount_rotation_debug(t07_user, right_arm);
  const Vector7d q_prev_solver = user_to_analytic_joints_debug(q_prev_user, right_arm);
  const bool prev_within_limits = joint_within_limits(q_prev_user, geom);
  const DebugSingularType target_singularity = classify_target_singularity_debug(ctx_target, geom);
  const double phi = vfa7_compute_arm_angle_from_q(q_prev_solver);

  std::cout << "Solver Dispatch Debug:\n";
  std::cout << "  right_arm = " << (right_arm ? "true" : "false") << "\n";
  std::cout << "  mount_enabled = " << (vfa7_is_mount_enabled() ? "true" : "false") << "\n";
  std::cout << "  geom.d1/d3/d5/a4/a5 = "
            << geom.d1 << ", " << geom.d3 << ", " << geom.d5 << ", "
            << geom.a4 << ", " << geom.a5 << "\n";
  std::cout << "  fallback_pos_weight/rot_weight = "
            << geom.fallback_pos_weight << ", " << geom.fallback_rot_weight << "\n";
  std::cout << "  fallback_accept_pos_tol/rot_tol = "
            << geom.fallback_accept_pos_tol << ", " << geom.fallback_accept_rot_tol << "\n";
  std::cout << "  ctx.prev_within_limits = " << (prev_within_limits ? "true" : "false") << "\n";
  std::cout << "  target_singularity = " << singular_type_to_cstr(target_singularity) << "\n";
  std::cout << "  vfa7_compute_arm_angle_from_q(ctx.q_prev_solver) = " << phi << "\n";
  std::cout << "  ctx.q_prev_user (deg) = " << (q_prev_user * 180.0 / kPi).transpose() << "\n";
  std::cout << "  ctx.q_prev_solver (deg) = " << (q_prev_solver * 180.0 / kPi).transpose() << "\n";
  std::cout << "  ctx.target = \n" << ctx_target << "\n\n";
}

void print_analytic_chain_debug(
  const Eigen::Matrix4d & t_target_virtual,
  const Vector7d & q_prev_solver)
{
  const VFA7Geom geom = get_vfa7_geom();
  const Eigen::Matrix3d r07 = t_target_virtual.block<3, 3>(0, 0);
  const Eigen::Vector3d p07 = t_target_virtual.block<3, 1>(0, 3);
  const Eigen::Vector3d s(0.0, 0.0, geom.d1);
  const Eigen::Vector3d w = p07;
  const Eigen::Vector3d sw = w - s;
  const double l = sw.norm();

  print_front3_formula_reference();
  print_front3_numeric_compare(
    "Seed q_prev front-3 compare:",
    q_prev_solver(0), q_prev_solver(1), q_prev_solver(2), q_prev_solver(3), geom);
  std::cout << "\n";

  std::cout << "Analytic Chain Debug:\n";
  std::cout << "  l(shoulder->wrist) = " << l << "\n";
  if (l < 1e-12) {
    std::cout << "  stop: wrist center too close to shoulder\n\n";
    return;
  }
  if (l > (geom.d3 + geom.d5) + 1e-9 || l < std::abs(geom.d3 - geom.d5) - 1e-9) {
    std::cout << "  stop: target out of workspace\n\n";
    return;
  }

  const Eigen::Vector3d usw = sw / l;
  const double ell = (geom.d3 * geom.d3 - geom.d5 * geom.d5 + l * l) / (2.0 * l);
  const double r2 = geom.d3 * geom.d3 - ell * ell;
  const double radius = std::sqrt(std::max(r2, 0.0));
  const Eigen::Vector3d c = s + ell * usw;

  std::cout << "  usw = [" << usw.transpose() << "]\n";
  std::cout << "  ell = " << ell << "\n";
  std::cout << "  radius = " << radius << "\n";
  std::cout << "  c = [" << c.transpose() << "]\n";
  if (radius < geom.elbow_sing_thresh) {
    std::cout << "  stop: elbow singularity\n\n";
    return;
  }

  std::cout << "  NOTE: this block is a debug reconstruction, not the solver's only path.\n";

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
  const double phi = vfa7_compute_arm_angle_from_q(q_prev_solver);
  const Eigen::Vector3d u_phi = std::cos(phi) * u1 + std::sin(phi) * u2;
  const std::array<Eigen::Vector3d, 2> e_candidates = {c + radius * u_phi, c - radius * u_phi};

  std::cout << "  u1 = [" << u1.transpose() << "]\n";
  std::cout << "  u2 = [" << u2.transpose() << "]\n";
  std::cout << "  phi = " << phi << " rad\n";
  std::cout << "  u_phi = [" << u_phi.transpose() << "]\n";

  for (int ei = 0; ei < 2; ++ei) {
    const Eigen::Vector3d & e = e_candidates[ei];
    const Eigen::Vector3d z3_base = (e - s) / geom.d3;
    const double rho = std::hypot(z3_base(0), z3_base(1));
    std::vector<std::pair<double, double>> shoulder_pairs;

    std::cout << "  E candidate #" << (ei + 1) << ": e = [" << e.transpose() << "]\n";
    std::cout << "    z3_base = [" << z3_base.transpose() << "], rho = " << rho << "\n";

    if (z3_base.norm() < 1e-12) {
      std::cout << "    stop: z3_base too small\n";
      continue;
    }

    if (rho < geom.shoulder_sing_thresh) {
      const double th2 = std::atan2(rho, z3_base(2));
      const double th1 = std::isnan(q_prev_solver(0)) ? 0.0 : q_prev_solver(0);
      shoulder_pairs.push_back({th1, th2});
    } else {
      const double th1a = std::atan2(z3_base(1), z3_base(0));
      const double th2a = std::atan2(rho, z3_base(2));
      shoulder_pairs.push_back({th1a, th2a});
      shoulder_pairs.push_back({th1a + kPi, -th2a});
    }

    for (std::size_t si = 0; si < shoulder_pairs.size(); ++si) {
      const double th1 = vfa7_wrap_to_pi(shoulder_pairs[si].first);
      const double th2 = vfa7_wrap_to_pi(shoulder_pairs[si].second);
      const Eigen::Matrix3d r02 =
        vfa7_rotz(th1) * vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th2);
      const Eigen::Vector3d z5_base = (w - e) / geom.d5;
      const Eigen::Vector3d z5_2 = r02.transpose() * z5_base;
      const double s4_abs = std::hypot(z5_2(0), z5_2(1));
      std::vector<Eigen::Vector2d> q34_candidates;

      std::cout << "    Shoulder pair #" << (si + 1) << ": th1=" << th1
                << ", th2=" << th2 << "\n";
      std::cout << "      z5_base = [" << z5_base.transpose() << "]\n";
      std::cout << "      z5_2 = [" << z5_2.transpose() << "], s4_abs = " << s4_abs << "\n";

      if (s4_abs < geom.wrist_sing_thresh) {
        const double th3 = std::isnan(q_prev_solver(0)) ? 0.0 : q_prev_solver(2);
        const double th4 = (z5_2(2) >= 0.0) ? 0.0 : kPi;
        q34_candidates.push_back(Eigen::Vector2d(th3, th4));
      } else {
        const double th3a = std::atan2(z5_2(1), z5_2(0));
        const double th4a = std::atan2(s4_abs, z5_2(2));
        q34_candidates.push_back(Eigen::Vector2d(th3a, th4a));
        q34_candidates.push_back(Eigen::Vector2d(th3a + kPi, -th4a));
      }

      for (std::size_t qi = 0; qi < q34_candidates.size(); ++qi) {
        const double th3 = vfa7_wrap_to_pi(q34_candidates[qi](0));
        const double th4 = vfa7_wrap_to_pi(q34_candidates[qi](1));
        const auto [r03, p03] = vfa7_R03_p03_fast(th1, th2, th3, geom);
        const double p03_err = (p03 - e).norm();
        std::cout << "      q34 candidate #" << (qi + 1)
                  << ": th3=" << th3 << ", th4=" << th4
                  << ", |p03-e|=" << p03_err << "\n";
        if (p03_err > 1e-5) {
          std::cout << "        reject: shoulder/elbow position mismatch\n";
          print_front3_numeric_compare(
            "        Front-3 detailed compare for this rejected candidate:",
            th1, th2, th3, th4, geom, &e);
          continue;
        }

        const Eigen::Matrix3d r34 = vfa7_rotx(-kPi / 2.0) * vfa7_rotz(th4);
        const Eigen::Matrix3d r04 = r03 * r34;
        const Eigen::Matrix3d r47 = r04.transpose() * r07;
        const VFA7WristSolutions wrist_sol = vfa7_solve_wrist_all(r47, geom.wrist_sing_thresh);

        std::cout << "        accept: p03 matched\n";
        std::cout << "        wrist singular = " << (wrist_sol.is_sing ? "true" : "false")
                  << ", wrist_solutions = " << wrist_sol.sols.size() << "\n";
        if (!wrist_sol.is_sing) {
          for (std::size_t wi = 0; wi < wrist_sol.sols.size(); ++wi) {
            std::cout << "          wrist #" << (wi + 1) << " = ["
                      << wrist_sol.sols[wi].transpose() << "]\n";
          }
        } else {
          std::cout << "          wrist psi = " << wrist_sol.psi
                    << ", th6_sing = " << wrist_sol.th6_sing << "\n";
        }
      }
    }
  }

  std::cout << "\n";
}

void print_joint_limit_check(const char * name, const Vector7d & q_rad, const VFA7Geom & geom)
{
  std::cout << name << " within VFA7 limits = "
            << (joint_within_limits(q_rad, geom) ? "true" : "false") << "\n";
  for (int i = 0; i < 7; ++i) {
    const double q_deg = rad_to_deg(q_rad(i));
    const double min_deg = rad_to_deg(geom.joint_min(i));
    const double max_deg = rad_to_deg(geom.joint_max(i));
    std::cout << "  J" << (i + 1) << ": " << q_deg
              << " deg, limit [" << min_deg << ", " << max_deg << "]";
    if (q_rad(i) < geom.joint_min(i)) {
      std::cout << "  BELOW by " << rad_to_deg(geom.joint_min(i) - q_rad(i)) << " deg";
    } else if (q_rad(i) > geom.joint_max(i)) {
      std::cout << "  ABOVE by " << rad_to_deg(q_rad(i) - geom.joint_max(i)) << " deg";
    }
    std::cout << "\n";
  }
}

void print_ik_candidates(
  const VFA7IKSolution & ik,
  const VFA7Geom & geom,
  const Eigen::Matrix4d & target_virtual)
{
  std::cout << "IK candidate count = " << ik.q_all.size() << "\n";
  for (std::size_t i = 0; i < ik.q_all.size(); ++i) {
    const Vector7d & q = ik.q_all[i];
    std::cout << "Candidate #" << (i + 1) << " (deg): "
              << (q * 180.0 / kPi).transpose() << "\n";
    print_joint_limit_check("  candidate", q, geom);

    for (const bool right_arm : {false, true}) {
      const Eigen::Matrix4d t_candidate = vfa7_fk_virtual(q, right_arm);
      const Eigen::Vector3d pos_err =
        target_virtual.block<3, 1>(0, 3) - t_candidate.block<3, 1>(0, 3);
      const double rot_err = vfa7_rotation_error(
        target_virtual.block<3, 3>(0, 0),
        t_candidate.block<3, 3>(0, 0));
      std::cout << "  FK error vs target virtual (right_arm="
                << (right_arm ? "true" : "false") << "): pos(mm)="
                << pos_err.transpose() << ", rot(rad)=" << rot_err << "\n";
    }
  }
}

void print_ik_summary(
  const VFA7IKSolution & ik,
  const Vector7d & q_input,
  const Vector7d & q_prev,
  const VFA7Geom & geom,
  const Eigen::Matrix4d & target_virtual,
  const Eigen::Matrix4d & target_tool,
  bool verbose)
{
  const Vector7d dq_raw = ik.q_end - q_input;
  const Vector7d dq = vfa7_wrap_to_pi(dq_raw);
  const double max_abs_dq_deg = (dq.cwiseAbs() * 180.0 / kPi).maxCoeff();
  const bool exact_same_as_input = (dq.cwiseAbs().maxCoeff() < 1e-12);
  const bool same_as_prev = ((ik.q_end - q_prev).cwiseAbs().maxCoeff() < 1e-12);

  std::cout << "IK Result\n";
  std::cout << "  solve_source = " << (ik.solve_source.empty() ? "(empty)" : ik.solve_source) << "\n";
  std::cout << "  solve_stage  = " << (ik.solve_stage.empty() ? "(empty)" : ik.solve_stage) << "\n";
  std::cout << "  ik_success   = " << (ik.ik_success ? "true" : "false") << "\n";
  std::cout << "  err_msg      = " << ik.err_msg << "\n";
  std::cout << "  IK q_end (deg): " << (ik.q_end * 180.0 / kPi).transpose() << "\n";
  std::cout << "  Delta from current (deg): " << (dq * 180.0 / kPi).transpose() << "\n";
  std::cout << "  Max |Delta joint| (deg): " << max_abs_dq_deg << "\n";

  if (ik.ik_success) {
    const Eigen::Matrix4d best_tool = vfa7_fk_tool(ik.q_end);
    const Eigen::Vector3d best_tool_pos = best_tool.block<3, 1>(0, 3);
    const Eigen::Vector3d best_tool_pos_err =
      target_tool.block<3, 1>(0, 3) - best_tool_pos;
    const double best_tool_rot_err = vfa7_rotation_error(
      target_tool.block<3, 3>(0, 0),
      best_tool.block<3, 3>(0, 0));
    std::cout << "  Final FK xyz (mm): " << best_tool_pos.transpose() << "\n";
    std::cout << "  Final FK error: xyz_mm=" << best_tool_pos_err.transpose()
              << ", rotation_deg=" << rad_to_deg(best_tool_rot_err) << "\n";
  }

  if (verbose) {
    std::cout << "  q_end == input = " << (exact_same_as_input ? "true" : "false") << "\n";
    std::cout << "  q_end == q_prev = " << (same_as_prev ? "true" : "false") << "\n";
    print_continuity_delta("  Continuity vs q_prev:", ik.q_end, q_prev);
    std::cout << "  Candidate count = " << ik.q_all.size() << "\n";
    print_ik_candidates(ik, geom, target_virtual);

    if (!ik.q_all.empty()) {
      for (std::size_t i = 0; i < ik.q_all.size(); ++i) {
        std::ostringstream label;
        label << "  Candidate #" << (i + 1) << " continuity:";
        print_continuity_delta(label.str().c_str(), ik.q_all[i], q_prev);
      }
    }

  }

  if (ik.ik_success) {
    std::cout << "\nIK SOLVED JOINT COMMAND\n";
    print_ros2_set_joint_call(ik.q_end * 180.0 / kPi);
  }

  std::cout << "\nFINAL CONCLUSION: ";
  if (ik.ik_success) {
    if (ik.solve_source == "mink-iterative") {
      std::cout << "MINK ITERATIVE IK (system runtime path)";
    } else if (ik.solve_source == "analytic") {
      std::cout << "GEOMETRIC / ANALYTIC IK";
    } else if (ik.solve_source == "numerical") {
      std::cout << "NUMERICAL FALLBACK (iterative)";
    } else if (ik.solve_source == "singular") {
      std::cout << "SINGULAR HANDLING (projection / fallback)";
    } else if (ik.solve_source.empty()) {
      std::cout << "UNKNOWN SUCCESS PATH";
    } else {
      std::cout << "UNKNOWN SUCCESS PATH (" << ik.solve_source << ")";
    }

    if (verbose && same_as_prev) {
      if (ik.solve_source == "numerical") {
        std::cout << " | fallback converged to q_prev (not a direct copy)";
      } else if (ik.solve_source == "analytic") {
        std::cout << " | direct analytic result";
      } else if (ik.solve_source == "singular") {
        std::cout << " | singular handling landed on q_prev";
      }
    }
  } else {
    if (ik.solve_source.empty() && ik.solve_stage.empty()) {
      std::cout << "FAILED IK, HOLD q_prev";
    } else {
      std::cout << "FAILED IK: ";
      if (!ik.solve_source.empty()) {
        std::cout << ik.solve_source;
      } else {
        std::cout << "unlabeled";
      }
      if (!ik.solve_stage.empty()) {
        std::cout << " / " << ik.solve_stage;
      }
      std::cout << " | HOLD q_prev";
    }
  }
  std::cout << "\n";
}

void print_fk_seed_block(
  const Vector7d & q_deg,
  const Vector7d & q_rad,
  std::size_t fk_index,
  bool verbose)
{
  const Eigen::Matrix4d t_virtual = ::vfa7_fk_virtual(q_rad);
  const Eigen::Matrix4d t_tool = ::vfa7_fk_tool(q_rad);
  const Eigen::Matrix4d t_target_virtual = t_tool * vfa7_tool_to_virtual();
  const Eigen::Matrix3d r = t_tool.block<3, 3>(0, 0);
  const Eigen::Vector3d p = t_tool.block<3, 1>(0, 3);
  const Eigen::Quaterniond quat(r);
  const Eigen::AngleAxisd aa(r);
  const auto abc = rotation_to_abc_sdk(t_tool);
  const VFA7Geom geom = get_vfa7_geom();

  std::cout << "\n================ FK BLOCK #" << fk_index << " ================\n";
  std::cout << "Current joints (deg): " << q_deg.transpose() << "\n";
  std::cout << "Current FK tool xyz (mm): " << p.transpose() << "\n";
  std::cout << "Current FK tool RPY (deg): "
            << rad_to_deg(abc[0]) << " " << rad_to_deg(abc[1]) << " "
            << rad_to_deg(abc[2]) << "\n";
  std::cout << "Current FK tool quaternion (w x y z): "
            << quat.w() << " " << quat.x() << " " << quat.y() << " " << quat.z() << "\n";
  std::cout << "Current FK reusable command: -ik "
            << p.x() << " " << p.y() << " " << p.z() << " "
            << rad_to_deg(abc[0]) << " " << rad_to_deg(abc[1]) << " "
            << rad_to_deg(abc[2]) << "\n";

  if (verbose) {
    print_ros2_set_joint_call(q_deg);
    const Eigen::Quaterniond quat_virtual(t_virtual.block<3, 3>(0, 0));
    std::cout << "FK Virtual pose xyz+quat(wxyz): "
              << t_virtual(0, 3) << " " << t_virtual(1, 3) << " " << t_virtual(2, 3) << " "
              << quat_virtual.w() << " " << quat_virtual.x() << " "
              << quat_virtual.y() << " " << quat_virtual.z() << "\n";
    print_per_joint_fk_steps(q_rad, true);
    std::cout << "Virtual T = \n" << t_virtual << "\n\n";
    std::cout << "Tool T = \n" << t_tool << "\n\n";
    std::cout << "Tool->Virtual target T = \n" << t_target_virtual << "\n\n";
    std::cout << "Axis-Angle (deg): angle = " << rad_to_deg(aa.angle())
              << ", axis = [" << aa.axis().x() << ", " << aa.axis().y()
              << ", " << aa.axis().z() << "]\n";
    std::cout << "FK model note: left-arm no-mount uses a4/a5 offsets in FK now.\n";
    print_joint_limit_check("q_prev/input", q_rad, geom);
  }
}

void print_ik_block(
  const std::array<double, 6> & pose_left,
  const Vector7d & q_prev,
  std::size_t ik_index,
  bool verbose)
{
  const Eigen::Matrix4d t_tool = pose_to_tf_mm_rad(pose_left);
  const Eigen::Matrix4d t_target_virtual = t_tool * vfa7_tool_to_virtual();
  const Eigen::Matrix4d current_tool = ::vfa7_fk_tool(q_prev);
  const Eigen::Vector3d target_delta =
    t_tool.block<3, 1>(0, 3) - current_tool.block<3, 1>(0, 3);
  const double target_rotation_delta = vfa7_rotation_error(
    current_tool.block<3, 3>(0, 0), t_tool.block<3, 3>(0, 0));
  const VFA7Geom geom = get_vfa7_geom();
  const VFA7IKSolution ik = ::vfa7_ik_tool(t_tool, q_prev);

  std::cout << "\n================ IK BLOCK #" << ik_index << " ================\n";
  std::cout << "Solver: system mink iterative IK\n";
  std::cout << "Target xyz (mm): " << t_tool.block<3, 1>(0, 3).transpose() << "\n";
  std::cout << "Target RPY (deg): "
            << rad_to_deg(pose_left[3]) << " " << rad_to_deg(pose_left[4]) << " "
            << rad_to_deg(pose_left[5]) << "\n";
  std::cout << "Current -> target xyz delta (mm): " << target_delta.transpose() << "\n";
  std::cout << "Current -> target rotation delta (deg): "
            << rad_to_deg(target_rotation_delta) << "\n";
  std::cout << "Current/seed joints (deg): " << (q_prev * 180.0 / kPi).transpose() << "\n\n";
  if (verbose) {
    std::cout << "Current tool T = \n" << current_tool << "\n\n";
    std::cout << "Tool T = \n" << t_tool << "\n\n";
    std::cout << "Tool->Virtual target T = \n" << t_target_virtual << "\n\n";
  }
  print_ik_summary(ik, q_prev, q_prev, geom, t_target_virtual, t_tool, verbose);
}

void print_ikq_block(
  const std::array<double, 3> & pos_mm,
  const Eigen::Quaterniond & quat,
  const Vector7d & q_prev,
  std::size_t ik_index,
  bool verbose)
{
  const Eigen::Matrix4d t_tool = pose_to_tf_mm_quat(pos_mm, quat);
  const Eigen::Matrix4d t_target_virtual = t_tool * vfa7_tool_to_virtual();
  const Eigen::Matrix4d current_tool = ::vfa7_fk_tool(q_prev);
  const Eigen::Vector3d target_delta =
    t_tool.block<3, 1>(0, 3) - current_tool.block<3, 1>(0, 3);
  const double target_rotation_delta = vfa7_rotation_error(
    current_tool.block<3, 3>(0, 0), t_tool.block<3, 3>(0, 0));
  const VFA7Geom geom = get_vfa7_geom();
  const VFA7IKSolution ik = ::vfa7_ik_tool(t_tool, q_prev);

  std::cout << "\n================ IK BLOCK #" << ik_index << " ================\n";
  std::cout << "Solver: system mink iterative IK\n";
  std::cout << "Target xyz+quaternion (mm, wxyz): ["
            << pos_mm[0] << ", " << pos_mm[1] << ", " << pos_mm[2] << ", "
            << quat.w() << ", " << quat.x() << ", " << quat.y() << ", " << quat.z()
            << "]\n";
  std::cout << "Current -> target xyz delta (mm): " << target_delta.transpose() << "\n";
  std::cout << "Current -> target rotation delta (deg): "
            << rad_to_deg(target_rotation_delta) << "\n";
  std::cout << "Current/seed joints (deg): " << (q_prev * 180.0 / kPi).transpose() << "\n\n";
  if (verbose) {
    std::cout << "Current tool T = \n" << current_tool << "\n\n";
    std::cout << "Tool T = \n" << t_tool << "\n\n";
    std::cout << "Tool->Virtual target T = \n" << t_target_virtual << "\n\n";
  }
  print_ik_summary(ik, q_prev, q_prev, geom, t_target_virtual, t_tool, verbose);
}

struct IKQYSearchResult
{
  bool found = false;
  double x_mm = 0.0;
  double z_mm = 0.0;
  double score = std::numeric_limits<double>::infinity();
  double q2_delta_abs_rad = std::numeric_limits<double>::infinity();
  double q4_delta_abs_rad = std::numeric_limits<double>::infinity();
  double final_pos_err_mm = std::numeric_limits<double>::infinity();
  double final_rot_err_rad = std::numeric_limits<double>::infinity();
  VFA7IKSolution ik;
  Eigen::Matrix4d target_tool = Eigen::Matrix4d::Identity();
  Eigen::Matrix4d target_virtual = Eigen::Matrix4d::Identity();
};

void maybe_accept_ikq_y_candidate(
  IKQYSearchResult & best,
  double x_mm,
  double y_mm,
  double z_mm,
  const Eigen::Quaterniond & quat,
  const Vector7d & q_seed,
  const Eigen::Vector3d & seed_tool_pos,
  bool have_seed,
  bool require_negative_q2,
  const VFA7Geom & geom)
{
  const std::array<double, 3> pos_mm = {x_mm, y_mm, z_mm};
  const Eigen::Matrix4d target_tool = pose_to_tf_mm_quat(pos_mm, quat);
  const Eigen::Matrix4d target_virtual = target_tool * vfa7_tool_to_virtual();
  const VFA7IKSolution ik = ::vfa7_ik_tool(target_tool, q_seed);

  if (!ik.ik_success || !joint_within_limits(ik.q_end, geom)) {
    return;
  }

  for (const auto & q_candidate : ik.q_all) {
    if (!joint_within_limits(q_candidate, geom)) {
      continue;
    }
    if (require_negative_q2 && q_candidate(1) >= 0.0) {
      continue;
    }

    const Eigen::Matrix4d fk_tool = ::vfa7_fk_tool(q_candidate);
    const double pos_err_mm =
      (target_tool.block<3, 1>(0, 3) - fk_tool.block<3, 1>(0, 3)).norm();
    const double rot_err_rad = vfa7_rotation_error(
      target_tool.block<3, 3>(0, 0),
      fk_tool.block<3, 3>(0, 0));

    if (pos_err_mm > 0.5 || rot_err_rad > 1e-3) {
      continue;
    }

    const Vector7d dq = wrapped_joint_delta(q_candidate, q_seed);
    const double q2_delta_abs = std::abs(dq(1));
    const double q4_delta_abs = std::abs(dq(3));
    const double joint_move = vfa7_joint_movement_distance(q_candidate, q_seed);
    const double seed_pos_penalty = have_seed ?
      (target_tool.block<3, 1>(0, 3) - seed_tool_pos).norm() * 1e-3 : 0.0;
    const double score = joint_move + seed_pos_penalty + pos_err_mm * 1e-3 + rot_err_rad;

    const bool better_q2 =
      (!best.found || q2_delta_abs < best.q2_delta_abs_rad - 1e-9);
    const bool better_q4_tie =
      best.found && std::abs(q2_delta_abs - best.q2_delta_abs_rad) <= 1e-9 &&
      q4_delta_abs < best.q4_delta_abs_rad - 1e-9;
    const bool better_score_tie =
      best.found && std::abs(q2_delta_abs - best.q2_delta_abs_rad) <= 1e-9 &&
      std::abs(q4_delta_abs - best.q4_delta_abs_rad) <= 1e-9 &&
      score < best.score;

    if (better_q2 || better_q4_tie || better_score_tie || !best.found) {
      best.found = true;
      best.x_mm = x_mm;
      best.z_mm = z_mm;
      best.score = score;
      best.q2_delta_abs_rad = q2_delta_abs;
      best.q4_delta_abs_rad = q4_delta_abs;
      best.final_pos_err_mm = pos_err_mm;
      best.final_rot_err_rad = rot_err_rad;
      best.ik = ik;
      best.ik.q_end = q_candidate;
      best.target_tool = target_tool;
      best.target_virtual = target_virtual;
    }
  }
}

void scan_ikq_y_xz_grid(
  IKQYSearchResult & best,
  double y_mm,
  const Eigen::Quaterniond & quat,
  const Vector7d & q_seed,
  const Eigen::Vector3d & seed_tool_pos,
  bool have_seed,
  bool require_negative_q2,
  const VFA7Geom & geom,
  double x_min,
  double x_max,
  double z_min,
  double z_max,
  double step)
{
  for (double x = x_min; x <= x_max + 1e-9; x += step) {
    for (double z = z_min; z <= z_max + 1e-9; z += step) {
      maybe_accept_ikq_y_candidate(
        best, x, y_mm, z, quat, q_seed, seed_tool_pos, have_seed, require_negative_q2, geom);
    }
  }
}

void print_ikq_y_search_block(
  double y_mm,
  const Eigen::Quaterniond & quat,
  const Vector7d & q_seed,
  bool have_seed,
  bool require_negative_q2,
  std::size_t ik_index,
  bool verbose)
{
  const VFA7Geom geom = get_vfa7_geom();
  const Eigen::Vector3d seed_tool_pos = ::vfa7_fk_tool(q_seed).block<3, 1>(0, 3);
  IKQYSearchResult best;

  std::cout << "\n================ IKQ-Y SEARCH BLOCK #" << ik_index << " ================\n";
  std::cout << "Input partial Cartesian pose: y_mm=" << y_mm
            << ", quat[wxyz]=[" << quat.w() << ", " << quat.x() << ", "
            << quat.y() << ", " << quat.z() << "]\n";
  std::cout << "Seed q_prev (deg): " << (q_seed * 180.0 / kPi).transpose() << "\n";
  std::cout << "Search target: find x,z that make IK feasible for this y and orientation.\n";
  std::cout << "Search range: x=[-900, 900] mm, z=[0, 1200] mm, coarse=25 mm, refine=5 mm.\n";
  std::cout << "Constraint: J2 " << (require_negative_q2 ? "< 0" : "free") << "\n";
  if (!have_seed) {
    std::cout << "[info] No prior -fk_joint seed; using zero q_prev for IK and scoring.\n";
  }

  scan_ikq_y_xz_grid(
    best, y_mm, quat, q_seed, seed_tool_pos, have_seed, require_negative_q2, geom,
    -900.0, 900.0, 0.0, 1200.0, 25.0);

  if (best.found) {
    scan_ikq_y_xz_grid(
      best, y_mm, quat, q_seed, seed_tool_pos, have_seed, require_negative_q2, geom,
      best.x_mm - 30.0, best.x_mm + 30.0,
      best.z_mm - 30.0, best.z_mm + 30.0,
      5.0);
  }

  if (!best.found) {
    std::cout << "\nIKQ-Y SEARCH FAILED\n";
    std::cout << "No feasible x,z was found in the default workspace grid.\n";
    std::cout << "Try a different orientation, a y closer to the arm workspace, or provide -fk_joint seed.\n";
    return;
  }

  std::cout << "\nIKQ-Y SEARCH FOUND POSE\n";
  std::cout << "  found xyz q1 q2 q3 q4 = "
            << best.x_mm << " " << y_mm << " " << best.z_mm << " "
            << quat.w() << " " << quat.x() << " " << quat.y() << " " << quat.z()
            << "  # q1=w, q2=x, q3=y, q4=z\n";
  std::cout << "  command form: -ikq "
            << best.x_mm << " " << y_mm << " " << best.z_mm << " "
            << quat.w() << " " << quat.x() << " " << quat.y() << " " << quat.z()
            << "\n";
  std::cout << "  search_score = " << best.score << "\n";
  std::cout << "  q2_delta_abs_deg = " << rad_to_deg(best.q2_delta_abs_rad) << "\n";
  std::cout << "  q4_delta_abs_deg = " << rad_to_deg(best.q4_delta_abs_rad) << "\n";
  std::cout << "  final_fk_error: pos_mm=" << best.final_pos_err_mm
            << ", rot_rad=" << best.final_rot_err_rad << "\n";

  print_ik_summary(
    best.ik, q_seed, q_seed, geom, best.target_virtual, best.target_tool, verbose);
}

void print_usage(const char * prog)
{
  std::cout << "Usage:\n"
            << "  " << prog << " -fk_joint q1 q2 q3 q4 q5 q6 q7 [-ik x y z rx_deg ry_deg rz_deg]...\n"
            << "  " << prog << " -fk_joint q1 q2 q3 q4 q5 q6 q7 [-ik_rad x y z rx_rad ry_rad rz_rad]...\n"
            << "  " << prog << " -fk_joint q1 q2 q3 q4 q5 q6 q7 [-ikq x y z qw qx qy qz]...\n"
            << "  " << prog << " -fk_joint q1 q2 q3 q4 q5 q6 q7 -ik_y target_y_mm\n"
            << "  " << prog << " -ik x y z rx_deg ry_deg rz_deg\n"
            << "  " << prog << " -ik_rad x y z rx_rad ry_rad rz_rad\n"
            << "  " << prog << " -ikq x y z qw qx qy qz\n"
            << "  " << prog << " -ikq_y y qw qx qy qz\n"
            << "  " << prog << " -ikq_y_neg2 y qw qx qy qz\n"
            << "  " << prog << " q1 q2 q3 q4 q5 q6 q7\n"
            << "Joint angles and -ik RPY angles are in degrees; -ik_rad RPY angles are in radians.\n"
            << "Cartesian positions are in mm. Quaternion order is Q1 Q2 Q3 Q4 = w x y z.\n"
            << "-ik_y keeps the current FK x, z, and orientation; only target y is replaced.\n"
            << "Add --verbose for full debug output.\n";
}
}  // namespace

int main(int argc, char ** argv)
{
  std::cout << std::fixed << std::setprecision(6);

  bool verbose = false;
  for (int i = 1; i < argc; ++i) {
    const std::string token = argv[i];
    if (token == "-v" || token == "--verbose") {
      verbose = true;
    }
  }

  const std::string first_token = argc > 1 ? argv[1] : "";
  const bool first_token_is_mode =
    first_token == "-fk_joint" || first_token == "-ik" || first_token == "-ik_rad" ||
    first_token == "-ikq" || first_token == "-ik_y" || first_token == "-ikq_y" ||
    first_token == "-ikq_y_neg2" ||
    first_token == "-v" || first_token == "--verbose";

  if (argc == 8 && !first_token_is_mode) {
    Vector7d q_deg = Vector7d::Zero();
    Vector7d q_rad = Vector7d::Zero();
    for (int i = 0; i < 7; ++i) {
      q_deg(i) = std::stod(argv[i + 1]);
      q_rad(i) = deg_to_rad(q_deg(i));
    }
    print_fk_seed_block(q_deg, q_rad, 1, verbose);
    return 0;
  }

  if (argc < 2) {
    print_usage(argv[0]);
    return 1;
  }

  std::size_t block_index = 1;
  Vector7d last_fk_q_rad = Vector7d::Zero();
  bool have_fk_seed = false;

  for (int i = 1; i < argc; ) {
    const std::string token = argv[i];
    if (token == "-fk_joint") {
      if (i + 7 >= argc) {
        print_usage(argv[0]);
        return 1;
      }
      Vector7d q_deg = Vector7d::Zero();
      Vector7d q_rad = Vector7d::Zero();
      for (int j = 0; j < 7; ++j) {
        q_deg(j) = std::stod(argv[i + 1 + j]);
        q_rad(j) = deg_to_rad(q_deg(j));
      }
      print_fk_seed_block(q_deg, q_rad, block_index++, verbose);
      last_fk_q_rad = q_rad;
      have_fk_seed = true;
      i += 8;
      continue;
    }

    if (token == "-ik" || token == "-ik_rad") {
      if (i + 6 >= argc) {
        print_usage(argv[0]);
        return 1;
      }
      Vector7d q_seed = have_fk_seed ? last_fk_q_rad : Vector7d::Zero();
      if (!have_fk_seed) {
        std::cout << "[info] No prior -fk_joint seed; using zero q_prev for IK.\n";
      }
      std::array<double, 6> pose_left{};
      for (int j = 0; j < 6; ++j) {
        pose_left[j] = std::stod(argv[i + 1 + j]);
      }
      if (token == "-ik") {
        std::cout << "[input] -ik RPY unit: degrees; converting to radians for the solver.\n";
        for (int j = 3; j < 6; ++j) {
          pose_left[j] = deg_to_rad(pose_left[j]);
        }
      }
      print_ik_block(pose_left, q_seed, block_index++, verbose);
      i += 7;
      continue;
    }

    if (token == "-ikq") {
      if (i + 7 >= argc) {
        print_usage(argv[0]);
        return 1;
      }
      Vector7d q_seed = have_fk_seed ? last_fk_q_rad : Vector7d::Zero();
      if (!have_fk_seed) {
        std::cout << "[info] No prior -fk_joint seed; using zero q_prev for IK.\n";
      }
      std::array<double, 3> pos_mm{};
      for (int j = 0; j < 3; ++j) {
        pos_mm[j] = std::stod(argv[i + 1 + j]);
      }
      const double qw = std::stod(argv[i + 4]);
      const double qx = std::stod(argv[i + 5]);
      const double qy = std::stod(argv[i + 6]);
      const double qz = std::stod(argv[i + 7]);
      print_ikq_block(pos_mm, Eigen::Quaterniond(qw, qx, qy, qz), q_seed, block_index++, verbose);
      i += 8;
      continue;
    }

    if (token == "-ik_y") {
      if (i + 1 >= argc) {
        print_usage(argv[0]);
        return 1;
      }
      if (!have_fk_seed) {
        std::cerr << "-ik_y requires -fk_joint first so x, z, and orientation can be copied from current FK.\n";
        return 1;
      }
      const double target_y_mm = std::stod(argv[i + 1]);
      const Eigen::Matrix4d current_tool = ::vfa7_fk_tool(last_fk_q_rad);
      const std::array<double, 3> pos_mm = {
        current_tool(0, 3), target_y_mm, current_tool(2, 3)};
      const Eigen::Quaterniond quat(current_tool.block<3, 3>(0, 0));
      std::cout << "[input] -ik_y keeps current FK x, z, and orientation; replacing only y with "
                << target_y_mm << " mm.\n";
      print_ikq_block(pos_mm, quat, last_fk_q_rad, block_index++, verbose);
      i += 2;
      continue;
    }

    if (token == "-ikq_y") {
      if (i + 5 >= argc) {
        print_usage(argv[0]);
        return 1;
      }
      Vector7d q_seed = have_fk_seed ? last_fk_q_rad : Vector7d::Zero();
      const double y_mm = std::stod(argv[i + 1]);
      const double qw = std::stod(argv[i + 2]);
      const double qx = std::stod(argv[i + 3]);
      const double qy = std::stod(argv[i + 4]);
      const double qz = std::stod(argv[i + 5]);
      print_ikq_y_search_block(
        y_mm, Eigen::Quaterniond(qw, qx, qy, qz), q_seed, have_fk_seed, false,
        block_index++, verbose);
      i += 6;
      continue;
    }

    if (token == "-ikq_y_neg2") {
      if (i + 5 >= argc) {
        print_usage(argv[0]);
        return 1;
      }
      Vector7d q_seed = have_fk_seed ? last_fk_q_rad : Vector7d::Zero();
      const double y_mm = std::stod(argv[i + 1]);
      const double qw = std::stod(argv[i + 2]);
      const double qx = std::stod(argv[i + 3]);
      const double qy = std::stod(argv[i + 4]);
      const double qz = std::stod(argv[i + 5]);
      print_ikq_y_search_block(
        y_mm, Eigen::Quaterniond(qw, qx, qy, qz), q_seed, have_fk_seed, true,
        block_index++, verbose);
      i += 6;
      continue;
    }

    if (token == "-v" || token == "--verbose") {
      ++i;
      continue;
    }

    std::cerr << "Unknown token: " << token << "\n";
    print_usage(argv[0]);
    return 1;
  }

  return 0;
}
