// Copyright 2026 Ronggang Shen shenronggang@openloong.net

#pragma once

#include <Eigen/Dense>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

using Vector7d = Eigen::Matrix<double, 7, 1>;
using Vector6d = Eigen::Matrix<double, 6, 1>;

struct VFA7IKSolution
{
  Vector7d q_end = Vector7d::Zero();
  std::vector<Vector7d> q_all;
  bool ik_success = false;
  std::string err_msg;
  std::string solve_source;
  std::string solve_stage;
};

struct VFA7Geom
{
  // All dimensions are in mm to match the legacy robot_kinematic solver.
  double d1 = 174.5;
  double d3 = 314.0;
  double d5 = 272.0;
  double a4 = 10;
  double a5 = -10;

  double tool_z = 97.0;

  double pos_tol = 1e-4;
  double rot_tol = 1e-4;
  double unique_tol = 1e-8;
  double shoulder_sing_thresh = 1e-4;
  double elbow_sing_thresh = 1e-4;
  double wrist_sing_thresh = 1e-4;

  // 分支迟滞(hysteresis):只抑制"相邻帧在两支解之间来回横跳"(抖动的本质),不惩罚分支本身、
  // 也不阻碍单支内部的正常运动(这点与上次失败的半径惩罚相反)。做法:记住上一帧选中的解,本帧默认
  // 延续"最接近上一帧选择的那支",仅当另一支在 joint_distance 上好出 margin 以上才真正切换。
  bool   branch_hysteresis_enabled = true;   // 关掉即回到纯 joint_distance 选择
  double branch_hysteresis_margin = 0.5;     // rad^2(joint_distance 为平方范数);大=更粘,小=更易切换

  // Numerical fallback tuning for teleoperation.
  int fallback_max_iterations = 24;
  double fallback_lambda = 5e-3;
  double fallback_step_scale = 0.5;
  double fallback_fd_step = 1e-6;
  double fallback_accept_pos_tol = 1e-3;
  double fallback_accept_rot_tol = 1e-3;
  double fallback_pos_weight = 1.0;
  double fallback_rot_weight = 0.20;
  Vector7d fallback_max_joint_step =
    (Vector7d() << 0.08, 0.06, 0.08, 0.06, 0.10, 0.05, 0.05).finished();

  // Vector7d joint_min =
  //   (Vector7d() << -6.2831, -1.8325, -6.2831, -2.3561, -6.2831, -1.0471, -1.5707).finished(); 
  //   //[-360.00, -105.00, -360.00, -135.00, -360.00, -60.00, -90.00]

  // Vector7d joint_max =
  //   (Vector7d() << 6.2831, 1.8325, 6.2831, 1.0471, 6.2831, 1.0471, 1.5707).finished();
  //   //[ 360.00,  105.00,  360.00,   60.00,  360.00,  60.00,  90.00]
  Vector7d joint_min =
      (Vector7d() << -3.1067, -2.0944, -3.1067, -1.0472, -3.1067, -0.9599, -0.9599).finished();
  // [-178.00, -120.00, -178.00, -60.00, -178.00, -55.00, -55.00]

  Vector7d joint_max =
      (Vector7d() <<  3.1067,  2.0944,  3.1067,  2.5307,  3.1067,  0.9599,  0.9599).finished();
  // [ 178.00,  120.00,  178.00, 145.00,  178.00,  55.00,  55.00]

  
};

struct VFA7WristSolutions
{
  bool is_sing = false;
  double psi = NAN;
  double th6_sing = NAN;
  std::vector<Eigen::Vector3d> sols;
};

struct VFA7ArmMountRPYDeg
{
  double rx = 0.0;
  double ry = 0.0;
  double rz = 0.0;
};

/// 获取 VFA7 几何参数与求解阈值配置（单位 mm / rad）。
VFA7Geom get_vfa7_geom();

/// 开关安装角补偿（关闭时与历史行为一致）。
void vfa7_set_mount_enabled(bool enabled);
/// 查询当前是否启用安装角补偿。
bool vfa7_is_mount_enabled();
/// 设置某一侧机械臂安装角（RPY，单位度）。
void vfa7_set_mount_rpy_deg(bool right_arm, double rx_deg, double ry_deg, double rz_deg);
/// 读取某一侧机械臂安装角（RPY，单位度）。
VFA7ArmMountRPYDeg vfa7_get_mount_rpy_deg(bool right_arm);
/// 设置已知安装角：左臂(90,0,180)，右臂(90,0,0)。
void vfa7_set_known_mount_rpy_deg();

/// 将标量角度规范到 [-pi, pi]。
double vfa7_wrap_to_pi(double a);
/// 将三维向量内各角度规范到 [-pi, pi]。
Eigen::Vector3d vfa7_wrap_to_pi(const Eigen::Vector3d & v);
/// 将 7 维关节角向量规范到 [-pi, pi]。
Vector7d vfa7_wrap_to_pi(const Vector7d & v);
/// 计算两个旋转矩阵之间的角度误差（rad）。
double vfa7_rotation_error(const Eigen::Matrix3d & ra, const Eigen::Matrix3d & rb);
/// 计算关节空间距离（平方范数，含角度 wrap）。
double vfa7_joint_distance(const Vector7d & q, const Vector7d & q_prev);
/// 计算关节总位移距离（各轴绝对差累加，含角度 wrap）。
double vfa7_joint_movement_distance(const Vector7d & q, const Vector7d & q_prev);
/// 按当前关节将目标关节做连续展开，减少 2pi 跳变。
void vfa7_vector_unwrapping(Vector7d & q_end, const Vector7d & q_now);
/// 将关节角限制在机械臂关节上下限内。
void vfa7_clamp_joint_limits(Vector7d & q, const VFA7Geom & geom);

/// 绕 Z 轴旋转矩阵。
Eigen::Matrix3d vfa7_rotz(double th);
/// 绕 X 轴旋转矩阵。
Eigen::Matrix3d vfa7_rotx(double th);
/// 绕 Y 轴旋转矩阵。
Eigen::Matrix3d vfa7_roty(double th);
/// 快速构造 DH 中的 Rz(theta)*Rx(alpha) 旋转矩阵。
Eigen::Matrix3d vfa7_rotz_rotx_fast(double theta, int alpha_code);

/// 左臂虚拟末端 FK（不含工具）。
Eigen::Matrix4d vfa7_fk_virtual(const Vector7d & q);
/// 左臂虚拟末端 FK（数组重载，不含工具）。
Eigen::Matrix4d vfa7_fk_virtual(const double q[7]);
/// 左臂工具末端 FK（含工具偏置）。
Eigen::Matrix4d vfa7_fk_tool(const Vector7d & q);
/// 指定左右臂的虚拟末端 FK（可叠加安装角）。
Eigen::Matrix4d vfa7_fk_virtual(const Vector7d & q, bool right_arm);
/// 指定左右臂的工具末端 FK（可叠加安装角）。
Eigen::Matrix4d vfa7_fk_tool(const Vector7d & q, bool right_arm);
/// 虚拟末端到工具末端的固定变换。
Eigen::Matrix4d vfa7_virtual_to_tool();
/// 工具末端到虚拟末端的固定变换。
Eigen::Matrix4d vfa7_tool_to_virtual();

/// 快速计算 R03 与 p03（肩-肘段）。
std::pair<Eigen::Matrix3d, Eigen::Vector3d> vfa7_R03_p03_fast(
  double th1, double th2, double th3,
  const VFA7Geom & geom);
/// 根据当前关节估计肘圆参数角 phi。
double vfa7_compute_arm_angle_from_q(const Vector7d & q);
/// 求解肩部两组解析分支。
std::vector<Eigen::Vector3d> vfa7_solve_shoulder_two_branches(const Eigen::Matrix3d & r03_des);
/// 从期望 R03 计算肩部奇异投影角 psi。
double vfa7_compute_shoulder_psi_from_R03(const Eigen::Matrix3d & r03_des, int c2_sign);
/// 肩部奇异时按上一帧关节做连续投影。
Eigen::Vector3d vfa7_shoulder_project_from_prev(
  double psi_sh, int c2_sign,
  const Eigen::Vector3d & q_prev_sh,
  double th2_fixed);
/// 求解腕部全部分支（含奇异判断）。
VFA7WristSolutions vfa7_solve_wrist_all(const Eigen::Matrix3d & r47, double sing_thresh);
/// 腕部奇异时按上一帧关节做连续投影。
Eigen::Vector3d vfa7_wrist_project_from_prev(
  double psi, double th6_sing,
  const Eigen::Vector3d & q_prev_wrist);

/// 连续解析 IK 主流程（输入虚拟末端位姿与 phi）。
VFA7IKSolution vfa7_ik_virtual_analytic_continuous(
  const Eigen::Matrix4d & t07, double phi,
  const Vector7d & q_prev);
/// 左臂虚拟末端 IK（含奇异/数值 fallback）。
VFA7IKSolution vfa7_ik_virtual(const Eigen::Matrix4d & t07, const Vector7d & q_prev);
/// 左臂工具末端 IK（内部转换到虚拟末端）。
VFA7IKSolution vfa7_ik_tool(const Eigen::Matrix4d & t_tool, const Vector7d & q_prev);
/// 指定左右臂虚拟末端 IK（可叠加安装角补偿）。
VFA7IKSolution vfa7_ik_virtual(
  const Eigen::Matrix4d & t07, const Vector7d & q_prev,
  bool right_arm);
/// 指定左右臂工具末端 IK（可叠加安装角补偿）。
VFA7IKSolution vfa7_ik_tool(
  const Eigen::Matrix4d & t_tool, const Vector7d & q_prev,
  bool right_arm);
