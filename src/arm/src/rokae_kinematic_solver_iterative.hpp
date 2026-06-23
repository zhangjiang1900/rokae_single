// Copyright 2026 Ronggang Shen shenronggang@openloong.net
//
// 迭代法（数值微分逆解）IK 求解器 —— 移植自 third/mink 的 differential IK。
//
// 设计原则：
//   1. 与几何法 rokae_kinematic_solver.hpp/.cpp 完全分离，不共用任何符号，
//      统一使用前缀 vfa7_iter_，避免与几何法的 vfa7_* 冲突。
//   2. 复用几何法里【已被验证绝对正确】的正运动学（vfa7_fk_virtual / vfa7_fk_tool）
//      作为同一套运动学模型 —— 这样迭代法与几何法在数学上指向同一台机械臂，
//      逆解结果天然可以互相验证（FK(IK_iter(T)) == T，且与 IK_geom 收敛到同一支）。
//   3. 沿用几何法清晰的“工具坐标系 / 虚拟末端坐标系”分层：
//        - vfa7_iter_ik_virtual : 目标为虚拟末端位姿 T07
//        - vfa7_iter_ik_tool    : 目标为工具末端位姿（内部转换到虚拟末端）
//      与几何法 vfa7_ik_virtual / vfa7_ik_tool 一一对应。
//
// mink 算法核心（单个 FrameTask 的 differential IK）：
//   error e = log_SE3( T_cur^{-1} * T_target )            （body twist，平移在前）
//   J_task  = -ljacinv_SE3(e) * J_body                    （任务雅可比 = de/dq）
//   解阻尼最小二乘   dq = (JᵀC²J + (μ+λ)I)^{-1} (-gain·JᵀC²e)
//   积分             q  <- q + dq                          （dt 在 v=dq/dt 与 q+=v·dt 中抵消）
//   反复迭代直到位姿误差收敛。

#pragma once

// 复用几何法的类型（Vector7d / Vector6d / VFA7Geom）、关节限位、FK 与若干工具函数。
#include "rokae_kinematic_solver.hpp"

#include <Eigen/Dense>
#include <string>

/// 迭代法作用的末端坐标系类型。
enum class VFA7IterFrame
{
  kVirtual,  ///< 虚拟末端（不含工具偏置），对应 vfa7_fk_virtual。
  kTool      ///< 工具末端（含工具偏置），对应 vfa7_fk_tool。
};

/// 迭代法求解配置 —— 字段语义对齐 mink 的 solve_ik / FrameTask 参数。
struct VFA7IterConfig
{
  // ---- FrameTask 权重（与 mink FrameTask.position_cost / orientation_cost 对应）----
  double position_cost = 1.0;       ///< 位置任务权重。
  double orientation_cost = 1.0;    ///< 姿态任务权重。

  // ---- mink solve_ik / Task 数值参数 ----
  double gain = 1.0;                ///< 任务增益 alpha ∈ [0,1]（1.0 = dead-beat）。
  double lm_damping = 1e-3;         ///< Levenberg-Marquardt 阻尼系数（误差大时才显著）。
  double damping = 1e-12;           ///< build_ik 的全局阻尼（保证 H 正定）。

  // ---- 迭代控制 ----
  int max_iterations = 100;         ///< 最大迭代次数。
  double fd_step = 1e-6;            ///< body 雅可比有限差分步长（rad）。

  // ---- 收敛判据（单位与几何法一致：位置 mm，姿态 rad）----
  double pos_tol = 1e-4;            ///< 位置收敛阈值（mm）。
  double rot_tol = 1e-5;            ///< 姿态收敛阈值（rad）。

  // ---- 边界处理 ----
  bool clamp_to_limits = true;      ///< 每步是否把关节裁剪到 VFA7Geom 的关节限位。

  // mink 模型以“米”为单位，几何法 FK 以“毫米”为单位。
  // 在 SE3 李代数运算前把平移从 mm 换算到 m，使 position_cost/orientation_cost
  // 的相对权重与 mink 行为一致；输出关节角（rad）不受影响。
  double length_scale_mm_to_m = 1e-3;
};

/// 迭代法逆解结果（字段风格对齐几何法 VFA7IKSolution）。
struct VFA7IterIKSolution
{
  Vector7d q_end = Vector7d::Zero();   ///< 求得的关节角（用户/驱动坐标，rad）。
  bool ik_success = false;             ///< 是否在容差内收敛。
  int iterations = 0;                  ///< 实际迭代步数。
  double pos_err = 0.0;                ///< 终止时位置误差（mm）。
  double rot_err = 0.0;                ///< 终止时姿态误差（rad）。
  std::string err_msg;                 ///< 诊断信息。
  std::string solve_source = "mink-iterative";  ///< 求解来源标记。
};

// ============================ SE3 / SO3 李代数（mink 端口）============================

/// 反对称矩阵 [w]_x。
Eigen::Matrix3d vfa7_iter_skew(const Eigen::Vector3d & w);

/// SO3 对数映射：旋转矩阵 -> 轴角向量 omega（角度落在 [0, pi]）。
Eigen::Vector3d vfa7_iter_so3_log(const Eigen::Matrix3d & r);

/// SE3 对数映射：齐次矩阵（平移单位为米）-> 6 维 twist（平移在前，旋转在后）。
Vector6d vfa7_iter_se3_log(const Eigen::Matrix4d & t_m);

/// SO3 左雅可比逆 Jl^{-1}(omega)。
Eigen::Matrix3d vfa7_iter_so3_ljacinv(const Eigen::Vector3d & w);

/// SE3 左雅可比平移耦合块 Q（mink 中的 _getQ，输入 6 维 twist）。
Eigen::Matrix3d vfa7_iter_getQ(const Vector6d & c);

/// SE3 左雅可比逆 Jl^{-1}(tangent)，6x6。
Eigen::Matrix<double, 6, 6> vfa7_iter_se3_ljacinv(const Vector6d & tangent);

// ============================ 正运动学（复用几何法）============================

/// 统一 FK 入口：根据末端类型 / 左右臂返回末端位姿（平移单位 mm，含安装角）。
Eigen::Matrix4d vfa7_iter_fk(const Vector7d & q, bool right_arm, VFA7IterFrame frame);

// ============================ 微分逆解核心 ============================

/// 指定末端的 body 雅可比（局部坐标系 twist，平移单位为米），有限差分计算，6x7。
Eigen::Matrix<double, 6, 7> vfa7_iter_body_jacobian(
  const Vector7d & q, bool right_arm, VFA7IterFrame frame, const VFA7IterConfig & cfg);

/// 单步微分逆解（对齐 mink solve_ik）：给定目标位姿，返回这一步的关节增量 dq。
Vector7d vfa7_iter_solve_ik_step(
  const Eigen::Matrix4d & target, const Vector7d & q,
  bool right_arm, VFA7IterFrame frame, const VFA7IterConfig & cfg);

/// 迭代逆解主流程：反复 solve_ik + 积分，直到位姿误差收敛。
VFA7IterIKSolution vfa7_iter_ik(
  const Eigen::Matrix4d & target, const Vector7d & q_prev,
  bool right_arm, VFA7IterFrame frame, const VFA7IterConfig & cfg = {});

// ============================ 对外 API（对齐几何法 vfa7_ik_*）============================

/// 虚拟末端迭代逆解（右臂可选，默认左臂）。
VFA7IterIKSolution vfa7_iter_ik_virtual(
  const Eigen::Matrix4d & t07, const Vector7d & q_prev,
  bool right_arm = false, const VFA7IterConfig & cfg = {});

/// 工具末端迭代逆解（内部用几何法的 tool<->virtual 关系不需要，直接对工具 FK 迭代）。
VFA7IterIKSolution vfa7_iter_ik_tool(
  const Eigen::Matrix4d & t_tool, const Vector7d & q_prev,
  bool right_arm = false, const VFA7IterConfig & cfg = {});
