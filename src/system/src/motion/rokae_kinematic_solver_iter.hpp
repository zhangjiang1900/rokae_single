// Copyright 2026 Ronggang Shen shenronggang@openloong.net
//
// 迭代法（数值微分）IK —— 与几何法 rokae_kinematic_solver 完全 drop-in 兼容。
// 算法移植自 third/mink 的 differential IK（单 FrameTask）：
//   error e = log_SE3( T_cur^{-1} * T_target )
//   J_task  = -ljacinv_SE3(e) * J_body
//   dq = (JᵀC²J + (μ+λ)I)^{-1} (-gain·JᵀC²e) ；  q <- q + dq ；反复迭代收敛。
//
// 设计要点（满足“注释 #include 即切换算法”的需求）：
//   * 复用几何法【已验证正确】的 FK（vfa7_fk_tool / vfa7_fk_virtual）与全部公共类型/工具函数，
//     因此 mount 角度、工具坐标系、左右臂等行为与几何法完全一致（mount 隐式正确处理）。
//   * 迭代法实现使用独立符号名 vfa7_iter_ik_*，与几何法 vfa7_ik_* 不冲突，
//     两套 .cpp 可同时编入二进制（无重复符号、无 FK 重复代码）。
//   * 头文件末尾用宏把 vfa7_ik_tool / vfa7_ik_virtual 重定向到迭代法实现，
//     上层 qwheel_motion.cpp 的调用名零改动即切到迭代法。
//
// 用法：在 qwheel_motion.h 里二选一 ——
//   #include "rokae_kinematic_solver.hpp"        // 几何法
//   #include "rokae_kinematic_solver_iter.hpp"   // 迭代法（本文件）

#pragma once

// 复用几何法的类型（VFA7IKSolution / VFA7Geom / Vector7d / Vector6d）、关节限位、FK 与工具函数。
#include "rokae_kinematic_solver.hpp"

#include <Eigen/Dense>

/// 迭代法工具末端逆解（drop-in，返回与几何法相同的 VFA7IKSolution）。
VFA7IKSolution vfa7_iter_ik_tool(
  const Eigen::Matrix4d & t_tool, const Vector7d & q_prev, bool right_arm = false);

/// 迭代法虚拟末端逆解（drop-in）。
VFA7IKSolution vfa7_iter_ik_virtual(
  const Eigen::Matrix4d & t07, const Vector7d & q_prev, bool right_arm = false);

// ---- 关键：把几何法调用名重定向到迭代法实现，使上层调用零改动 ----
// 注意：几何法 .cpp（rokae_kinematic_solver.cpp）不包含本头文件，故其内部仍定义
// 真实的 vfa7_ik_* 符号；本宏只影响【包含了本头文件】的翻译单元里的调用点。
#define vfa7_ik_tool vfa7_iter_ik_tool
#define vfa7_ik_virtual vfa7_iter_ik_virtual
