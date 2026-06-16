/*
 * Copyright (c) WheelLoong - All Rights Reserved
 *
 * 一阶低通滤波 + 运动学约束规划器
 * 用于对 IK 输出的关节角度指令进行平滑滤波，同时保证速度、加速度、加加速度限制。
 * 适用场景：人形机器人双臂关节指令的后处理，抑制抖动，实现柔顺运动。
 */

#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

class ArmVelPlanner
{
public:
  // ArmVelPlanner(
  //   max_velocity, max_acceleration, max_jerk, time_constant, period)
  ArmVelPlanner(
    float max_velocity = 1.2f, float max_acceleration = 6.0f, float max_jerk = 200.0f,
    float time_constant = 0.03f, float period = 0.001f)
  : max_velocity_(sanitizePositive(max_velocity, 1.2f)),
    max_acceleration_(sanitizePositive(max_acceleration, 6.0f)),
    max_jerk_(sanitizePositive(max_jerk, 200.0f)),
    tau_(sanitizePositive(time_constant, 0.03f)),
    period_(sanitizePositive(period, 0.001f)),
    kMinStopVelocity_(std::max(max_velocity_ * 0.02f, 1e-3f))
  {
  }

  void configure(
    float max_velocity, float max_acceleration, float max_jerk, float time_constant, float period)
  {
    max_velocity_ = sanitizePositive(max_velocity, 1.2f);
    max_acceleration_ = sanitizePositive(max_acceleration, 6.0f);
    max_jerk_ = sanitizePositive(max_jerk, 200.0f);
    tau_ = sanitizePositive(time_constant, 0.03f);
    period_ = sanitizePositive(period, 0.001f);
    kMinStopVelocity_ = std::max(max_velocity_ * 0.02f, 1e-3f);
    vel_ = std::clamp(vel_, -max_velocity_, max_velocity_);
    acc_ = std::clamp(acc_, -max_acceleration_, max_acceleration_);
  }

  /**
     * @brief 重置规划器内部状态
     * @param current 当前位置值（rad）
     */
  void reset(float current)
  {
    pos_ = std::isfinite(current) ? current : 0.0f;
    vel_ = 0.0f;
    acc_ = 0.0f;
    initialized_ = true;
  }

  /**
     * @brief 更新规划器：输入期望关节角，输出平滑后的关节角
     * @param target  当前周期 IK 解算出的关节角指令 (rad)
     * @param current 当前实际关节角（此版本中未使用，保留用于未来扩展）
     * @return 平滑后的关节角 (rad)
     */
  float update(float target, float current = std::numeric_limits<float>::quiet_NaN())
  {
    if (!initialized_) {
      reset(std::isfinite(current) ? current : target);
    }

    // 无效目标直接返回当前位置
    if (!std::isfinite(target)) {
      return pos_;
    }

    // 计算误差
    const float err = target - pos_;

    // ========== 1. 终点吸附：极小误差 + 速度极低 => 直接到达 ==========
    if (shouldSnapToTarget(err)) {
      pos_ = target;
      vel_ = 0.0f;
      acc_ = 0.0f;
      return pos_;
    }

    // ========== 2. 一阶低通滤波产生期望速度 ==========
    // 公式： desired_velocity = (target - pos) / tau
    // 相当于一个纯比例控制，但比例系数 = 1/tau，避免了传统 P 控制的无谓超调。
    float desired_velocity = err / tau_;

    // 速度限幅
    desired_velocity = std::clamp(desired_velocity, -max_velocity_, max_velocity_);

    // ========== 3. 制动速度限制：保证能在剩余距离内停下 ==========
    // 以最大减速度能够安全停车所需的最大速度
    const float braking_speed = std::sqrt(std::max(0.0f, 2.0f * max_acceleration_ * std::abs(err)));
    desired_velocity =
      std::copysign(std::min(std::abs(desired_velocity), braking_speed), desired_velocity);

    // ========== 4. 期望加速度（速度误差驱动） ==========
    float desired_acceleration = (desired_velocity - vel_) / period_;
    desired_acceleration = std::clamp(desired_acceleration, -max_acceleration_, max_acceleration_);

    // ========== 5. 加加速度（jerk）限制 ==========
    const float max_acc_step = max_jerk_ * period_;
    acc_ += std::clamp(desired_acceleration - acc_, -max_acc_step, max_acc_step);
    acc_ = std::clamp(acc_, -max_acceleration_, max_acceleration_);

    // ========== 6. 积分得到速度和位置 ==========
    vel_ += acc_ * period_;
    vel_ = std::clamp(vel_, -max_velocity_, max_velocity_);
    pos_ += vel_ * period_;

    // ========== 7. 过冲与终点吸附保护 ==========
    const float remain = target - pos_;
    if ((err > 0.0f && remain <= 0.0f) || (err < 0.0f && remain >= 0.0f)) {
      pos_ = target;
      vel_ = 0.0f;
      acc_ = 0.0f;
      return pos_;
    }

    const float stop_distance = std::abs(vel_) * std::abs(vel_) / (2.0f * max_acceleration_);
    if (std::abs(remain) <= stop_distance && std::abs(vel_) <= kMinStopVelocity_) {
      pos_ = target;
      vel_ = 0.0f;
      acc_ = 0.0f;
    }

    return pos_;
  }

  // 状态查询接口
  float getPosition() const {return pos_;}
  float getVelocity() const {return vel_;}
  float getAcceleration() const {return acc_;}

private:
  /**
     * @brief 判断是否可以直接吸附到目标
     *        条件：位置误差极小 + 速度极小 + 加速度极小
     */
  bool shouldSnapToTarget(float err) const
  {
    return std::abs(err) <= kPositionTolerance_ && std::abs(vel_) <= kVelocityTolerance_ &&
           std::abs(acc_) <= kAccelerationTolerance_;
  }

  /**
     * @brief 确保参数为正的有效值，否则使用后备值
     */
  static float sanitizePositive(float value, float fallback)
  {
    return (std::isfinite(value) && value > 0.0f) ? value : fallback;
  }

  // 运动学约束参数
  float max_velocity_;
  float max_acceleration_;
  float max_jerk_;
  float tau_;               // 一阶低通时间常数 (s)
  float period_;            // 控制周期 (s)
  float kMinStopVelocity_;  // 最小停止速度阈值

  // 状态变量
  float pos_{0.0f};
  float vel_{0.0f};
  float acc_{0.0f};
  bool initialized_{false};

  static constexpr float kPositionTolerance_ = 1e-4f;
  static constexpr float kVelocityTolerance_ = 2e-3f;
  static constexpr float kAccelerationTolerance_ = 1e-2f;
};
