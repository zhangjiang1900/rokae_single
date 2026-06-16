/*
* Copyright (c) WheelLoong - All Rights Reserved
*/

#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

class JointSmoothingFilter
{
private:
  float max_vel_;
  float max_acc_;
  float max_jerk_;
  float dt_;
  float pos_gain_;
  float vel_time_constant_;
  float feedback_gain_;

  float pos_{0.0f};
  float vel_{0.0f};
  float acc_{0.0f};
  bool initialized_{false};

  // 放宽静止阈值，避免频繁启停卡顿
  static constexpr float MIN_DT = 1e-6f;
  static constexpr float EPS_POS = 3e-3f;
  static constexpr float EPS_VEL = 1e-3f;
  static constexpr float EPS_ACC = 1e-3f;

public:
  explicit JointSmoothingFilter(
    float max_vel = 1.57f, float max_acc = 6.98f, float max_jerk = 349.0f, float dt = 0.001f,
    float pos_gain = 20.0f, float vel_time_constant = 0.02f, float feedback_gain = 0.0f)
  : max_vel_(sanitize_limit(max_vel)),
    max_acc_(sanitize_limit(max_acc)),
    max_jerk_(sanitize_limit(max_jerk)),
    dt_(std::max(dt, MIN_DT)),
    pos_gain_(std::max(pos_gain, 0.0f)),
    vel_time_constant_(std::max(vel_time_constant, dt_)),
    feedback_gain_(std::clamp(feedback_gain, 0.0f, 1.0f))
  {
  }

  void init(float current)
  {
    pos_ = std::isfinite(current) ? current : 0.0f;
    vel_ = 0.0f;
    acc_ = 0.0f;
    initialized_ = true;
  }

  float update(float target) {return update(target, std::numeric_limits<float>::quiet_NaN());}

  float update(float target, float current)
  {
    if (!initialized_) {
      init(std::isfinite(current) ? current : target);
    }

    if (!std::isfinite(target)) {
      return pos_;
    }

    // 反馈融合
    if (std::isfinite(current) && feedback_gain_ > 0.0f) {
      pos_ += feedback_gain_ * (current - pos_);
    }

    float err = target - pos_;

    // 静止区域：只保持不动，不强行跳变 → 不卡顿
    if (std::abs(err) < EPS_POS && std::abs(vel_) < EPS_VEL && std::abs(acc_) < EPS_ACC) {
      vel_ = 0.0f;
      acc_ = 0.0f;
      return pos_;
    }

    // 速度参考
    float vel_ref = pos_gain_ * err;
    if (max_vel_ > 0.0f) {
      vel_ref = std::clamp(vel_ref, -max_vel_, max_vel_);
    }

    // 计算加速度
    float acc_cmd = (vel_ref - vel_) / vel_time_constant_;

    // Jerk 限制
    if (max_jerk_ > 0.0f) {
      float max_step = max_jerk_ * dt_;
      acc_cmd = std::clamp(acc_cmd, acc_ - max_step, acc_ + max_step);
    }

    // Acc 限制
    if (max_acc_ > 0.0f) {
      acc_cmd = std::clamp(acc_cmd, -max_acc_, max_acc_);
    }

    // 速度积分
    float vel_new = vel_ + acc_cmd * dt_;
    if (max_vel_ > 0.0f) {
      vel_new = std::clamp(vel_new, -max_vel_, max_vel_);
    }

    // 位置积分
    float pos_new = pos_ + vel_new * dt_;

    // 取消过冲硬停止 → 彻底解决卡顿！
    // 原来的逻辑会突然停，造成一顿一顿
    // 现在完全平滑过渡，不跳变

    pos_ = pos_new;
    vel_ = vel_new;
    acc_ = acc_cmd;

    return pos_;
  }

  float get() const {return pos_;}
  float get_velocity() const {return vel_;}
  float get_acceleration() const {return acc_;}

private:
  static float sanitize_limit(float value)
  {
    return (std::isfinite(value) && value > 0.0f) ? value : -1.0f;
  }
};
