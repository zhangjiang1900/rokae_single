/*
* Copyright (c) WheelLoong - All Rights Reserved
* Unauthorized copying of this file, via any medium is strictly prohibited
* Proprietary and confidential
* Author: 沈荣港 Ronggang Shen <shenronggang@openloong.net>, 2026/03/31
*/

#pragma once
#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

class LowPassFilter
{
public:
  enum class Mode { kLegacy, kConstraintOnly };

  struct Config
  {
    Mode mode = Mode::kLegacy;
    float alpha = 0.5f;               // 仅 legacy 模式使用
    float max_delta = 0.01f;          // 单步位置限制（legacy），<=0 表示禁用
    float max_cur_delta = 1.5f;       // 与当前反馈差值限制，<=0 表示禁用
    float max_vel = -1.0f;            // 最大速度(rad/s), <=0 表示不限制
    float max_acc = -1.0f;            // 最大加速度(rad/s^2), <=0 表示不限制
    float max_jerk = -1.0f;           // 最大加加速度(rad/s^3), <=0 表示不限制
    float dt = 0.008f;                // 控制周期(s)
    float pos_gain = 18.0f;           // 位置误差到速度参考的比例增益（1/s）
    float vel_time_constant = 0.04f;  // 速度环时间常数（s）
    float feedback_gain = 0.0f;       // update(target,current) 时的反馈对齐强度（0~1）
  };

private:
  // 基础参数
  float max_delta_;
  float max_cur_delta_;
  float max_vel_;
  float max_acc_;
  float max_jerk_;
  float dt_;
  float pos_gain_;
  float vel_time_constant_;
  float feedback_gain_;

  // 状态量（数值稳定性优化）
  float pos_{0.0f};  // 滤波器输出位置（直接给电机）
  float vel_{0.0f};  // 输出速度
  float acc_{0.0f};  // 输出加速度
  bool initialized_{false};

  // 静态常量：数值精度阈值
  static constexpr float EPS_POS = 1e-8f;
  static constexpr float EPS_VEL = 1e-7f;
  static constexpr float EPS_ACC = 1e-6f;
  static constexpr float MIN_DT = 1e-6f;

public:
  // 构造函数：参数合法性校验强化
  explicit LowPassFilter(
    float max_delta = -1.0f, float max_cur_delta = -1.0f, float max_vel = 1.57f,
    float max_acc = 6.98f, float max_jerk = 349.0f, float dt = 0.008f, float pos_gain = 20.0f,
    float vel_time_constant = 0.01f, float feedback_gain = 0.0f)
  : max_delta_(sanitize_signed_limit(max_delta)),
    max_cur_delta_(sanitize_limit(max_cur_delta)),
    max_vel_(sanitize_limit(max_vel)),
    max_acc_(sanitize_limit(max_acc)),
    max_jerk_(sanitize_limit(max_jerk)),
    dt_(std::max(dt, MIN_DT)),
    pos_gain_(std::max(pos_gain, 0.0f)),
    vel_time_constant_(std::max(vel_time_constant, dt_)),
    feedback_gain_(std::clamp(feedback_gain, 0.0f, 1.0f))
  {
  }

  // 初始化接口
  void init(float current)
  {
    pos_ = std::isfinite(current) ? current : 0.0f;
    vel_ = 0.0f;
    acc_ = 0.0f;
    initialized_ = true;
  }

  /**
   * @brief 核心更新函数：逆解后调用，输出直接给电机
   * @param target 逆解输出目标位置
   * @param current 电机实际反馈位置
   * @return 滤波后位置（直接驱动电机）
   */
  float update(float target, float current)
  {
    // 未初始化：自动初始化
    if (!initialized_) {
      init(std::isfinite(current) ? current : target);
    }

    // 非法目标值：保持当前输出
    if (!std::isfinite(target)) {
      return pos_;
    }

    // 反馈融合：平滑跟踪实际位置（抑制漂移）
    if (std::isfinite(current) && feedback_gain_ > 0.0f) {
      pos_ += feedback_gain_ * (current - pos_);
    }

    // 软限幅：单步位置约束（legacy兼容）
    if (max_delta_ > 0.0f) {
      target = pos_ + std::clamp(target - pos_, -max_delta_, max_delta_);
    }

    // 软限幅：与反馈偏差约束
    if (max_cur_delta_ > 0.0f && std::isfinite(current)) {
      target = current + std::clamp(target - current, -max_cur_delta_, max_cur_delta_);
    }

    // 静止判断：误差极小直接锁定目标，消除微抖
    const float err = target - pos_;
    if (std::abs(err) < EPS_POS && std::abs(vel_) < EPS_VEL && std::abs(acc_) < EPS_ACC) {
      pos_ = target;
      vel_ = 0.0f;
      acc_ = 0.0f;
      return pos_;
    }

    // ====================== 机器人专用平滑运动算法 ======================
    // 1. 位置环生成期望加速度
    float acc_cmd = pos_gain_ * err;

    // 2. 速度限幅（抗积分饱和）
    if (max_vel_ > 0.0f) {
      const float max_acc_from_vel = max_vel_ / vel_time_constant_;
      acc_cmd = std::clamp(acc_cmd, -max_acc_from_vel, max_acc_from_vel);
    }

    // 3. 转换为加速度指令
    acc_cmd = (acc_cmd - vel_) / vel_time_constant_;

    // 4. 加加速度(Jerk)限幅：核心优化，实现S型曲线，运动极致平滑
    if (max_jerk_ > 0.0f) {
      const float max_jerk_step = max_jerk_ * dt_;
      acc_cmd = acc_ + std::clamp(acc_cmd - acc_, -max_jerk_step, max_jerk_step);
    }

    // 5. 加速度限幅
    if (max_acc_ > 0.0f) {
      acc_cmd = std::clamp(acc_cmd, -max_acc_, max_acc_);
    }

    // 6. 速度积分 + 限幅
    float vel_cmd = vel_ + acc_cmd * dt_;
    if (max_vel_ > 0.0f) {
      vel_cmd = std::clamp(vel_cmd, -max_vel_, max_vel_);
    }

    // 7. 位置积分
    const float pos_cmd = pos_ + vel_cmd * dt_;

    // 8. 过冲保护：到达目标后立即停止，无超调
    if ((target - pos_) * (target - pos_cmd) <= 0.0f) {
      pos_ = target;
      vel_ = 0.0f;
      acc_ = 0.0f;
      return pos_;
    }

    // 更新状态
    pos_ = pos_cmd;
    vel_ = vel_cmd;
    acc_ = acc_cmd;

    return pos_;
  }

  // 无反馈重载接口
  float update(float target) {return update(target, std::numeric_limits<float>::quiet_NaN());}

  // 获取当前输出
  float get() const {return pos_;}

  // 获取内部状态（调试用，不影响控制）
  float get_velocity() const {return vel_;}
  float get_acceleration() const {return acc_;}

private:
  // 限幅参数校验
  static float sanitize_limit(float value)
  {
    return (std::isfinite(value) && value > 0.0f) ? value : -1.0f;
  }

  // 带符号限幅参数校验
  static float sanitize_signed_limit(float value) {return std::isfinite(value) ? value : -1.0f;}
};
