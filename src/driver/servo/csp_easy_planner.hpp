/*
* Copyright (c) WheelLoong - All Rights Reserved
*/

#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

class CspEasyPlanner
{
public:
  struct Config
  {
    float max_velocity = 100.0f;       // mm/s
    float max_acceleration = 6000.0f;  // mm/s^2
    float period = 0.001f;             // s
  };

  CspEasyPlanner()
  : config_(sanitize(Config {})) {}

  CspEasyPlanner(float max_velocity, float max_acceleration, float period)
  : config_(sanitize(Config {max_velocity, max_acceleration, period}))
  {
  }

  explicit CspEasyPlanner(const Config & config)
  : config_(sanitize(config)) {}

  void configure(const Config & config) {config_ = sanitize(config);}

  void reset(float current)
  {
    pos_ = std::isfinite(current) ? current : 0.0f;
    vel_ = 0.0f;
    initialized_ = true;
  }

  float update(float target, float current = std::numeric_limits<float>::quiet_NaN())
  {
    if (!initialized_) {
      reset(std::isfinite(current) ? current : target);
    }

    if (!std::isfinite(target)) {
      return pos_;
    }

    return advanceToward(target, config_.period);
  }

private:
  static Config sanitize(const Config & config)
  {
    Config sanitized = config;
    sanitized.max_velocity =
      (std::isfinite(sanitized.max_velocity) && sanitized.max_velocity > 0.0f) ?
      sanitized.max_velocity :
      100.0f;
    sanitized.max_acceleration =
      (std::isfinite(sanitized.max_acceleration) && sanitized.max_acceleration > 0.0f) ?
      sanitized.max_acceleration :
      6000.0f;
    sanitized.period =
      (std::isfinite(sanitized.period) && sanitized.period > 0.0f) ? sanitized.period : 0.002f;
    return sanitized;
  }

  float advanceToward(float target, float dt)
  {
    const float err = target - pos_;
    if (std::abs(err) <= kPositionEpsilon && std::abs(vel_) <= kVelocityEpsilon) {
      pos_ = target;
      vel_ = 0.0f;
      return pos_;
    }

    const float desired_speed = buildDesiredSpeed(err);
    const float max_delta_v = config_.max_acceleration * dt;
    vel_ += std::clamp(desired_speed - vel_, -max_delta_v, max_delta_v);

    const float step = vel_ * dt;
    if ((step > 0.0f && step >= err) || (step < 0.0f && step <= err)) {
      pos_ = target;
      vel_ = 0.0f;
      return pos_;
    }

    pos_ += step;

    const float remain = target - pos_;
    if ((err > 0.0f && remain <= 0.0f) || (err < 0.0f && remain >= 0.0f)) {
      pos_ = target;
      vel_ = 0.0f;
    }

    return pos_;
  }

  float buildDesiredSpeed(float err) const
  {
    if (std::abs(err) <= kPositionEpsilon) {
      return 0.0f;
    }

    const float stop_speed =
      std::sqrt(std::max(0.0f, 2.0f * config_.max_acceleration * std::abs(err)));
    return std::copysign(std::min(config_.max_velocity, stop_speed), err);
  }

  Config config_;
  float pos_{0.0f};
  float vel_{0.0f};
  bool initialized_{false};

  static constexpr float kPositionEpsilon = 1e-4f;
  static constexpr float kVelocityEpsilon = 1e-3f;
};
