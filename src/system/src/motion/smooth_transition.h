#pragma once
#include <chrono>
#include <cmath>
#include <algorithm>
#include <iostream>
class SmoothTransition
{
private:
    // 目标参数
    double target_rad_ = 0.0;         // 最终目标弧度
    unsigned int duration_ms_ = 3000; // 过渡总时间(毫秒)

    // 起始状态
    double start_rad_ = 0.0;               // 起始弧度
    std::chrono::milliseconds start_time_; // 开始时间(毫秒)

    // 运动约束
    double max_velocity_ = 0.001;        // 最大速度(rad/ms) = rad/s ÷ 1000
    double max_acceleration_ = 0.000002; // 最大加速度(rad/ms²) = rad/s² ÷ 1e6

    // 状态变量
    double last_output_ = 0.0;            // 上一次输出的期望弧度
    double last_velocity_ = 0.0;          // 上一次速度(rad/ms)
    std::chrono::milliseconds last_time_; // 上一次计算时间(毫秒)

    // 获取当前时间(毫秒)
    std::chrono::milliseconds getCurrentTime() const
    {
        auto now = std::chrono::high_resolution_clock::now();
        return std::chrono::duration_cast<std::chrono::milliseconds>(
            now.time_since_epoch());
    }

public:
    // 构造函数
    SmoothTransition()
    {
        last_time_ = getCurrentTime();
        start_time_ = last_time_;
    }

    // 初始化过渡参数
    // current_rad: 当前弧度
    // target: 目标弧度
    // time_ms: 过渡总时间(毫秒)
    // max_vel: 最大速度(rad/s)
    // max_accel: 最大加速度(rad/s²)
    void init(double current_rad,
              double target,
              unsigned int time_ms = 3000,
              double max_vel = 0.05,
              double max_accel = 0.001)
    {
        start_rad_ = current_rad;
        target_rad_ = target;
        duration_ms_ = (time_ms > 10) ? time_ms : 10; // 最小10毫秒

        // 单位转换：rad/s → rad/ms，rad/s² → rad/ms²
        max_velocity_ = (max_vel > 0.00001) ? (max_vel / 1000.0) : 0.00001;
        max_acceleration_ = (max_accel > 1e-9) ? (max_accel / 1000000.0) : 1e-9;

        // 初始化状态
        start_time_ = getCurrentTime();
        last_output_ = current_rad;
        last_velocity_ = 0.0;
        last_time_ = start_time_;
    }

    // 计算当前期望弧度（核心方法）
    // current_rad: 电机当前实际弧度（用于反馈）
    // 返回: 平滑过渡后的期望弧度
    double getCurrentTarget(double current_rad)
    {
        auto current_time = getCurrentTime();
        unsigned long elapsed_ms = (current_time - start_time_).count();

        // 过渡完成，返回目标值
        if (abs(current_rad - target_rad_) < 0.05)
        {
            return target_rad_;
        }
        // 限制速度
        if (elapsed_ms < 8)
            elapsed_ms = 8;
        // 1. 计算理论理想位置（基于时间进度）
        double progress = static_cast<double>(elapsed_ms) / duration_ms_;
        double ideal_rad = start_rad_ + (target_rad_ - start_rad_) * progress;

        // 2. 计算时间步长（毫秒）
        unsigned long dt_ms = (current_time - last_time_).count();
        if (dt_ms == 0)
            dt_ms = 1; // 避免除零
        last_time_ = current_time;

        // 3. 计算反馈偏差（当前实际位置与上一次期望位置的差距）
        double error = current_rad - last_output_;

        // 4. 调整目标位置（结合理论值和实际偏差，避免轨迹偏离）
        double adjusted_target = ideal_rad * 0.8 + (current_rad + error) * 0.1;

        // 5. 计算速度并应用约束
        double ideal_velocity = (adjusted_target - last_output_) / dt_ms;

        // 限制加速度
        double max_vel_change = max_acceleration_ * dt_ms;
        double constrained_velocity = std::clamp(
            ideal_velocity,
            last_velocity_ - max_vel_change,
            last_velocity_ + max_vel_change);

        // 限制速度
        constrained_velocity = std::clamp(
            constrained_velocity,
            -max_velocity_,
            max_velocity_);

        // 6. 计算新的期望位置（结合当前弧度反馈）
        double new_rad = current_rad + constrained_velocity * 1;

        // // 动态反馈权重：接近目标时增加实际位置权重
        // double feedback_weight = (progress > 0.8) ? 0.3 : 0.1;
        // new_rad = new_rad * (1 - feedback_weight) + current_rad * feedback_weight;
        std::cout << " start_rad_: " << start_rad_
                  << " current_rad: " << current_rad
                  << " progress: " << progress
                  << " ,ideal_rad: " << ideal_rad
                  << " ,dt_ms: " << dt_ms
                  << " ,error: " << error
                  << " ,adjusted_target: " << adjusted_target
                  << " ,ideal_velocity: " << ideal_velocity
                  << " ,max_vel_change: " << max_vel_change
                  << " ,constrained_velocity: " << constrained_velocity // << " ,feedback_weight: " << feedback_weight
                  << " ,new_rad: " << new_rad

                  << std::endl;
        // 更新状态
        last_output_ = new_rad;
        last_velocity_ = constrained_velocity;

        return new_rad;
    }

    // 检查过渡是否完成
    bool isCompleted() const
    {
        auto current_time = getCurrentTime();
        unsigned long elapsed_ms = (current_time - start_time_).count();
        return elapsed_ms >= duration_ms_;
    }

    // 重置过渡（从当前位置重新开始）
    void reset(double current_rad)
    {
        start_rad_ = current_rad;
        start_time_ = getCurrentTime();
        last_output_ = current_rad;
        last_velocity_ = 0.0;
        last_time_ = start_time_;
    }

    // 设置新的目标弧度（不改变过渡时间）
    void setNewTarget(double new_target)
    {
        target_rad_ = new_target;
        start_rad_ = last_output_;
        start_time_ = getCurrentTime();
    }

    // 设置最大速度(rad/s)
    void setMaxVelocity(double max_vel)
    {
        if (max_vel > 0.00001)
        {
            max_velocity_ = max_vel / 1000.0; // 转换为rad/ms
        }
    }

    // 设置最大加速度(rad/s²)
    void setMaxAcceleration(double max_accel)
    {
        if (max_accel > 1e-9)
        {
            max_acceleration_ = max_accel / 1000000.0; // 转换为rad/ms²
        }
    }
};
