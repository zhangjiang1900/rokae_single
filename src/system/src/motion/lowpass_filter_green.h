#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

class LowPassFilter {
public:
    enum class Mode {
        kLegacy,
        kConstraintOnly
    };

    struct Config {
        Mode mode = Mode::kLegacy;
        double alpha = 0.5;
        double max_delta = 0.01;
        double max_cur_delta = 1.5;
        double max_vel = -1.0;
        double max_acc = -1.0;
        double max_jerk = -1.0;
        double dt = 0.008;
        double pos_gain = 18.0;
        double vel_time_constant = 0.04;
        double feedback_gain = 0.0;
    };

private:
    Mode mode_ = Mode::kLegacy;
    double alpha_ = 0.5;
    double max_delta_ = 0.01;
    double max_cur_delta_ = 1.5;
    double max_vel_ = -1.0;
    double max_acc_ = -1.0;
    double max_jerk_ = -1.0;
    double dt_ = 0.008;
    double pos_gain_ = 18.0;
    double vel_time_constant_ = 0.04;
    double feedback_gain_ = 0.0;

    double last_output_ = 0.0;
    double last_velocity_ = 0.0;
    double last_acceleration_ = 0.0;
    bool is_initialized_ = false;

public:
    LowPassFilter(double alpha = 0.5, double max_d = 0.01)
        : alpha_(sanitize_alpha(alpha)),
          max_delta_(sanitize_nonnegative(max_d, 0.01)) {}

    explicit LowPassFilter(const Config &cfg) {
        apply_config(cfg);
    }

    void apply_config(const Config &cfg) {
        mode_ = cfg.mode;
        alpha_ = sanitize_alpha(cfg.alpha);
        max_delta_ = sanitize_signed_limit(cfg.max_delta, 0.01);
        max_cur_delta_ = sanitize_signed_limit(cfg.max_cur_delta, 1.5);
        max_vel_ = sanitize_limit(cfg.max_vel);
        max_acc_ = sanitize_limit(cfg.max_acc);
        max_jerk_ = sanitize_limit(cfg.max_jerk);
        dt_ = (cfg.dt > 1e-6) ? cfg.dt : 0.008;
        pos_gain_ = (cfg.pos_gain > 0.0) ? cfg.pos_gain : 18.0;
        vel_time_constant_ = std::max(
            (cfg.vel_time_constant > 1e-4) ? cfg.vel_time_constant : 0.04,
            dt_);
        feedback_gain_ = std::clamp(
            std::isfinite(cfg.feedback_gain) ? cfg.feedback_gain : 0.0,
            0.0,
            1.0);
    }

    void init(double current) {
        last_output_ = std::isfinite(current) ? current : 0.0;
        last_velocity_ = 0.0;
        last_acceleration_ = 0.0;
        is_initialized_ = true;
    }

    double update(double target, double current) {
        if (!is_initialized_) {
            init(std::isfinite(current) ? current : target);
        }
        if (!std::isfinite(target)) {
            return last_output_;
        }

        if (mode_ == Mode::kLegacy) {
            return update_legacy(target, current);
        }
        return update_constraint(target, current);
    }

    double update(double target) {
        return update(target, std::numeric_limits<double>::quiet_NaN());
    }

    double get() const {
        return last_output_;
    }

    void set_mode(Mode mode) {
        mode_ = mode;
    }

    Mode mode() const {
        return mode_;
    }

    void set_alpha(double new_alpha) {
        alpha_ = sanitize_alpha(new_alpha);
    }

    void set_max_delta(double new_max_delta) {
        max_delta_ = sanitize_signed_limit(new_max_delta, max_delta_);
    }

    void set_cur_delta(double new_max_cur_delta) {
        max_cur_delta_ = sanitize_signed_limit(new_max_cur_delta, max_cur_delta_);
    }

    void set_max_vel(double new_max_vel) {
        max_vel_ = sanitize_limit(new_max_vel);
    }

    void set_max_acc(double new_max_acc) {
        max_acc_ = sanitize_limit(new_max_acc);
    }

    void set_max_jerk(double new_max_jerk) {
        max_jerk_ = sanitize_limit(new_max_jerk);
    }

    void set_dt(double new_dt) {
        if (new_dt > 1e-6) {
            dt_ = new_dt;
            vel_time_constant_ = std::max(vel_time_constant_, dt_);
        }
    }

    void set_pos_gain(double new_pos_gain) {
        if (new_pos_gain > 0.0) {
            pos_gain_ = new_pos_gain;
        }
    }

    void set_vel_time_constant(double new_vel_time_constant) {
        if (new_vel_time_constant > 1e-4) {
            vel_time_constant_ = std::max(new_vel_time_constant, dt_);
        }
    }

    void set_feedback_gain(double new_feedback_gain) {
        feedback_gain_ = std::clamp(
            std::isfinite(new_feedback_gain) ? new_feedback_gain : 0.0,
            0.0,
            1.0);
    }

private:
    static double sanitize_alpha(double value) {
        return (std::isfinite(value) && value > 0.0 && value < 1.0) ? value : 0.5;
    }

    static double sanitize_limit(double value) {
        return (std::isfinite(value) && value > 0.0) ? value : -1.0;
    }

    static double sanitize_nonnegative(double value, double fallback) {
        return (std::isfinite(value) && value > 0.0) ? value : fallback;
    }

    static double sanitize_signed_limit(double value, double fallback) {
        return std::isfinite(value) ? value : fallback;
    }

    double clamp_delta(double target, double reference) const {
        if (!(max_delta_ > 0.0)) {
            return target;
        }
        return reference + std::clamp(target - reference, -max_delta_, max_delta_);
    }

    double clamp_cur_delta(double target, double current) const {
        if (!(max_cur_delta_ > 0.0) || !std::isfinite(current)) {
            return target;
        }
        return current + std::clamp(target - current, -max_cur_delta_, max_cur_delta_);
    }

    double update_legacy(double target, double current) {
        const double filtered_target = alpha_ * target + (1.0 - alpha_) * last_output_;
        const double limited_output = clamp_delta(filtered_target, last_output_);
        const double limited_cur_output = clamp_cur_delta(limited_output, current);
        last_output_ = limited_cur_output;
        return last_output_;
    }

    double update_constraint(double target, double current) {
        if (std::isfinite(current) && feedback_gain_ > 0.0) {
            last_output_ += feedback_gain_ * (current - last_output_);
        }

        target = clamp_delta(target, last_output_);
        target = clamp_cur_delta(target, current);

        if (dt_ <= 1e-6 || !std::isfinite(last_output_)) {
            last_output_ = target;
            last_velocity_ = 0.0;
            last_acceleration_ = 0.0;
            return target;
        }

        const double err = target - last_output_;
        if (std::abs(err) < 1e-7 &&
            std::abs(last_velocity_) < 1e-5 &&
            std::abs(last_acceleration_) < 1e-4) {
            last_output_ = target;
            last_velocity_ = 0.0;
            last_acceleration_ = 0.0;
            return target;
        }

        double vel_ref = pos_gain_ * err;
        if (max_vel_ > 0.0) {
            vel_ref = std::clamp(vel_ref, -max_vel_, max_vel_);
        }

        double acc_cmd = (vel_ref - last_velocity_) / vel_time_constant_;
        if (max_acc_ > 0.0) {
            acc_cmd = std::clamp(acc_cmd, -max_acc_, max_acc_);
        }
        if (max_jerk_ > 0.0) {
            acc_cmd = last_acceleration_ + std::clamp(
                acc_cmd - last_acceleration_,
                -max_jerk_ * dt_,
                max_jerk_ * dt_);
        }
        if (max_acc_ > 0.0) {
            acc_cmd = std::clamp(acc_cmd, -max_acc_, max_acc_);
        }

        double vel_cmd = last_velocity_ + acc_cmd * dt_;
        if (max_vel_ > 0.0) {
            vel_cmd = std::clamp(vel_cmd, -max_vel_, max_vel_);
        }

        double output = last_output_ + vel_cmd * dt_;
        if ((target - last_output_) * (target - output) <= 0.0) {
            last_output_ = target;
            last_velocity_ = 0.0;
            last_acceleration_ = 0.0;
            return target;
        }

        last_output_ = output;
        last_velocity_ = vel_cmd;
        last_acceleration_ = acc_cmd;
        return output;
    }
};
