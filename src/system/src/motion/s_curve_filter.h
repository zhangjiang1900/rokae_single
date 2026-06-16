#pragma once

#include <algorithm>
#include <array>
#include <cmath>

class LowPassFilter {
private:
    static constexpr std::array<double, 7> kDefaultVmaxDeg_ = {
        175.0, 175.0, 270.0, 270.0, 240.0, 240.0, 240.0
    };
    static constexpr std::array<double, 7> kDefaultAmaxDeg_ = {
        1300.0, 1000.0, 2500.0, 2500.0, 5000.0, 5000.0, 5000.0
    };
    static constexpr std::array<double, 7> kDefaultJmaxDeg_ = {
        13000.0, 10000.0, 20000.0, 20000.0, 40000.0, 40000.0, 40000.0
    };

    // Quintic S-curve time-scaling:
    // s(t)=10u^3-15u^4+6u^5, u=t/T
    static constexpr double kVelScale_ = 1.875;              // max |ds/du|
    static constexpr double kAccScale_ = 5.773502691896258;  // max |d2s/du2|
    static constexpr double kJerkScale_ = 60.0;              // max |d3s/du3|

    double dt_;
    double vmax_;
    double amax_;
    double jmax_;

    double start_pos_;
    double target_pos_;
    double duration_;
    double elapsed_;

    double last_output_;
    double last_velocity_;
    double last_accel_;
    double last_jerk_;

    bool is_initialized_;
    bool plan_active_;

    // Compatibility fields so this header can be swapped in
    // where three_filter.h / lowpass_filter_rokae.h are used.
    double alpha_compat_;
    double max_delta_compat_;
    double max_cur_delta_compat_;
    double kp_compat_;
    double kd_compat_;

public:
    LowPassFilter(
        double dt = 0.001,
        double kp = 100.0,
        double kd = 20.0,
        double max_v = 2.0,
        double max_a = 10.0,
        double max_j = 100.0,
        double max_e = 0.5
    )
        : dt_(dt),
          vmax_(max_v),
          amax_(max_a),
          jmax_(max_j),
          start_pos_(0.0),
          target_pos_(0.0),
          duration_(0.0),
          elapsed_(0.0),
          last_output_(0.0),
          last_velocity_(0.0),
          last_accel_(0.0),
          last_jerk_(0.0),
          is_initialized_(false),
          plan_active_(false),
          alpha_compat_(0.5),
          max_delta_compat_(0.01),
          max_cur_delta_compat_(max_e),
          kp_compat_(kp),
          kd_compat_(kd) {
        sanitize_basic_params();
    }

    void init(double current) {
        start_pos_ = current;
        target_pos_ = current;
        duration_ = 0.0;
        elapsed_ = 0.0;
        last_output_ = current;
        last_velocity_ = 0.0;
        last_accel_ = 0.0;
        last_jerk_ = 0.0;
        is_initialized_ = true;
        plan_active_ = false;
    }

    void init(double current, int joint_index) {
        set_joint_index(joint_index);
        init(current);
    }

    double update(double target, double current) {
        if (!is_initialized_) {
            init(current);
        }

        if (need_replan(target, current)) {
            plan_from(current, target);
        }

        advance_one_step();
        return last_output_;
    }

    double update(double target) {
        if (!is_initialized_) {
            init(target);
        }

        if (!plan_active_ || std::fabs(target - target_pos_) > 1e-12) {
            plan_from(last_output_, target);
        }

        advance_one_step();
        return last_output_;
    }

    double get() const { return last_output_; }
    double get_position() const { return last_output_; }
    double get_velocity() const { return last_velocity_; }
    double get_acceleration() const { return last_accel_; }
    double get_jerk() const { return last_jerk_; }

    void set_alpha(double new_alpha) {
        if (new_alpha > 0.0 && new_alpha < 1.0) {
            alpha_compat_ = new_alpha;
        }
    }

    void set_max_delta(double new_max_delta) {
        if (new_max_delta > 0.0) {
            max_delta_compat_ = new_max_delta;
        }
    }

    void set_cur_delta(double new_max_cur_delta) {
        if (new_max_cur_delta > 0.0) {
            max_cur_delta_compat_ = new_max_cur_delta;
        }
    }

    void set_dt(double new_dt) {
        if (new_dt > 0.0) {
            dt_ = new_dt;
        }
    }

    void set_joint_index(int joint_index) {
        if (joint_index < 0 || joint_index >= static_cast<int>(kDefaultVmaxDeg_.size())) {
            return;
        }
        set_dynamic_limits_deg(
            kDefaultVmaxDeg_[joint_index],
            kDefaultAmaxDeg_[joint_index],
            kDefaultJmaxDeg_[joint_index]);
    }

    void set_dynamic_limits(double vmax, double amax, double jmax) {
        if (vmax > 0.0) {
            vmax_ = vmax;
        }
        if (amax > 0.0) {
            amax_ = amax;
        }
        if (jmax > 0.0) {
            jmax_ = jmax;
        }
    }

    void set_dynamic_limits_deg(double vmax_deg, double amax_deg, double jmax_deg) {
        set_dynamic_limits(
            deg_to_rad(vmax_deg),
            deg_to_rad(amax_deg),
            deg_to_rad(jmax_deg));
    }

    static constexpr std::array<double, 7> default_vmax_deg() {
        return kDefaultVmaxDeg_;
    }

    static constexpr std::array<double, 7> default_amax_deg() {
        return kDefaultAmaxDeg_;
    }

    static constexpr std::array<double, 7> default_jmax_deg() {
        return kDefaultJmaxDeg_;
    }

private:
    static double deg_to_rad(double deg) {
        return deg * M_PI / 180.0;
    }

    void sanitize_basic_params() {
        if (dt_ <= 0.0) {
            dt_ = 0.001;
        }
        if (vmax_ <= 0.0) {
            vmax_ = deg_to_rad(175.0);
        }
        if (amax_ <= 0.0) {
            amax_ = deg_to_rad(1300.0);
        }
        if (jmax_ <= 0.0) {
            jmax_ = deg_to_rad(13000.0);
        }
        if (max_delta_compat_ <= 0.0) {
            max_delta_compat_ = 0.01;
        }
        if (max_cur_delta_compat_ <= 0.0) {
            max_cur_delta_compat_ = 1.5;
        }
    }

    bool need_replan(double target, double current) const {
        if (!plan_active_) {
            return true;
        }
        if (std::fabs(target - target_pos_) > 1e-12) {
            return true;
        }
        if (max_cur_delta_compat_ > 0.0 &&
            std::fabs(current - last_output_) > max_cur_delta_compat_) {
            return true;
        }
        return false;
    }

    void plan_from(double current, double target) {
        start_pos_ = current;
        target_pos_ = target;
        elapsed_ = 0.0;

        const double dq = target_pos_ - start_pos_;
        const double abs_dq = std::fabs(dq);

        if (abs_dq <= 1e-12) {
            duration_ = 0.0;
            plan_active_ = false;
            last_output_ = target_pos_;
            last_velocity_ = 0.0;
            last_accel_ = 0.0;
            last_jerk_ = 0.0;
            return;
        }

        const double t_v = abs_dq * kVelScale_ / vmax_;
        const double t_a = std::sqrt(abs_dq * kAccScale_ / amax_);
        const double t_j = std::cbrt(abs_dq * kJerkScale_ / jmax_);

        duration_ = std::max({t_v, t_a, t_j, dt_});
        plan_active_ = true;

        last_output_ = start_pos_;
        last_velocity_ = 0.0;
        last_accel_ = 0.0;
        last_jerk_ = 0.0;
    }

    void advance_one_step() {
        if (!plan_active_) {
            last_output_ = target_pos_;
            last_velocity_ = 0.0;
            last_accel_ = 0.0;
            last_jerk_ = 0.0;
            return;
        }

        elapsed_ = std::min(elapsed_ + dt_, duration_);
        sample_at(elapsed_);

        if (elapsed_ >= duration_ - 1e-12) {
            last_output_ = target_pos_;
            last_velocity_ = 0.0;
            last_accel_ = 0.0;
            last_jerk_ = 0.0;
            plan_active_ = false;
        }
    }

    void sample_at(double t) {
        const double tau = std::clamp(t / duration_, 0.0, 1.0);
        const double tau2 = tau * tau;
        const double tau3 = tau2 * tau;
        const double tau4 = tau3 * tau;
        const double tau5 = tau4 * tau;

        const double s = 10.0 * tau3 - 15.0 * tau4 + 6.0 * tau5;
        const double ds = 30.0 * tau2 - 60.0 * tau3 + 30.0 * tau4;
        const double dds = 60.0 * tau - 180.0 * tau2 + 120.0 * tau3;
        const double ddds = 60.0 - 360.0 * tau + 360.0 * tau2;

        const double dq = target_pos_ - start_pos_;
        const double inv_t = 1.0 / duration_;
        const double inv_t2 = inv_t * inv_t;
        const double inv_t3 = inv_t2 * inv_t;

        last_output_ = start_pos_ + dq * s;
        last_velocity_ = dq * ds * inv_t;
        last_accel_ = dq * dds * inv_t2;
        last_jerk_ = dq * ddds * inv_t3;
    }
};
