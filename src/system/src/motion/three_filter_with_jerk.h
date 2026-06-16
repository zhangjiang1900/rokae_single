#pragma once

#include <array>
#include <cmath>

class LowPassFilter {
private:
    static constexpr int kDof = 7;

    static constexpr std::array<double, kDof> kDefaultVmaxDeg_ = {
        175.0, 175.0, 270.0, 270.0, 240.0, 240.0, 240.0
    };
    static constexpr std::array<double, kDof> kDefaultAmaxDeg_ = {
        1300.0, 1000.0, 2500.0, 2500.0, 5000.0, 5000.0, 5000.0
    };
    static constexpr std::array<double, kDof> kDefaultJmaxDeg_ = {
        13000.0, 10000.0, 20000.0, 20000.0, 40000.0, 40000.0, 40000.0
    };

    double x1_;
    double x2_;
    double x3_;
    bool is_initialized_;

    double dt_;
    double max_vel_;
    double max_acc_;
    double max_jerk_;
    double max_error_;

    double kp_;
    double kd_;

    double pos_eps_;
    double vel_eps_;
    double acc_eps_;

    double alpha_compat_;
    double max_delta_compat_;
    double max_cur_delta_compat_;

    int joint_index_;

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
        : x1_(0.0),
          x2_(0.0),
          x3_(0.0),
          is_initialized_(false),
          dt_(dt),
          max_vel_(max_v),
          max_acc_(max_a),
          max_jerk_(max_j),
          max_error_(max_e),
          kp_(kp),
          kd_(kd),
          pos_eps_(1e-4),
          vel_eps_(1e-3),
          acc_eps_(1e-2),
          alpha_compat_(0.5),
          max_delta_compat_(1e9),
          max_cur_delta_compat_(max_e),
          joint_index_(0) {}

    void init(double current) {
        x1_ = current;
        x2_ = 0.0;
        x3_ = 0.0;
        is_initialized_ = true;
    }

    void init(double current, int joint_index) {
        set_joint_index(joint_index);
        init(current);
    }

    double update(double target, double current) {
        if (!is_initialized_) {
            init(current);
        }

        if (dt_ <= 0.0) {
            return current;
        }

        const double dist = target - x1_;
        const double vel = x2_;
        const double acc = x3_;
        const double dist_abs = std::fabs(dist);
        const double vel_abs = std::fabs(vel);
        const double acc_abs = std::fabs(acc);

        if (near_goal(dist, vel, acc)) {
            x1_ = target;
            x2_ = 0.0;
            x3_ = 0.0;
            return x1_;
        }

        const double dir = sign_nonzero(dist);
        const double jerk_margin =
            vel_abs * dt_ +
            0.5 * acc_abs * dt_ * dt_ +
            (acc_abs * acc_abs) / std::max(2.0 * max_jerk_, 1e-9);
        const double dist_for_speed = std::max(0.0, dist_abs - jerk_margin);
        const double v_allow = std::sqrt(std::max(0.0, 2.0 * max_acc_ * dist_for_speed));
        const double v_ref = dir * std::min(max_vel_, v_allow);
        const double kv_traj = std::max(kd_, 2.0 * std::sqrt(std::max(kp_, 1e-9)));
        double a_traj = kv_traj * (v_ref - vel);
        if (vel * dist > 0.0 && vel_abs > v_allow + vel_eps_) {
            a_traj = -sign_nonzero(vel) * max_acc_;
        }
        a_traj = clamp_value(a_traj, -max_acc_, max_acc_);

        double a_stable = kp_ * dist - kd_ * vel;
        a_stable = clamp_value(a_stable, -max_acc_, max_acc_);

        const double blend = compute_blend(std::fabs(dist), std::fabs(vel));
        double a_des = blend * a_traj + (1.0 - blend) * a_stable;

        if (dist_abs < std::max(max_error_ * 0.20, pos_eps_ * 20.0)) {
            const double capture_gain = std::max(kp_ * 1.2, 1.0);
            a_des = clamp_value(
                a_des + capture_gain * dist - 0.75 * kd_ * vel,
                -max_acc_,
                max_acc_);
        }

        const double lead = x1_ - current;
        const bool near_lead_wall = std::fabs(lead) >= max_error_ * 0.92;
        if (near_lead_wall && lead * dist > 0.0) {
            const double lead_dir = sign_nonzero(lead);
            if (lead_dir > 0.0) {
                a_des = std::min(a_des, 0.0);
            } else {
                a_des = std::max(a_des, 0.0);
            }
        }

        const double j_limit = std::max(max_jerk_ * dt_, 1e-9);
        const double jerk = clamp_value(a_des - x3_, -j_limit, j_limit);
        x3_ = clamp_value(x3_ + jerk, -max_acc_, max_acc_);

        x2_ = clamp_value(x2_ + x3_ * dt_, -max_vel_, max_vel_);

        double new_pos = x1_ + x2_ * dt_;
        new_pos = clamp_step_from_previous(new_pos, x1_);
        new_pos = clamp_step_from_current(new_pos, current);

        if ((target - x1_) * (target - new_pos) <= 0.0 &&
            dist_abs < std::max(estimate_stop_distance(vel_abs, acc_abs) * 1.2, pos_eps_ * 4.0)) {
            x1_ = target;
            x2_ = 0.0;
            x3_ = 0.0;
            return x1_;
        }

        x1_ = new_pos;

        if (std::fabs(x1_ - current) >= max_error_ - 1e-9) {
            const double lead_dir = sign_nonzero(x1_ - current);
            if (x2_ * lead_dir > 0.0) {
                x2_ *= 0.80;
            }
            if (x3_ * lead_dir > 0.0) {
                x3_ *= 0.60;
            }
        }

        if (near_goal(target - x1_, x2_, x3_)) {
            x1_ = target;
            x2_ = 0.0;
            x3_ = 0.0;
        }

        return x1_;
    }

    double update(double target) {
        if (!is_initialized_) {
            init(target);
        }
        return update(target, x1_);
    }

    double get() const { return x1_; }
    double get_position() const { return x1_; }
    double get_velocity() const { return x2_; }
    double get_acceleration() const { return x3_; }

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
            max_error_ = new_max_cur_delta;
        }
    }

    void set_dt(double new_dt) {
        if (new_dt > 0.0) {
            dt_ = new_dt;
            acc_eps_ = std::max(vel_eps_ / std::max(dt_, 1e-6), 1e-3);
        }
    }

    void set_joint_index(int joint_index) {
        if (joint_index < 0 || joint_index >= kDof) {
            return;
        }
        joint_index_ = joint_index;
        set_dynamic_limits_deg(
            kDefaultVmaxDeg_[joint_index],
            kDefaultAmaxDeg_[joint_index],
            kDefaultJmaxDeg_[joint_index]);
    }

    void set_dynamic_limits(double vmax, double amax, double jmax) {
        if (vmax > 0.0) {
            max_vel_ = vmax;
        }
        if (amax > 0.0) {
            max_acc_ = amax;
        }
        if (jmax > 0.0) {
            max_jerk_ = jmax;
        }
    }

    void set_dynamic_limits_deg(double vmax_deg, double amax_deg, double jmax_deg) {
        set_dynamic_limits(
            deg_to_rad(vmax_deg),
            deg_to_rad(amax_deg),
            deg_to_rad(jmax_deg));
    }

    static constexpr std::array<double, kDof> default_vmax_deg() {
        return kDefaultVmaxDeg_;
    }

    static constexpr std::array<double, kDof> default_amax_deg() {
        return kDefaultAmaxDeg_;
    }

    static constexpr std::array<double, kDof> default_jmax_deg() {
        return kDefaultJmaxDeg_;
    }

    static void apply_coordinated_limits_deg(
        LowPassFilter filters[kDof],
        const std::array<double, kDof>& current,
        const std::array<double, kDof>& target,
        const std::array<double, kDof>& vmax_deg,
        const std::array<double, kDof>& amax_deg,
        const std::array<double, kDof>& jmax_deg) {

        double t_max = 0.0;
        std::array<double, kDof> dist{};
        for (int i = 0; i < kDof; ++i) {
            dist[i] = std::fabs(target[i] - current[i]);
            const double vmax = std::max(vmax_deg[i], 1e-6);
            t_max = std::max(t_max, dist[i] / vmax);
        }

        if (t_max < 1e-9) {
            for (int i = 0; i < kDof; ++i) {
                filters[i].set_dynamic_limits_deg(vmax_deg[i], amax_deg[i], jmax_deg[i]);
            }
            return;
        }

        for (int i = 0; i < kDof; ++i) {
            const double vmax = std::max(vmax_deg[i], 1e-6);
            const double ti = dist[i] / vmax;
            double scale = (ti > 1e-9) ? (ti / t_max) : 0.15;
            scale = clamp_value(scale, 0.15, 1.0);
            filters[i].set_dynamic_limits_deg(
                vmax_deg[i] * scale,
                amax_deg[i] * scale,
                jmax_deg[i] * scale);
        }
    }

private:
    bool near_goal(double dist, double vel, double acc) const {
        return std::fabs(dist) < pos_eps_ &&
               std::fabs(vel) < vel_eps_ &&
               std::fabs(acc) < std::max(acc_eps_, vel_eps_ / std::max(dt_, 1e-6));
    }

    double clamp_step_from_previous(double next, double previous) const {
        if (max_delta_compat_ <= 0.0 || !std::isfinite(max_delta_compat_)) {
            return next;
        }
        return previous + clamp_value(next - previous, -max_delta_compat_, max_delta_compat_);
    }

    double clamp_step_from_current(double next, double current) const {
        return current + clamp_value(next - current, -max_error_, max_error_);
    }

    double estimate_stop_distance(double vel_abs, double acc_abs) const {
        const double jerk_term =
            vel_abs * acc_abs / std::max(max_jerk_, 1e-9) +
            (acc_abs * acc_abs) / std::max(2.0 * max_jerk_, 1e-9);
        const double brake_term = (vel_abs * vel_abs) / std::max(2.0 * max_acc_, 1e-9);
        const double sample_term = vel_abs * dt_;
        return brake_term + jerk_term + sample_term;
    }

    double compute_blend(double dist_abs, double vel_abs) const {
        const double dist_scale = std::max(max_error_ * 0.6, pos_eps_ * 20.0);
        const double vel_scale = std::max(max_vel_ * 0.20, vel_eps_ * 10.0);

        const double dist_ratio = clamp_value(dist_abs / std::max(dist_scale, 1e-9), 0.0, 1.0);
        const double vel_ratio = clamp_value(vel_abs / std::max(vel_scale, 1e-9), 0.0, 1.0);
        const double ratio = std::max(dist_ratio, vel_ratio);

        const double blend_near = 0.08;
        const double blend_far = 0.72;
        return blend_near + (blend_far - blend_near) * ratio;
    }

    static double sign_nonzero(double value) {
        return (value >= 0.0) ? 1.0 : -1.0;
    }

    static double clamp_value(double value, double low, double high) {
        if (value < low) {
            return low;
        }
        if (value > high) {
            return high;
        }
        return value;
    }

    static double deg_to_rad(double deg) {
        return deg * M_PI / 180.0;
    }
};
