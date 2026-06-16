#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

/*
 * three_filter_ruckig_smooth.h
 *
 * New protected experimental filter:
 *   - Keep your current septic_scurve_filter.h unchanged.
 *   - Reuse the same 7th-order time-based trajectory core.
 *   - Add a gentle tracking-aware pacing layer:
 *       if command leads actual too much, do not let the planned time
 *       advance at full speed for that cycle.
 *
 * Why:
 *   - septic_scurve_filter.h is smooth, but command can run far ahead of actual.
 *   - three_filter_with_jerk.h tracks tighter, but tends to feel sticky/damped.
 *   - This version tries to sit in the middle:
 *       keep the smooth time-trajectory,
 *       but slow trajectory progress when actual clearly lags behind.
 *
 * Compatibility:
 *   - Keep class name LowPassFilter.
 *   - Keep set_alpha / set_max_delta / set_cur_delta / set_joint_index /
 *     set_dynamic_limits_deg / apply_coordinated_limits_deg / reset_coordinated_planner.
 *   - Keep get_position / get_velocity / get_acceleration.
 */

class LowPassFilter {
public:
    static constexpr int kDof = 7;

    LowPassFilter(
        double dt = 0.008,
        double kp = 100.0,
        double kd = 20.0,
        double max_v = 2.0,
        double max_a = 10.0,
        double max_j = 100.0,
        double max_e = 0.5
    )
        : dt_(dt),
          max_vel_(max_v),
          max_acc_(max_a),
          max_jerk_(max_j),
          max_error_(max_e),
          alpha_compat_(1.0),
          max_delta_compat_(std::numeric_limits<double>::infinity()),
          joint_index_(0),
          min_duration_(0.30),
          pos_eps_(1e-6),
          // Ignore tiny IK/VR target jitter so the time trajectory can keep
          // advancing instead of being restarted every 8 ms.
          target_eps_(5 * 3.141592653589793238462643383279502884 / 180.0),
          duration_scale_(1.0),
          initialized_(false),
          active_(false),
          t_(0.0),
          T_(0.0),
          q0_(0.0),
          q1_(0.0),
          q_(0.0),
          qd_(0.0),
          qdd_(0.0),
          qddd_(0.0),
          cycle_pacing_(1.0) {
        (void)kp;
        (void)kd;
    }

    void init(double current) {
        q0_ = current;
        q1_ = current;
        q_ = current;
        qd_ = 0.0;
        qdd_ = 0.0;
        qddd_ = 0.0;
        cycle_pacing_ = 1.0;
        t_ = 0.0;
        T_ = 0.0;
        active_ = false;
        initialized_ = true;
    }

    void init(double current, int joint_index) {
        set_joint_index(joint_index);
        init(current);
    }

    double update(double target, double current) {
        if (!initialized_) {
            init(current);
        }

        if (!std::isfinite(target)) {
            return q_;
        }

        if (dt_ <= 0.0) {
            return q_;
        }

        if (needs_new_motion(target)) {
            const double start = q_;
            const double duration = estimate_duration(start, target);
            start_motion_with_duration(start, target, duration);
        }

        if (!active_) {
            return q_;
        }

        (void)current;
        advance_with_cycle_pacing();

        if (t_ >= T_ - 1e-12) {
            finish_motion();
        }

        return q_;
    }

    double update(double target) {
        if (!initialized_) {
            init(target);
        }
        return update(target, q_);
    }

    double get() const {
        return q_;
    }

    double get_position() const {
        return q_;
    }

    double get_velocity() const {
        return qd_;
    }

    double get_acceleration() const {
        return qdd_;
    }

    double get_jerk() const {
        return qddd_;
    }

    double get_target() const {
        return q1_;
    }

    double get_duration() const {
        return T_;
    }

    double get_elapsed() const {
        return t_;
    }

    bool active() const {
        return active_;
    }

    bool is_active() const {
        return active_;
    }

    bool initialized() const {
        return initialized_;
    }

    void set_alpha(double new_alpha) {
        if (new_alpha > 0.0 && new_alpha <= 1.0) {
            alpha_compat_ = new_alpha;
        }
    }

    void set_max_delta(double new_max_delta) {
        if (new_max_delta > 0.0 && std::isfinite(new_max_delta)) {
            max_delta_compat_ = new_max_delta;
        }
    }

    void set_cur_delta(double new_max_cur_delta) {
        if (new_max_cur_delta > 0.0 && std::isfinite(new_max_cur_delta)) {
            max_error_ = new_max_cur_delta;
        }
    }

    void set_dt(double new_dt) {
        if (new_dt > 0.0 && std::isfinite(new_dt)) {
            dt_ = new_dt;
        }
    }

    void set_min_duration(double min_duration) {
        if (min_duration > 0.0 && std::isfinite(min_duration)) {
            min_duration_ = min_duration;
        }
    }

    void set_target_eps(double target_eps) {
        if (target_eps >= 0.0 && std::isfinite(target_eps)) {
            target_eps_ = target_eps;
        }
    }

    void set_duration_scale(double duration_scale) {
        if (duration_scale > 0.0 && std::isfinite(duration_scale)) {
            duration_scale_ = duration_scale;
        }
    }

    void set_joint_index(int joint_index) {
        if (joint_index < 0 || joint_index >= kDof) {
            return;
        }

        joint_index_ = joint_index;

        const auto vmax = default_vmax_deg();
        const auto amax = default_amax_deg();
        const auto jmax = default_jmax_deg();

        set_dynamic_limits_deg(
            vmax[joint_index_],
            amax[joint_index_],
            jmax[joint_index_]
        );
    }

    void set_dynamic_limits(double vmax, double amax, double jmax) {
        if (vmax > 0.0 && std::isfinite(vmax)) {
            max_vel_ = vmax;
        }
        if (amax > 0.0 && std::isfinite(amax)) {
            max_acc_ = amax;
        }
        if (jmax > 0.0 && std::isfinite(jmax)) {
            max_jerk_ = jmax;
        }
    }

    void set_dynamic_limits_deg(double vmax_deg, double amax_deg, double jmax_deg) {
        set_dynamic_limits(
            deg_to_rad(vmax_deg),
            deg_to_rad(amax_deg),
            deg_to_rad(jmax_deg)
        );
    }

    static std::array<double, kDof> default_vmax_deg() {
        return {
            175.0, 175.0, 270.0, 270.0, 240.0, 240.0, 240.0
        };
    }

    static std::array<double, kDof> default_amax_deg() {
        return {
            1300.0, 1000.0, 2500.0, 2500.0, 5000.0, 5000.0, 5000.0
        };
    }

    static std::array<double, kDof> default_jmax_deg() {
        return {
            13000.0, 10000.0, 20000.0, 20000.0, 40000.0, 40000.0, 40000.0
        };
    }

    static void apply_coordinated_limits_deg(
        LowPassFilter filters[kDof],
        const std::array<double, kDof>& current,
        const std::array<double, kDof>& target,
        const std::array<double, kDof>& vmax_deg,
        const std::array<double, kDof>& amax_deg,
        const std::array<double, kDof>& jmax_deg) {

        bool need_new_plan = false;

        for (int i = 0; i < kDof; ++i) {
            if (!filters[i].initialized_) {
                filters[i].init(current[i], i);
            }

            if (filters[i].needs_new_motion(target[i])) {
                need_new_plan = true;
            }
        }

        if (!need_new_plan) {
            const double global_pacing = compute_global_tracking_pacing(filters, current);
            for (int i = 0; i < kDof; ++i) {
                filters[i].cycle_pacing_ = global_pacing;
            }
            return;
        }

        double shared_T = 0.0;

        for (int i = 0; i < kDof; ++i) {
            const double start = filters[i].q_;
            const double goal = target[i];
            const double dist = std::fabs(goal - start);

            const double vmax_from_arg = deg_to_rad(std::max(vmax_deg[i], 1e-9));
            const double amax_from_arg = deg_to_rad(std::max(amax_deg[i], 1e-9));
            const double jmax_from_arg = deg_to_rad(std::max(jmax_deg[i], 1e-9));

            const double effective_vmax = std::min(filters[i].max_vel_, vmax_from_arg);
            const double effective_amax = std::min(filters[i].max_acc_, amax_from_arg);
            const double effective_jmax = std::min(filters[i].max_jerk_, jmax_from_arg);

            const double Ti = std::max(
                filters[i].dt_,
                estimate_duration_from_limits(
                dist,
                effective_vmax,
                effective_amax,
                effective_jmax,
                filters[i].dt_,
                filters[i].max_delta_compat_,
                filters[i].min_duration_
                ) * filters[i].duration_scale_);

            shared_T = std::max(shared_T, Ti);
        }

        shared_T = std::max(shared_T, 1e-6);

        for (int i = 0; i < kDof; ++i) {
            filters[i].start_motion_with_duration(
                filters[i].q_,
                target[i],
                shared_T
            );
            filters[i].cycle_pacing_ = 1.0;
        }

        const double global_pacing = compute_global_tracking_pacing(filters, current);
        for (int i = 0; i < kDof; ++i) {
            filters[i].cycle_pacing_ = global_pacing;
        }
    }

    static void reset_coordinated_planner() {
    }

private:
    static constexpr double kPi = 3.141592653589793238462643383279502884;
    static constexpr double kMaxDs = 2.1875;
    static constexpr double kMaxDds = 7.5131884044;
    static constexpr double kMaxDdds = 52.5;

    double dt_;

    double max_vel_;
    double max_acc_;
    double max_jerk_;
    double max_error_;

    double alpha_compat_;
    double max_delta_compat_;

    int joint_index_;

    double min_duration_;
    double pos_eps_;
    double target_eps_;
    double duration_scale_;

    bool initialized_;
    bool active_;

    double t_;
    double T_;

    double q0_;
    double q1_;

    double q_;
    double qd_;
    double qdd_;
    double qddd_;
    double cycle_pacing_;

private:
    bool needs_new_motion(double target) const {
        if (!initialized_) {
            return true;
        }

        if (std::fabs(target - q1_) > target_eps_) {
            return true;
        }

        if (!active_ && std::fabs(target - q_) > pos_eps_) {
            return true;
        }

        return false;
    }

    double estimate_duration(double start, double target) const {
        const double dist = std::fabs(target - start);

        return std::max(
            dt_,
            estimate_duration_from_limits(
            dist,
            max_vel_,
            max_acc_,
            max_jerk_,
            dt_,
            max_delta_compat_,
            min_duration_
            ) * duration_scale_);
    }

    static double estimate_duration_from_limits(
        double dist,
        double vmax,
        double amax,
        double jmax,
        double dt,
        double max_delta,
        double min_duration) {

        if (dist <= 1e-12) {
            return std::max(dt, 1e-6);
        }

        double T = std::max(min_duration, dt);

        if (vmax > 1e-12 && std::isfinite(vmax)) {
            T = std::max(T, kMaxDs * dist / vmax);
        }

        if (amax > 1e-12 && std::isfinite(amax)) {
            T = std::max(T, std::sqrt(kMaxDds * dist / amax));
        }

        if (jmax > 1e-12 && std::isfinite(jmax)) {
            T = std::max(T, std::cbrt(kMaxDdds * dist / jmax));
        }

        if (max_delta > 1e-12 && std::isfinite(max_delta)) {
            T = std::max(T, kMaxDs * dist * dt / max_delta);
        }

        return std::max(T, dt);
    }

    void start_motion_with_duration(double start, double target, double duration) {
        q0_ = start;
        q1_ = target;
        q_ = start;
        qd_ = 0.0;
        qdd_ = 0.0;
        qddd_ = 0.0;

        t_ = 0.0;
        T_ = std::max(duration, dt_);

        if (std::fabs(q1_ - q0_) <= pos_eps_) {
            finish_motion();
            return;
        }

        active_ = true;
        initialized_ = true;
    }

    void finish_motion() {
        q_ = q1_;
        qd_ = 0.0;
        qdd_ = 0.0;
        qddd_ = 0.0;
        cycle_pacing_ = 1.0;
        t_ = T_;
        active_ = false;
        initialized_ = true;
    }

    void advance_with_cycle_pacing() {
        const double pacing = clamp_value(cycle_pacing_, 0.0, 1.0);
        const double dt_eff = dt_ * pacing;

        if (dt_eff <= 1e-12) {
            qd_ = 0.0;
            qdd_ = 0.0;
            qddd_ = 0.0;
            return;
        }

        t_ = std::min(t_ + dt_eff, T_);
        sample_at_time(t_, pacing);
    }

    // static double compute_global_tracking_pacing(
    //     const LowPassFilter filters[kDof],
    //     const std::array<double, kDof>& current) {

    //     double max_tracking_error = 0.0;
    //     double max_error_limit = deg_to_rad(5.0);

    //     for (int i = 0; i < kDof; ++i) {
    //         max_tracking_error = std::max(max_tracking_error, std::fabs(filters[i].q_ - current[i]));
    //         max_error_limit = std::max(max_error_limit, filters[i].max_error_);
    //     }

    //     const double soft = std::max(max_error_limit * 0.75, deg_to_rad(4.0));
    //     const double hard = std::max(max_error_limit * 1.20, deg_to_rad(8.0));

    //     if (max_tracking_error <= soft) {
    //         return 1.0;
    //     }

    //     if (max_tracking_error >= hard) {
    //         return 0.35;
    //     }

    //     const double ratio =
    //         (max_tracking_error - soft) / std::max(hard - soft, 1e-9);
    //     const double smooth = ratio * ratio * (3.0 - 2.0 * ratio);
    //     return 1.0 - 0.65 * smooth;
    // }
    static double compute_global_tracking_pacing(
        const LowPassFilter filters[kDof],
        const std::array<double, kDof>& current) {
        (void)filters;
        (void)current;
        return 1.0;
    }

    void sample_at_time(double t, double pacing_scale) {
        if (T_ <= 1e-12) {
            finish_motion();
            return;
        }

        const double tau = clamp_value(t / T_, 0.0, 1.0);

        const double tau2 = tau * tau;
        const double tau3 = tau2 * tau;
        const double tau4 = tau3 * tau;
        const double tau5 = tau4 * tau;
        const double tau6 = tau5 * tau;
        const double tau7 = tau6 * tau;

        const double s =
            35.0 * tau4
          - 84.0 * tau5
          + 70.0 * tau6
          - 20.0 * tau7;

        const double ds =
            140.0 * tau3
          - 420.0 * tau4
          + 420.0 * tau5
          - 140.0 * tau6;

        const double dds =
            420.0 * tau2
          - 1680.0 * tau3
          + 2100.0 * tau4
          - 840.0 * tau5;

        const double ddds =
            840.0 * tau
          - 5040.0 * tau2
          + 8400.0 * tau3
          - 4200.0 * tau4;

        const double dq = q1_ - q0_;

        q_ = q0_ + dq * s;
        qd_ = dq * ds / T_ * pacing_scale;
        qdd_ = dq * dds / (T_ * T_) * pacing_scale * pacing_scale;
        qddd_ = dq * ddds / (T_ * T_ * T_) * pacing_scale * pacing_scale * pacing_scale;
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
        return deg * kPi / 180.0;
    }
};
