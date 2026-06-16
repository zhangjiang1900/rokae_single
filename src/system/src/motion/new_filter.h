#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

/*
 * kick_quintic_state_filter.h
 *
 * Goal:
 *   - No duration.
 *   - No time-based trajectory planning.
 *   - Recursive servo filter.
 *   - First cycle has an obvious joint movement.
 *   - Then continue with smooth velocity / acceleration state.
 *   - Avoid oscillation around target.
 *
 * Core:
 *   q_ : command position
 *   v_ : command velocity per update
 *   a_ : command acceleration per update^2
 *
 * Units:
 *   max_step_       : rad / update
 *   max_acc_step_   : rad / update^2
 *   max_jerk_step_  : rad / update^3
 *   min_start_step_ : rad / update
 */

class LowPassFilter {
public:
    static constexpr int kDof = 7;

    /*
     * Main constructor.
     *
     * alpha:
     *   recursive quintic progress.
     *
     * max_step:
     *   maximum command position change per cycle.
     *
     * max_acc_step:
     *   maximum velocity change per cycle.
     *
     * max_jerk_step:
     *   maximum acceleration change per cycle.
     *
     * min_start_step:
     *   forced first-cycle movement when starting from rest.
     */
    LowPassFilter(
        double alpha = 0.35,
        double max_step = 0.010,
        double max_acc_step = 0.0030,
        double max_jerk_step = 0.0010,
        double min_start_step = 0.0040
    )
        : alpha_(alpha),
          max_step_(max_step),
          max_acc_step_(max_acc_step),
          max_jerk_step_(max_jerk_step),
          min_start_step_(min_start_step),
          max_error_(0.30),
          joint_index_(0),
          initialized_(false),
          q_(0.0),
          v_(0.0),
          a_(0.0),
          jerk_(0.0),
          target_(0.0),
          last_target_(0.0),
          external_scale_(1.0),
          tracking_scale_(1.0),
          stop_pos_eps_(1e-6),
          stop_vel_eps_(1e-6),
          stop_acc_eps_(1e-6),
          start_kick_enabled_(true),
          previous_active_(false) {
        sanitize_parameters();
    }

    /*
     * Compatibility constructor.
     *
     * If your old code still calls:
     *
     *   LowPassFilter(dt, kp, kd, max_v, max_a, max_j, max_e)
     *
     * it can still compile.
     *
     * But internally this filter is NOT duration based.
     * dt is only used to convert physical limits to per-cycle limits.
     */
    LowPassFilter(
        double dt,
        double kp,
        double kd,
        double max_v,
        double max_a,
        double max_j,
        double max_e
    )
        : alpha_(0.35),
          max_step_(max_v * dt),
          max_acc_step_(max_a * dt * dt),
          max_jerk_step_(max_j * dt * dt * dt),
          min_start_step_(0.0040),
          max_error_(max_e),
          joint_index_(0),
          initialized_(false),
          q_(0.0),
          v_(0.0),
          a_(0.0),
          jerk_(0.0),
          target_(0.0),
          last_target_(0.0),
          external_scale_(1.0),
          tracking_scale_(1.0),
          stop_pos_eps_(1e-6),
          stop_vel_eps_(1e-6),
          stop_acc_eps_(1e-6),
          start_kick_enabled_(true),
          previous_active_(false) {
        (void)kp;
        (void)kd;

        if (dt <= 0.0 || !std::isfinite(dt)) {
            max_step_ = 0.010;
            max_acc_step_ = 0.0030;
            max_jerk_step_ = 0.0010;
        }

        sanitize_parameters();
    }

    void init(double current) {
        q_ = current;
        v_ = 0.0;
        a_ = 0.0;
        jerk_ = 0.0;

        target_ = current;
        last_target_ = current;

        external_scale_ = 1.0;
        tracking_scale_ = 1.0;

        previous_active_ = false;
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

        if (!std::isfinite(target) || !std::isfinite(current)) {
            return q_;
        }

        target_ = target;

        double err = target_ - q_;
        double abs_err = std::fabs(err);

        if (is_settled(abs_err)) {
            q_ = target_;
            v_ = 0.0;
            a_ = 0.0;
            jerk_ = 0.0;
            previous_active_ = false;
            external_scale_ = 1.0;
            tracking_scale_ = 1.0;
            last_target_ = target_;
            return q_;
        }

        /*
         * Tracking scale:
         * If command is far away from actual robot feedback,
         * reduce all limits smoothly.
         *
         * We do NOT clamp q directly,
         * because direct q clamp produces acceleration corners.
         */
        const double local_scale = compute_tracking_scale(current);
        tracking_scale_ = std::min(local_scale, external_scale_);

        const double scale = clamp_value(tracking_scale_, 0.10, 1.0);

        const double max_step = std::max(1e-12, max_step_ * scale);
        const double max_acc_step = std::max(1e-12, max_acc_step_ * scale);
        const double max_jerk_step = std::max(1e-12, max_jerk_step_ * scale);

        /*
         * Detect start from rest.
         *
         * This is the key for your requirement:
         *   "0 秒开始，下一个周期必须有明显 joint 变化"
         *
         * Strictly speaking, this breaks perfect velocity continuity at the first cycle.
         * But it avoids the tiny S-curve startup.
         */
        const bool active_now = true;

        const bool from_rest =
            !previous_active_
            && std::fabs(v_) <= stop_vel_eps_
            && std::fabs(a_) <= stop_acc_eps_
            && abs_err > min_start_step_;

        const bool target_jumped =
            std::fabs(target_ - last_target_) > min_start_step_;

        if (start_kick_enabled_ && from_rest) {
            const double dir = sign_nonzero(err);

            double kick = std::min(min_start_step_, max_step);
            kick = std::min(kick, abs_err);

            /*
             * If target suddenly changed a lot, allow a little stronger kick.
             */
            if (target_jumped) {
                kick = std::min(1.5 * min_start_step_, max_step);
                kick = std::min(kick, abs_err);
            }

            q_ += dir * kick;

            /*
             * Important:
             * Set internal velocity equal to this first step.
             * Otherwise the next cycle will see an artificial velocity mismatch.
             */
            v_ = dir * kick;

            /*
             * Keep acceleration zero after kick.
             * The next cycles will build acceleration smoothly from this state.
             */
            a_ = 0.0;
            jerk_ = 0.0;

            previous_active_ = active_now;
            last_target_ = target_;
            external_scale_ = 1.0;

            return q_;
        }

        /*
         * Recompute error after possible kick.
         */
        err = target_ - q_;
        abs_err = std::fabs(err);

        /*
         * Quintic recursive guide.
         *
         * This gives the "five-order" behavior without duration:
         *
         *   guide_step = h(alpha) * error
         *
         * where:
         *
         *   h(x) = 10x^3 - 15x^4 + 6x^5
         */
        const double h = quintic_smooth(alpha_);

        double guide_step = h * err;

        /*
         * Smooth saturation instead of hard clamp.
         *
         * Hard clamp causes velocity / acceleration corners.
         * tanh smooth-limit makes the transition rounder.
         */
        guide_step = smooth_limit(guide_step, max_step);

        /*
         * Braking cap:
         *
         * When close to target, allowed step becomes smaller.
         * This is the anti-oscillation part.
         */
        const double brake_step =
            std::sqrt(std::max(0.0, 2.0 * max_acc_step * abs_err));

        if (brake_step > 1e-12 && std::isfinite(brake_step)) {
            guide_step = soft_limit_by_abs(guide_step, brake_step);
        }

        /*
         * Desired velocity per update.
         */
        double v_des = guide_step;

        /*
         * If current velocity moves away from target,
         * do not keep accelerating away.
         */
        if (v_ * err < 0.0) {
            v_des = 0.0;
        }

        /*
         * Desired acceleration.
         *
         * a_des = v_des - v_
         *
         * Use smooth limit, not hard clamp.
         */
        double a_des = v_des - v_;
        a_des = smooth_limit(a_des, max_acc_step);

        /*
         * Jerk-limited acceleration update.
         *
         * This is the main acceleration-continuity mechanism.
         */
        const double old_a = a_;

        double da = a_des - a_;
        da = smooth_limit(da, max_jerk_step);

        double a_new = a_ + da;
        a_new = smooth_limit(a_new, max_acc_step);

        /*
         * Velocity update.
         */
        double v_new = v_ + a_new;
        v_new = smooth_limit(v_new, max_step);

        /*
         * Near target, also softly restrict velocity.
         */
        if (brake_step > 1e-12 && std::isfinite(brake_step)) {
            v_new = soft_limit_by_abs(v_new, brake_step);
        }

        /*
         * Direction protection.
         * If velocity would move away from target, stop it.
         */
        if (v_new * err < 0.0) {
            v_new = 0.0;
            a_new = 0.0;
        }

        double q_new = q_ + v_new;

        /*
         * Monotonic anti-overshoot.
         *
         * This prevents joint from crossing target and then coming back.
         */
        const double new_err = target_ - q_new;

        if (err * new_err <= 0.0) {
            q_new = target_;
            v_new = 0.0;
            a_new = 0.0;
        }

        q_ = q_new;
        jerk_ = a_new - old_a;
        a_ = a_new;
        v_ = v_new;

        previous_active_ = active_now;
        last_target_ = target_;
        external_scale_ = 1.0;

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
        return v_;
    }

    double get_acceleration() const {
        return a_;
    }

    double get_jerk() const {
        return jerk_;
    }

    double get_target() const {
        return target_;
    }

    bool active() const {
        return !is_settled(std::fabs(target_ - q_));
    }

    bool is_active() const {
        return active();
    }

    bool initialized() const {
        return initialized_;
    }

    /*
     * alpha:
     *   Larger -> faster recursive response.
     *   Smaller -> smoother but slower.
     */
    void set_alpha(double new_alpha) {
        if (new_alpha > 0.0 && new_alpha < 1.0 && std::isfinite(new_alpha)) {
            alpha_ = new_alpha;
        }
    }

    /*
     * Old compatibility:
     * max_delta = max position step per update.
     */
    void set_max_delta(double new_max_delta) {
        if (new_max_delta > 0.0 && std::isfinite(new_max_delta)) {
            max_step_ = new_max_delta;
            sanitize_parameters();
        }
    }

    /*
     * Max command-current error.
     */
    void set_cur_delta(double new_max_cur_delta) {
        if (new_max_cur_delta > 0.0 && std::isfinite(new_max_cur_delta)) {
            max_error_ = new_max_cur_delta;
        }
    }

    /*
     * Direct per-cycle limit tuning.
     */
    void set_step_limits(
        double max_step,
        double max_acc_step,
        double max_jerk_step
    ) {
        if (max_step > 0.0 && std::isfinite(max_step)) {
            max_step_ = max_step;
        }

        if (max_acc_step > 0.0 && std::isfinite(max_acc_step)) {
            max_acc_step_ = max_acc_step;
        }

        if (max_jerk_step > 0.0 && std::isfinite(max_jerk_step)) {
            max_jerk_step_ = max_jerk_step;
        }

        sanitize_parameters();
    }

    void set_start_kick(double min_start_step) {
        if (min_start_step > 0.0 && std::isfinite(min_start_step)) {
            min_start_step_ = min_start_step;
        }
    }

    void enable_start_kick(bool enable) {
        start_kick_enabled_ = enable;
    }

    void set_stop_eps(double pos_eps, double vel_eps, double acc_eps) {
        if (pos_eps > 0.0 && std::isfinite(pos_eps)) {
            stop_pos_eps_ = pos_eps;
        }

        if (vel_eps > 0.0 && std::isfinite(vel_eps)) {
            stop_vel_eps_ = vel_eps;
        }

        if (acc_eps > 0.0 && std::isfinite(acc_eps)) {
            stop_acc_eps_ = acc_eps;
        }
    }

    void set_step_limits_deg(
        double max_step_deg,
        double max_acc_step_deg,
        double max_jerk_step_deg
    ) {
        set_step_limits(
            deg_to_rad(max_step_deg),
            deg_to_rad(max_acc_step_deg),
            deg_to_rad(max_jerk_step_deg)
        );
    }

    void set_start_kick_deg(double min_start_step_deg) {
        set_start_kick(deg_to_rad(min_start_step_deg));
    }

    void set_stop_eps_deg(double pos_eps_deg) {
        if (pos_eps_deg > 0.0 && std::isfinite(pos_eps_deg)) {
            stop_pos_eps_ = deg_to_rad(pos_eps_deg);
        }
    }

    void set_joint_index(int joint_index) {
        if (joint_index < 0 || joint_index >= kDof) {
            return;
        }

        joint_index_ = joint_index;
    }

    /*
     * Optional physical-limit setter.
     *
     * This does NOT create duration planning.
     * It only converts rad/s, rad/s^2, rad/s^3 to per-cycle limits.
     */
    void set_dynamic_limits(
        double vmax,
        double amax,
        double jmax,
        double dt = 0.008
    ) {
        if (dt <= 0.0 || !std::isfinite(dt)) {
            return;
        }

        if (vmax > 0.0 && std::isfinite(vmax)) {
            max_step_ = vmax * dt;
        }

        if (amax > 0.0 && std::isfinite(amax)) {
            max_acc_step_ = amax * dt * dt;
        }

        if (jmax > 0.0 && std::isfinite(jmax)) {
            max_jerk_step_ = jmax * dt * dt * dt;
        }

        sanitize_parameters();
    }

    void set_dynamic_limits_deg(
        double vmax_deg,
        double amax_deg,
        double jmax_deg,
        double dt = 0.008
    ) {
        set_dynamic_limits(
            deg_to_rad(vmax_deg),
            deg_to_rad(amax_deg),
            deg_to_rad(jmax_deg),
            dt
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

    /*
     * Coordinated interface.
     *
     * Since this filter has no shared duration,
     * coordination is implemented as a global scale.
     */
    static void apply_coordinated_limits_deg(
        LowPassFilter filters[kDof],
        const std::array<double, kDof>& current,
        const std::array<double, kDof>& target,
        const std::array<double, kDof>& vmax_deg,
        const std::array<double, kDof>& amax_deg,
        const std::array<double, kDof>& jmax_deg
    ) {
        (void)vmax_deg;
        (void)amax_deg;
        (void)jmax_deg;

        double global_scale = 1.0;

        for (int i = 0; i < kDof; ++i) {
            if (!filters[i].initialized_) {
                filters[i].init(current[i], i);
            }

            filters[i].target_ = target[i];

            const double scale_i = filters[i].compute_tracking_scale(current[i]);
            global_scale = std::min(global_scale, scale_i);
        }

        global_scale = clamp_value(global_scale, 0.10, 1.0);

        for (int i = 0; i < kDof; ++i) {
            filters[i].external_scale_ = global_scale;
        }
    }

    static void reset_coordinated_planner() {
    }

private:
    static constexpr double kPi = 3.141592653589793238462643383279502884;

private:
    double alpha_;

    double max_step_;
    double max_acc_step_;
    double max_jerk_step_;
    double min_start_step_;

    double max_error_;

    int joint_index_;

    bool initialized_;

    double q_;
    double v_;
    double a_;
    double jerk_;

    double target_;
    double last_target_;

    double external_scale_;
    double tracking_scale_;

    double stop_pos_eps_;
    double stop_vel_eps_;
    double stop_acc_eps_;

    bool start_kick_enabled_;
    bool previous_active_;

private:
    void sanitize_parameters() {
        if (alpha_ <= 0.0 || alpha_ >= 1.0 || !std::isfinite(alpha_)) {
            alpha_ = 0.35;
        }

        if (max_step_ <= 0.0 || !std::isfinite(max_step_)) {
            max_step_ = 0.010;
        }

        if (max_acc_step_ <= 0.0 || !std::isfinite(max_acc_step_)) {
            max_acc_step_ = 0.0030;
        }

        if (max_jerk_step_ <= 0.0 || !std::isfinite(max_jerk_step_)) {
            max_jerk_step_ = 0.0010;
        }

        if (min_start_step_ <= 0.0 || !std::isfinite(min_start_step_)) {
            min_start_step_ = 0.0040;
        }

        if (max_error_ <= 0.0 || !std::isfinite(max_error_)) {
            max_error_ = 0.30;
        }

        max_step_ = std::max(max_step_, min_start_step_);

        max_acc_step_ = std::min(max_acc_step_, max_step_);
        max_jerk_step_ = std::min(max_jerk_step_, max_acc_step_);
    }

    bool is_settled(double abs_err) const {
        return abs_err <= stop_pos_eps_
            && std::fabs(v_) <= stop_vel_eps_
            && std::fabs(a_) <= stop_acc_eps_;
    }

    double compute_tracking_scale(double current) const {
        const double lead = std::fabs(q_ - current);

        const double soft = std::max(0.60 * max_error_, deg_to_rad(2.0));
        const double hard = std::max(1.00 * max_error_, deg_to_rad(5.0));

        if (lead <= soft) {
            return 1.0;
        }

        if (lead >= hard) {
            return 0.20;
        }

        const double r = (lead - soft) / std::max(hard - soft, 1e-12);
        const double s = r * r * (3.0 - 2.0 * r);

        return 1.0 - 0.80 * s;
    }

    static double quintic_smooth(double x) {
        x = clamp_value(x, 0.0, 1.0);

        const double x2 = x * x;
        const double x3 = x2 * x;
        const double x4 = x3 * x;
        const double x5 = x4 * x;

        return 10.0 * x3 - 15.0 * x4 + 6.0 * x5;
    }

    /*
     * Smooth limiter:
     *
     * Hard clamp:
     *   y = clamp(x, -limit, limit)
     *
     * Smooth clamp:
     *   y = limit * tanh(x / limit)
     *
     * This reduces sharp corners in velocity / acceleration.
     */
    static double smooth_limit(double x, double limit) {
        if (limit <= 1e-12 || !std::isfinite(limit)) {
            return 0.0;
        }

        return limit * std::tanh(x / limit);
    }

    /*
     * Soft absolute limiter.
     *
     * Keeps sign of x, limits magnitude smoothly.
     */
    static double soft_limit_by_abs(double x, double abs_limit) {
        if (abs_limit <= 1e-12 || !std::isfinite(abs_limit)) {
            return 0.0;
        }

        return abs_limit * std::tanh(x / abs_limit);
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

    static double sign_nonzero(double x) {
        return x >= 0.0 ? 1.0 : -1.0;
    }

    static double deg_to_rad(double deg) {
        return deg * kPi / 180.0;
    }
};