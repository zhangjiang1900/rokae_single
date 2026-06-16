#pragma once

/*
 * three_filter_ruckig.h
 *
 * Drop-in style replacement for your previous three_filter.h / three_filter_with_jerk.h.
 *
 * Main idea:
 *   - Keep class name LowPassFilter for compatibility with your existing test scripts.
 *   - Internally use Ruckig for jerk-limited online trajectory generation.
 *   - For good robot motion, DO NOT use each joint independently.
 *     Call apply_coordinated_limits_deg(...) once per 1 ms cycle before calling update(...)
 *     for each joint. This lets Ruckig plan all 7 joints as one synchronized trajectory.
 *
 * Dependency:
 *   #include <ruckig/ruckig.hpp>
 *
 * Typical loop:
 *
 *   std::array<LowPassFilter, 7> filters;
 *   for (int i = 0; i < 7; ++i) {
 *       filters[i].init(q_start[i], i);
 *   }
 *
 *   // In every servo cycle:
 *   LowPassFilter::apply_coordinated_limits_deg(
 *       filters.data(), actual, target, vmax_deg_s, amax_deg_s2, jmax_deg_s3);
 *
 *   for (int i = 0; i < 7; ++i) {
 *       q_cmd[i] = filters[i].update(target[i], actual[i]);
 *   }
 *
 * Notes:
 *   - All positions are radians.
 *   - Limits passed to set_dynamic_limits are radians/s, radians/s^2, radians/s^3.
 *   - Limits passed to apply_coordinated_limits_deg are degrees/s, degrees/s^2, degrees/s^3.
 *   - For a 6-axis robot, use the first 6 joints and keep joint 7 equal to 0.
 */

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>

#include <ruckig/ruckig.hpp>

class LowPassFilter {
public:
    static constexpr int kDof = 7;

    enum class Status {
        Working,
        Finished,
        Error
    };

private:
    static constexpr std::array<double, kDof> kDefaultVmaxDeg_ = {
        175.0, 175.0, 270.0, 270.0, 240.0, 240.0, 240.0
    };

    static constexpr std::array<double, kDof> kDefaultAmaxDeg_ = {
        1300.0, 1000.0, 2500.0, 2500.0, 5000.0, 5000.0, 5000.0
    };

    static constexpr std::array<double, kDof> kDefaultJmaxDeg_ = {
        13000.0, 10000.0, 20000.0, 20000.0, 40000.0, 40000.0, 40000.0
    };

    // Single-axis state, kept for compatibility with old LowPassFilter API.
    double x1_;  // position
    double x2_;  // velocity
    double x3_;  // acceleration

    bool is_initialized_;
    int joint_index_;

    double dt_;

    // Physical limits, rad/s, rad/s^2, rad/s^3.
    double max_vel_;
    double max_acc_;
    double max_jerk_;

    // Maximum allowed difference between actual position and commanded position.
    // This is not used to clip the target; it is only used to detect tracking loss.
    double max_tracking_error_;

    // These are kept only for source compatibility with your old constructors/scripts.
    double kp_compat_;
    double kd_compat_;
    double alpha_compat_;
    double max_delta_compat_;
    double max_cur_delta_compat_;

    // Finish thresholds.
    double pos_eps_;
    double vel_eps_;

    // One-dimensional Ruckig fallback. This is used only if coordinated planning
    // was not prepared by apply_coordinated_limits_deg(...).
    std::unique_ptr<ruckig::Ruckig<1>> single_otg_;
    ruckig::InputParameter<1> single_input_;
    ruckig::OutputParameter<1> single_output_;
    bool single_has_target_;
    double single_last_target_;
    Status last_status_;

    // If true, update(...) simply returns the command prepared by the 7-axis coordinator.
    bool coordinated_ready_;

public:
    LowPassFilter(
        double dt = 0.001,
        double kp = 100.0,
        double kd = 20.0,
        double max_v = 2.0,
        double max_a = 10.0,
        double max_j = 100.0,
        double max_tracking_error = 0.5
    )
        : x1_(0.0),
          x2_(0.0),
          x3_(0.0),
          is_initialized_(false),
          joint_index_(0),
          dt_(dt),
          max_vel_(max_v),
          max_acc_(max_a),
          max_jerk_(max_j),
          max_tracking_error_(max_tracking_error),
          kp_compat_(kp),
          kd_compat_(kd),
          alpha_compat_(0.5),
          max_delta_compat_(0.01),
          max_cur_delta_compat_(max_tracking_error),
          pos_eps_(deg_to_rad(0.02)),
          vel_eps_(deg_to_rad(0.10)),
          single_otg_(nullptr),
          single_has_target_(false),
          single_last_target_(0.0),
          last_status_(Status::Working),
          coordinated_ready_(false) {
        reset_single_axis_otg();
    }

    LowPassFilter(const LowPassFilter&) = delete;
    LowPassFilter& operator=(const LowPassFilter&) = delete;
    LowPassFilter(LowPassFilter&&) = default;
    LowPassFilter& operator=(LowPassFilter&&) = default;

    void init(double current) {
        x1_ = current;
        x2_ = 0.0;
        x3_ = 0.0;
        is_initialized_ = true;
        coordinated_ready_ = false;
        single_has_target_ = false;
        reset_single_axis_input(current, current, true);
    }

    void init(double current, int joint_index) {
        set_joint_index(joint_index);
        init(current);
    }

    /*
     * Old API:
     *   update(target, current)
     *
     * If apply_coordinated_limits_deg(...) has been called in this servo cycle,
     * this function returns the already coordinated Ruckig output.
     *
     * If not, this function falls back to a single-axis Ruckig planner.
     * The fallback is smooth but does not synchronize multiple joints.
     */
    double update(double target, double current) {
        if (!is_initialized_) {
            init(current);
        }

        if (coordinated_ready_) {
            coordinated_ready_ = false;
            return x1_;
        }

        return update_single_axis(target, current);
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
    Status get_status() const { return last_status_; }
    bool finished() const { return last_status_ == Status::Finished; }
    bool error() const { return last_status_ == Status::Error; }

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
            max_tracking_error_ = new_max_cur_delta;
        }
    }

    void set_max_tracking_error(double new_max_tracking_error) {
        if (new_max_tracking_error > 0.0) {
            max_tracking_error_ = new_max_tracking_error;
            max_cur_delta_compat_ = new_max_tracking_error;
        }
    }

    void set_max_tracking_error_deg(double new_max_tracking_error_deg) {
        set_max_tracking_error(deg_to_rad(new_max_tracking_error_deg));
    }

    void set_finish_eps(double pos_eps, double vel_eps) {
        if (pos_eps > 0.0) {
            pos_eps_ = pos_eps;
        }
        if (vel_eps > 0.0) {
            vel_eps_ = vel_eps;
        }
    }

    void set_finish_eps_deg(double pos_eps_deg, double vel_eps_deg) {
        set_finish_eps(deg_to_rad(pos_eps_deg), deg_to_rad(vel_eps_deg));
    }

    void set_dt(double new_dt) {
        if (new_dt > 0.0 && std::fabs(new_dt - dt_) > 1e-12) {
            dt_ = new_dt;
            reset_single_axis_otg();
            single_has_target_ = false;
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

        single_has_target_ = false;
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

    /*
     * Recommended API for robot servo mode.
     *
     * Call this once per RT cycle before calling filters[i].update(...).
     * It produces one synchronized 7-axis Ruckig step.
     *
     * actual:   measured or last-commanded joint position, rad
     * target:   target joint position, rad
     * vmax_deg: deg/s
     * amax_deg: deg/s^2
     * jmax_deg: deg/s^3
     */
    static void apply_coordinated_limits_deg(
        LowPassFilter filters[kDof],
        const std::array<double, kDof>& actual,
        const std::array<double, kDof>& target,
        const std::array<double, kDof>& vmax_deg,
        const std::array<double, kDof>& amax_deg,
        const std::array<double, kDof>& jmax_deg) {

        std::array<double, kDof> vmax{};
        std::array<double, kDof> amax{};
        std::array<double, kDof> jmax{};

        for (int i = 0; i < kDof; ++i) {
            vmax[i] = deg_to_rad(vmax_deg[i]);
            amax[i] = deg_to_rad(amax_deg[i]);
            jmax[i] = deg_to_rad(jmax_deg[i]);
        }

        apply_coordinated_limits(filters, actual, target, vmax, amax, jmax);
    }

    /*
     * Same as apply_coordinated_limits_deg, but limits are already in radians:
     * vmax: rad/s
     * amax: rad/s^2
     * jmax: rad/s^3
     */
    static void apply_coordinated_limits(
        LowPassFilter filters[kDof],
        const std::array<double, kDof>& actual,
        const std::array<double, kDof>& target,
        const std::array<double, kDof>& vmax,
        const std::array<double, kDof>& amax,
        const std::array<double, kDof>& jmax) {

        if (filters == nullptr) {
            return;
        }

        const double dt = filters[0].dt_;
        double max_tracking_error = filters[0].max_tracking_error_;
        double pos_eps = filters[0].pos_eps_;
        double vel_eps = filters[0].vel_eps_;

        for (int i = 0; i < kDof; ++i) {
            filters[i].joint_index_ = i;
            if (!filters[i].is_initialized_) {
                filters[i].init(actual[i]);
            }

            max_tracking_error = std::min(max_tracking_error, filters[i].max_tracking_error_);
            pos_eps = std::max(pos_eps, filters[i].pos_eps_);
            vel_eps = std::max(vel_eps, filters[i].vel_eps_);
        }

        Coordinator& c = coordinator();
        c.set_dt(dt);

        const Status status = c.update(
            actual,
            target,
            vmax,
            amax,
            jmax,
            max_tracking_error,
            pos_eps,
            vel_eps);

        for (int i = 0; i < kDof; ++i) {
            filters[i].x1_ = c.last_position[i];
            filters[i].x2_ = c.last_velocity[i];
            filters[i].x3_ = c.last_acceleration[i];
            filters[i].last_status_ = status;
            filters[i].coordinated_ready_ = true;
            filters[i].is_initialized_ = true;
        }
    }

    static Status last_coordinated_status() {
        return coordinator().last_status;
    }

    static bool coordinated_finished() {
        return coordinator().last_status == Status::Finished;
    }

    static bool coordinated_error() {
        return coordinator().last_status == Status::Error;
    }

    static void reset_coordinated_planner() {
        coordinator().reset();
    }

private:
    struct Coordinator {
        double dt;
        bool initialized;
        Status last_status;

        std::unique_ptr<ruckig::Ruckig<kDof>> otg;
        ruckig::InputParameter<kDof> input;
        ruckig::OutputParameter<kDof> output;

        std::array<double, kDof> last_target;
        std::array<double, kDof> last_position;
        std::array<double, kDof> last_velocity;
        std::array<double, kDof> last_acceleration;

        Coordinator()
            : dt(0.001),
              initialized(false),
              last_status(Status::Working),
              otg(new ruckig::Ruckig<kDof>(dt)),
              last_target{},
              last_position{},
              last_velocity{},
              last_acceleration{} {}

        void reset() {
            initialized = false;
            last_status = Status::Working;
            last_target.fill(0.0);
            last_position.fill(0.0);
            last_velocity.fill(0.0);
            last_acceleration.fill(0.0);
            otg.reset(new ruckig::Ruckig<kDof>(dt));
        }

        void set_dt(double new_dt) {
            if (new_dt > 0.0 && std::fabs(new_dt - dt) > 1e-12) {
                dt = new_dt;
                reset();
            }
        }

        Status update(
            const std::array<double, kDof>& actual,
            const std::array<double, kDof>& target,
            const std::array<double, kDof>& vmax,
            const std::array<double, kDof>& amax,
            const std::array<double, kDof>& jmax,
            double max_tracking_error,
            double pos_eps,
            double vel_eps) {

            std::array<double, kDof> safe_vmax = vmax;
            std::array<double, kDof> safe_amax = amax;
            std::array<double, kDof> safe_jmax = jmax;

            for (int i = 0; i < kDof; ++i) {
                safe_vmax[i] = std::max(std::fabs(safe_vmax[i]), 1e-6);
                safe_amax[i] = std::max(std::fabs(safe_amax[i]), 1e-6);
                safe_jmax[i] = std::max(std::fabs(safe_jmax[i]), 1e-6);
            }

            const bool tracking_bad =
                initialized &&
                max_abs_diff(actual, last_position) > std::max(max_tracking_error, 1e-6);

            const bool target_changed =
                !initialized ||
                max_abs_diff(target, last_target) > 1e-10;

            if (!initialized || tracking_bad) {
                // Start from measured actual position. If tracking was lost, do not trust
                // the previous internal velocity/acceleration.
                for (int i = 0; i < kDof; ++i) {
                    input.current_position[i] = actual[i];
                    input.current_velocity[i] = 0.0;
                    input.current_acceleration[i] = 0.0;
                }
            } else if (target_changed) {
                // Keep the continuous internal state produced by pass_to_input(...).
                // Only change target; Ruckig will generate a smooth replan.
            }

            for (int i = 0; i < kDof; ++i) {
                input.target_position[i] = target[i];
                input.target_velocity[i] = 0.0;
                input.target_acceleration[i] = 0.0;

                input.max_velocity[i] = safe_vmax[i];
                input.max_acceleration[i] = safe_amax[i];
                input.max_jerk[i] = safe_jmax[i];
            }

            last_target = target;

            const ruckig::Result result = otg->update(input, output);
            const int result_code = static_cast<int>(result);

            if (result_code < 0) {
                fallback_bounded_step(actual, target, safe_vmax);
                last_status = Status::Error;
                initialized = true;
                return last_status;
            }

            last_position = output.new_position;
            last_velocity = output.new_velocity;
            last_acceleration = output.new_acceleration;

            output.pass_to_input(input);
            initialized = true;

            if (near_target(last_position, last_velocity, last_acceleration, target, pos_eps, vel_eps) ||
                result == ruckig::Result::Finished) {
                for (int i = 0; i < kDof; ++i) {
                    last_position[i] = target[i];
                    last_velocity[i] = 0.0;
                    last_acceleration[i] = 0.0;

                    input.current_position[i] = target[i];
                    input.current_velocity[i] = 0.0;
                    input.current_acceleration[i] = 0.0;
                }
                last_status = Status::Finished;
            } else {
                last_status = Status::Working;
            }

            return last_status;
        }

        void fallback_bounded_step(
            const std::array<double, kDof>& actual,
            const std::array<double, kDof>& target,
            const std::array<double, kDof>& vmax) {

            for (int i = 0; i < kDof; ++i) {
                const double step = std::max(std::fabs(vmax[i]) * dt, 1e-6);
                const double delta = clamp_value(target[i] - actual[i], -step, step);

                last_position[i] = actual[i] + delta;
                last_velocity[i] = delta / std::max(dt, 1e-9);
                last_acceleration[i] = 0.0;

                input.current_position[i] = last_position[i];
                input.current_velocity[i] = last_velocity[i];
                input.current_acceleration[i] = 0.0;
            }
        }
    };

    static Coordinator& coordinator() {
        static Coordinator c;
        return c;
    }

    double update_single_axis(double target, double current) {
        const bool tracking_bad =
            std::fabs(current - x1_) > std::max(max_tracking_error_, 1e-6);

        const bool target_changed =
            !single_has_target_ ||
            std::fabs(target - single_last_target_) > 1e-10;

        if (tracking_bad || target_changed) {
            reset_single_axis_input(current, target, tracking_bad);
        }

        single_input_.target_position[0] = target;
        single_input_.target_velocity[0] = 0.0;
        single_input_.target_acceleration[0] = 0.0;

        single_input_.max_velocity[0] = std::max(std::fabs(max_vel_), 1e-6);
        single_input_.max_acceleration[0] = std::max(std::fabs(max_acc_), 1e-6);
        single_input_.max_jerk[0] = std::max(std::fabs(max_jerk_), 1e-6);

        single_last_target_ = target;
        single_has_target_ = true;

        const ruckig::Result result = single_otg_->update(single_input_, single_output_);
        const int result_code = static_cast<int>(result);

        if (result_code < 0) {
            const double step = std::max(std::fabs(max_vel_) * dt_, 1e-6);
            const double delta = clamp_value(target - current, -step, step);

            x1_ = current + delta;
            x2_ = delta / std::max(dt_, 1e-9);
            x3_ = 0.0;

            reset_single_axis_input(x1_, target, true);
            last_status_ = Status::Error;
            return x1_;
        }

        x1_ = single_output_.new_position[0];
        x2_ = single_output_.new_velocity[0];
        x3_ = single_output_.new_acceleration[0];

        single_output_.pass_to_input(single_input_);

        if (std::fabs(x1_ - target) < pos_eps_ &&
            std::fabs(x2_) < vel_eps_ &&
            std::fabs(x3_) < std::max(vel_eps_ / std::max(dt_, 1e-9), 1e-9)) {

            x1_ = target;
            x2_ = 0.0;
            x3_ = 0.0;

            single_input_.current_position[0] = target;
            single_input_.current_velocity[0] = 0.0;
            single_input_.current_acceleration[0] = 0.0;

            last_status_ = Status::Finished;
            return x1_;
        }

        last_status_ = (result == ruckig::Result::Finished) ? Status::Finished : Status::Working;
        return x1_;
    }

    void reset_single_axis_otg() {
        single_otg_.reset(new ruckig::Ruckig<1>(dt_));
    }

    void reset_single_axis_input(double current, double target, bool zero_motion_state) {
        single_input_.current_position[0] = current;

        if (zero_motion_state) {
            single_input_.current_velocity[0] = 0.0;
            single_input_.current_acceleration[0] = 0.0;
        } else {
            single_input_.current_velocity[0] = clamp_value(x2_, -std::fabs(max_vel_), std::fabs(max_vel_));
            single_input_.current_acceleration[0] = clamp_value(x3_, -std::fabs(max_acc_), std::fabs(max_acc_));
        }

        single_input_.target_position[0] = target;
        single_input_.target_velocity[0] = 0.0;
        single_input_.target_acceleration[0] = 0.0;
        single_input_.max_velocity[0] = std::max(std::fabs(max_vel_), 1e-6);
        single_input_.max_acceleration[0] = std::max(std::fabs(max_acc_), 1e-6);
        single_input_.max_jerk[0] = std::max(std::fabs(max_jerk_), 1e-6);
    }

    static bool near_target(
        const std::array<double, kDof>& position,
        const std::array<double, kDof>& velocity,
        const std::array<double, kDof>& acceleration,
        const std::array<double, kDof>& target,
        double pos_eps,
        double vel_eps) {

        for (int i = 0; i < kDof; ++i) {
            if (std::fabs(position[i] - target[i]) > pos_eps) {
                return false;
            }
            if (std::fabs(velocity[i]) > vel_eps) {
                return false;
            }

            // Loose acceleration check near stop.
            const double acc_eps = std::max(vel_eps / 0.001, 1e-6);
            if (std::fabs(acceleration[i]) > acc_eps) {
                return false;
            }
        }
        return true;
    }

    static double max_abs_diff(
        const std::array<double, kDof>& a,
        const std::array<double, kDof>& b) {

        double result = 0.0;
        for (int i = 0; i < kDof; ++i) {
            result = std::max(result, std::fabs(a[i] - b[i]));
        }
        return result;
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
