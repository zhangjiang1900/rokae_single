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

        double alpha_;
        double last_output_;
        double last_velocity_;
        double last_accel_;
        bool is_initialized_;
        double max_delta_;
        double max_cur_delta_;
        double vmax_;
        double amax_;
        double jmax_;
        double dt_;

    public:
        LowPassFilter(
            double alpha = 0.5,
            double max_d = 0.01
        ) : alpha_(alpha),
            last_output_(0.0),
            last_velocity_(0.0),
            last_accel_(0.0),
            is_initialized_(false),
            max_delta_(max_d),
            max_cur_delta_(1.5),
            vmax_(deg_to_rad(175.0)),
            amax_(deg_to_rad(1300.0)),
            jmax_(deg_to_rad(13000.0)),
            dt_(0.01) {
            sanitize_basic_params();
        }

        void init(double current) {
            last_output_ = current;
            last_velocity_ = 0.0;
            last_accel_ = 0.0;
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

            const double filtered_target =
                alpha_ * target + (1.0 - alpha_) * last_output_;
            const double next_output =
                advance_with_limits(filtered_target, current, true);
            last_output_ = next_output;
            return last_output_;
        }

        double update(double target) {
            if (!is_initialized_) {
                init(target);
            }

            const double filtered_target =
                alpha_ * target + (1.0 - alpha_) * last_output_;
            const double next_output =
                advance_with_limits(filtered_target, last_output_, false);
            last_output_ = next_output;
            return last_output_;
        }

        double get() const {
            return last_output_;
        }

        void set_alpha(double new_alpha) {
            if (new_alpha > 0.0 && new_alpha < 1.0) {
                alpha_ = new_alpha;
            }
        }

        void set_max_delta(double new_max_delta) {
            if (new_max_delta > 0.0) {
                max_delta_ = new_max_delta;
            }
        }

        void set_cur_delta(double new_max_cur_delta) {
            max_cur_delta_ = new_max_cur_delta;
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
            dt_ = 0.001;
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

        static double clamp_value(double value, double low, double high) {
            return std::min(std::max(value, low), high);
        }

        void sanitize_basic_params() {
            if (alpha_ <= 0.0 || alpha_ >= 1.0) {
                alpha_ = 0.5;
            }
            if (max_delta_ <= 0.0) {
                max_delta_ = 0.01;
            }
            if (max_cur_delta_ <= 0.0) {
                max_cur_delta_ = 1.5;
            }
            if (dt_ <= 0.0) {
                dt_ = 0.001;
            }
        }

        double advance_with_limits(double target, double current, bool use_current_limit) {
            const double err = target - last_output_;
            const double dir = (err >= 0.0) ? 1.0 : -1.0;
            const double prev_velocity = last_velocity_;
            const double prev_accel = last_accel_;

            double desired_accel = dir * amax_;
            const double accel_step = jmax_ * dt_;
            desired_accel = clamp_value(
                desired_accel,
                prev_accel - accel_step,
                prev_accel + accel_step);

            double next_velocity = prev_velocity + desired_accel * dt_;
            next_velocity = clamp_value(next_velocity, -vmax_, vmax_);

            double step = next_velocity * dt_;
            if (std::abs(step) > std::abs(err)) {
                step = err;
                next_velocity = step / dt_;
                desired_accel = (next_velocity - prev_velocity) / dt_;
            }

            double next_output = last_output_ + step;
            next_output = clamp_delta(next_output, last_output_);
            if (use_current_limit) {
                next_output = clamp_cur_delta(next_output, current);
            }

            const double actual_step = next_output - last_output_;
            last_velocity_ = actual_step / dt_;
            last_accel_ = (last_velocity_ - prev_velocity) / dt_;
            return next_output;
        }

        double clamp_delta(double target, double last) const {
            const double delta = target - last;
            if (delta > max_delta_) {
                return last + max_delta_;
            }
            if (delta < -max_delta_) {
                return last - max_delta_;
            }
            return target;
        }

        double clamp_cur_delta(double target, double cur) const {
            const double delta = target - cur;
            if (delta > max_cur_delta_) {
                return cur + max_cur_delta_;
            }
            if (delta < -max_cur_delta_) {
                return cur - max_cur_delta_;
            }
            return target;
        }
};
