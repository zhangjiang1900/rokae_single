#pragma once

class LowPassFilter {
    private:
        double alpha;
        double last_output;
        bool is_initialized;
        double max_delta;
        double max_cur_delta = 1.5;

    public:
        LowPassFilter(
            double alpha_ = 0.5,
            double max_d = 0.01
        ) : alpha(alpha_),
            max_delta(max_d),
            is_initialized(false) {
            if (alpha <= 0.0 || alpha >= 1.0) {
                alpha = 0.5;
            }
            if (max_delta <= 0.0) {
                max_delta = 0.01;
            }
        }

        void init(double current) {
            last_output = current;
            is_initialized = true;
        }

        double update(double target, double current) {
            if (!is_initialized) {
                init(current);
            }

            double filtered_target = alpha * target + (1 - alpha) * last_output;
            double limited_output = clamp_delta(filtered_target, last_output);
            double limited_cur_output = clamp_cur_delta(limited_output, current);
            last_output = limited_cur_output;
            return last_output;
        }

        double update(double target) {
            if (!is_initialized) {
                init(target);
            }

            double filtered_target = alpha * target + (1 - alpha) * last_output;
            double limited_output = clamp_delta(filtered_target, last_output);
            last_output = limited_output;
            return last_output;
        }

        double get() const {
            return last_output;
        }

        void set_alpha(double new_alpha) {
            if (new_alpha > 0.0 && new_alpha < 1.0) {
                alpha = new_alpha;
            }
        }

        void set_max_delta(double new_max_delta) {
            if (new_max_delta > 0.0) {
                max_delta = new_max_delta;
            }
        }

        void set_cur_delta(double new_max_cur_delta) {
            max_cur_delta = new_max_cur_delta;
        }

    private:
        double clamp_delta(double target, double last) {
            double delta = target - last;
            if (delta > max_delta) {
                return last + max_delta;
            }
            else if (delta < -max_delta) {
                return last - max_delta;
            }
            return target;
        }

        double clamp_cur_delta(double target, double cur) {
            double delta = target - cur;
            if (delta > max_cur_delta) {
                return cur + max_cur_delta;
            }
            else if (delta < -max_cur_delta) {
                return cur - max_cur_delta;
            }
            return target;
        }
};
