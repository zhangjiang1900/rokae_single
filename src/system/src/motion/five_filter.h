#pragma once

#include <cmath>

class QuinticFilter {
private:
    // 这里的 alpha 不再是一阶低通权重
    // 而是五次插值进度 s 每次增加的步长
    // s = s + alpha
    double alpha;

    double last_output;
    bool is_initialized;

    // 每次输出相对于上一次输出的最大变化
    // 如果 max_delta <= 0，则不启用这个限制
    double max_delta;

    // 输出目标相对于机器人当前反馈 current 的最大差值
    // 如果 max_cur_delta <= 0，则不启用这个限制
    double max_cur_delta = 1.5;

    // 五次多项式插值起点和终点
    double q_start;
    double q_target;

    // 归一化进度，范围 [0, 1]
    double s;

    // 当前是否正在插值
    bool is_moving;

    // 判断目标是否变化
    double target_epsilon;

public:
    QuinticFilter(
        double alpha_ = 0.001,
        double max_d = 0.01
    ) : alpha(alpha_),
        last_output(0.0),
        is_initialized(false),
        max_delta(max_d),
        q_start(0.0),
        q_target(0.0),
        s(1.0),
        is_moving(false),
        target_epsilon(1e-6) {
        
        if (alpha <= 0.0 || alpha > 1.0) {
            alpha = 0.001;
        }
    }

    void init(double current) {
        last_output = current;

        q_start = current;
        q_target = current;

        s = 1.0;
        is_moving = false;
        is_initialized = true;
    }

    double update(double target, double current) {
        if (!is_initialized) {
            init(current);
        }

        // 如果目标变化，则从当前输出点重新规划一条五次曲线
        if (std::fabs(target - q_target) > target_epsilon) {
            q_start = last_output;
            q_target = target;
            s = 0.0;
            is_moving = true;
        }

        if (!is_moving) {
            double limited_cur_output = clamp_cur_delta(last_output, current);
            last_output = limited_cur_output;
            return last_output;
        }

        // 推进归一化进度
        s += alpha;

        if (s > 1.0) {
            s = 1.0;
        }

        // 真正的五次多项式插值
        double h = quintic_smooth(s);
        double raw_output = q_start + (q_target - q_start) * h;

        // 限制相对于上一次输出的最大变化
        double limited_output = clamp_delta(raw_output, last_output);

        // 限制相对于机器人当前反馈的最大差值
        double limited_cur_output = clamp_cur_delta(limited_output, current);

        last_output = limited_cur_output;

        // 如果 s 已经到 1，并且输出也足够接近目标，则结束
        if (s >= 1.0 && std::fabs(last_output - q_target) <= target_epsilon) {
            last_output = q_target;
            is_moving = false;
        }

        return last_output;
    }

    double update(double target) {
        if (!is_initialized) {
            init(target);
        }

        // 如果目标变化，则从当前输出点重新规划一条五次曲线
        if (std::fabs(target - q_target) > target_epsilon) {
            q_start = last_output;
            q_target = target;
            s = 0.0;
            is_moving = true;
        }

        if (!is_moving) {
            return last_output;
        }

        s += alpha;

        if (s > 1.0) {
            s = 1.0;
        }

        double h = quintic_smooth(s);
        double raw_output = q_start + (q_target - q_start) * h;

        double limited_output = clamp_delta(raw_output, last_output);

        last_output = limited_output;

        if (s >= 1.0 && std::fabs(last_output - q_target) <= target_epsilon) {
            last_output = q_target;
            is_moving = false;
        }

        return last_output;
    }

    double get() const {
        return last_output;
    }

    bool moving() const {
        return is_moving;
    }

    double get_progress() const {
        return s;
    }

    void set_alpha(double new_alpha) {
        if (new_alpha > 0.0 && new_alpha <= 1.0) {
            alpha = new_alpha;
        }
    }

    void set_max_delta(double new_max_delta) {
        max_delta = new_max_delta;
    }

    void set_cur_delta(double new_max_cur_delta) {
        max_cur_delta = new_max_cur_delta;
    }

    void set_target_epsilon(double eps) {
        if (eps > 0.0) {
            target_epsilon = eps;
        }
    }

private:
    double quintic_smooth(double x) const {
        if (x <= 0.0) {
            return 0.0;
        }

        if (x >= 1.0) {
            return 1.0;
        }

        double x2 = x * x;
        double x3 = x2 * x;
        double x4 = x3 * x;
        double x5 = x4 * x;

        return 10.0 * x3 - 15.0 * x4 + 6.0 * x5;
    }

    double clamp_delta(double target, double last) const {
        if (max_delta <= 0.0) {
            return target;
        }

        double delta = target - last;

        if (delta > max_delta) {
            return last + max_delta;
        } else if (delta < -max_delta) {
            return last - max_delta;
        }

        return target;
    }

    double clamp_cur_delta(double target, double cur) const {
        if (max_cur_delta <= 0.0) {
            return target;
        }

        double delta = target - cur;

        if (delta > max_cur_delta) {
            return cur + max_cur_delta;
        } else if (delta < -max_cur_delta) {
            return cur - max_cur_delta;
        }

        return target;
    }
};