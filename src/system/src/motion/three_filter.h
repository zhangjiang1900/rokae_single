#pragma once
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

    double x1, x2, x3;   // position, velocity, acceleration
    bool is_initialized;

    double dt;

    // 物理约束
    double max_vel;
    double max_acc;
    double max_jerk;

    double max_error; // target 与 current 偏差限制

    // 控制参数（类似PD）
    double kp;
    double kd;

    // 兼容 lowpass_filter_rokae.h 的初始化接口
    double alpha_compat;
    double max_delta_compat;
    double max_cur_delta_compat;

public:
    LowPassFilter(
        double dt_ = 0.001,
        double kp_ = 100.0,
        double kd_ = 20.0,
        double max_v = 2.0,
        double max_a = 10.0,
        double max_j = 100.0,
        double max_e = 0.5
    )
        : dt(dt_),
          kp(kp_), kd(kd_),
          max_vel(max_v),
          max_acc(max_a),
          max_jerk(max_j),
          max_error(max_e),
          is_initialized(false),
          alpha_compat(0.5),
          max_delta_compat(0.01),
          max_cur_delta_compat(max_e) {}

    void init(double current) {
        x1 = current;
        x2 = 0.0;
        x3 = 0.0;
        is_initialized = true;
    }

    void init(double current, int joint_index) {
        set_joint_index(joint_index);
        init(current);
    }

    double update(double target, double current) {
        if (!is_initialized) {
            init(current);
        }

        // ===== 1. 限制 target（防跳变）=====
        double error_tc = target - current;
        if (error_tc > max_error) target = current + max_error;
        if (error_tc < -max_error) target = current - max_error;

        // ===== 2. 位置误差 =====
        double e = target - x1;

        // ===== 3. 期望加速度（PD形式）=====
        double a_des = kp * e - kd * x2;

        // ===== ⭐ 4. jerk限制（核心！）=====
        double j = a_des - x3;

        double j_limit = max_jerk * dt;

        if (j > j_limit) j = j_limit;
        if (j < -j_limit) j = -j_limit;

        x3 += j;

        // ===== 5. 加速度限制 =====
        if (x3 > max_acc) x3 = max_acc;
        if (x3 < -max_acc) x3 = -max_acc;

        // ===== 6. 更新速度 =====
        x2 += x3 * dt;

        if (x2 > max_vel) x2 = max_vel;
        if (x2 < -max_vel) x2 = -max_vel;

        // ===== 7. 更新位置 =====
        x1 += x2 * dt;

        // ===== 8. 防止漂离 current（工程关键）=====
        double drift = x1 - current;
        if (std::fabs(drift) > max_error) {
            x1 = current + (drift > 0 ? max_error : -max_error);
        }

        return x1;
    }

    double update(double target) {
        if (!is_initialized) {
            init(target);
        }
        return update(target, x1);
    }

    double get() const { return x1; }
    double get_position() const { return x1; }
    double get_velocity() const { return x2; }
    double get_acceleration() const { return x3; }

    void set_alpha(double new_alpha) {
        if (new_alpha > 0.0 && new_alpha < 1.0) {
            alpha_compat = new_alpha;
        }
    }

    void set_max_delta(double new_max_delta) {
        if (new_max_delta > 0.0) {
            max_delta_compat = new_max_delta;
        }
    }

    void set_cur_delta(double new_max_cur_delta) {
        if (new_max_cur_delta > 0.0) {
            max_cur_delta_compat = new_max_cur_delta;
            max_error = new_max_cur_delta;
        }
    }

    void set_dt(double new_dt) {
        if (new_dt > 0.0) {
            dt = new_dt;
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
            max_vel = vmax;
        }
        if (amax > 0.0) {
            max_acc = amax;
        }
        if (jmax > 0.0) {
            max_jerk = jmax;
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
};

