#pragma once
#include "plan.h"
#include "qwheel_data.h"
#include "qwheel_error.h"
#include <rclcpp/rclcpp.hpp>
#include "motion/smooth_filter.h"
#include "motion/robot_kinematic.h"
#include "motion/arm_lowfilter.h"
#include "motion/lowpass_filter.h"
#include "motion/qwheel_motion.h"
#include <cstdio>
#include <cstdlib>
#include <ctime>
#include <vector>
#include <string>
#include <fstream>
#include <sstream>
#include <algorithm>
#include "smooth_transition.h"
#include "oscillator_simple.h"
#include "vr_processing/vr_handler.h"

#include <cmath> // 添加cmath头文件
#define TEST
namespace Plan
{
    class RemotePlanClass final : public PlanBaseClass
    {
    private:
        ArmDelta vr_delta_pose_left, vr_delta_pose_right;
        bool flag_remote_left = true, flag_remote_right = true;
        // double joints_cache_left[7] = {deg2rad(122.121), deg2rad(-73.219), deg2rad(-98.875), deg2rad(-99.444), deg2rad(15.417), deg2rad(-24.008), deg2rad(63.438)},
        // joints_cache_right[7] = {deg2rad(-122.169), deg2rad(-71.488), deg2rad(96.319), deg2rad(-98.430), deg2rad(-6.644), deg2rad(25.032), deg2rad(-58.550)};
        double joints_cache_left[7] = {deg2rad(130.000), deg2rad(-75.000), deg2rad(-105.000), deg2rad(-100.000), deg2rad(5.000), deg2rad(-30.000), deg2rad(70.000)},
               joints_cache_right[7] = {deg2rad(-130.000), deg2rad(-75.000), deg2rad(105.000), deg2rad(-100.000), deg2rad(-5.000), deg2rad(30.000), deg2rad(-70.000)};
        double joints_left_exp[7] = {deg2rad(130.000), deg2rad(-75.000), deg2rad(-105.000), deg2rad(-100.000), deg2rad(5.000), deg2rad(-30.000), deg2rad(70.000)},
               joints_right_exp[7] = {deg2rad(-130.000), deg2rad(-75.000), deg2rad(105.000), deg2rad(-100.000), deg2rad(-5.000), deg2rad(30.000), deg2rad(-70.000)};
        int count = 0;
        double vr_init[7] = {0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0};
        QWheelMotion qm;
        bool first_ = true;
        bool back_home = true;
        LowPassFilter lowpass_filter_left[7];
        LowPassFilter lowpass_filter_right[7];
        int _state = 0;                       // 0:预备回原位 1：滤波初始化赋值 2：滤波初始化完成 3：回原位 4：遥操作
        const double STEP_SIZE = 0.00001;     // 每个控制周期的最大移动步长
        double current_left_joints[7] = {0};  // 过渡过程中左臂当前位置
        double current_right_joints[7] = {0}; // 过渡过程中右臂当前位置
        double tp[2][7];
        // // 收肘姿态
        double init_joint[2][7] = {{deg2rad(130.000), deg2rad(-75.000), deg2rad(-105.000), deg2rad(-100.000), deg2rad(5.000), deg2rad(-30.000), deg2rad(70.000)},
                                    {deg2rad(-130.000), deg2rad(-75.000), deg2rad(105.000), deg2rad(-100.000), deg2rad(-5.000), deg2rad(30.000), deg2rad(-70.000)}};
        SimpleOscillator oscillator[7];
        // 左臂为0
        // double init_joint[2][7] = {{deg2rad(50), deg2rad(-20), deg2rad(-70), deg2rad(-70), deg2rad(25), deg2rad(0), deg2rad(20)},
        //                            {deg2rad(-122.169), deg2rad(-71.488), deg2rad(96.319), deg2rad(-98.430), deg2rad(-6.644), deg2rad(25.032), deg2rad(-58.550)}};

        bool hey_first_ = true;

        double waist_offs[2] = {0.1, 0.8};       // 腰部增量 0:俯仰(最大有效值：0～60.0) 1:升降（最大有效值:0~400.0）
        double waist_lim[2][2] = {{0.0, 60.0},   // 俯仰轴软限位：下限0.0，上限60.0（匹配注释有效区间0~60，取安全子区间）
                                  {0.0, 400.0}}; // 升降轴软限位：下限0.0，上限400.0（匹配注释有效区间0~400，取安全子区间）
        double start_pos[2][7];
        MeanSmoother smoother_filter[2][7];
        // 首次平滑过渡 到原位
        bool left_arm_at_home = false;  // 左臂所有关节是否在原位
        bool right_arm_at_home = false; // 右臂所有关节是否在原位
        bool left_back_home = true;     // 左臂回原位请求
        bool right_back_home = true;    // 右臂回原位请求
        bool waist_ctrl_flag = false;
        double EPSILON = 0.01; // 允许误差
        SmoothTransition transition[2][7];
        // bool use_filter = true;
        bool use_filter = false;

        LowFilter left_arm_filters[7];  // 左臂低通滤波器
        LowFilter right_arm_filters[7]; // 右臂低通滤波器

        double dt = 0.008; // 控制周期 1ms
        std::vector<FilterParams> loadFilterParamsFromJSON(const std::string &filename);
        // 滤波器：变惯量开关，加速度限制，速度限制，控制周期，最小惯量限制，刚度系数，变惯量增益

        inline std::string trim(const std::string &str) const
        {
            size_t start = str.find_first_not_of(" \t\n\r");
            size_t end = str.find_last_not_of(" \t\n\r");
            if (start == std::string::npos || end == std::string::npos)
                return "";
            return str.substr(start, end - start + 1);
        }

        // 辅助函数：解析JSON值
        inline double parseJsonValue(const std::string &valueStr)
        {
            std::string trimmed = trim(valueStr);
            if (trimmed.empty())
                return 0.0;
            return std::stod(trimmed);
        }

        // VR 处理器
        VRHandler vr_handler_;
        ArmDelta left_remote_cmd_;
        ArmDelta right_remote_cmd_;

    public:
        RemotePlanClass();
        ~RemotePlanClass();
        bool hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool bye(QWheel::inputStruct &inRef) override;
    };

}