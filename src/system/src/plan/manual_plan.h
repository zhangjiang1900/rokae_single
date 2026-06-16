#pragma once
#include "plan.h"
#include "qwheel_data.h"
#include "motion/arm_lowfilter.h"
#include "motion/lowpass_filter.h"
namespace Plan
{
    class ManualPlanClass final : public PlanBaseClass
    {
    private:
        std::vector<FilterParams> loadFilterParamsFromJSON(const std::string &filename);
        // 滤波器：变惯量开关，加速度限制，速度限制，控制周期，最小惯量限制，刚度系数，变惯量增益
        LowPassFilter lowpass_filter_left[7];
        LowPassFilter lowpass_filter_right[7];
        double waist_lim[2][2] = {{00.0, 60.0},   // 俯仰轴软限位：下限0.0，上限60.0（匹配注释有效区间0~60，取安全子区间）
                                  {00.0, 400.0}}; // 升降轴软限位：下限0.0，上限400.0（匹配注释有效区间0~400，取安全子区间）
        LowFilter left_arm_filters[7];            // 左臂低通滤波器
        LowFilter right_arm_filters[7];           // 右臂低通滤波器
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

    public:
        ManualPlanClass();
        ~ManualPlanClass();
        bool hey(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool run(const QWheel::inputStruct &inRef, QWheel::outputStruct &outRef) override;
        bool bye(QWheel::inputStruct &inRef) override;
    };
}