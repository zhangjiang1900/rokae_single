#ifndef VR_CONFIG_H
#define VR_CONFIG_H

#include <string>
#include <unordered_map>

// -------------------------------------------
// VR 按键触发配置
// -------------------------------------------
struct VRKeyTriggerSetting
{
    std::string key;     // "Button_LB"
    std::string trigger; // "continuous"
    int value;           // 1 / 0 / -1 (float)
};

struct VRFunctionMapping
{
    std::unordered_map<std::string, VRKeyTriggerSetting> mapping;

    VRFunctionMapping()
    {
        mapping["init_left_arm"] = {"button_X", "short", 1};
        mapping["init_right_arm"] = {"button_A", "short", 1};

        mapping["left_arm_action"] = {"button_LB", "continuous", 1};
        mapping["right_arm_action"] = {"button_RB", "continuous", 1};

        mapping["left_arm_quit"] = {"button_LB", "release", 0};
        mapping["right_arm_quit"] = {"button_RB", "release", 0};

        mapping["left_grab_action"] = {"button_LT", "continuous", -1};
        mapping["right_grab_action"] = {"button_RT", "continuous", -1};

        mapping["enable"] = {"button_B", "short", 1};
    }
};

// -------------------------------------------
// VR 配置固化类
// -------------------------------------------
struct VRConfig
{
    // 初始位姿
    double left_init_pos[3] = {0.0, 0.0, 0.0};
    double left_init_quat[4] = {1.0, 0.0, 0.0, 0.0};

    double right_init_pos[3] = {0.0, 0.0, 0.0};
    double right_init_quat[4] = {1.0, 0.0, 0.0, 0.0};

    bool publish_raw_data = false;

    VRFunctionMapping func_mapping;

    // 触发风格映射
    std::unordered_map<std::string, int> trigger_style = {
        {"continuous", 3},
        {"long", 2},
        {"short", 1},
        {"release", 0},
        {"none", -1}};
};

#endif // VR_CONFIG_H
