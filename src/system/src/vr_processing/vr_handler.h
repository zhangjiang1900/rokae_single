#ifndef VR_HANDLER_H
#define VR_HANDLER_H

#include <string>
#include <unordered_map>
#include <vector>
#include <chrono>
#include <Eigen/Dense>
#include <array>
#include <iostream>

#include "vr_config.h"

enum class TriggerStyle
{
    NONE = -1,
    RELEASE = 0,
    SHORT_PRESS = 1,
    LONG_PRESS = 2,
    CONTINUOUS_PRESS = 3
};

// 单个按键/触发器的状态
struct VRTrigger
{
    double value = 0.0; // float or int as double
    TriggerStyle style = TriggerStyle::RELEASE;
    std::chrono::steady_clock::time_point log_time = std::chrono::steady_clock::now();
};


struct ArmDelta
{
    bool init_flag;
    bool action_flag;
    Eigen::Vector3d pos_delta;
    Eigen::Matrix3d rot_delta;
    double grab;
    double joystick;
    bool enable;
};

class VRHandler
{
public:
    VRHandler();
    ~VRHandler() = default; 

    void processRawData(
        const std::vector<float> &raw_data,
        ArmDelta &left_out,
        ArmDelta &right_out);

    const std::unordered_map<std::string, VRTrigger> &getTriggerMap() const { return trigger_map_; }

private:
    void reshapeRawData(const std::vector<float>& raw_data, Eigen::Matrix<float, 48, 7> &data_map);
    void updateTriggersFromData(const Eigen::Matrix<float, 48, 7> &data_map);
    void updateBoolTrigger(VRTrigger &t, float key_value, float epsilon = 1e-4);
    void updateContinuousTrigger(VRTrigger &t, float key_value, float epsilon = 1e-4);
    void updateContinuousFloatTrigger(VRTrigger &t, float key_value);

    bool checkKey(const std::string &key_name) const;

    void getPosRotFromData(
        const Eigen::Matrix<float, 48, 7> &data_map,
        bool left_or_right,
        bool raw_data_flag,
        Eigen::Vector3d &pos,
        Eigen::Matrix3d &rot
    );

    Eigen::Vector3d calcDeltaPos(const Eigen::Vector3d &cur, const Eigen::Vector3d &cache) const;
    Eigen::Matrix3d calcDeltaRot(const Eigen::Matrix3d &cur, const Eigen::Matrix3d &cache) const;
    double grabGamma(double raw, double gamma = 0.6, double dead = 0.01) const;

    Eigen::Matrix3d quatToRot(const Eigen::Quaterniond &q) const;
    Eigen::Matrix3d quatVectorToRotationMatrix(const Eigen::Vector4d &quat_vec);
    Eigen::Matrix4d transformMatrix(const Eigen::Matrix4d &T_old);


    Eigen::Vector3d filterPosition(const Eigen::Vector3d &raw_new, Eigen::Vector3d &prev_filtered, double alpha);
    Eigen::Matrix3d filterRotation(const Eigen::Matrix3d &raw_new_mat, Eigen::Quaterniond &prev_filtered_quat, double alpha);

private : 
    VRConfig config_;

    std::unordered_map<std::string, VRTrigger> trigger_map_;

    Eigen::Vector3d temp_left_pos_cache_;
    Eigen::Matrix3d temp_left_rot_cache_;
    Eigen::Vector3d temp_right_pos_cache_;
    Eigen::Matrix3d temp_right_rot_cache_;

    Eigen::Vector3d last_left_pos_cache_;
    Eigen::Matrix3d last_left_rot_cache_;
    Eigen::Vector3d last_right_pos_cache_;
    Eigen::Matrix3d last_right_rot_cache_;

    double left_grab_;
    double right_grab_;

    double LONG_TRIGGER_PHASE;

    bool init_left_arm_;
    bool init_right_arm_;
    bool first_trigger_left_;
    bool first_trigger_right_;
    bool left_action_flag_;
    bool right_action_flag_;
    bool enable_flag_;

    double filter_alpha_pos_ = 0.9; 
    double filter_alpha_rot_ = 0.8; 

    Eigen::Vector3d prev_filtered_left_pos_delta_;
    Eigen::Vector3d prev_filtered_right_pos_delta_;

    Eigen::Quaterniond prev_filtered_left_rot_delta_q_;
    Eigen::Quaterniond prev_filtered_right_rot_delta_q_;
};

#endif // VR_HANDLER_H