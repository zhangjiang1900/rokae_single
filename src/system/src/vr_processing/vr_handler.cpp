#include "vr_handler.h"
#include "vr_config.h"
#include <cmath>
#include <iostream>
#include <Eigen/Geometry>
#include <vector>

using namespace std::chrono;

static inline void ensure_key(std::unordered_map<std::string, VRTrigger> &m, const std::string &k) {
    if (m.find(k) == m.end()) m.emplace(k, VRTrigger());
}

VRHandler::VRHandler()
{
    ensure_key(trigger_map_, "button_A");
    ensure_key(trigger_map_, "button_B");
    ensure_key(trigger_map_, "button_X");
    ensure_key(trigger_map_, "button_Y");
    ensure_key(trigger_map_, "button_LB");
    ensure_key(trigger_map_, "button_RB");
    ensure_key(trigger_map_, "button_LT");
    ensure_key(trigger_map_, "button_RT");
    ensure_key(trigger_map_, "joystick_left");
    ensure_key(trigger_map_, "joystick_right");

    // set last caches to zero/identity
    last_left_pos_cache_.setZero();
    last_right_pos_cache_.setZero();
    last_left_rot_cache_.setIdentity();
    last_right_rot_cache_.setIdentity();

    // set temp caches to identity/zero
    temp_left_pos_cache_.setZero();
    temp_right_pos_cache_.setZero();
    temp_left_rot_cache_.setIdentity();
    temp_right_rot_cache_.setIdentity();

    // ================== 初始化滤波状态 ==================
    prev_filtered_left_pos_delta_.setZero();
    prev_filtered_right_pos_delta_.setZero();
    prev_filtered_left_rot_delta_q_.setIdentity();
    prev_filtered_right_rot_delta_q_.setIdentity();
    

    filter_alpha_pos_ = 0.8; // 位置滤波强度
    filter_alpha_rot_ = 0.7; // 旋转滤波强度 (旋转通常需要更平滑)


    first_trigger_left_ = true;
    first_trigger_right_ = true;
    left_grab_ = 0.0;
    right_grab_ = 0.0;
    LONG_TRIGGER_PHASE = 1.0;
    left_action_flag_ = false;
    right_action_flag_ = false;
    init_left_arm_ = false;
    init_right_arm_ = false;
    enable_flag_ = false;
}

void VRHandler::reshapeRawData(const std::vector<float>& raw_data, Eigen::Matrix<float, 48, 7> &data_map)
{
    if (raw_data.size() != 48 * 7) {
        std::cerr << "VR data size mismatch! Expected 336 floats but got "
                  << raw_data.size() << std::endl;
        return;
    }
    // Eigen::Map<const Eigen::Matrix<float, 48, 7>> map(raw_data.data());
    Eigen::Map<const Eigen::Matrix<float, 48, 7, Eigen::RowMajor>> map(raw_data.data());
    data_map = map;
    // std::cout << "data_map = \n" << data_map << std::endl;
}

// ----------------------------------
void VRHandler::updateBoolTrigger(VRTrigger &t, float key_value, float epsilon)
{
    if (std::abs(key_value - 1.0f) < epsilon) {
        t.value = 1.0f;
        t.style = TriggerStyle::CONTINUOUS_PRESS;
    } else {
        if (t.style == TriggerStyle::CONTINUOUS_PRESS) {
            auto now = steady_clock::now();
            double press_duration = duration<double>(now - t.log_time).count(); // 秒
            if (press_duration < LONG_TRIGGER_PHASE) {
                t.value = 1.0f;
                t.style = TriggerStyle::SHORT_PRESS;
            } else {
                t.value = 1.0f;
                t.style = TriggerStyle::LONG_PRESS;
            }
        } else {
            t.value = 0.0f;
            t.style = TriggerStyle::RELEASE;
            t.log_time = steady_clock::now();
        }
    }
}

void VRHandler::updateContinuousFloatTrigger(VRTrigger &t, float key_value)
{
    if (key_value <= 0.0f) {
        t.value = 0.0f;
        t.style = TriggerStyle::RELEASE;
    } else if (key_value > 1.0f) {
        t.value = 1.0f;
        t.style = TriggerStyle::CONTINUOUS_PRESS;
    } else {
        t.value = key_value;
        t.style = TriggerStyle::CONTINUOUS_PRESS;
    }
}

void VRHandler::updateContinuousTrigger(VRTrigger &t, float key_value, float epsilon)
{
    if (std::abs(key_value - 1.0f) < epsilon) {
        t.value = 1.0f;
        t.style = TriggerStyle::CONTINUOUS_PRESS;
    } else if (std::abs(key_value - 2.0f) < epsilon) {
        t.value = 2.0f;
        t.style = TriggerStyle::CONTINUOUS_PRESS;
    } else if (std::abs(key_value - 3.0f) < epsilon) {
        t.value = 3.0f;
        t.style = TriggerStyle::CONTINUOUS_PRESS;
    } else if (std::abs(key_value - 4.0f) < epsilon) {
        t.value = 4.0f;
        t.style = TriggerStyle::CONTINUOUS_PRESS;
    } else {
        t.value = 0.0f;
        t.style = TriggerStyle::RELEASE;
    }
}



void VRHandler::updateTriggersFromData(const Eigen::Matrix<float, 48, 7> &data_map) {

    updateBoolTrigger(trigger_map_["button_A"], data_map(1,5));
    updateBoolTrigger(trigger_map_["button_B"], data_map(1,1));
    updateBoolTrigger(trigger_map_["button_X"], data_map(1,4));
    updateBoolTrigger(trigger_map_["button_Y"], data_map(1,6));
    updateBoolTrigger(trigger_map_["button_LB"], data_map(1,2));
    updateBoolTrigger(trigger_map_["button_RB"], data_map(1,3));

    updateContinuousFloatTrigger(trigger_map_["button_LT"], data_map(1,0));
    updateContinuousFloatTrigger(trigger_map_["button_RT"], data_map(2,2));
    updateContinuousTrigger(trigger_map_["joystick_left"], data_map(2,1));
    updateContinuousTrigger(trigger_map_["joystick_right"], data_map(2,0));
}


void VRHandler::getPosRotFromData(
    const Eigen::Matrix<float, 48, 7> &data_map,
    bool left_or_right,
    bool raw_data_flag,
    Eigen::Vector3d &pos,
    Eigen::Matrix3d &rot
)
{
    const int left_pos_row_offset = 0; 
    const int right_pos_row_offset = 24;

    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    Eigen::Vector4d quat;

    if (left_or_right) { // 左手
        transform(0,3) = static_cast<double>(data_map(left_pos_row_offset, 0));
        transform(1,3) = static_cast<double>(data_map(left_pos_row_offset, 1));
        transform(2,3) = static_cast<double>(data_map(left_pos_row_offset, 2));

        quat << static_cast<double>(data_map(left_pos_row_offset, 3)),
                static_cast<double>(data_map(left_pos_row_offset, 4)),
                static_cast<double>(data_map(left_pos_row_offset, 5)),
                static_cast<double>(data_map(left_pos_row_offset, 6));

        quat[1] *= -1;
        quat[2] *= -1;
        quat[3] *= -1;

        transform.block<3,3>(0,0) = quatVectorToRotationMatrix(quat);

        if (!raw_data_flag) {
            Eigen::Matrix4d new_transform = transformMatrix(transform);
            pos = new_transform.block<3,1>(0,3);
            rot = new_transform.block<3,3>(0,0);
        } else {
            pos = transform.block<3,1>(0,3);
            rot = transform.block<3,3>(0,0);
        }

    } else { // 右手
        transform(0,3) = static_cast<double>(data_map(right_pos_row_offset, 0));
        transform(1,3) = static_cast<double>(data_map(right_pos_row_offset, 1));
        transform(2,3) = static_cast<double>(data_map(right_pos_row_offset, 2));

        quat << static_cast<double>(data_map(right_pos_row_offset, 3)),
                static_cast<double>(data_map(right_pos_row_offset, 4)),
                static_cast<double>(data_map(right_pos_row_offset, 5)),
                static_cast<double>(data_map(right_pos_row_offset, 6));

        quat[1] *= -1;
        quat[2] *= -1;
        quat[3] *= -1;

        transform.block<3,3>(0,0) = quatVectorToRotationMatrix(quat);

        if (!raw_data_flag) {
            Eigen::Matrix4d new_transform = transformMatrix(transform);
            pos = new_transform.block<3,1>(0,3);
            rot = new_transform.block<3,3>(0,0);
        } else {
            pos = transform.block<3,1>(0,3);
            rot = transform.block<3,3>(0,0);
        }
    }
}

// check_key
bool VRHandler::checkKey(const std::string &key_name) const {
    auto it = config_.func_mapping.mapping.find(key_name);
    if (it == config_.func_mapping.mapping.end()) return false;
    const VRKeyTriggerSetting &b = it->second;

    auto jt = trigger_map_.find(b.key);
    if (jt == trigger_map_.end()) return false;
    const VRTrigger &t = jt->second;

    TriggerStyle expect_style =
    static_cast<TriggerStyle>(config_.trigger_style.at(b.trigger));

    if (b.value < 0.0) {
        return (t.value > 0.0 && t.style == expect_style);
    } else {
        int intv = static_cast<int>(std::round(t.value));
        if (intv == static_cast<int>(std::round(b.value)) && t.style == expect_style) return true;
        return false;
    }
}

Eigen::Matrix3d VRHandler::quatToRot(const Eigen::Quaterniond &q) const {
    return q.normalized().toRotationMatrix();
}

Eigen::Vector3d VRHandler::calcDeltaPos(const Eigen::Vector3d &cur, const Eigen::Vector3d &cache) const {
    return cur - cache;
}

Eigen::Matrix3d VRHandler::calcDeltaRot(const Eigen::Matrix3d &cur, const Eigen::Matrix3d &cache) const {
    return cur.inverse() * cache;
}

double VRHandler::grabGamma(double raw, double gamma, double dead) const {
    double x = std::max(0.0, std::min(1.0, raw));
    if (x < dead) return 0.0;
    if (x >= 1.0 - dead * 10.0) return x;
    return std::pow(x, gamma);
}

// ================== 新增：平滑滤波算法实现 ==================

// 位置：一阶低通滤波 (Exponential Moving Average)
Eigen::Vector3d VRHandler::filterPosition(const Eigen::Vector3d &raw_new, Eigen::Vector3d &prev_filtered, double alpha)
{
    // y[k] = alpha * x[k] + (1 - alpha) * y[k-1]
    Eigen::Vector3d filtered = alpha * raw_new + (1.0 - alpha) * prev_filtered;
    prev_filtered = filtered; // 更新历史
    return filtered;
}

// 旋转：四元数球面线性插值 (SLERP)
Eigen::Matrix3d VRHandler::filterRotation(const Eigen::Matrix3d &raw_new_mat, Eigen::Quaterniond &prev_filtered_quat, double alpha)
{
    Eigen::Quaterniond target_quat(raw_new_mat);
    
    // 确保四元数最短路径插值 (防止转 350度 变成 -10度 时的抖动)
    if (prev_filtered_quat.dot(target_quat) < 0.0) {
        target_quat.coeffs() = -target_quat.coeffs();
    }

    // SLERP 插值
    // current = prev.slerp(alpha, target)
    // 注意：slerp的参数t通常定义为从a到b的比例。这里我们将raw作为目标，利用alpha逐渐逼近。
    Eigen::Quaterniond filtered_quat = prev_filtered_quat.slerp(alpha, target_quat);
    filtered_quat.normalize(); // 归一化防止误差积累

    prev_filtered_quat = filtered_quat; // 更新历史
    return filtered_quat.toRotationMatrix();
}


// ----------------- main processing -----------------
void VRHandler::processRawData(
    const std::vector<float> &raw_data,
    ArmDelta &left_out,
    ArmDelta &right_out
)
{
    Eigen::Vector3d VR_left_pos;
    Eigen::Matrix3d VR_left_rot;
    Eigen::Vector3d VR_right_pos;
    Eigen::Matrix3d VR_right_rot;
    
    // init_left_arm_ = false;
    // init_right_arm_ = false;

    Eigen::Matrix<float, 48, 7> data_map;
    reshapeRawData(raw_data, data_map);

    updateTriggersFromData(data_map); // get  trigger_map_
    getPosRotFromData(data_map, true, false, VR_left_pos, VR_left_rot);  // 左手
    getPosRotFromData(data_map, false, false, VR_right_pos, VR_right_rot); // 右手

    // left arm progress
    // [DIAG] button_X 溯源：在最源头打印 init_left_arm(button_X) 的上升沿与原始位 data_map(1,4)。
    // 若"没按 X 也回 home"，这里能看到原始数据是否把 X 误读成按下(≈1.0)。
    {
        const bool x_now = checkKey("init_left_arm");
        static bool s_prev_x = false;
        if (x_now && !s_prev_x) {
            std::cout << "[DIAG][vr_handler] button_X 上升沿(init_left_arm) raw data_map(1,4)="
                      << data_map(1, 4) << std::endl;
        }
        s_prev_x = x_now;
    }
    if (checkKey("init_left_arm")) {
        init_left_arm_ = true;
        left_action_flag_ = false;
    }else{
        init_left_arm_ = false;
    }

    if (checkKey("left_arm_quit")){
        first_trigger_left_ = true;
        left_action_flag_ = false;
    }
    
    if (!init_left_arm_) {
        if (checkKey("left_arm_action")) {
            // 没有触发 X/home，且正在按住 LB
            // 第一次按下 LB 时，记录当前手柄位姿作为 VR 增量的零点
            if (first_trigger_left_) {
                temp_left_pos_cache_ = VR_left_pos;
                temp_left_rot_cache_ = VR_left_rot;
                first_trigger_left_ = false;
                prev_filtered_left_pos_delta_.setZero();
                prev_filtered_left_rot_delta_q_.setIdentity();
            }
            // 当前手柄位姿 - LB 按下瞬间的手柄位姿 = 累计 VR 增量

            Eigen::Vector3d raw_dpos = calcDeltaPos(VR_left_pos, temp_left_pos_cache_);
            Eigen::Matrix3d raw_drot = calcDeltaRot(VR_left_rot, temp_left_rot_cache_);
             // 对 VR 增量做一层滤波，然后输出给上层
            last_left_pos_cache_ = filterPosition(raw_dpos, prev_filtered_left_pos_delta_, filter_alpha_pos_);
            last_left_rot_cache_ = filterRotation(raw_drot, prev_filtered_left_rot_delta_q_, filter_alpha_rot_);

            left_action_flag_ = true;

        } else { //没初始化，也没按LB
            // 没有触发 X/home，也没有按 LB
            // 清空 VR 增量，并允许下一次 LB 重新记录手柄锚点
            last_left_pos_cache_ = Eigen::Vector3d::Zero();
            last_left_rot_cache_ = Eigen::Matrix3d::Identity();
            first_trigger_left_ = true;
            left_action_flag_ = false;
            prev_filtered_left_pos_delta_.setZero();
            prev_filtered_left_rot_delta_q_.setIdentity();
        }

    } else { // 初始化状态，输出零增量，按下X
        // 当前检测到 X/home 命令
        // 此时禁止 LB 跟随输出，清空增量，让上层只执行回 home
        last_left_pos_cache_ = Eigen::Vector3d::Zero();
        last_left_rot_cache_ = Eigen::Matrix3d::Identity();
        first_trigger_left_ = true;
        prev_filtered_left_pos_delta_.setZero();
        prev_filtered_left_rot_delta_q_.setIdentity();
        left_action_flag_ = false;
    }

    if (checkKey("left_grab_action")) {
        auto jt = trigger_map_.find(config_.func_mapping.mapping.at("left_grab_action").key);
        if (jt != trigger_map_.end()) left_grab_ = grabGamma(jt->second.value);
    } else {
        left_grab_ = 0.0;
    }
    
    left_out.action_flag = left_action_flag_;
    left_out.init_flag = init_left_arm_;
    left_out.pos_delta = last_left_pos_cache_ * 1000.0;
    left_out.rot_delta = last_left_rot_cache_;
    left_out.grab = left_grab_;
    left_out.joystick = trigger_map_.at("joystick_left").value;

    // right arm progress 
    if (checkKey("init_right_arm")) {
        init_right_arm_ = true;
        right_action_flag_ = false;
    }else{
        init_right_arm_ = false;
    }

    if (checkKey("right_arm_quit")){
        first_trigger_right_ = true;
        right_action_flag_ = false;
    }
    if (checkKey("enable")){
        enable_flag_ = true;
    }else{
        enable_flag_ = false;
    }


    if (!init_right_arm_) {
        if (checkKey("right_arm_action")) {
            if (first_trigger_right_) {
                temp_right_pos_cache_ = VR_right_pos;
                temp_right_rot_cache_ = VR_right_rot;
                first_trigger_right_ = false;
                // Reset filters
                prev_filtered_right_pos_delta_.setZero();
                prev_filtered_right_rot_delta_q_.setIdentity();
            }
            Eigen::Vector3d raw_dpos = calcDeltaPos(VR_right_pos, temp_right_pos_cache_);
            Eigen::Matrix3d raw_drot = calcDeltaRot(VR_right_rot, temp_right_rot_cache_);

            // Apply Filter
            last_right_pos_cache_ = filterPosition(raw_dpos, prev_filtered_right_pos_delta_, filter_alpha_pos_);
            last_right_rot_cache_ = filterRotation(raw_drot, prev_filtered_right_rot_delta_q_, filter_alpha_rot_);

            right_action_flag_ = true;
        } else {
            last_right_pos_cache_ = Eigen::Vector3d::Zero();
            last_right_rot_cache_ = Eigen::Matrix3d::Identity();
            first_trigger_right_ = true;
            prev_filtered_right_pos_delta_.setZero();
            prev_filtered_right_rot_delta_q_.setIdentity();
            right_action_flag_ = false;
        }

    } else {
        last_right_pos_cache_ = Eigen::Vector3d::Zero();
        last_right_rot_cache_ = Eigen::Matrix3d::Identity();
        first_trigger_right_ = true;
        right_action_flag_ = false;
        prev_filtered_right_pos_delta_.setZero();
        prev_filtered_right_rot_delta_q_.setIdentity();
    }

    if (checkKey("right_grab_action")) {
        auto jt = trigger_map_.find(config_.func_mapping.mapping.at("right_grab_action").key);
        if (jt != trigger_map_.end()) right_grab_ = grabGamma(jt->second.value);
    } else {
        right_grab_ = 0.0;
    }

    right_out.action_flag = right_action_flag_;
    right_out.init_flag = init_right_arm_;
    right_out.pos_delta = last_right_pos_cache_ * 1000.0;
    right_out.rot_delta = last_right_rot_cache_;
    right_out.grab = right_grab_;
    right_out.joystick = trigger_map_.at("joystick_right").value;
    right_out.enable = enable_flag_;
}


Eigen::Matrix3d VRHandler::quatVectorToRotationMatrix(const Eigen::Vector4d &quat_vec)
{
    //  w, x, y, z
    Eigen::Quaterniond q(quat_vec[0], quat_vec[1], quat_vec[2], quat_vec[3]);
    return q.normalized().toRotationMatrix();
}


Eigen::Matrix4d VRHandler::transformMatrix(const Eigen::Matrix4d &T_old)
{
    Eigen::Matrix3d R_change;
    R_change << 0, 0, 1,
               -1, 0, 0,
                0, 1, 0;

    Eigen::Matrix3d R_old = T_old.block<3,3>(0,0);
    Eigen::Vector3d t_old = T_old.block<3,1>(0,3);

    Eigen::Matrix4d T_new = Eigen::Matrix4d::Identity();
    T_new.block<3,3>(0,0) = R_change * R_old * R_change.transpose();
    T_new.block<3,1>(0,3) = R_change * t_old;

    return T_new;
}
