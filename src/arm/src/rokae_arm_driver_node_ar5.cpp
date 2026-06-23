#include "rokae_arm_driver_node_ar5.h"
#include "path_utils.h"
#include "rokae_vr_sim_udp_samples.h"
#include "rokae_kinematic_solver.hpp"
#include "rokae/planner.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <ctime>
#include <Eigen/Geometry>
#include <fstream>
#include <future>
#include <iomanip>
#include <sstream>

namespace
{
    
constexpr double deg_to_rad_local(double deg)
{
    return deg * M_PI / 180.0;
}

constexpr double rad_to_deg_local(double rad)
{
    return rad * 180.0 / M_PI;
}

constexpr int kArmDof = 7;
constexpr int kVrWriterPeriodMs = 8;
constexpr int kElapsedTightMs = 6;
constexpr int kElapsedSevereMs = 30;
constexpr double kHomeReachTolRad = deg_to_rad_local(1);
constexpr double kFilterDt = 0.008;
constexpr double kFilterAlpha = 1.0;
constexpr double kFilterMinDuration = 0.30; //0.3
constexpr double kFilterTargetEpsRad = deg_to_rad_local(0.5); //5deg
constexpr double kFilterDurationScale = 1; //1.0
constexpr double kV2TargetAcceptTolRad = deg_to_rad_local(10);
const std::string kStage1JsonPath = wheel_utils::rokae_path("src/config/arm_config/vr_filter_stage1.json");
constexpr std::array<double, kArmDof> kFilterMaxDeltaDeg = {
    0.7, 0.7, 0.7, 0.7, 0.7, 0.7, 0.7};
constexpr std::array<double, kArmDof> kFilterCurDeltaDeg = {
    15.0, 15.0, 15.0, 15.0, 15.0, 15.0, 15.0};
constexpr std::array<double, kArmDof> kFilterVmaxDeg = {
    175.0, 175.0, 270.0, 270.0, 240.0, 240.0, 240.0};
constexpr std::array<double, kArmDof> kFilterAmaxDeg = {
    1300.0, 1000.0, 2500.0, 2500.0, 5000.0, 5000.0, 5000.0};
constexpr std::array<double, kArmDof> kFilterJmaxDeg = {
    13000.0, 10000.0, 20000.0, 20000.0, 40000.0, 40000.0, 40000.0};

struct ArmNodeLocalIKSolution
{
    std::vector<Vector7d> q_all;
    bool ik_success = false;
    Vector7d q_end = Vector7d::Zero();
    std::string err_msg;
};

void write_sim_udp_samples_manifest()
{
    std::ofstream os(wheel_utils::rokae_path("src/arm/src/rokae_vr_sim_udp_samples_manifest.csv"),
                     std::ios::out | std::ios::trunc);
    if (!os.is_open()) {
        return;
    }

    os << "index,name,left_raw_x_m,left_raw_y_m,left_raw_z_m,left_qw,left_qx,left_qy,left_qz,left_lb,"
       << "final_rokae_x_mm,final_rokae_y_mm,final_rokae_z_mm\n";
    for (size_t i = 0; i < rokae_vr_sim::kSimUdpSamples.size(); ++i) {
        const auto &sample = rokae_vr_sim::kSimUdpSamples[i];
        os << i
           << "," << sample.name
           << "," << sample.left_raw_x_m
           << "," << sample.left_raw_y_m
           << "," << sample.left_raw_z_m
           << "," << sample.left_qw
           << "," << sample.left_qx
           << "," << sample.left_qy
           << "," << sample.left_qz
           << "," << (sample.left_lb ? 1 : 0)
           << "," << sample.left_raw_z_m * 1000.0
           << "," << -sample.left_raw_y_m * 1000.0
           << "," << -sample.left_raw_x_m * 1000.0
           << "\n";
    }
}


std::array<double, kArmDof> home_joint_rad()
{
    return {
        deg_to_rad_local(0.0),
        deg_to_rad_local(30.0),
        deg_to_rad_local(0.0),
        deg_to_rad_local(60.0),
        deg_to_rad_local(0.0),
        deg_to_rad_local(0.0),
        deg_to_rad_local(0.0),
    };
}

std::string now_string_ms()
{
    const auto now = std::chrono::system_clock::now();
    const auto t = std::chrono::system_clock::to_time_t(now);
    const auto ms =
        std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) %
        1000;
    std::tm tm_now{};
    localtime_r(&t, &tm_now);
    std::ostringstream oss;
    oss << std::put_time(&tm_now, "%F %T")
        << "." << std::setw(3) << std::setfill('0') << ms.count();
    return oss.str();
}

std::string fmt_joint_deg(const std::array<double, kArmDof> &q, int precision = 3)
{
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < kArmDof; ++i) {
        oss << std::fixed << std::setprecision(precision) << rad_to_deg_local(q[i]);
        if (i + 1 != kArmDof) {
            oss << ", ";
        }
    }
    oss << "]";
    return oss.str();
}

std::string fmt_vec3(const Eigen::Vector3d &v, int precision = 3)
{
    std::ostringstream oss;
    oss << "["
        << std::fixed << std::setprecision(precision)
        << v.x() << ", " << v.y() << ", " << v.z() << "]";
    return oss.str();
}

Eigen::Vector3d rotation_to_rotvec_deg(const Eigen::Matrix3d &rot)
{
    Eigen::AngleAxisd angle_axis(rot);
    Eigen::Vector3d rotvec = angle_axis.axis() * angle_axis.angle();
    if (!rotvec.allFinite()) {
        rotvec.setZero();
    }
    return rotvec * 180.0 / M_PI;
}

std::string fmt_rotvec_deg(const Eigen::Matrix3d &rot, int precision = 2)
{
    return fmt_vec3(rotation_to_rotvec_deg(rot), precision);
}

std::string classify_sol_fail_reason(const std::string &err_msg,
                                     bool ik_success,
                                     bool same_to_q_now_left)
{
    if (same_to_q_now_left && ik_success) {
        return "not-a-fail: solver_success_and_same_to_q_now_left";
    }
    if (ik_success) {
        return "solver_success";
    }

    if (err_msg.find("joint limits") != std::string::npos ||
        err_msg.find("violate VFA7 joint limits") != std::string::npos) {
        return "joint_limit_violation";
    }
    if (err_msg.find("workspace") != std::string::npos ||
        err_msg.find("out of workspace") != std::string::npos ||
        err_msg.find("too close to shoulder") != std::string::npos) {
        return "workspace_or_reachability";
    }
    if (err_msg.find("continuity") != std::string::npos) {
        return "continuity_reject";
    }
    if (err_msg.find("singularity") != std::string::npos ||
        err_msg.find("Singularity") != std::string::npos) {
        return "singularity";
    }
    if (err_msg.find("move distance too large") != std::string::npos) {
        return "move_distance_too_large";
    }
    if (err_msg.find("No IK solution") != std::string::npos) {
        return "no_ik_solution";
    }
    if (err_msg.find("returned-q_prev") != std::string::npos ||
        err_msg.find("keep seed") != std::string::npos) {
        return "seed_held_by_solver";
    }

    return err_msg.empty() ? "unknown" : err_msg;
}

std::string fmt_xyz_euler_deg_from_tf(const Eigen::Matrix4d &tf, int precision = 3)
{
    std::array<double, 16> tf_array{};
    for (int i = 0; i < 16; ++i) {
        tf_array[i] = tf(i / 4, i % 4);
    }

    std::array<double, 6> posture{};
    rokae::Utils::transArrayToPosture(tf_array, posture);

    std::ostringstream oss;
    oss << "["
        << std::fixed << std::setprecision(precision)
        << rad_to_deg_local(posture[3]) << ", "
        << rad_to_deg_local(posture[4]) << ", "
        << rad_to_deg_local(posture[5]) << "]";
    return oss.str();
}

std::string fmt_pose_m_rad(const rokae::CartesianPosition &pose, int precision = 6)
{
    std::ostringstream oss;
    oss << "xyz_m=["
        << std::fixed << std::setprecision(precision)
        << pose.trans[0] << ", " << pose.trans[1] << ", " << pose.trans[2]
        << "] rpy_rad=["
        << pose.rpy[0] << ", " << pose.rpy[1] << ", " << pose.rpy[2] << "]";
    return oss.str();
}

const char *elapsed_status_string(long long elapsed_ms)
{
    if (elapsed_ms > kElapsedSevereMs) {
        return "SEVERE_OVERRUN";
    }
    if (elapsed_ms > kVrWriterPeriodMs) {
        return "OVERRUN";
    }
    if (elapsed_ms >= kElapsedTightMs) {
        return "TIGHT";
    }
    return "OK";
}

long long duration_us_since(const std::chrono::steady_clock::time_point &begin)
{
    return std::chrono::duration_cast<std::chrono::microseconds>(
               std::chrono::steady_clock::now() - begin)
        .count();
}

void csv_joint_deg(std::ostream &os, const std::array<double, kArmDof> &q)
{
    for (int i = 0; i < kArmDof; ++i) {
        os << "," << std::fixed << std::setprecision(6) << rad_to_deg_local(q[i]);
    }
}

void csv_vec3(std::ostream &os, const Eigen::Vector3d &v)
{
    os << "," << std::fixed << std::setprecision(6)
       << v.x() << "," << v.y() << "," << v.z();
}

void csv_delta_xyz_mm(std::ostream &os, const Eigen::Matrix4d &delta)
{
    os << "," << std::fixed << std::setprecision(6)
       << delta(0, 3) << "," << delta(1, 3) << "," << delta(2, 3);
}

void csv_pose(std::ostream &os, const rokae::CartesianPosition &pose)
{
    os << "," << std::fixed << std::setprecision(9)
       << pose.trans[0] << "," << pose.trans[1] << "," << pose.trans[2]
       << "," << pose.rpy[0] << "," << pose.rpy[1] << "," << pose.rpy[2];
}

void csv_pose_or_nan(std::ostream &os,
                     const rokae::CartesianPosition &pose,
                     bool valid)
{
    if (valid) {
        csv_pose(os, pose);
        return;
    }
    for (int i = 0; i < 6; ++i) {
        os << ",nan";
    }
}

void csv_bool(std::ostream &os, bool value)
{
    os << "," << (value ? 1 : 0);
}

void write_log_separator(std::ostream &os, const char *event, uint64_t tick)
{
    os << "\n"
       << "############################## " << event
       << " tick=" << tick
       << " ##############################"
       << "\n";
}

std::array<double, kArmDof> read_left_joints_from_arm_out(Data::dataCenterClass &dc)
{
    Data::armStruct arm_out{};
    dc.shmArmOut.get(&arm_out, true);

    std::array<double, kArmDof> q{};
    for (int i = 0; i < kArmDof; ++i) {
        q[i] = arm_out.left_arm_joints[i];
    }
    return q;
}

std::array<double, kArmDof> read_left_joints_from_arm_in(Data::dataCenterClass &dc)
{
    Data::armStruct arm_in{};
    dc.shmArmIn.get(&arm_in, true);

    std::array<double, kArmDof> q{};
    for (int i = 0; i < kArmDof; ++i) {
        q[i] = arm_in.left_arm_joints[i];
    }
    return q;
}

bool joints_are_finite(const std::array<double, kArmDof> &q)
{
    for (double value : q) {
        if (!std::isfinite(value)) {
            return false;
        }
    }
    return true;
}

bool joints_are_effectively_zero(const std::array<double, kArmDof> &q)
{
    for (double value : q) {
        if (std::abs(value) > 1e-9) {
            return false;
        }
    }
    return true;
}

void write_left_joints_to_arm_out(Data::dataCenterClass &dc,
                                  const std::array<double, kArmDof> &q)
{
    Data::armStruct arm_out{};
    for (int i = 0; i < kArmDof; ++i) {
        arm_out.left_arm_joints[i] = q[i];
        arm_out.right_arm_joints[i] = 0.0;
    }
    std::memset(arm_out.left_arm_cart, 0, sizeof(arm_out.left_arm_cart));
    std::memset(arm_out.right_arm_cart, 0, sizeof(arm_out.right_arm_cart));
    dc.shmArmOut.set(&arm_out);
}

bool read_left_joints_from_sdk(AR5 *driver, std::array<double, kArmDof> &q)
{
    if (driver == nullptr) {
        return false;
    }

    std::vector<float> actual_joints(kArmDof, 0.0f);
    std::vector<float> actual_cart(12, 0.0f);
    std::vector<float> actual_quat(14, 0.0f);
    std::error_code ec;
    if (!driver->getMotorActual(actual_joints, actual_cart, actual_quat, ec)) {
        return false;
    }

    for (int i = 0; i < kArmDof; ++i) {
        q[i] = static_cast<double>(actual_joints[i]);
    }
    return joints_are_finite(q);
}

std::array<double, kArmDof> read_left_joints_actual(Data::dataCenterClass &dc,
                                                   AR5 *driver,
                                                   bool *used_sdk = nullptr)
{
    if (used_sdk != nullptr) {
        *used_sdk = false;
    }

    std::array<double, kArmDof> q = read_left_joints_from_arm_out(dc);

    return q;
}

double max_abs_joint_diff(const std::array<double, kArmDof> &a,
                          const std::array<double, kArmDof> &b)
{
    double diff = 0.0;
    for (int i = 0; i < kArmDof; ++i) {
        diff = std::max(diff, std::abs(a[i] - b[i]));
    }
    return diff;
}

void write_left_joint_command(Data::dataCenterClass &dc,
                              const std::array<double, kArmDof> &cmd)
{
    Data::armStruct arm_cmd{};
    for (int i = 0; i < kArmDof; ++i) {
        arm_cmd.left_arm_joints[i] = cmd[i];
        arm_cmd.right_arm_joints[i] = 0.0;
    }
    std::memset(arm_cmd.left_arm_cart, 0, sizeof(arm_cmd.left_arm_cart));
    std::memset(arm_cmd.right_arm_cart, 0, sizeof(arm_cmd.right_arm_cart));
    dc.shmArmIn.set(&arm_cmd);
}

double parse_number_after_key(const std::string &text, const std::string &key, double fallback)
{
    const auto key_pos = text.find('"' + key + '"');
    if (key_pos == std::string::npos) {
        return fallback;
    }

    const auto colon_pos = text.find(':', key_pos);
    if (colon_pos == std::string::npos) {
        return fallback;
    }

    const auto number_begin = text.find_first_of("0123456789.-+", colon_pos + 1);
    if (number_begin == std::string::npos) {
        return fallback;
    }

    size_t number_end = number_begin;
    while (number_end < text.size()) {
        const char c = text[number_end];
        if ((c >= '0' && c <= '9') || c == '.' || c == '-' || c == '+' || c == 'e' || c == 'E') {
            ++number_end;
            continue;
        }
        break;
    }

    try {
        return std::stod(text.substr(number_begin, number_end - number_begin));
    } catch (...) {
        return fallback;
    }
}

void configure_vr_filters(RokaeArmNodeTrajectoryFilter filters[kArmDof],
                          const std::array<double, kArmDof> &start)
{
    RokaeArmNodeTrajectoryFilter::reset_coordinated_planner();
    for (int i = 0; i < kArmDof; ++i) {
        filters[i].set_alpha(kFilterAlpha);
        filters[i].set_dt(kFilterDt);
        filters[i].set_max_delta(deg_to_rad_local(kFilterMaxDeltaDeg[i]));
        filters[i].set_cur_delta(deg_to_rad_local(kFilterCurDeltaDeg[i]));
        filters[i].set_min_duration(kFilterMinDuration);
        filters[i].set_target_eps(kFilterTargetEpsRad);
        filters[i].set_duration_scale(kFilterDurationScale);
        filters[i].set_joint_index(i);
        filters[i].init(start[i], i);
        filters[i].set_dynamic_limits_deg(
            kFilterVmaxDeg[i], kFilterAmaxDeg[i], kFilterJmaxDeg[i]);
    }
}

void configure_vr_filters_stage1(RokaeArmNodeStage1Filter filters[kArmDof],
                                 const std::array<double, kArmDof> &start)
{
    double cut_f_hz = 2.0;
    double max_derivate = 0.8;
    double max_acc = 1.0;
    double max_jerk = 200.0;
    double period = kFilterDt;

    {
        std::ifstream json_in(kStage1JsonPath);
        if (json_in.is_open()) {
            std::stringstream buffer;
            buffer << json_in.rdbuf();
            const std::string text = buffer.str();
            cut_f_hz = parse_number_after_key(text, "cutF_hz", cut_f_hz);
            max_derivate = parse_number_after_key(text, "maxDerivate", max_derivate);
            max_acc = parse_number_after_key(text, "maxAcc", max_acc);
            max_jerk = parse_number_after_key(text, "maxJerk", max_jerk);
            period = parse_number_after_key(text, "period", period);
        } else {
            std::ofstream json_out(kStage1JsonPath, std::ios::out | std::ios::trunc);
            if (json_out.is_open()) {
                json_out << "{\n"
                         << "  \"cutF_hz\": 2.0,\n"
                         << "  \"maxDerivate\": 0.8,\n"
                         << "  \"maxAcc\": 1.0,\n"
                         << "  \"maxJerk\": 200.0,\n"
                         << "  \"period\": " << kFilterDt << "\n"
                         << "}\n";
            }
        }
    }

    for (int i = 0; i < kArmDof; ++i) {
        const float tau = 0.1f;
        const float vmax = static_cast<float>(deg_to_rad_local(kFilterVmaxDeg[i]/3));
        const float amax = static_cast<float>(deg_to_rad_local(kFilterAmaxDeg[i]/3));
        const float jmax = static_cast<float>(deg_to_rad_local(kFilterJmaxDeg[i]/3));
        const float dt = static_cast<float>(period);
        filters[i] = RokaeArmNodeStage1Filter(vmax, amax, jmax, tau, dt);
        filters[i].reset(static_cast<float>(start[i]));
    }

}

// void configure_vr_filters_stage2(RokaeArmNodePhysicalQuinticKickFilter filters[kArmDof],
//                                  const std::array<double, kArmDof> &start)
// {
//     for (int i = 0; i < kArmDof; ++i) {
//         filters[i] = RokaeArmNodePhysicalQuinticKickFilter();
//         filters[i].set_dt(kFilterDt);
//         filters[i].set_alpha(0.55);
//         filters[i].set_max_delta(deg_to_rad_local(kFilterMaxDeltaDeg[i]));
//         filters[i].set_cur_delta(deg_to_rad_local(kFilterCurDeltaDeg[i]));
//         filters[i].set_start_kick(deg_to_rad_local(0.004));
//         filters[i].set_start_kick_velocity_ratio(1.0);
//         filters[i].set_stop_eps(
//             deg_to_rad_local(1e-6),
//             deg_to_rad_local(1e-4),
//             deg_to_rad_local(1e-3));
//         filters[i].set_joint_index(i);
//         filters[i].set_dynamic_limits(
//             deg_to_rad_local(kFilterVmaxDeg[i]),
//             deg_to_rad_local(kFilterAmaxDeg[i]),
//             deg_to_rad_local(kFilterJmaxDeg[i]));
//         filters[i].init(start[i]);
//     }
// }

std::array<double, kArmDof> filter_next_command(
    RokaeArmNodeTrajectoryFilter filters[kArmDof],
    const std::array<double, kArmDof> &current_cmd,
    const std::array<double, kArmDof> &target)
{
    RokaeArmNodeTrajectoryFilter::apply_coordinated_limits_deg(
        filters, current_cmd, target, kFilterVmaxDeg, kFilterAmaxDeg, kFilterJmaxDeg);

    std::array<double, kArmDof> next_cmd = current_cmd;
    for (int i = 0; i < kArmDof; ++i) {
        next_cmd[i] = filters[i].update(target[i], current_cmd[i]);
    }
    return next_cmd;
}

std::array<double, kArmDof> filter_next_command_stage12(
    RokaeArmNodeStage1Filter stage1_filters[kArmDof],
    // RokaeArmNodeStage1Filter stage2_filters[kArmDof],
    const std::array<double, kArmDof> &current_feedback,
    const std::array<double, kArmDof> &target)
{
    std::array<double, kArmDof> stage1_cmd = current_feedback;
    for (int i = 0; i < kArmDof; ++i) {
        stage1_cmd[i] = static_cast<double>(
            stage1_filters[i].update(
                static_cast<float>(target[i]),
                static_cast<float>(current_feedback[i])));
    }

    // std::array<double, kArmDof> next_cmd = current_cmd;
    // for (int i = 0; i < kArmDof; ++i) {
    //     next_cmd[i] = stage2_filters[i].update(stage1_cmd[i], current_cmd[i]);
    // }
    // return next_cmd;
    return stage1_cmd;
}

std::array<double, kArmDof> apply_joint_s_line(
    const std::array<double, kArmDof> &current_cmd,
    const std::array<double, kArmDof> &current_feedback,
    std::array<double, kArmDof> &joint_s_start,
    std::shared_ptr<rokae::JointMotionGenerator> &joint_s,
    double &joint_s_time,
    bool &joint_s_inited,
    std::array<double, kArmDof> &joint_s_delta,
    std::array<double, kArmDof> &joint_s_cmd_cache)
{
    if (!joint_s_inited || max_abs_joint_diff(current_cmd, joint_s_cmd_cache) > deg_to_rad_local(0.001)) {
        joint_s_start = current_feedback;
        joint_s = std::make_shared<rokae::JointMotionGenerator>(0.8, current_cmd);
        joint_s->calculateSynchronizedValues(joint_s_start);
        joint_s_time = 0.0;
        joint_s_inited = true;
        joint_s_cmd_cache = current_cmd;
    }

    joint_s_time += kFilterDt;
    if (!joint_s) {
        return current_cmd;
    }

    if (!joint_s->calculateDesiredValues(joint_s_time, joint_s_delta)) {
        std::array<double, kArmDof> next_cmd = joint_s_start;
        for (int i = 0; i < kArmDof; ++i) {
            next_cmd[i] = joint_s_start[i] + joint_s_delta[i];
        }
        return next_cmd;
    }

    return current_cmd;
}

Eigen::Matrix3d quat_vector_to_rotation_matrix(const Eigen::Vector4d &quat_vec)
{
    Eigen::Quaterniond q(quat_vec[0], quat_vec[1], quat_vec[2], quat_vec[3]);
    return q.normalized().toRotationMatrix();
}

Eigen::Matrix3d rotation_from_rotvec(const Eigen::Vector3d &rotvec)
{
    const double angle = rotvec.norm();
    if (!std::isfinite(angle) || angle < 1e-12) {
        return Eigen::Matrix3d::Identity();
    }
    return Eigen::AngleAxisd(angle, rotvec / angle).toRotationMatrix();
}

Eigen::Matrix3d remap_final_rokae_rotation(const Eigen::Matrix3d &rot)
{
    Eigen::AngleAxisd angle_axis(rot);
    const Eigen::Vector3d old_rotvec = angle_axis.axis() * angle_axis.angle();
    if (!old_rotvec.allFinite()) {
        return rot;
    }

    Eigen::Vector3d new_rotvec;
    new_rotvec << old_rotvec.y(), -old_rotvec.x(), -old_rotvec.z();
    return rotation_from_rotvec(new_rotvec);
}

Eigen::Matrix4d transform_vr_matrix(const Eigen::Matrix4d &old_tf)
{
    Eigen::Matrix3d r_change;
    r_change << 0, 0, 1,
               -1, 0, 0,
                0, 1, 0;

    Eigen::Matrix4d new_tf = Eigen::Matrix4d::Identity();
    new_tf.block<3, 3>(0, 0) =
        r_change * old_tf.block<3, 3>(0, 0) * r_change.transpose();
    new_tf.block<3, 1>(0, 3) = r_change * old_tf.block<3, 1>(0, 3);
    return new_tf;
}

bool extract_left_vr_pose(const std::vector<float> &raw_data,
                          Eigen::Vector3d &pos,
                          Eigen::Matrix3d &rot)
{
    if (raw_data.size() != 48u * 7u) {
        return false;
    }

    Eigen::Map<const Eigen::Matrix<float, 48, 7, Eigen::RowMajor>> data_map(raw_data.data());
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform(0, 3) = static_cast<double>(data_map(0, 0));
    transform(1, 3) = static_cast<double>(data_map(0, 1));
    transform(2, 3) = static_cast<double>(data_map(0, 2));

    Eigen::Vector4d quat;
    quat << static_cast<double>(data_map(0, 3)),
        static_cast<double>(data_map(0, 4)),
        static_cast<double>(data_map(0, 5)),
        static_cast<double>(data_map(0, 6));
    quat[1] *= -1.0;
    quat[2] *= -1.0;
    quat[3] *= -1.0;

    transform.block<3, 3>(0, 0) = quat_vector_to_rotation_matrix(quat);
    const Eigen::Matrix4d transformed = transform_vr_matrix(transform);
    pos = transformed.block<3, 1>(0, 3);
    rot = transformed.block<3, 3>(0, 0);
    return true;
}

struct VrPoseDebug
{
    bool valid = false;
    Eigen::Vector3d raw_pos_m = Eigen::Vector3d::Zero();
    Eigen::Matrix3d raw_rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d vrhandler_pos_m = Eigen::Vector3d::Zero();
    Eigen::Matrix3d vrhandler_rot = Eigen::Matrix3d::Identity();
    Eigen::Vector3d raw_delta_mm = Eigen::Vector3d::Zero();
    Eigen::Vector3d vrhandler_delta_mm = Eigen::Vector3d::Zero();
};

VrPoseDebug make_vr_pose_debug(const std::vector<float> &raw_data,
                               const Eigen::Vector3d &anchor_raw_pos_m,
                               const Eigen::Vector3d &anchor_vrhandler_pos_m)
{
    VrPoseDebug debug;
    if (raw_data.size() != 48u * 7u) {
        return debug;
    }

    Eigen::Map<const Eigen::Matrix<float, 48, 7, Eigen::RowMajor>> data_map(raw_data.data());
    Eigen::Matrix4d transform = Eigen::Matrix4d::Identity();
    transform(0, 3) = static_cast<double>(data_map(0, 0));
    transform(1, 3) = static_cast<double>(data_map(0, 1));
    transform(2, 3) = static_cast<double>(data_map(0, 2));

    Eigen::Vector4d quat;
    quat << static_cast<double>(data_map(0, 3)),
        static_cast<double>(data_map(0, 4)),
        static_cast<double>(data_map(0, 5)),
        static_cast<double>(data_map(0, 6));
    quat[1] *= -1.0;
    quat[2] *= -1.0;
    quat[3] *= -1.0;

    transform.block<3, 3>(0, 0) = quat_vector_to_rotation_matrix(quat);
    const Eigen::Matrix4d transformed = transform_vr_matrix(transform);

    debug.valid = true;
    debug.raw_pos_m = transform.block<3, 1>(0, 3);
    debug.raw_rot = transform.block<3, 3>(0, 0);
    debug.vrhandler_pos_m = transformed.block<3, 1>(0, 3);
    debug.vrhandler_rot = transformed.block<3, 3>(0, 0);
    debug.raw_delta_mm = (debug.raw_pos_m - anchor_raw_pos_m) * 1000.0;
    debug.vrhandler_delta_mm = (debug.vrhandler_pos_m - anchor_vrhandler_pos_m) * 1000.0;
    return debug;
}

Eigen::Matrix4d make_rokae_delta_from_vr(const ArmDelta &remote_cmd,
                                         bool use_rotation,
                                         double position_limit_mm)
{
    Eigen::Matrix3d r_align;
    r_align << 0, 0, 1,
               0, -1, 0,
              -1, 0, 0;

    Eigen::Matrix3d t_align;
    // VRHandler has already mapped UDP raw [x,y,z] -> [z,-x,y].
    // User calibration wants the final arm-base/IK delta [z,-y,-x],
    // so this second stage maps [a,b,c] -> [a,-c,b].
    t_align << 1, 0, 0,
               0, 0, -1,
               0, 1, 0;

    Eigen::Vector3d t_vr = remote_cmd.pos_delta;
    if (position_limit_mm > 0.0) {
        const double norm = t_vr.norm();
        if (norm > position_limit_mm) {
            t_vr *= position_limit_mm / norm;
        }
    }

    Eigen::Matrix3d r_vr = Eigen::Matrix3d::Identity();
    if (use_rotation) {
        // VRHandler stores rot_delta as current.inverse() * anchor. The hand
        // calibration is described in the intuitive motion direction
        // anchor.inverse() * current, so transpose it before the frame change.
        r_vr = remote_cmd.rot_delta.transpose();
    }

    Eigen::Matrix4d delta = Eigen::Matrix4d::Identity();
    delta.block<3, 3>(0, 0) =
        remap_final_rokae_rotation(r_align * r_vr * r_align.transpose());
    delta.block<3, 1>(0, 3) = t_align * t_vr;
    return delta;
}

std::array<double, 3> delta_translation_mm(const Eigen::Matrix4d &delta)
{
    return {delta(0, 3), delta(1, 3), delta(2, 3)};
}

std::array<double, 9> delta_rotation_array(const Eigen::Matrix4d &delta)
{
    return {
        delta(0, 0), delta(0, 1), delta(0, 2),
        delta(1, 0), delta(1, 1), delta(1, 2),
        delta(2, 0), delta(2, 1), delta(2, 2),
    };
}

struct ArmNodeIkResult
{
    uint64_t generation = 0;
    bool success = false;
    int solver_code = 0;
    std::string message;
    std::array<double, kArmDof> solution{};
    std::array<double, kArmDof> seed{};
    std::array<double, kArmDof> anchor_joints{};
    bool anchor_pose_valid = false;
    bool target_pose_valid = false;
    rokae::CartesianPosition anchor_pose{};
    rokae::CartesianPosition target_pose{};
    Eigen::Matrix4d delta = Eigen::Matrix4d::Identity();
};
}  // namespace

RokaeArmDriverNode::RokaeArmDriverNode(const rclcpp::NodeOptions &options):
    Node("rokae_arm_driver_node", options), 
    arm_driver_initialized_(false),
    ar5_arm_driver(nullptr),
    dc(Data::dataCenterClass::instance()){
    // Constructor implementation
    try{
        act_joints_dual.resize(14, 0.0f);
        act_cart_dual.resize(12, 0.0f);
        act_quat_dual.resize(14, 0.0f);
        cmd_joints_dual.resize(14, 0.0f);
        cmd_quat_dual.resize(14, 0.0f);

         // 创建发布器和服务
        arm_info_pub_ = this->create_publisher<arm_common::msg::ArmInfo>("arm/get_info", 10);
        arm_info_msg = std::make_shared<arm_common::msg::ArmInfo>();

        auto publish_freq = this->declare_parameter("publish_frequency", 125.0);
        my_callback_group_ = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);

        timer_ = this->create_wall_timer( //timer = 定时器（自己一直跑）
            std::chrono::milliseconds(static_cast<int>(1000.0 / publish_freq)),
            std::bind(&RokaeArmDriverNode::publish_arm_info_callback, this),
            my_callback_group_
        );
        
        set_joint_service_ = this->create_service<arm_common::srv::SetJoints>(
            "/arm/set_joint",
            std::bind(&RokaeArmDriverNode::handle_arm_set_joints, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );
        
        // set_cart_service_ = this->create_service<arm_common::srv::SetCartesion>(
        //     "/arm/set_cart",
        //     std::bind(&RokaeArmDriverNode::handle_arm_set_cart, this, std::placeholders::_1, std::placeholders::_2),
        //     rmw_qos_profile_services_default,
        //     my_callback_group_
        // );

        // set_circular_service_ = this->create_service<arm_common::srv::SetCircular>(
        //     "/arm/set_circular",
        //     std::bind(&RokaeArmDriverNode::handle_arm_set_circular, this, std::placeholders::_1, std::placeholders::_2),
        //     rmw_qos_profile_services_default,
        //     my_callback_group_
        // );

        enable_service_ = this->create_service<arm_common::srv::SetEnable>(
            "/arm/set_enable",
            std::bind(&RokaeArmDriverNode::handle_arm_enable, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );

        hold_service_ = this->create_service<arm_common::srv::HoldOn>(
            "/arm/hold_on",
            std::bind(&RokaeArmDriverNode::handle_arm_hold, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );

        set_speed_ = this->create_service<arm_common::srv::SetSpeed>(
            "/arm/set_speed",
            std::bind(&RokaeArmDriverNode::handle_arm_set_speed, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );

        this->declare_parameter<std::string>("switch_servo_impl", "v4");
        vr_teleop_enabled_ = this->declare_parameter("vr_teleop_enabled", true);
        vr_teleop_use_rotation_ = this->declare_parameter("vr_teleop_use_rotation", true);
        vr_teleop_position_limit_mm_ = this->declare_parameter("vr_teleop_position_limit_mm", 120.0);
        vr_teleop_ik_period_ms_ = this->declare_parameter("vr_teleop_ik_period_ms", 40);
        vr_teleop_ik_period_ms_ = std::max(8, vr_teleop_ik_period_ms_);
        vr_teleop_sim_udp_ = this->declare_parameter("vr_teleop_sim_udp", true);
        vr_teleop_sim_udp_sample_period_ms_ =
            this->declare_parameter("vr_teleop_sim_udp_sample_period_ms", 80);
        vr_teleop_sim_udp_sample_period_ms_ =
            std::max(kVrWriterPeriodMs, vr_teleop_sim_udp_sample_period_ms_);

        switch_servo_service_ = this->create_service<arm_common::srv::SwitchServo>(
            "/arm/switch_servo",
            std::bind(&RokaeArmDriverNode::handle_arm_switch_servo, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );

        // VLA 专用伺服服务（40ms 周期），与 /arm/switch_servo 独立
        switch_servo_vla_service_ = this->create_service<arm_common::srv::SwitchServo>(
            "/arm/switch_servo_vla",
            std::bind(&RokaeArmDriverNode::handle_arm_switch_servo_vla, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );

        // RL 调试专用伺服服务(暂同 v4 8ms),独立于 /arm/switch_servo 和 _vla
        switch_servo_rl_service_ = this->create_service<arm_common::srv::SwitchServo>(
            "/arm/switch_servo_rl",
            std::bind(&RokaeArmDriverNode::handle_arm_switch_servo_rl, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );

        clear_error_service_ = this->create_service<arm_common::srv::ClearError>(  // 新增清除报错服务
            "/arm/clear_error",
            std::bind(&RokaeArmDriverNode::handle_arm_clear_error, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );

        solve_rokae_delta_ik_service_ = this->create_service<arm_common::srv::SolveRokaeDeltaIk>(
            "/arm/solve_rokae_delta_ik",
            std::bind(&RokaeArmDriverNode::handle_solve_rokae_delta_ik, this,
                    std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );

        bridge_info_sub_ = this->create_subscription<bridge_common::msg::BridgeInfo>(
            "/bridge/get_info",
            10,
            std::bind(&RokaeArmDriverNode::sub_bridge_info_for_vr, this, std::placeholders::_1)
        );

        set_cart_service_ = this->create_service<arm_common::srv::SetCartesianWithElbow>(
            "/arm/set_cart",
            std::bind(&RokaeArmDriverNode::handle_arm_set_cart, this,
                    std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );

        set_circular_service_ = this->create_service<arm_common::srv::SetCircularWithElbow>(
            "/arm/set_circular",
            std::bind(&RokaeArmDriverNode::handle_arm_set_circular, this,
                    std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );

        servo_move_enable_service_ = this->create_service<arm_common::srv::ServoMoveEnable>(
            "/servo_move_enable",
            std::bind(
                &RokaeArmDriverNode::handle_servo_move_enable, this, std::placeholders::_1,
                std::placeholders::_2),
            rmw_qos_profile_services_default, my_callback_group_
        );

        vr_control_service_ = this->create_service<arm_common::srv::ServoMove>(
            "/servo_move", //用到这个
            std::bind(
                &RokaeArmDriverNode::handle_arm_servo_move, this, std::placeholders::_1,
                std::placeholders::_2),
            rmw_qos_profile_services_default,
            my_callback_group_
        );


        vr_teleop_log_.open(
            wheel_utils::rokae_path("logs/arm_node_vr_teleop_latest.txt"),
            std::ios::out | std::ios::trunc);
        if (vr_teleop_log_.is_open()) {
            vr_teleop_log_ << "# arm-node VR teleop log started" << std::endl;
            vr_teleop_log_ << "# X: home, LB hold: cumulative VR delta -> VFA7 FK/IK -> shm joints" << std::endl;
            vr_teleop_log_ << "# position mapping: UDP raw [x,y,z] -> VRHandler [z,-x,y] -> IK/base [z,-y,-x]" << std::endl;
            vr_teleop_log_ << "# period_ms=" << kVrWriterPeriodMs
                            << " ik_period_ms=" << vr_teleop_ik_period_ms_
                            << " position_limit_mm=" << vr_teleop_position_limit_mm_
                            << " use_rotation=" << (vr_teleop_use_rotation_ ? 1 : 0)
                            << " sim_udp=" << (vr_teleop_sim_udp_ ? 1 : 0)
                            << " sim_udp_sample_period_ms=" << vr_teleop_sim_udp_sample_period_ms_
                            << std::endl;
            if (vr_teleop_sim_udp_) {
                vr_teleop_log_ << "# SIM_UDP enabled: generated samples are listed in "
                                << wheel_utils::rokae_path("src/arm/src/rokae_vr_sim_udp_samples_manifest.csv")
                                << std::endl;
            }
        }
        write_sim_udp_samples_manifest();

        vr_teleop_cycle_log_.open(
            wheel_utils::rokae_path("logs/arm_node_vr_teleop_cycles_latest.csv"),
            std::ios::out | std::ios::trunc);
        if (vr_teleop_cycle_log_.is_open()) {
            vr_teleop_cycle_log_
                << "wall_time,tick,mode,source,sim_sample,have_vr,left_action,left_action_rising,home_active,ik_inflight,"
                << "ik_generation,accepted_ik_generation,last_ik_success,solver_code,"
                << "vr_delta_mm_x,vr_delta_mm_y,vr_delta_mm_z,"
                << "ik_delta_mm_x,ik_delta_mm_y,ik_delta_mm_z";
            for (const char *prefix : {"actual_deg", "cmd_before_deg", "desired_deg", "filtered_cmd_deg",
                                       "anchor_joint_deg", "ik_seed_deg", "ik_solution_deg"}) {
                for (int i = 1; i <= kArmDof; ++i) {
                    vr_teleop_cycle_log_ << "," << prefix << "_j" << i;
                }
            }
            for (const char *prefix : {"anchor_pose", "target_pose"}) {
                vr_teleop_cycle_log_
                    << "," << prefix << "_x_m"
                    << "," << prefix << "_y_m"
                    << "," << prefix << "_z_m"
                    << "," << prefix << "_r_rad"
                    << "," << prefix << "_p_rad"
                    << "," << prefix << "_y_rad";
            }
            vr_teleop_cycle_log_
                << ",anchor_pose_valid,target_pose_valid,solver_message"
                << std::endl;
        }
        // 启动异步初始化线程
        init_thread_ = std::thread(&RokaeArmDriverNode::initialize_arm_driver, this);
        //vr_teleop_thread_ = std::thread(&RokaeArmDriverNode::vr_teleop_loop_v2, this);
        
    }catch (const std::exception &e){
        RCLCPP_ERROR(this->get_logger(), "Constructor error: %s", e.what());
        rclcpp::shutdown();
        throw;
    }

}

RokaeArmDriverNode::~RokaeArmDriverNode(){
    vr_teleop_stop_.store(true);
    if (vr_teleop_thread_.joinable()){
        vr_teleop_thread_.join();
    }
    if (vr_teleop_log_.is_open()){
        vr_teleop_log_ << "# arm-node VR teleop log stopped" << std::endl;
        vr_teleop_log_.close();
    }
    if (vr_teleop_cycle_log_.is_open()){
        vr_teleop_cycle_log_.close();
    }

    vr_control_active_ = false;
    if (vr_control_thread_.joinable()){
        vr_control_thread_.join();
    }

    if (init_thread_.joinable()){
        init_thread_.join();
    }

    if (arm_driver_initialized_){
        ar5_arm_driver->setDriverRunLeft(false);
        //r5_arm_driver->setDriverRunRight(false);
        ar5_arm_driver->setServoModeLeft(false);
        //ar5_arm_driver->setServoModeRight(false);
    }

    delete ar5_arm_driver;
}

void RokaeArmDriverNode::sub_bridge_info_for_vr(
    std::shared_ptr<bridge_common::msg::BridgeInfo> msg) {
    if (!msg) {
        return;
    }

    std::lock_guard<std::mutex> lock(latest_bridge_mtx_);
    latest_remote_online_ = msg->remote.online;
    latest_remote_data_ = msg->remote.data;

}

bool RokaeArmDriverNode::isJointDiff(double q_base[7], double q_input[7])
{
    double EPSILON = 0.1;
    for (int i = 0; i < 7; ++i)
    {
        double diff = std::abs(q_base[i] - q_input[i]);
        if (diff >= EPSILON)
        {
            return false;
        }
    }
    return true;
}
Eigen::Matrix4d RokaeArmDriverNode::getDeltaVR(ArmDelta &remote_cmd, bool arm_side)
{
    Eigen::Matrix4d tf_delta_vr;
    // std::cout << "delta_vr:\n" << delta_vr << std::endl;

    // Eigen::Matrix3d R_align = (Eigen::Matrix3d() << 0, 0, 1, //从 VR 坐标系到 arm 坐标系的旋转变换”
    //                             0, 1, 0,
    //                             -1, 0, 0)
    //                               .finished();
    //VR的udp：left手，大拇指x（x跟眼睛方向一致，x向前指），食指y，中指z；
    const Eigen::Matrix3d R_align_nominal = (Eigen::Matrix3d() << 0, 0, -1, //从 VR 坐标系到 arm 坐标系的旋转变换”
                                        0, 1, 0,
                                        1, 0, 0)
                                          .finished();
    const Eigen::Matrix3d R_align = arm_side ? R_align_nominal
                                             : (left_home_rotation_correction_ * R_align_nominal);

    Eigen::Matrix3d t_align;

    // Eigen::Matrix3d t_align = (Eigen::Matrix3d() << 1, 0, 0,
    //                             0, 0, 1,
    //                             0, -1, 0)
    //                                 .finished();
    if (arm_side){ //right
        t_align = (Eigen::Matrix3d() << 1, 0, 0,
                                0, 0, 1,
                                0, -1, 0)
                                  .finished();
    }else{//left(左)
        t_align = (Eigen::Matrix3d() << 1, 0, 0,
                                0, 1, 0,
                                0, 0, 1)
                                    .finished();
    }

    Eigen::Matrix3d R_vr = remote_cmd.rot_delta; //在 VR 坐标系下表达的旋转”
    Eigen::Vector3d t_vr = remote_cmd.pos_delta;

    Eigen::Matrix3d R_arm = R_align * R_vr * R_align.transpose(); //那么同一个物理旋转，换到 arm 坐标系下表达
    // Eigen::Vector3d t_arm = R_align * t_vr;
    Eigen::Vector3d t_arm = t_align * t_vr;

    tf_delta_vr = Eigen::Matrix4d::Identity();
    tf_delta_vr.block<3, 3>(0, 0) = R_arm;
    tf_delta_vr.block<3, 1>(0, 3) = t_arm;

    return tf_delta_vr;
}

void vector_unwrapping(Vector7d &q_end, const Vector7d &q_now)
{
    for (int i = 0; i < 7; ++i)
    {
        double diff = q_end(i) - q_now(i);
        // 将角度差调整到[-π, π]区间
        while (diff > M_PI) {
            diff -= 2*M_PI;
            q_end(i) -= 2*M_PI;
        }
        while (diff < -M_PI) {
            diff += 2*M_PI;
            q_end(i) += 2*M_PI;
        }
        
        if (fabs(diff) > M_PI) {
            if (diff > 0) {
                q_end(i) -= 2*M_PI;
            } else {
                q_end(i) += 2*M_PI;
            }
        }
    }
}

void clamp_joint_limits(Vector7d &q) {
    const VFA7Geom geom = get_vfa7_geom();
    for (int i = 0; i < 7; ++i) {
        q(i) = std::max(geom.joint_min(i), std::min(q(i), geom.joint_max(i)));
    }
}

double joint_movement_distance(const Vector7d &q, const Vector7d &q_prev)
{
    double distance = 0.0;
    for (int i = 0; i < 7; ++i)
    {
        double diff = q(i) - q_prev(i);
        // 考虑周期性的最短路径
        if (diff > M_PI) {
            diff = diff - 2*M_PI;
        } else if (diff < -M_PI) {
            diff = diff + 2*M_PI;
        }
        distance += fabs(diff);
    }
    return distance;
}

void RokaeArmDriverNode::vr_teleop_loop_v2() {
    if (!vr_teleop_enabled_) {
        RCLCPP_INFO(this->get_logger(), "arm-node VR teleop planner disabled by parameter");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "arm-node VR teleop planner started");

    std::array<double, kArmDof> anchor_joints = home_joint_rad();
    std::array<double, kArmDof> desired_target = anchor_joints;
    std::array<double, kArmDof> current_cmd = anchor_joints;
    std::array<double, kArmDof> last_accepted_target = anchor_joints;
    std::array<double, kArmDof> joint_s_start = anchor_joints;
    std::array<double, kArmDof> joint_s_delta{};
    std::array<double, kArmDof> joint_s_cmd_cache = anchor_joints;
    std::shared_ptr<rokae::JointMotionGenerator> joint_s;
    double joint_s_time = 0.0;
    bool joint_s_inited = false;
    const std::array<double, kArmDof> home = home_joint_rad();
    constexpr double kV2HomeEpsilonRad = deg_to_rad_local(1);

   
    bool left_action_was_active = false;
    bool left_home_active = false;
    bool x_was_pressed = false;

    Eigen::Matrix4d last_ik_delta = Eigen::Matrix4d::Identity();
 
    rokae::CartesianPosition last_ik_anchor_pose{};
    rokae::CartesianPosition last_ik_target_pose{};
    uint64_t debug_tick = 0;
    std::array<double, 6> last_fk_posture{};
    bool last_fk_posture_valid = false;
    std::array<double, 7> last_fk_q_input{};
    bool last_fk_q_input_valid = false;
    Eigen::Matrix4d last_fk_tf = Eigen::Matrix4d::Identity();
    bool last_fk_tf_valid = false;
    Eigen::Matrix4d last_tf_q_cache = Eigen::Matrix4d::Identity();
    bool last_tf_q_cache_valid = false;
    Eigen::Matrix4d last_tf_delta_vr = Eigen::Matrix4d::Identity();
    bool last_tf_delta_vr_valid = false;
    Eigen::Vector3d last_remote_cmd_pos_delta = Eigen::Vector3d::Zero();
    bool last_remote_cmd_pos_delta_valid = false;
    Eigen::Matrix3d last_remote_cmd_rot_delta = Eigen::Matrix3d::Identity();
    bool last_remote_cmd_rot_delta_valid = false;
    Vector7d last_q_now_left = Vector7d::Zero();
    bool last_q_now_left_valid = false;
    Eigen::Matrix4d last_tf_new = Eigen::Matrix4d::Identity();
    bool last_tf_new_valid = false;
    Vector7d last_sol_left_q_end = Vector7d::Zero();
    bool last_sol_left_q_end_valid = false;
    bool last_sol_left_ik_success = false;
    std::string last_sol_left_err_msg;
    Vector7d last_ik_q_end = Vector7d::Zero();
    bool last_ik_q_end_valid = false;

    Eigen::Vector3d left_anchor_raw_pos_m = Eigen::Vector3d::Zero();
    Eigen::Vector3d left_anchor_vrhandler_pos_m = Eigen::Vector3d::Zero();

    auto fmt_posture6 = [](const std::array<double, 6> &posture) {
        std::ostringstream oss;
        oss << "[" << posture[0] << ", " << posture[1] << ", " << posture[2]
            << ", " << rad_to_deg_local(posture[3]) << ", "
            << rad_to_deg_local(posture[4]) << ", "
            << rad_to_deg_local(posture[5]) << "]";
        return oss.str();
    };

    auto fmt_vec7 = [](const Vector7d &q) {
        std::ostringstream oss;
        oss << "[" << q(0) << ", " << q(1) << ", " << q(2) << ", " << q(3)
            << ", " << q(4) << ", " << q(5) << ", " << q(6) << "]";
        return oss.str();
    };

    auto fmt_tf4 = [](const Eigen::Matrix4d &tf) {
        std::ostringstream oss;
        oss << "[";
        for (int r = 0; r < 4; ++r) {
            if (r > 0) {
                oss << "; ";
            }
            oss << "[" << tf(r, 0) << ", " << tf(r, 1) << ", " << tf(r, 2) << ", " << tf(r, 3) << "]";
        }
        oss << "]";
        return oss.str();
    };

    auto getFwdKineT_local = [this, &last_fk_posture, &last_fk_posture_valid, &last_fk_q_input, &last_fk_q_input_valid, &last_fk_tf, &last_fk_tf_valid](
                                 const double q[7],
                                 bool arm_side,
                                 long long *fk_copy_us = nullptr,
                                 long long *fk_calc_us = nullptr,
                                 long long *fk_posture_convert_us = nullptr,
                                 long long *fk_lock_wait_us = nullptr,
                                 long long *fk_model_calc_us = nullptr) {
        (void)arm_side;
        Eigen::Matrix4d tf = Eigen::Matrix4d::Identity();
        if (ar5_arm_driver == nullptr) {
            return tf;
        }

        const auto copy_begin = std::chrono::steady_clock::now();
        for (int i = 0; i < 7; ++i) {
            last_fk_q_input[i] = q[i];
        }
        last_fk_q_input_valid = true;

        Vector7d q_vec;
        for (int i = 0; i < 7; ++i) {
            q_vec(i) = q[i];
        }
        if (fk_copy_us != nullptr) {
            *fk_copy_us = duration_us_since(copy_begin);
        }

        const auto calc_begin = std::chrono::steady_clock::now();
        tf = vfa7_fk_tool(q_vec, false);
        if (fk_calc_us != nullptr) {
            *fk_calc_us = duration_us_since(calc_begin);
        }
        if (fk_lock_wait_us != nullptr) {
            *fk_lock_wait_us = 0;
        }
        if (fk_model_calc_us != nullptr) {
            *fk_model_calc_us = duration_us_since(calc_begin);
        }

        const auto posture_begin = std::chrono::steady_clock::now();
        std::array<double, 16> tf_array{};
        for (int i = 0; i < 16; ++i) {
            tf_array[i] = tf(i / 4, i % 4);
        }
        std::array<double, 6> posture_raw{};
        rokae::Utils::transArrayToPosture(tf_array, posture_raw);
        std::array<double, 6> posture{ //m，rad
            posture_raw[0],
            posture_raw[1],
            posture_raw[2],
            posture_raw[3],
            posture_raw[4],
            posture_raw[5]
        };
        last_fk_posture = posture;
        last_fk_posture_valid = true;
        last_fk_tf = tf;
        last_fk_tf_valid = true;
        if (fk_posture_convert_us != nullptr) {
            *fk_posture_convert_us = duration_us_since(posture_begin);
        }
        return tf;
    };

    auto ik7dof_slover_local = [this, &last_ik_q_end, &last_ik_q_end_valid](
                                   const Eigen::Matrix4d &tf_target,
                                   const Vector7d &q_seed,
                                   bool arm_side,
                                   long long *ik_pose_convert_us = nullptr,
                                   long long *ik_model_calc_us = nullptr,
                                   long long *ik_post_process_us = nullptr) {
        (void)arm_side;
        ArmNodeLocalIKSolution sol{};
        sol.q_end = q_seed;
        sol.ik_success = false;

        if (ar5_arm_driver == nullptr) {
            sol.err_msg = "arm driver is null";
            return sol;
        }

        if (ik_pose_convert_us != nullptr) {
            *ik_pose_convert_us = 0;
        }
        if (ik_model_calc_us != nullptr) {
            *ik_model_calc_us = 0;
        }
        if (ik_post_process_us != nullptr) {
            *ik_post_process_us = 0;
        }

        const auto pose_convert_begin = std::chrono::steady_clock::now();
        if (ik_pose_convert_us != nullptr) {
            *ik_pose_convert_us = duration_us_since(pose_convert_begin);
        }

        const auto model_calc_begin = std::chrono::steady_clock::now();
        const VFA7IKSolution ik_result = vfa7_ik_tool(tf_target, q_seed, false);
        if (ik_model_calc_us != nullptr) {
            *ik_model_calc_us = duration_us_since(model_calc_begin);
        }

        if (!ik_result.ik_success) {
            last_ik_q_end = sol.q_end;
            last_ik_q_end_valid = true;
            sol.err_msg = std::string("vfa7 ik failed: ") + ik_result.err_msg;
            if (!ik_result.solve_source.empty() || !ik_result.solve_stage.empty()) {
                sol.err_msg += " source=" + ik_result.solve_source + " stage=" + ik_result.solve_stage;
            }
            return sol;
        }

        const auto post_process_begin = std::chrono::steady_clock::now();
        sol.q_end = ik_result.q_end;
        sol.q_all = ik_result.q_all;

        vector_unwrapping(sol.q_end, q_seed);
        clamp_joint_limits(sol.q_end);
        last_ik_q_end = sol.q_end;
        last_ik_q_end_valid = true;

        const double move_distance = joint_movement_distance(sol.q_end, q_seed);
        if (move_distance >= M_PI) {
            sol.q_end = q_seed;
            last_ik_q_end = sol.q_end;
            last_ik_q_end_valid = true;
            sol.err_msg = "vfa7 ik move distance too large, keep seed";
            if (ik_post_process_us != nullptr) {
                *ik_post_process_us = duration_us_since(post_process_begin);
            }
            return sol;
        }

        sol.q_all.clear();
        sol.q_all.push_back(sol.q_end);
        sol.ik_success = true;
        sol.err_msg = "vfa7 ik success source=" + ik_result.solve_source +
            " stage=" + ik_result.solve_stage;
        if (ik_post_process_us != nullptr) {
            *ik_post_process_us = duration_us_since(post_process_begin);
        }
        return sol;
    };

    
    auto start_ik_request = [&]( ArmDelta &remote_cmd,
                                 double q_now[7],
                                 double q_end[7],
                                 double q_cache[7],
                                bool arm_side,
                                long long *fk_us = nullptr,
                                long long *fk_copy_us = nullptr,
                                long long *fk_calc_us = nullptr,
                                long long *fk_posture_convert_us = nullptr,
                                long long *fk_lock_wait_us = nullptr,
                                long long *fk_model_calc_us = nullptr,
                                long long *delta_us = nullptr,
                                long long *ik_us = nullptr,
                                long long *ik_pose_convert_us = nullptr,
                                long long *ik_model_calc_us = nullptr,
                                long long *ik_post_process_us = nullptr) {
        last_remote_cmd_pos_delta = remote_cmd.pos_delta;
        last_remote_cmd_pos_delta_valid = true;
        last_remote_cmd_rot_delta = remote_cmd.rot_delta;
        last_remote_cmd_rot_delta_valid = true;

        const auto fk_begin = std::chrono::steady_clock::now();
        Eigen::Matrix4d tf_q_cache = getFwdKineT_local(q_cache,
                                               arm_side,
                                               fk_copy_us,
                                               fk_calc_us,
                                               fk_posture_convert_us,
                                               fk_lock_wait_us,
                                               fk_model_calc_us);
        if (fk_us != nullptr) {
            *fk_us = duration_us_since(fk_begin);
        }
        last_tf_q_cache = tf_q_cache;
        last_tf_q_cache_valid = true;
        
        const auto delta_begin = std::chrono::steady_clock::now();
        Eigen::Matrix4d tf_delta_vr = getDeltaVR(remote_cmd, arm_side);
        last_tf_delta_vr = tf_delta_vr;
        last_tf_delta_vr_valid = true;

        //const auto delta_pos = delta_translation_mm(delta);
        //const auto delta_rot = delta_rotation_array(delta);
        // 3. 提取分量
        Eigen::Matrix3d R_cache = tf_q_cache.block<3,3>(0,0);
        Eigen::Vector3d t_cache = tf_q_cache.block<3,1>(0,3);
        // 从 T_delta_VR 提取增量旋转 R_delta_VR 和增量平移 t_delta_VR
        Eigen::Matrix3d R_delta_vr = tf_delta_vr.block<3, 3>(0, 0);
        Eigen::Vector3d t_delta_vr = tf_delta_vr.block<3, 1>(0, 3);

         // 4. 计算新的目标姿态 (T_new)

        // 新的旋转 (保持末端坐标系增量)：
        Eigen::Matrix3d R_new = R_cache * R_delta_vr;
        // 新的平移 (改为世界坐标系增量)：
        // t_new = t_cache + t_delta_vr
        Eigen::Vector3d t_new = t_cache + t_delta_vr;

        // 构建tf_new
        Eigen::Matrix4d tf_new = Eigen::Matrix4d::Identity();
        tf_new.block<3, 3>(0, 0) = R_new;
        tf_new.block<3, 1>(0, 3) = t_new;
        if (delta_us != nullptr) {
            *delta_us = duration_us_since(delta_begin);
        }
        last_tf_new = tf_new;
        last_tf_new_valid = true;

        const auto ik_begin = std::chrono::steady_clock::now();
        if(arm_side){
            // bool analytical_IK_success = getInvKineQ_k1(tf_new, q_now, q_end, arm_side);
            //Vector7d q_now_right = double_to_vector(q_now);
            Vector7d q_now_right;
            for (int i = 0; i < 7; ++i) {
                q_now_right(i) = q_now[i];
            }
            ArmNodeLocalIKSolution sol_right = ik7dof_slover_local(
                tf_new, q_now_right, arm_side, ik_pose_convert_us, ik_model_calc_us, ik_post_process_us);
            //vector_to_double(sol_right.q_end, q_end);
            for (int i = 0; i < 7; ++i) {
                q_end[i] = sol_right.q_end(i);
            }
        }
        else{
            //Vector7d q_now_left = double_to_vector(q_now);
            Vector7d q_now_left;
            for (int i = 0; i < 7; ++i) {
                q_now_left(i) = q_now[i];
            }
            last_q_now_left = q_now_left;
            last_q_now_left_valid = true;
            ArmNodeLocalIKSolution sol_left = ik7dof_slover_local(
                tf_new, q_now_left, arm_side, ik_pose_convert_us, ik_model_calc_us, ik_post_process_us);
            last_sol_left_q_end = sol_left.q_end;
            last_sol_left_q_end_valid = true;
            last_sol_left_ik_success = sol_left.ik_success;
            last_sol_left_err_msg = sol_left.err_msg;
            for (int i = 0; i < 7; ++i) {
                q_end[i] = sol_left.q_end(i);
            }
        }
        if (ik_us != nullptr) {
            *ik_us = duration_us_since(ik_begin);
        }

    };

    while (rclcpp::ok() && !vr_teleop_stop_.load()) {
        const auto cycle_begin = std::chrono::steady_clock::now();
        ++debug_tick;
        long long stage_remote_us = 0;
        long long stage_start_ik_total_us = 0;
        long long stage_start_ik_fk_us = 0;
        long long stage_fk_copy_us = 0;
        long long stage_fk_calcFkLeft_us = 0;
        long long stage_fk_posture_convert_us = 0;
        long long stage_fk_lock_wait_us = 0;
        long long stage_fk_model_calc_us = 0;
        long long stage_start_ik_delta_us = 0;
        long long stage_start_ik_ik_us = 0;
        long long stage_ik_pose_convert_us = 0;
        long long stage_ik_model_calc_us = 0;
        long long stage_ik_post_process_us = 0;
        long long stage_filter_us = 0;

        if (!arm_driver_initialized_.load() || ar5_arm_driver == nullptr) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }

       if (!ar5_arm_driver->isServoReadyLeft()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        dc.shmArmOut.get(&dc.armOut);
        //memcpy(arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        //memcpy(&dc.armIn.left_arm_joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        if (first_) {
            current_cmd = read_left_joints_actual(dc, ar5_arm_driver); //读取armOut的实际关节角度
            if (max_abs_joint_diff(current_cmd, std::array<double, kArmDof>{}) < 0.01) {
                current_cmd = read_left_joints_from_arm_in(dc); //如果armOut的实际关节角度全是0（可能是读错了），就改为读取armIn的关节角度
            }
      
            // desired_target = current_cmd;
            // configure_vr_filters(vr_filters_left_, current_cmd);//根据当前关节角度配置滤波器
            // write_left_joint_command(dc, current_cmd);//把当前关节角度写回armIn的目标关节角度
            //filters_ready = true;
            desired_target = current_cmd;
            last_accepted_target = current_cmd;
            //configure_vr_filters(vr_filters_left_, current_cmd);//根据当前关节角度配置滤波器
            configure_vr_filters_stage1(vr_stage1_filters_left_, current_cmd);
            // joint_s_start = current_cmd;
            // joint_s_cmd_cache = current_cmd;
            // joint_s_delta.fill(0.0);
            // joint_s.reset();
            // joint_s_time = 0.0;
            // joint_s_inited = false;
            // configure_vr_filters_stage2(vr_stage2_filters_left_, current_cmd);
            write_left_joint_command(dc, current_cmd);//把当前关节角度写回armIn的目标关节角度
            memcpy(arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            memcpy(joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            first_ = false;
        }
        
        bool remote_online = false;
        std::vector<float> remote_data;
        {
            ///std::lock_guard<std::mutex> lock(latest_bridge_mtx_);
            remote_online = latest_remote_online_;
            remote_data = latest_remote_data_;
        }

        if(remote_online){
            const auto remote_begin = std::chrono::steady_clock::now();
            vr_handler_.processRawData(remote_data, left_remote_cmd_, right_remote_cmd_);
            stage_remote_us = duration_us_since(remote_begin);
            bool left_arm_at_home = true;
           // bool right_arm_at_home = true;
            // for (int i = 0; i < kArmDof; ++i){
            //     if (std::abs(dc.armOut.left_arm_joints[i] - home[i]) > kHomeReachTolRad) {
            //         left_arm_at_home = false;
            //     }
            //     // if (std::abs(dc.armOut.left_arm_joints[i] - home[i]) > kHomeReachTolRad) {
            //     //     right_arm_at_home = false;
            //     // }
            // }
            for (int i = 0; i < kArmDof; ++i){
                const double diffL = std::abs(init_joint[0][i] - dc.armOut.left_arm_joints[i]);
                if (diffL >= kV2HomeEpsilonRad) {
                    left_arm_at_home = false;
                }
            }

            if (left_remote_cmd_.init_flag == true){
                left_back_home = true;
            }

            if(left_back_home == true){
                std::cout <<"左臂正在返回home" <<std::endl;
                if (left_arm_at_home) {
                    left_back_home = false;
                    const auto home_actual = read_left_joints_actual(dc, ar5_arm_driver);
                    {
                        Vector7d q_home_actual = Vector7d::Zero();
                        Vector7d q_home_nominal = Vector7d::Zero();
                        for (int i = 0; i < kArmDof; ++i) {
                            q_home_actual(i) = home_actual[i];
                            q_home_nominal(i) = init_joint[0][i];
                        }
                        //对比实际和home的偏差。
                        const Eigen::Matrix4d tf_home_actual = vfa7_fk_tool(q_home_actual, false);
                        const Eigen::Matrix4d tf_home_nominal = vfa7_fk_tool(q_home_nominal, false);
                        left_home_rotation_correction_ =
                            tf_home_actual.block<3, 3>(0, 0) *
                            tf_home_nominal.block<3, 3>(0, 0).transpose();
                    }
                    // for (int i = 0; i < 7; ++i) {
                    //     vr_filters_left_[i].set_cur_delta((i < 4) ? deg2rad(15) : deg2rad(40));
                    // }

                    // vr_filters_left_[0].set_max_delta(deg2rad(0.7));
                    // vr_filters_left_[1].set_max_delta(deg2rad(0.7));
                    // vr_filters_left_[2].set_max_delta(deg2rad(0.7));
                    // vr_filters_left_[3].set_max_delta(deg2rad(0.7));
                    // vr_filters_left_[4].set_max_delta(deg2rad(0.9));
                    // vr_filters_left_[5].set_max_delta(deg2rad(0.9));
                    // vr_filters_left_[6].set_max_delta(deg2rad(0.9));
                    configure_vr_filters_stage1(vr_stage1_filters_left_, home_actual);
                    // joint_s_start = home_actual;
                    // joint_s_cmd_cache = home_actual;
                    // joint_s_delta.fill(0.0);
                    // joint_s.reset();
                    // joint_s_time = 0.0;
                    // joint_s_inited = false;
                    // configure_vr_filters_stage2(vr_stage2_filters_left_, home_actual);

                    std::cout <<"左臂成功返回到home位置" <<std::endl;
                    memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
                    memcpy(joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
                    memcpy(&arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
                    //last_accepted_target = read_left_joints_actual(dc, ar5_arm_driver);

                }
                else{
                    memcpy(&arm_joints_left_exp, init_joint[0], sizeof(init_joint[0]));
                }
            }
            else{
                std::cout <<"跟踪VR" <<std::endl;
                if (left_remote_cmd_.action_flag == 1){
                    // if (!left_action_was_active) {
                    //     memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(joints_cache_left));
                    // }
                    vr_delta_pose_left = left_remote_cmd_;
                    //double ik_target_candidate[7];
                    //memcpy(ik_target_candidate, arm_joints_left_exp, sizeof(ik_target_candidate));
                    const auto start_ik_begin = std::chrono::steady_clock::now();
                    start_ik_request(vr_delta_pose_left,
                                     dc.armOut.left_arm_joints,
                                     joints_left_exp,
                                     joints_cache_left,
                                     0,
                                     &stage_start_ik_fk_us,
                                     &stage_fk_copy_us,
                                     &stage_fk_calcFkLeft_us,
                                     &stage_fk_posture_convert_us,
                                     &stage_fk_lock_wait_us,
                                     &stage_fk_model_calc_us,
                                     &stage_start_ik_delta_us,
                                     &stage_start_ik_ik_us,
                                     &stage_ik_pose_convert_us,
                                     &stage_ik_model_calc_us,
                                     &stage_ik_post_process_us);//1走左臂 VFA7 IK/FK
                    stage_start_ik_total_us = duration_us_since(start_ik_begin);
                    memcpy(&arm_joints_left_exp, joints_left_exp, sizeof(joints_left_exp));
                    // std::array<double, kArmDof> candidate_target{};
                    // for (int i = 0; i < kArmDof; ++i) {
                    //     candidate_target[i] = ik_target_candidate[i];
                    // }

                    // 按住LB时持续跟随，但只有IK目标跳变足够大才换目标。
                    // if (!left_action_was_active ||
                    //     max_abs_joint_diff(candidate_target, last_accepted_target) > kV2TargetAcceptTolRad) {
                    //     memcpy(joints_left_exp, ik_target_candidate, sizeof(ik_target_candidate));
                    //     memcpy(arm_joints_left_exp, ik_target_candidate, sizeof(ik_target_candidate));
                    //     last_accepted_target = candidate_target;
                    // }
                }
                else{
                    if (!isJointDiff(joints_left_exp, dc.armOut.left_arm_joints) ){ //如果当前的期望关节角度和armOut的实际关节角度差异较大（说明armOut的实际关节角度可能已经更新了），就更新期望关节角度并进行一次IK计算，以跟上armOut的实际状态；否则就不更新期望关节角度，保持原来的IK目标，继续跟踪VR输入。
                        const auto start_ik_begin = std::chrono::steady_clock::now();
                        start_ik_request(vr_delta_pose_left,
                                         dc.armOut.left_arm_joints,
                                         joints_left_exp,
                                         joints_cache_left,
                                         0,
                                         &stage_start_ik_fk_us,
                                         &stage_fk_copy_us,
                                         &stage_fk_calcFkLeft_us,
                                         &stage_fk_posture_convert_us,
                                         &stage_fk_lock_wait_us,
                                         &stage_fk_model_calc_us,
                                         &stage_start_ik_delta_us,
                                         &stage_start_ik_ik_us,
                                         &stage_ik_pose_convert_us,
                                         &stage_ik_model_calc_us,
                                         &stage_ik_post_process_us);//1走左臂 VFA7 IK/FK
                        stage_start_ik_total_us = duration_us_since(start_ik_begin);
                        memcpy(&arm_joints_left_exp, joints_left_exp, sizeof(joints_left_exp));
                    }else{
                        memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(joints_cache_left)); // 更新q_cache
                    }

                    // memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(joints_cache_left));
                    // memcpy(joints_left_exp, dc.armOut.left_arm_joints, sizeof(joints_left_exp));
                    // memcpy(arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(arm_joints_left_exp));
                    // last_accepted_target = read_left_joints_actual(dc, ar5_arm_driver);
                }
                //left_action_was_active = (left_remote_cmd_.action_flag == 1);
            }  
        } 
        // else {
        //     left_action_was_active = false;
        // }

        // ArmDelta left_cmd{};
        // ArmDelta right_cmd{};
        // const bool have_vr = remote_online && remote_data.size() == 48u * 7u;
        // if (have_vr) {
            
        // }
        //dc.shmArmOut.get(&dc.armOut);    
        
        current_cmd = read_left_joints_from_arm_in(dc); //命令值
        //const auto actual_feedback_raw = read_left_joints_actual(dc, ar5_arm_driver); //真实值
        //std::array<double, kArmDof> current_feedback = actual_feedback_raw;
        if (!joints_are_finite(current_cmd) ||
            max_abs_joint_diff(current_cmd, std::array<double, kArmDof>{}) < 1e-9) {
            current_cmd = read_left_joints_actual(dc, ar5_arm_driver);
        }
        // if (!joints_are_finite(current_feedback) ||
        //     max_abs_joint_diff(current_feedback, std::array<double, kArmDof>{}) < 1e-9) {
        //     current_feedback = current_cmd;
        // }
        if (left_back_home) {
            current_cmd = read_left_joints_actual(dc, ar5_arm_driver);
        }
        for (int i = 0; i < kArmDof; ++i) {
            desired_target[i] = arm_joints_left_exp[i];
        }
        // if (left_back_home) {
        //     last_accepted_target = desired_target;
        // }
        {
            const auto filter_begin = std::chrono::steady_clock::now();
            current_cmd = filter_next_command_stage12(vr_stage1_filters_left_,
                                                      current_cmd,
                                                      desired_target);
            stage_filter_us = duration_us_since(filter_begin);
        }
        // current_cmd = apply_joint_s_line(desired_target,
        //                                  current_feedback,
        //                                  joint_s_start,
        //                                  joint_s,
        //                                  joint_s_time,
        //                                  joint_s_inited,
        //                                  joint_s_delta,
        //                                  joint_s_cmd_cache);

        {
            const auto elapsed_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - cycle_begin).count();
            const char *elapsed_status = elapsed_status_string(elapsed_ms);
            std::ostringstream debug_line;
            debug_line << "##############################\n"
                       << "[" << now_string_ms() << "] V2_DEBUG"
                       << " tick=" << debug_tick << "\n"
                       << "remote_cmd_pos_delta="
                       << (last_remote_cmd_pos_delta_valid ? fmt_vec3(last_remote_cmd_pos_delta, 6) : std::string("[]")) << "\n"
                       << "remote_cmd_rot_delta_rotvec_deg="
                       << (last_remote_cmd_rot_delta_valid ? fmt_rotvec_deg(last_remote_cmd_rot_delta, 3) : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "joints_cache_left=" << ([&]() {
                            std::array<double, kArmDof> q{};
                            for (int i = 0; i < kArmDof; ++i) q[i] = joints_cache_left[i];
                            return fmt_joint_deg(q);
                        })() << "\n"
                       << "tf_q_cache=\n"
                       << (last_tf_q_cache_valid ? fmt_tf4(last_tf_q_cache) : std::string("[]")) << "\n"
                       << "tf_q_cache_posture_xyzrpy="
                       << (last_fk_posture_valid ? fmt_posture6(last_fk_posture) : std::string("[]")) << "\n"
                       << "tf_q_cache_rotvec_deg="
                       << (last_tf_q_cache_valid ? fmt_rotvec_deg(last_tf_q_cache.block<3, 3>(0, 0), 3) : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "tf_delta_vr=\n"
                       << (last_tf_delta_vr_valid ? fmt_tf4(last_tf_delta_vr) : std::string("[]")) << "\n"
                       << "tf_delta_vr_rotvec_deg="
                       << (last_tf_delta_vr_valid ? fmt_rotvec_deg(last_tf_delta_vr.block<3, 3>(0, 0), 3) : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "q_now_left=" << (last_q_now_left_valid ? ([&]() {
                            std::array<double, kArmDof> q{};
                            for (int i = 0; i < kArmDof; ++i) q[i] = last_q_now_left(i);
                            return fmt_joint_deg(q);
                       })() : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "tf_new=\n"
                       << (last_tf_new_valid ? fmt_tf4(last_tf_new) : std::string("[]")) << "\n"
                       << "xyz q1 q2 q3 q4 = " << (last_tf_new_valid ? ([&]() {
                            const Eigen::Matrix3d r = last_tf_new.block<3, 3>(0, 0);
                            const Eigen::Quaterniond q(r);
                            std::ostringstream oss;
                            oss << last_tf_new(0, 3) << " " << last_tf_new(1, 3) << " " << last_tf_new(2, 3)
                                << " " << q.w() << " " << q.x() << " " << q.y() << " " << q.z()
                                << "  # q1=w, q2=x, q3=y, q4=z";
                            return oss.str();
                       })() : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "sol_left_q_end=" << (last_sol_left_q_end_valid ? ([&]() {
                            bool same_to_q_now_left = last_q_now_left_valid;
                            std::array<double, kArmDof> q{};
                            for (int i = 0; i < kArmDof; ++i) {
                                q[i] = last_sol_left_q_end(i);
                                if (same_to_q_now_left &&
                                    std::abs(last_sol_left_q_end(i) - last_q_now_left(i)) >= 0.001) {
                                    same_to_q_now_left = false;
                                }
                            }
                            return same_to_q_now_left ? std::string("SAME_to_q_now_left")
                                                      : fmt_joint_deg(q);
                        })() : std::string("[]")) << "\n"
                       << "sol_fail_reason=" << (last_sol_left_q_end_valid ? ([&]() {
                            bool same_to_q_now_left = last_q_now_left_valid;
                            if (same_to_q_now_left) {
                                for (int i = 0; i < kArmDof; ++i) {
                                    if (std::abs(last_sol_left_q_end(i) - last_q_now_left(i)) >= 0.001) {
                                        same_to_q_now_left = false;
                                        break;
                                    }
                                }
                            }
                            return classify_sol_fail_reason(last_sol_left_err_msg,
                                                            last_sol_left_ik_success,
                                                            same_to_q_now_left);
                        })() : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "desired_target=" << fmt_joint_deg(desired_target) << "\n"
                       //<< "accepted_target=" << fmt_joint_deg(last_accepted_target) << "\n"
                       << "current_cmd=" << fmt_joint_deg(current_cmd) << "\n"
                       << "dc.armOut.left_arm_joints=" << ([&]() {
                            std::array<double, kArmDof> q{};
                            for (int i = 0; i < kArmDof; ++i) q[i] = dc.armOut.left_arm_joints[i];
                            return fmt_joint_deg(q);
                        })() << "\n"
                       << "arm_out_left=" << fmt_joint_deg(read_left_joints_from_arm_out(dc)) << "\n"
                       //<< "stage_remote_us=" << stage_remote_us << "\n"
                       //<< "stage_start_ik_total_us=" << stage_start_ik_total_us << "\n"
                       //<< "stage_start_ik_fk_us=" << stage_start_ik_fk_us << "\n"
                       //<< "fk_copy_us=" << stage_fk_copy_us << "\n"
                       //<< "fk_vfa7_tool_us=" << stage_fk_calcFkLeft_us << "\n"
                       //<< "fk_lock_wait_us=" << stage_fk_lock_wait_us << "\n"
                       //<< "fk_model_calc_us=" << stage_fk_model_calc_us << "\n"
                       //<< "fk_posture_convert_us=" << stage_fk_posture_convert_us << "\n"
                       //<< "stage_start_ik_delta_us=" << stage_start_ik_delta_us << "\n"
                       //<< "stage_start_ik_ik_us=" << stage_start_ik_ik_us << "\n"
                       //<< "ik_pose_convert_us=" << stage_ik_pose_convert_us << "\n"
                       //<< "ik_model_calc_us=" << stage_ik_model_calc_us << "\n"
                       //<< "ik_post_process_us=" << stage_ik_post_process_us << "\n"
                       //<< "stage_filter_us=" << stage_filter_us << "\n"
                       //<< "elapsed_ms=" << elapsed_ms << "\n"
                       << "elapsed_status=" << elapsed_status
                       << " (OK:<" << kElapsedTightMs
                       << "ms, TIGHT:" << kElapsedTightMs << "~" << kVrWriterPeriodMs
                       << "ms, OVERRUN:>" << kVrWriterPeriodMs
                       << "ms, SEVERE:>" << kElapsedSevereMs << "ms)\n"
                       << "##############################";
            std::cout << debug_line.str() << std::endl;
            if (vr_teleop_log_.is_open()) {
                vr_teleop_log_ << debug_line.str() << "\n";
            }
            if (elapsed_ms > kVrWriterPeriodMs) {
                std::cout << "!!! V2_DEBUG_PERIOD_WARN tick=" << debug_tick
                          << " elapsed_ms=" << elapsed_ms
                          << " status=" << elapsed_status
                          << " period_ms=" << kVrWriterPeriodMs
                          << " remote_us=" << stage_remote_us
                          << " start_ik_total_us=" << stage_start_ik_total_us
                          << " fk_us=" << stage_start_ik_fk_us
                          << " fk_copy_us=" << stage_fk_copy_us
                          << " fk_vfa7_tool_us=" << stage_fk_calcFkLeft_us
                          << " fk_lock_wait_us=" << stage_fk_lock_wait_us
                          << " fk_model_calc_us=" << stage_fk_model_calc_us
                          << " fk_posture_convert_us=" << stage_fk_posture_convert_us
                          << " delta_us=" << stage_start_ik_delta_us
                          << " ik_us=" << stage_start_ik_ik_us
                          << " ik_pose_convert_us=" << stage_ik_pose_convert_us
                          << " ik_model_calc_us=" << stage_ik_model_calc_us
                          << " ik_post_process_us=" << stage_ik_post_process_us
                          << " filter_us=" << stage_filter_us
                          << std::endl;
            }
        }

        // if (!left_back_home && !left_remote_cmd_.action_flag) {
        //     memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        // }
        // current_cmd = filter_next_command(vr_filters_left_, dc.armOut.left_arm_joints, arm_joints_left_exp);

        {
            for (int i = 0; i < 7; ++i)
            {
                //dc.armIn.left_arm_joints[i] = fit[i].update(arm_joints_left_exp[i],dc.armOut.left_arm_joints[i]);
                dc.armIn.left_arm_joints[i] = current_cmd[i];
                //dc.armIn.left_arm_joints[i] = init_joint[0][i];
                //dc.armIn.right_arm_joints[i] = lowpass_filter_right[i].update(outRef.rob.arm_joints_right_exp[i], dc.armOut.right_arm_joints[i]);
            }
            dc.shmArmIn.set(&dc.armIn);
        }

        const auto elapsed = std::chrono::steady_clock::now() - cycle_begin;
        const auto period = std::chrono::milliseconds(kVrWriterPeriodMs);
        if (elapsed < period) {
            std::this_thread::sleep_for(period - elapsed);
        }
    }

    RCLCPP_INFO(this->get_logger(), "arm-node VR teleop planner stopped");
}

#if 0
void RokaeArmDriverNode::vr_teleop_loop_v3() {
    if (!vr_teleop_enabled_) {
        RCLCPP_INFO(this->get_logger(), "arm-node VR teleop planner disabled by parameter");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "arm-node VR teleop planner started");

    std::array<double, kArmDof> anchor_joints = home_joint_rad();
    std::array<double, kArmDof> desired_target = anchor_joints;
    std::array<double, kArmDof> current_cmd = anchor_joints;
    std::array<double, kArmDof> last_accepted_target = anchor_joints;
    std::array<double, kArmDof> joint_s_start = anchor_joints;
    std::array<double, kArmDof> joint_s_delta{};
    std::array<double, kArmDof> joint_s_cmd_cache = anchor_joints;
    std::shared_ptr<rokae::JointMotionGenerator> joint_s;
    double joint_s_time = 0.0;
    bool joint_s_inited = false;
    const std::array<double, kArmDof> home = home_joint_rad();
    constexpr double kV2HomeEpsilonRad = deg_to_rad_local(1);

   
    bool left_action_was_active = false;
    bool left_home_active = false;
    bool x_was_pressed = false;

    Eigen::Matrix4d last_ik_delta = Eigen::Matrix4d::Identity();
 
    rokae::CartesianPosition last_ik_anchor_pose{};
    rokae::CartesianPosition last_ik_target_pose{};
    uint64_t debug_tick = 0;
    std::array<double, 6> last_fk_posture{};
    bool last_fk_posture_valid = false;
    std::array<double, 7> last_fk_q_input{};
    bool last_fk_q_input_valid = false;
    Eigen::Matrix4d last_fk_tf = Eigen::Matrix4d::Identity();
    bool last_fk_tf_valid = false;
    Eigen::Matrix4d last_tf_q_cache = Eigen::Matrix4d::Identity();
    bool last_tf_q_cache_valid = false;
    Eigen::Matrix4d last_tf_delta_vr = Eigen::Matrix4d::Identity();
    bool last_tf_delta_vr_valid = false;
    Eigen::Vector3d last_remote_cmd_pos_delta = Eigen::Vector3d::Zero();
    bool last_remote_cmd_pos_delta_valid = false;
    Eigen::Matrix3d last_remote_cmd_rot_delta = Eigen::Matrix3d::Identity();
    bool last_remote_cmd_rot_delta_valid = false;
    Vector7d last_q_now_left = Vector7d::Zero();
    bool last_q_now_left_valid = false;
    Eigen::Matrix4d last_tf_new = Eigen::Matrix4d::Identity();
    bool last_tf_new_valid = false;
    Vector7d last_sol_left_q_end = Vector7d::Zero();
    bool last_sol_left_q_end_valid = false;
    bool last_sol_left_ik_success = false;
    std::string last_sol_left_err_msg;
    Vector7d last_ik_q_end = Vector7d::Zero();
    bool last_ik_q_end_valid = false;

    Eigen::Vector3d left_anchor_raw_pos_m = Eigen::Vector3d::Zero();
    Eigen::Vector3d left_anchor_vrhandler_pos_m = Eigen::Vector3d::Zero();

    rokae::arm_minc::LeftArmMincAdapter minc_left;
    std::string minc_init_error;
    if (!minc_left.initialize(&minc_init_error)) {
        RCLCPP_ERROR(this->get_logger(),
                     "arm-node VR teleop v3 MINC init failed: %s",
                     minc_init_error.c_str());
        return;
    }
    RCLCPP_INFO(this->get_logger(),
                "arm-node VR teleop v3 using MINC model: %s",
                minc_left.model_path().c_str());

    auto fmt_posture6 = [](const std::array<double, 6> &posture) {
        std::ostringstream oss;
        oss << "[" << posture[0] << ", " << posture[1] << ", " << posture[2]
            << ", " << rad_to_deg_local(posture[3]) << ", "
            << rad_to_deg_local(posture[4]) << ", "
            << rad_to_deg_local(posture[5]) << "]";
        return oss.str();
    };

    auto fmt_vec7 = [](const Vector7d &q) {
        std::ostringstream oss;
        oss << "[" << q(0) << ", " << q(1) << ", " << q(2) << ", " << q(3)
            << ", " << q(4) << ", " << q(5) << ", " << q(6) << "]";
        return oss.str();
    };

    auto fmt_tf4 = [](const Eigen::Matrix4d &tf) {
        std::ostringstream oss;
        oss << "[";
        for (int r = 0; r < 4; ++r) {
            if (r > 0) {
                oss << "; ";
            }
            oss << "[" << tf(r, 0) << ", " << tf(r, 1) << ", " << tf(r, 2) << ", " << tf(r, 3) << "]";
        }
        oss << "]";
        return oss.str();
    };

    auto getFwdKineT_local = [this, &minc_left, &last_fk_posture, &last_fk_posture_valid, &last_fk_q_input, &last_fk_q_input_valid, &last_fk_tf, &last_fk_tf_valid](
                                 const double q[7],
                                 bool arm_side,
                                 long long *fk_copy_us = nullptr,
                                 long long *fk_calc_us = nullptr,
                                 long long *fk_posture_convert_us = nullptr,
                                 long long *fk_lock_wait_us = nullptr,
                                 long long *fk_model_calc_us = nullptr) {
        (void)arm_side;
        Eigen::Matrix4d tf = Eigen::Matrix4d::Identity();
        if (ar5_arm_driver == nullptr) {
            return tf;
        }

        const auto copy_begin = std::chrono::steady_clock::now();
        for (int i = 0; i < 7; ++i) {
            last_fk_q_input[i] = q[i];
        }
        last_fk_q_input_valid = true;

        std::array<double, kArmDof> q_array{};
        for (int i = 0; i < 7; ++i) {
            q_array[i] = q[i];
        }
        if (fk_copy_us != nullptr) {
            *fk_copy_us = duration_us_since(copy_begin);
        }

        const auto calc_begin = std::chrono::steady_clock::now();
        std::string fk_error;
        const bool fk_ok = minc_left.fk_tool(q_array, tf, &fk_error);
        if (fk_calc_us != nullptr) {
            *fk_calc_us = duration_us_since(calc_begin);
        }
        if (fk_lock_wait_us != nullptr) {
            *fk_lock_wait_us = 0;
        }
        if (fk_model_calc_us != nullptr) {
            *fk_model_calc_us = duration_us_since(calc_begin);
        }
        if (!fk_ok) {
            last_fk_posture_valid = false;
            last_fk_tf = Eigen::Matrix4d::Identity();
            last_fk_tf_valid = false;
            if (fk_posture_convert_us != nullptr) {
                *fk_posture_convert_us = 0;
            }
            RCLCPP_WARN_THROTTLE(this->get_logger(),
                                 *this->get_clock(),
                                 2000,
                                 "vr_teleop_loop_v3 MINC FK failed: %s",
                                 fk_error.c_str());
            return tf;
        }

        const auto posture_begin = std::chrono::steady_clock::now();
        std::array<double, 16> tf_array{};
        for (int i = 0; i < 16; ++i) {
            tf_array[i] = tf(i / 4, i % 4);
        }
        std::array<double, 6> posture_raw{};
        rokae::Utils::transArrayToPosture(tf_array, posture_raw);
        std::array<double, 6> posture{ //m，rad
            posture_raw[0],
            posture_raw[1],
            posture_raw[2],
            posture_raw[3],
            posture_raw[4],
            posture_raw[5]
        };
        last_fk_posture = posture;
        last_fk_posture_valid = true;
        last_fk_tf = tf;
        last_fk_tf_valid = true;
        if (fk_posture_convert_us != nullptr) {
            *fk_posture_convert_us = duration_us_since(posture_begin);
        }
        return tf;
    };

    auto ik7dof_slover_local = [this, &minc_left, &last_ik_q_end, &last_ik_q_end_valid](
                                   const Eigen::Matrix4d &tf_target,
                                   const Vector7d &q_seed,
                                   bool arm_side,
                                   long long *ik_pose_convert_us = nullptr,
                                   long long *ik_model_calc_us = nullptr,
                                   long long *ik_post_process_us = nullptr) {
        (void)arm_side;
        ArmNodeLocalIKSolution sol{};
        sol.q_end = q_seed;
        sol.ik_success = false;

        if (ar5_arm_driver == nullptr) {
            sol.err_msg = "arm driver is null";
            return sol;
        }

        if (ik_pose_convert_us != nullptr) {
            *ik_pose_convert_us = 0;
        }
        if (ik_model_calc_us != nullptr) {
            *ik_model_calc_us = 0;
        }
        if (ik_post_process_us != nullptr) {
            *ik_post_process_us = 0;
        }

        const auto pose_convert_begin = std::chrono::steady_clock::now();
        if (ik_pose_convert_us != nullptr) {
            *ik_pose_convert_us = duration_us_since(pose_convert_begin);
        }

        std::array<double, kArmDof> seed_q{};
        for (int i = 0; i < kArmDof; ++i) {
            seed_q[i] = q_seed(i);
        }
        std::array<double, kArmDof> ik_q = seed_q;
        std::string ik_error;
        const auto model_calc_begin = std::chrono::steady_clock::now();
        const bool ik_ok = minc_left.ik_tool(tf_target, seed_q, ik_q, &ik_error);
        if (ik_model_calc_us != nullptr) {
            *ik_model_calc_us = duration_us_since(model_calc_begin);
        }

        if (!ik_ok) {
            last_ik_q_end = sol.q_end;
            last_ik_q_end_valid = true;
            sol.err_msg = std::string("minc ik failed: ") + ik_error;
            return sol;
        }

        const auto post_process_begin = std::chrono::steady_clock::now();
        for (int i = 0; i < kArmDof; ++i) {
            sol.q_end(i) = ik_q[i];
        }

        vector_unwrapping(sol.q_end, q_seed);
        clamp_joint_limits(sol.q_end);
        last_ik_q_end = sol.q_end;
        last_ik_q_end_valid = true;

        const double move_distance = joint_movement_distance(sol.q_end, q_seed);
        if (move_distance >= M_PI) {
            sol.q_end = q_seed;
            last_ik_q_end = sol.q_end;
            last_ik_q_end_valid = true;
            sol.err_msg = "vfa7 ik move distance too large, keep seed";
            if (ik_post_process_us != nullptr) {
                *ik_post_process_us = duration_us_since(post_process_begin);
            }
            return sol;
        }

        sol.q_all.clear();
        sol.q_all.push_back(sol.q_end);
        sol.ik_success = true;
        sol.err_msg = "minc ik success";
        if (ik_post_process_us != nullptr) {
            *ik_post_process_us = duration_us_since(post_process_begin);
        }
        return sol;
    };

    
    auto start_ik_request = [&]( ArmDelta &remote_cmd,
                                 double q_now[7],
                                 double q_end[7],
                                 double q_cache[7],
                                bool arm_side,
                                long long *fk_us = nullptr,
                                long long *fk_copy_us = nullptr,
                                long long *fk_calc_us = nullptr,
                                long long *fk_posture_convert_us = nullptr,
                                long long *fk_lock_wait_us = nullptr,
                                long long *fk_model_calc_us = nullptr,
                                long long *delta_us = nullptr,
                                long long *ik_us = nullptr,
                                long long *ik_pose_convert_us = nullptr,
                                long long *ik_model_calc_us = nullptr,
                                long long *ik_post_process_us = nullptr) {
        last_remote_cmd_pos_delta = remote_cmd.pos_delta;
        last_remote_cmd_pos_delta_valid = true;
        last_remote_cmd_rot_delta = remote_cmd.rot_delta;
        last_remote_cmd_rot_delta_valid = true;

        const auto fk_begin = std::chrono::steady_clock::now();
        Eigen::Matrix4d tf_q_cache = getFwdKineT_local(q_cache,
                                               arm_side,
                                               fk_copy_us,
                                               fk_calc_us,
                                               fk_posture_convert_us,
                                               fk_lock_wait_us,
                                               fk_model_calc_us);
        if (fk_us != nullptr) {
            *fk_us = duration_us_since(fk_begin);
        }
        last_tf_q_cache = tf_q_cache;
        last_tf_q_cache_valid = true;
        
        const auto delta_begin = std::chrono::steady_clock::now();
        Eigen::Matrix4d tf_delta_vr = getDeltaVR(remote_cmd, arm_side);
        last_tf_delta_vr = tf_delta_vr;
        last_tf_delta_vr_valid = true;

        //const auto delta_pos = delta_translation_mm(delta);
        //const auto delta_rot = delta_rotation_array(delta);
        // 3. 提取分量
        Eigen::Matrix3d R_cache = tf_q_cache.block<3,3>(0,0);
        Eigen::Vector3d t_cache = tf_q_cache.block<3,1>(0,3);
        // 从 T_delta_VR 提取增量旋转 R_delta_VR 和增量平移 t_delta_VR
        Eigen::Matrix3d R_delta_vr = tf_delta_vr.block<3, 3>(0, 0);
        Eigen::Vector3d t_delta_vr = tf_delta_vr.block<3, 1>(0, 3);

         // 4. 计算新的目标姿态 (T_new)

        // 新的旋转 (保持末端坐标系增量)：
        Eigen::Matrix3d R_new = R_cache * R_delta_vr;
        // 新的平移 (改为世界坐标系增量)：
        // t_new = t_cache + t_delta_vr
        Eigen::Vector3d t_new = t_cache + t_delta_vr;

        // 构建tf_new
        Eigen::Matrix4d tf_new = Eigen::Matrix4d::Identity();
        tf_new.block<3, 3>(0, 0) = R_new;
        tf_new.block<3, 1>(0, 3) = t_new;
        if (delta_us != nullptr) {
            *delta_us = duration_us_since(delta_begin);
        }
        last_tf_new = tf_new;
        last_tf_new_valid = true;

        const auto ik_begin = std::chrono::steady_clock::now();
        if(arm_side){
            // bool analytical_IK_success = getInvKineQ_k1(tf_new, q_now, q_end, arm_side);
            //Vector7d q_now_right = double_to_vector(q_now);
            Vector7d q_now_right;
            for (int i = 0; i < 7; ++i) {
                q_now_right(i) = q_now[i];
            }
            ArmNodeLocalIKSolution sol_right = ik7dof_slover_local(
                tf_new, q_now_right, arm_side, ik_pose_convert_us, ik_model_calc_us, ik_post_process_us);
            //vector_to_double(sol_right.q_end, q_end);
            for (int i = 0; i < 7; ++i) {
                q_end[i] = sol_right.q_end(i);
            }
        }
        else{
            //Vector7d q_now_left = double_to_vector(q_now);
            Vector7d q_now_left;
            for (int i = 0; i < 7; ++i) {
                q_now_left(i) = q_now[i];
            }
            last_q_now_left = q_now_left;
            last_q_now_left_valid = true;
            ArmNodeLocalIKSolution sol_left = ik7dof_slover_local(
                tf_new, q_now_left, arm_side, ik_pose_convert_us, ik_model_calc_us, ik_post_process_us);
            last_sol_left_q_end = sol_left.q_end;
            last_sol_left_q_end_valid = true;
            last_sol_left_ik_success = sol_left.ik_success;
            last_sol_left_err_msg = sol_left.err_msg;
            for (int i = 0; i < 7; ++i) {
                q_end[i] = sol_left.q_end(i);
            }
        }
        if (ik_us != nullptr) {
            *ik_us = duration_us_since(ik_begin);
        }

    };

    while (rclcpp::ok() && !vr_teleop_stop_.load()) {
        const auto cycle_begin = std::chrono::steady_clock::now();
        ++debug_tick;
        long long stage_remote_us = 0;
        long long stage_start_ik_total_us = 0;
        long long stage_start_ik_fk_us = 0;
        long long stage_fk_copy_us = 0;
        long long stage_fk_calcFkLeft_us = 0;
        long long stage_fk_posture_convert_us = 0;
        long long stage_fk_lock_wait_us = 0;
        long long stage_fk_model_calc_us = 0;
        long long stage_start_ik_delta_us = 0;
        long long stage_start_ik_ik_us = 0;
        long long stage_ik_pose_convert_us = 0;
        long long stage_ik_model_calc_us = 0;
        long long stage_ik_post_process_us = 0;
        long long stage_filter_us = 0;

        if (!arm_driver_initialized_.load() || ar5_arm_driver == nullptr) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }

       if (!ar5_arm_driver->isServoReadyLeft()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }
        dc.shmArmOut.get(&dc.armOut);
        //memcpy(arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        //memcpy(&dc.armIn.left_arm_joints, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        if (first_) {
            current_cmd = read_left_joints_actual(dc, ar5_arm_driver); //读取armOut的实际关节角度
            if (max_abs_joint_diff(current_cmd, std::array<double, kArmDof>{}) < 0.01) {
                current_cmd = read_left_joints_from_arm_in(dc); //如果armOut的实际关节角度全是0（可能是读错了），就改为读取armIn的关节角度
            }
      
            // desired_target = current_cmd;
            // configure_vr_filters(vr_filters_left_, current_cmd);//根据当前关节角度配置滤波器
            // write_left_joint_command(dc, current_cmd);//把当前关节角度写回armIn的目标关节角度
            //filters_ready = true;
            desired_target = current_cmd;
            last_accepted_target = current_cmd;
            //configure_vr_filters(vr_filters_left_, current_cmd);//根据当前关节角度配置滤波器
            configure_vr_filters_stage1(vr_stage1_filters_left_, current_cmd);
            // joint_s_start = current_cmd;
            // joint_s_cmd_cache = current_cmd;
            // joint_s_delta.fill(0.0);
            // joint_s.reset();
            // joint_s_time = 0.0;
            // joint_s_inited = false;
            // configure_vr_filters_stage2(vr_stage2_filters_left_, current_cmd);
            write_left_joint_command(dc, current_cmd);//把当前关节角度写回armIn的目标关节角度
            memcpy(arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            memcpy(joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
            first_ = false;
        }
        
        bool remote_online = false;
        std::vector<float> remote_data;
        {
            ///std::lock_guard<std::mutex> lock(latest_bridge_mtx_);
            remote_online = latest_remote_online_;
            remote_data = latest_remote_data_;
        }

        if(remote_online){
            const auto remote_begin = std::chrono::steady_clock::now();
            vr_handler_.processRawData(remote_data, left_remote_cmd_, right_remote_cmd_);
            stage_remote_us = duration_us_since(remote_begin);
            bool left_arm_at_home = true;
           // bool right_arm_at_home = true;
            // for (int i = 0; i < kArmDof; ++i){
            //     if (std::abs(dc.armOut.left_arm_joints[i] - home[i]) > kHomeReachTolRad) {
            //         left_arm_at_home = false;
            //     }
            //     // if (std::abs(dc.armOut.left_arm_joints[i] - home[i]) > kHomeReachTolRad) {
            //     //     right_arm_at_home = false;
            //     // }
            // }
            for (int i = 0; i < kArmDof; ++i){
                const double diffL = std::abs(init_joint[0][i] - dc.armOut.left_arm_joints[i]);
                if (diffL >= kV2HomeEpsilonRad) {
                    left_arm_at_home = false;
                }
            }

            if (left_remote_cmd_.init_flag == true){
                left_back_home = true;
            }

            if(left_back_home == true){
                std::cout <<"左臂正在返回home" <<std::endl;
                if (left_arm_at_home) {
                    left_back_home = false;
                    const auto home_actual = read_left_joints_actual(dc, ar5_arm_driver);
                    {
                        std::array<double, kArmDof> home_nominal{};
                        for (int i = 0; i < kArmDof; ++i) {
                            home_nominal[i] = init_joint[0][i];
                        }
                        Eigen::Matrix4d tf_home_actual = Eigen::Matrix4d::Identity();
                        Eigen::Matrix4d tf_home_nominal = Eigen::Matrix4d::Identity();
                        std::string home_fk_actual_error;
                        std::string home_fk_nominal_error;
                        const bool home_fk_actual_ok =
                            minc_left.fk_tool(home_actual, tf_home_actual, &home_fk_actual_error);
                        const bool home_fk_nominal_ok =
                            minc_left.fk_tool(home_nominal, tf_home_nominal, &home_fk_nominal_error);
                        if (home_fk_actual_ok && home_fk_nominal_ok) {
                            left_home_rotation_correction_ =
                                tf_home_actual.block<3, 3>(0, 0) *
                                tf_home_nominal.block<3, 3>(0, 0).transpose();
                        } else {
                            left_home_rotation_correction_ = Eigen::Matrix3d::Identity();
                            RCLCPP_WARN(this->get_logger(),
                                        "vr_teleop_loop_v3 home correction FK failed: actual=%s nominal=%s",
                                        home_fk_actual_error.c_str(),
                                        home_fk_nominal_error.c_str());
                        }
                    }
                    // for (int i = 0; i < 7; ++i) {
                    //     vr_filters_left_[i].set_cur_delta((i < 4) ? deg2rad(15) : deg2rad(40));
                    // }

                    // vr_filters_left_[0].set_max_delta(deg2rad(0.7));
                    // vr_filters_left_[1].set_max_delta(deg2rad(0.7));
                    // vr_filters_left_[2].set_max_delta(deg2rad(0.7));
                    // vr_filters_left_[3].set_max_delta(deg2rad(0.7));
                    // vr_filters_left_[4].set_max_delta(deg2rad(0.9));
                    // vr_filters_left_[5].set_max_delta(deg2rad(0.9));
                    // vr_filters_left_[6].set_max_delta(deg2rad(0.9));
                    configure_vr_filters_stage1(vr_stage1_filters_left_, home_actual);
                    // joint_s_start = home_actual;
                    // joint_s_cmd_cache = home_actual;
                    // joint_s_delta.fill(0.0);
                    // joint_s.reset();
                    // joint_s_time = 0.0;
                    // joint_s_inited = false;
                    // configure_vr_filters_stage2(vr_stage2_filters_left_, home_actual);

                    std::cout <<"左臂成功返回到home位置" <<std::endl;
                    memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
                    memcpy(joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
                    memcpy(&arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
                    //last_accepted_target = read_left_joints_actual(dc, ar5_arm_driver);

                }
                else{
                    memcpy(&arm_joints_left_exp, init_joint[0], sizeof(init_joint[0]));
                }
            }
            else{
                std::cout <<"跟踪VR" <<std::endl;
                if (left_remote_cmd_.action_flag == 1){
                    // if (!left_action_was_active) {
                    //     memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(joints_cache_left));
                    // }
                    vr_delta_pose_left = left_remote_cmd_;
                    //double ik_target_candidate[7];
                    //memcpy(ik_target_candidate, arm_joints_left_exp, sizeof(ik_target_candidate));
                    const auto start_ik_begin = std::chrono::steady_clock::now();
                    start_ik_request(vr_delta_pose_left,
                                     dc.armOut.left_arm_joints,
                                     joints_left_exp,
                                     joints_cache_left,
                                     0,
                                     &stage_start_ik_fk_us,
                                     &stage_fk_copy_us,
                                     &stage_fk_calcFkLeft_us,
                                     &stage_fk_posture_convert_us,
                                     &stage_fk_lock_wait_us,
                                     &stage_fk_model_calc_us,
                                     &stage_start_ik_delta_us,
                                     &stage_start_ik_ik_us,
                                     &stage_ik_pose_convert_us,
                                     &stage_ik_model_calc_us,
                                     &stage_ik_post_process_us);//1走左臂 VFA7 IK/FK
                    stage_start_ik_total_us = duration_us_since(start_ik_begin);
                    memcpy(&arm_joints_left_exp, joints_left_exp, sizeof(joints_left_exp));
                    // std::array<double, kArmDof> candidate_target{};
                    // for (int i = 0; i < kArmDof; ++i) {
                    //     candidate_target[i] = ik_target_candidate[i];
                    // }

                    // 按住LB时持续跟随，但只有IK目标跳变足够大才换目标。
                    // if (!left_action_was_active ||
                    //     max_abs_joint_diff(candidate_target, last_accepted_target) > kV2TargetAcceptTolRad) {
                    //     memcpy(joints_left_exp, ik_target_candidate, sizeof(ik_target_candidate));
                    //     memcpy(arm_joints_left_exp, ik_target_candidate, sizeof(ik_target_candidate));
                    //     last_accepted_target = candidate_target;
                    // }
                }
                else{
                    if (!isJointDiff(joints_left_exp, dc.armOut.left_arm_joints) ){ //如果当前的期望关节角度和armOut的实际关节角度差异较大（说明armOut的实际关节角度可能已经更新了），就更新期望关节角度并进行一次IK计算，以跟上armOut的实际状态；否则就不更新期望关节角度，保持原来的IK目标，继续跟踪VR输入。
                        const auto start_ik_begin = std::chrono::steady_clock::now();
                        start_ik_request(vr_delta_pose_left,
                                         dc.armOut.left_arm_joints,
                                         joints_left_exp,
                                         joints_cache_left,
                                         0,
                                         &stage_start_ik_fk_us,
                                         &stage_fk_copy_us,
                                         &stage_fk_calcFkLeft_us,
                                         &stage_fk_posture_convert_us,
                                         &stage_fk_lock_wait_us,
                                         &stage_fk_model_calc_us,
                                         &stage_start_ik_delta_us,
                                         &stage_start_ik_ik_us,
                                         &stage_ik_pose_convert_us,
                                         &stage_ik_model_calc_us,
                                         &stage_ik_post_process_us);//1走左臂 VFA7 IK/FK
                        stage_start_ik_total_us = duration_us_since(start_ik_begin);
                        memcpy(&arm_joints_left_exp, joints_left_exp, sizeof(joints_left_exp));
                    }else{
                        memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(joints_cache_left)); // 更新q_cache
                    }

                    // memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(joints_cache_left));
                    // memcpy(joints_left_exp, dc.armOut.left_arm_joints, sizeof(joints_left_exp));
                    // memcpy(arm_joints_left_exp, dc.armOut.left_arm_joints, sizeof(arm_joints_left_exp));
                    // last_accepted_target = read_left_joints_actual(dc, ar5_arm_driver);
                }
                //left_action_was_active = (left_remote_cmd_.action_flag == 1);
            }  
        } 
        // else {
        //     left_action_was_active = false;
        // }

        // ArmDelta left_cmd{};
        // ArmDelta right_cmd{};
        // const bool have_vr = remote_online && remote_data.size() == 48u * 7u;
        // if (have_vr) {
            
        // }
        //dc.shmArmOut.get(&dc.armOut);    
        
        current_cmd = read_left_joints_from_arm_in(dc); //命令值
        //const auto actual_feedback_raw = read_left_joints_actual(dc, ar5_arm_driver); //真实值
        //std::array<double, kArmDof> current_feedback = actual_feedback_raw;
        if (!joints_are_finite(current_cmd) ||
            max_abs_joint_diff(current_cmd, std::array<double, kArmDof>{}) < 1e-9) {
            current_cmd = read_left_joints_actual(dc, ar5_arm_driver);
        }
        // if (!joints_are_finite(current_feedback) ||
        //     max_abs_joint_diff(current_feedback, std::array<double, kArmDof>{}) < 1e-9) {
        //     current_feedback = current_cmd;
        // }
        if (left_back_home) {
            current_cmd = read_left_joints_actual(dc, ar5_arm_driver);
        }
        for (int i = 0; i < kArmDof; ++i) {
            desired_target[i] = arm_joints_left_exp[i];
        }
        // if (left_back_home) {
        //     last_accepted_target = desired_target;
        // }
        {
            const auto filter_begin = std::chrono::steady_clock::now();
            current_cmd = filter_next_command_stage12(vr_stage1_filters_left_,
                                                      current_cmd,
                                                      desired_target);
            stage_filter_us = duration_us_since(filter_begin);
        }
        // current_cmd = apply_joint_s_line(desired_target,
        //                                  current_feedback,
        //                                  joint_s_start,
        //                                  joint_s,
        //                                  joint_s_time,
        //                                  joint_s_inited,
        //                                  joint_s_delta,
        //                                  joint_s_cmd_cache);

        {
            const auto elapsed_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - cycle_begin).count();
            const char *elapsed_status = elapsed_status_string(elapsed_ms);
            std::ostringstream debug_line;
            debug_line << "##############################\n"
                       << "[" << now_string_ms() << "] V2_DEBUG"
                       << " tick=" << debug_tick << "\n"
                       << "remote_cmd_pos_delta="
                       << (last_remote_cmd_pos_delta_valid ? fmt_vec3(last_remote_cmd_pos_delta, 6) : std::string("[]")) << "\n"
                       << "remote_cmd_rot_delta_rotvec_deg="
                       << (last_remote_cmd_rot_delta_valid ? fmt_rotvec_deg(last_remote_cmd_rot_delta, 3) : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "joints_cache_left=" << ([&]() {
                            std::array<double, kArmDof> q{};
                            for (int i = 0; i < kArmDof; ++i) q[i] = joints_cache_left[i];
                            return fmt_joint_deg(q);
                        })() << "\n"
                       << "tf_q_cache=\n"
                       << (last_tf_q_cache_valid ? fmt_tf4(last_tf_q_cache) : std::string("[]")) << "\n"
                       << "tf_q_cache_posture_xyzrpy="
                       << (last_fk_posture_valid ? fmt_posture6(last_fk_posture) : std::string("[]")) << "\n"
                       << "tf_q_cache_rotvec_deg="
                       << (last_tf_q_cache_valid ? fmt_rotvec_deg(last_tf_q_cache.block<3, 3>(0, 0), 3) : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "tf_delta_vr=\n"
                       << (last_tf_delta_vr_valid ? fmt_tf4(last_tf_delta_vr) : std::string("[]")) << "\n"
                       << "tf_delta_vr_rotvec_deg="
                       << (last_tf_delta_vr_valid ? fmt_rotvec_deg(last_tf_delta_vr.block<3, 3>(0, 0), 3) : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "q_now_left=" << (last_q_now_left_valid ? ([&]() {
                            std::array<double, kArmDof> q{};
                            for (int i = 0; i < kArmDof; ++i) q[i] = last_q_now_left(i);
                            return fmt_joint_deg(q);
                       })() : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "tf_new=\n"
                       << (last_tf_new_valid ? fmt_tf4(last_tf_new) : std::string("[]")) << "\n"
                       << "xyz q1 q2 q3 q4 = " << (last_tf_new_valid ? ([&]() {
                            const Eigen::Matrix3d r = last_tf_new.block<3, 3>(0, 0);
                            const Eigen::Quaterniond q(r);
                            std::ostringstream oss;
                            oss << last_tf_new(0, 3) << " " << last_tf_new(1, 3) << " " << last_tf_new(2, 3)
                                << " " << q.w() << " " << q.x() << " " << q.y() << " " << q.z()
                                << "  # q1=w, q2=x, q3=y, q4=z";
                            return oss.str();
                       })() : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "sol_left_q_end=" << (last_sol_left_q_end_valid ? ([&]() {
                            bool same_to_q_now_left = last_q_now_left_valid;
                            std::array<double, kArmDof> q{};
                            for (int i = 0; i < kArmDof; ++i) {
                                q[i] = last_sol_left_q_end(i);
                                if (same_to_q_now_left &&
                                    std::abs(last_sol_left_q_end(i) - last_q_now_left(i)) >= 0.001) {
                                    same_to_q_now_left = false;
                                }
                            }
                            return same_to_q_now_left ? std::string("SAME_to_q_now_left")
                                                      : fmt_joint_deg(q);
                        })() : std::string("[]")) << "\n"
                       << "sol_fail_reason=" << (last_sol_left_q_end_valid ? ([&]() {
                            bool same_to_q_now_left = last_q_now_left_valid;
                            if (same_to_q_now_left) {
                                for (int i = 0; i < kArmDof; ++i) {
                                    if (std::abs(last_sol_left_q_end(i) - last_q_now_left(i)) >= 0.001) {
                                        same_to_q_now_left = false;
                                        break;
                                    }
                                }
                            }
                            return classify_sol_fail_reason(last_sol_left_err_msg,
                                                            last_sol_left_ik_success,
                                                            same_to_q_now_left);
                        })() : std::string("[]")) << "\n"
                       << "*********************************\n"
                       << "desired_target=" << fmt_joint_deg(desired_target) << "\n"
                       //<< "accepted_target=" << fmt_joint_deg(last_accepted_target) << "\n"
                       << "current_cmd=" << fmt_joint_deg(current_cmd) << "\n"
                       << "dc.armOut.left_arm_joints=" << ([&]() {
                            std::array<double, kArmDof> q{};
                            for (int i = 0; i < kArmDof; ++i) q[i] = dc.armOut.left_arm_joints[i];
                            return fmt_joint_deg(q);
                        })() << "\n"
                       << "arm_out_left=" << fmt_joint_deg(read_left_joints_from_arm_out(dc)) << "\n"
                       //<< "stage_remote_us=" << stage_remote_us << "\n"
                       //<< "stage_start_ik_total_us=" << stage_start_ik_total_us << "\n"
                       //<< "stage_start_ik_fk_us=" << stage_start_ik_fk_us << "\n"
                       //<< "fk_copy_us=" << stage_fk_copy_us << "\n"
                       //<< "fk_vfa7_tool_us=" << stage_fk_calcFkLeft_us << "\n"
                       //<< "fk_lock_wait_us=" << stage_fk_lock_wait_us << "\n"
                       //<< "fk_model_calc_us=" << stage_fk_model_calc_us << "\n"
                       //<< "fk_posture_convert_us=" << stage_fk_posture_convert_us << "\n"
                       //<< "stage_start_ik_delta_us=" << stage_start_ik_delta_us << "\n"
                       //<< "stage_start_ik_ik_us=" << stage_start_ik_ik_us << "\n"
                       //<< "ik_pose_convert_us=" << stage_ik_pose_convert_us << "\n"
                       //<< "ik_model_calc_us=" << stage_ik_model_calc_us << "\n"
                       //<< "ik_post_process_us=" << stage_ik_post_process_us << "\n"
                       //<< "stage_filter_us=" << stage_filter_us << "\n"
                       //<< "elapsed_ms=" << elapsed_ms << "\n"
                       << "elapsed_status=" << elapsed_status
                       << " (OK:<" << kElapsedTightMs
                       << "ms, TIGHT:" << kElapsedTightMs << "~" << kVrWriterPeriodMs
                       << "ms, OVERRUN:>" << kVrWriterPeriodMs
                       << "ms, SEVERE:>" << kElapsedSevereMs << "ms)\n"
                       << "##############################";
            std::cout << debug_line.str() << std::endl;
            if (vr_teleop_log_.is_open()) {
                vr_teleop_log_ << debug_line.str() << "\n";
            }
            if (elapsed_ms > kVrWriterPeriodMs) {
                std::cout << "!!! V2_DEBUG_PERIOD_WARN tick=" << debug_tick
                          << " elapsed_ms=" << elapsed_ms
                          << " status=" << elapsed_status
                          << " period_ms=" << kVrWriterPeriodMs
                          << " remote_us=" << stage_remote_us
                          << " start_ik_total_us=" << stage_start_ik_total_us
                          << " fk_us=" << stage_start_ik_fk_us
                          << " fk_copy_us=" << stage_fk_copy_us
                          << " fk_vfa7_tool_us=" << stage_fk_calcFkLeft_us
                          << " fk_lock_wait_us=" << stage_fk_lock_wait_us
                          << " fk_model_calc_us=" << stage_fk_model_calc_us
                          << " fk_posture_convert_us=" << stage_fk_posture_convert_us
                          << " delta_us=" << stage_start_ik_delta_us
                          << " ik_us=" << stage_start_ik_ik_us
                          << " ik_pose_convert_us=" << stage_ik_pose_convert_us
                          << " ik_model_calc_us=" << stage_ik_model_calc_us
                          << " ik_post_process_us=" << stage_ik_post_process_us
                          << " filter_us=" << stage_filter_us
                          << std::endl;
            }
        }

        // if (!left_back_home && !left_remote_cmd_.action_flag) {
        //     memcpy(joints_cache_left, dc.armOut.left_arm_joints, sizeof(dc.armOut.left_arm_joints));
        // }
        // current_cmd = filter_next_command(vr_filters_left_, dc.armOut.left_arm_joints, arm_joints_left_exp);

        {
            for (int i = 0; i < 7; ++i)
            {
                //dc.armIn.left_arm_joints[i] = fit[i].update(arm_joints_left_exp[i],dc.armOut.left_arm_joints[i]);
                dc.armIn.left_arm_joints[i] = current_cmd[i];
                //dc.armIn.left_arm_joints[i] = init_joint[0][i];
                //dc.armIn.right_arm_joints[i] = lowpass_filter_right[i].update(outRef.rob.arm_joints_right_exp[i], dc.armOut.right_arm_joints[i]);
            }
            dc.shmArmIn.set(&dc.armIn);
        }

        const auto elapsed = std::chrono::steady_clock::now() - cycle_begin;
        const auto period = std::chrono::milliseconds(kVrWriterPeriodMs);
        if (elapsed < period) {
            std::this_thread::sleep_for(period - elapsed);
        }
    }

    RCLCPP_INFO(this->get_logger(), "arm-node VR teleop planner stopped");
}
#endif

void RokaeArmDriverNode::vr_teleop_loop_v3() {
    RCLCPP_WARN(this->get_logger(),
                "vr_teleop_loop_v3 MINC backend disabled in main node due startup conflict; fallback to v2");
    vr_teleop_loop_v2();
}



void RokaeArmDriverNode::vr_teleop_loop() {
    if (!vr_teleop_enabled_) {
        RCLCPP_INFO(this->get_logger(), "arm-node VR teleop planner disabled by parameter");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "arm-node VR teleop planner started");

    std::array<double, kArmDof> anchor_joints = home_joint_rad();
    std::array<double, kArmDof> last_success_target = anchor_joints;
    std::array<double, kArmDof> desired_target = anchor_joints;
    std::array<double, kArmDof> current_cmd = anchor_joints;
    const std::array<double, kArmDof> home = home_joint_rad();
    bool filters_ready = false;
    bool left_action_was_active = false;
    bool left_home_active = false;
    bool x_was_pressed = false;
    bool ik_inflight = false;
    bool last_ik_success = false;
    int last_ik_solver_code = 0;
    std::string last_ik_message;
    std::array<double, kArmDof> last_ik_seed = anchor_joints;
    std::array<double, kArmDof> last_ik_anchor = anchor_joints;
    std::array<double, kArmDof> last_ik_solution = anchor_joints;
    Eigen::Matrix4d last_ik_delta = Eigen::Matrix4d::Identity();
    bool last_ik_anchor_pose_valid = false;
    bool last_ik_target_pose_valid = false;
    rokae::CartesianPosition last_ik_anchor_pose{};
    rokae::CartesianPosition last_ik_target_pose{};
    Eigen::Vector3d left_anchor_raw_pos_m = Eigen::Vector3d::Zero();
    Eigen::Vector3d left_anchor_vrhandler_pos_m = Eigen::Vector3d::Zero();
    uint64_t ik_generation = 0;
    uint64_t accepted_ik_generation = 0;
    uint64_t tick = 0;
    size_t sim_udp_index = 0;
    auto last_sim_udp_step_time = std::chrono::steady_clock::time_point::min();
    std::future<ArmNodeIkResult> ik_future;
    auto last_ik_request_time = std::chrono::steady_clock::time_point::min();

    auto start_ik_request = [&](const ArmDelta &left_cmd,
                                const std::array<double, kArmDof> &seed,
                                const std::array<double, kArmDof> &anchor,
                                const uint64_t generation) {
        const Eigen::Matrix4d delta =
            make_rokae_delta_from_vr(left_cmd, vr_teleop_use_rotation_,
                                     vr_teleop_position_limit_mm_);
        const auto delta_pos = delta_translation_mm(delta);
        const auto delta_rot = delta_rotation_array(delta);

        ik_future = std::async(
            std::launch::async,
            [this, seed, anchor, delta_pos, delta_rot, delta, generation]() {
                ArmNodeIkResult result;
                result.generation = generation;
                result.delta = delta;
                result.solution = seed;
                result.seed = seed;
                result.anchor_joints = anchor;

                if (!arm_driver_initialized_.load() || ar5_arm_driver == nullptr) {
                    result.success = false;
                    result.solver_code = -1;
                    result.message = "arm driver not initialized";
                    return result;
                }

                const bool zero_translation =
                    std::abs(delta_pos[0]) < 1e-6 &&
                    std::abs(delta_pos[1]) < 1e-6 &&
                    std::abs(delta_pos[2]) < 1e-6;
                const bool identity_rotation =
                    (delta.block<3, 3>(0, 0) - Eigen::Matrix3d::Identity()).norm() < 1e-9;
                if (zero_translation && identity_rotation) {
                    result.success = true;
                    result.solver_code = 0;
                    result.solution = anchor;
                    result.message = "zero delta, hold anchor";
                    return result;
                }

                result.success = ar5_arm_driver->solveDeltaIkLeft(
                    seed,
                    anchor,
                    delta_pos,
                    delta_rot,
                    result.solution,
                    result.solver_code,
                    result.message,
                    &result.anchor_pose,
                    &result.target_pose);
                result.anchor_pose_valid = result.success || result.solver_code == 0 ||
                    result.message.find("official calcIk failed") != std::string::npos;
                result.target_pose_valid = result.anchor_pose_valid &&
                    result.message.find("official calcFk failed") == std::string::npos;
                return result;
            });
        ik_inflight = true;
        last_ik_request_time = std::chrono::steady_clock::now();
    };

    while (rclcpp::ok() && !vr_teleop_stop_.load()) {
        const auto cycle_begin = std::chrono::steady_clock::now();

        if (!arm_driver_initialized_.load() || ar5_arm_driver == nullptr) {
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            continue;
        }

        if (!filters_ready) {
            current_cmd = read_left_joints_actual(dc, ar5_arm_driver);
            if (!joints_are_finite(current_cmd) ||
                max_abs_joint_diff(current_cmd, std::array<double, kArmDof>{}) < 1e-9) {
                current_cmd = read_left_joints_from_arm_in(dc);
            }
            if (!joints_are_finite(current_cmd)) {
                current_cmd = home;
            }
            anchor_joints = current_cmd;
            last_success_target = current_cmd;
            desired_target = current_cmd;
            configure_vr_filters(vr_filters_left_, current_cmd);
            write_left_joint_command(dc, current_cmd);
            filters_ready = true;
        }

        bool remote_online = false;
        std::vector<float> remote_data;
        const char *sim_udp_name = "";
        {   
            remote_online = latest_remote_online_;
            remote_data = latest_remote_data_;
        }

        if (vr_teleop_sim_udp_ && remote_online && remote_data.size() == 48u * 7u) {
            const bool real_lb_pressed = rokae_vr_sim::left_lb_pressed(remote_data);
            const auto now = std::chrono::steady_clock::now();
            if (!real_lb_pressed) {
                sim_udp_index = 0;
                last_sim_udp_step_time = std::chrono::steady_clock::time_point::min();
                sim_udp_name = "sim_udp_wait_real_lb";
            } else if (last_sim_udp_step_time == std::chrono::steady_clock::time_point::min()) {
                last_sim_udp_step_time = now;
            } else if (now - last_sim_udp_step_time >=
                    std::chrono::milliseconds(vr_teleop_sim_udp_sample_period_ms_)) {
                if (sim_udp_index + 1u < rokae_vr_sim::kSimUdpSamples.size()) {
                    ++sim_udp_index;
                }
                last_sim_udp_step_time = now;
            }

            if (real_lb_pressed) {
                const auto &sample = rokae_vr_sim::kSimUdpSamples[sim_udp_index];
                remote_data = rokae_vr_sim::apply_sample_to_bridge_raw_data(remote_data, sample);
                sim_udp_name = sample.name;
            }
        }

        ArmDelta left_cmd{};
        ArmDelta right_cmd{};
        const bool have_vr = remote_online && remote_data.size() == 48u * 7u;
        if (have_vr) {
            vr_handler_.processRawData(remote_data, left_cmd, right_cmd);
        }

        const bool left_action = have_vr && left_cmd.action_flag;
        const bool left_action_rising = left_action && !left_action_was_active;
        const bool x_pressed = have_vr && left_cmd.init_flag;
        const bool x_rising = x_pressed && !x_was_pressed;

        if (x_rising) {
            current_cmd = read_left_joints_from_arm_in(dc); //目标
            const auto actual = read_left_joints_actual(dc, ar5_arm_driver);//实际
            if (!joints_are_finite(current_cmd)) {
                current_cmd = actual;
            }
            if (!joints_are_finite(current_cmd)) {
                current_cmd = home;
            }
            desired_target = home;
            last_success_target = home;
            anchor_joints = actual;
            configure_vr_filters(vr_filters_left_, current_cmd);
            left_home_active = true;

            if (vr_teleop_log_.is_open()) {
                vr_teleop_log_ << "[" << now_string_ms() << "] X_HOME_START"
                                << " tick=" << tick
                                << " current_cmd_deg=" << fmt_joint_deg(current_cmd)
                                << " actual_deg=" << fmt_joint_deg(actual)
                                << " home_deg=" << fmt_joint_deg(home)
                                << std::endl;
            }
        }

        if (left_action_rising) {
            bool anchor_used_sdk_actual = false;
            const auto actual = read_left_joints_actual(dc, ar5_arm_driver, &anchor_used_sdk_actual);
            current_cmd = read_left_joints_from_arm_in(dc);
            if (!joints_are_finite(current_cmd)) {
                current_cmd = actual;
            }
            if (!joints_are_finite(current_cmd)) {
                current_cmd = last_success_target;
            }

            anchor_joints = actual;
            if (!joints_are_finite(anchor_joints)) {
                anchor_joints = current_cmd;
            }
            last_success_target = anchor_joints;
            desired_target = anchor_joints;
            configure_vr_filters(vr_filters_left_, current_cmd);
            left_home_active = false;

            rokae::CartesianPosition anchor_pose{};
            int fk_code = 0;
            std::string fk_message;
            const bool fk_ok = ar5_arm_driver->calcFkLeft(
                anchor_joints, anchor_pose, fk_code, fk_message);

            Eigen::Vector3d vr_abs_pos = Eigen::Vector3d::Zero();
            Eigen::Matrix3d vr_abs_rot = Eigen::Matrix3d::Identity();
            const bool have_abs_vr_pose =
                extract_left_vr_pose(remote_data, vr_abs_pos, vr_abs_rot);
            const VrPoseDebug anchor_vr_debug =
                make_vr_pose_debug(remote_data, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());
            if (anchor_vr_debug.valid) {
                left_anchor_raw_pos_m = anchor_vr_debug.raw_pos_m;
                left_anchor_vrhandler_pos_m = anchor_vr_debug.vrhandler_pos_m;
            }

            if (vr_teleop_log_.is_open()) {
                write_log_separator(vr_teleop_log_, "LB_PRESS_ANCHOR", tick);
                vr_teleop_log_ << "[" << now_string_ms() << "] LB_PRESS_ANCHOR"
                                << " tick=" << tick
                                << " source=" << (vr_teleop_sim_udp_ ? "SIM_UDP" : "VR")
                                << " sim_sample=" << sim_udp_name
                                << " raw_size=" << remote_data.size()
                                << " anchor_used_sdk_actual=" << (anchor_used_sdk_actual ? 1 : 0)
                                << " have_abs_vr_pose=" << (have_abs_vr_pose ? 1 : 0)
                                << " fk_ok=" << (fk_ok ? 1 : 0)
                                << " fk_code=" << fk_code
                                << "\n";
                vr_teleop_log_ << "    vr_left_abs_pos_control_frame_m="
                                << fmt_vec3(vr_abs_pos, 6) << "\n";
                vr_teleop_log_ << "    udp_raw_abs_pos_m="
                                << (anchor_vr_debug.valid ? fmt_vec3(anchor_vr_debug.raw_pos_m, 6) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    udp_raw_abs_rotvec_deg="
                                << (anchor_vr_debug.valid ? fmt_rotvec_deg(anchor_vr_debug.raw_rot, 2) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    vrhandler_abs_pos_m="
                                << (anchor_vr_debug.valid ? fmt_vec3(anchor_vr_debug.vrhandler_pos_m, 6) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    vrhandler_abs_rotvec_deg="
                                << (anchor_vr_debug.valid ? fmt_rotvec_deg(anchor_vr_debug.vrhandler_rot, 2) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    remote_delta_pos_mm="
                                << fmt_vec3(left_cmd.pos_delta, 3) << "\n";
                vr_teleop_log_ << "    anchor_joint_deg="
                                << fmt_joint_deg(anchor_joints) << "\n";
                vr_teleop_log_ << "    current_cmd_deg="
                                << fmt_joint_deg(current_cmd) << "\n";
                vr_teleop_log_ << "    anchor_fk="
                                << (fk_ok ? fmt_pose_m_rad(anchor_pose) : fk_message)
                                << "\n";
                vr_teleop_log_.flush();
            }
        }

        if (left_action) {
            left_home_active = false;

            if (ik_inflight &&
                ik_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
                const ArmNodeIkResult result = ik_future.get();
                ik_inflight = false;

                if (result.generation >= accepted_ik_generation) {
                    accepted_ik_generation = result.generation;
                    last_ik_success = result.success && joints_are_finite(result.solution);
                    last_ik_solver_code = result.solver_code;
                    last_ik_message = result.message;
                    last_ik_seed = result.seed;
                    last_ik_anchor = result.anchor_joints;
                    last_ik_solution = result.solution;
                    last_ik_delta = result.delta;
                    last_ik_anchor_pose_valid = result.anchor_pose_valid;
                    last_ik_target_pose_valid = result.target_pose_valid;
                    last_ik_anchor_pose = result.anchor_pose;
                    last_ik_target_pose = result.target_pose;
                    if (result.success && joints_are_finite(result.solution)) {
                        last_success_target = result.solution;
                        desired_target = result.solution;
                    }

                    if (vr_teleop_log_.is_open() &&
                        (result.success || (tick % 25) == 0)) {
                        write_log_separator(vr_teleop_log_, "IK_RESULT", tick);
                        vr_teleop_log_ << "[" << now_string_ms() << "] IK_RESULT"
                                        << " tick=" << tick
                                        << " gen=" << result.generation
                                        << " success=" << (result.success ? 1 : 0)
                                        << " code=" << result.solver_code
                                        << " delta_mm=["
                                        << result.delta(0, 3) << ", "
                                        << result.delta(1, 3) << ", "
                                        << result.delta(2, 3) << "]"
                                        << "\n";
                        vr_teleop_log_ << "    msg=" << result.message << "\n";
                        vr_teleop_log_ << "    chain=anchor_joint_deg + arm-node cartesian delta -> official FK/IK -> ik_solution_deg\n";
                        vr_teleop_log_ << "    ik_delta_meaning=base-frame translation mm and rotation matrix sent to AR5::solveDeltaIkLeft\n";
                        vr_teleop_log_ << "    target_deg="
                                        << fmt_joint_deg(last_success_target) << "\n";
                        vr_teleop_log_ << "    target_deg_meaning=latest accepted official IK joint target before 8ms joint filter\n";
                        vr_teleop_log_ << "    ik_anchor_joint_deg="
                                        << fmt_joint_deg(result.anchor_joints) << "\n";
                        vr_teleop_log_ << "    ik_seed_deg="
                                        << fmt_joint_deg(result.seed) << "\n";
                        vr_teleop_log_ << "    ik_solution_deg="
                                        << fmt_joint_deg(result.solution) << "\n";
                        vr_teleop_log_ << "    ik_anchor_pose="
                                        << (result.anchor_pose_valid
                                                ? fmt_pose_m_rad(result.anchor_pose)
                                                : std::string("nan"))
                                        << "\n";
                        vr_teleop_log_ << "    ik_target_pose="
                                        << (result.target_pose_valid
                                                ? fmt_pose_m_rad(result.target_pose)
                                                : std::string("nan"))
                                        << "\n";
                        if (result.anchor_pose_valid && result.target_pose_valid) {
                            vr_teleop_log_ << "    ik_pose_delta_m=["
                                            << (result.target_pose.trans[0] - result.anchor_pose.trans[0]) << ", "
                                            << (result.target_pose.trans[1] - result.anchor_pose.trans[1]) << ", "
                                            << (result.target_pose.trans[2] - result.anchor_pose.trans[2]) << "]\n";
                        }
                        vr_teleop_log_.flush();
                    }
                }
            }

            const auto now = std::chrono::steady_clock::now();
            const bool ik_due =
                !ik_inflight &&
                (last_ik_request_time == std::chrono::steady_clock::time_point::min() ||
                 now - last_ik_request_time >=
                     std::chrono::milliseconds(vr_teleop_ik_period_ms_));
            if (ik_due) {
                const auto seed = last_success_target;
                start_ik_request(left_cmd, seed, anchor_joints, ++ik_generation);
            }
        } else {
            if (ik_inflight &&
                ik_future.wait_for(std::chrono::milliseconds(0)) == std::future_status::ready) {
                (void)ik_future.get();
                ik_inflight = false;
            }

            if (!left_home_active) {
                const auto actual = read_left_joints_actual(dc, ar5_arm_driver);
                if (joints_are_finite(actual)) {
                    current_cmd = actual;
                    last_success_target = actual;
                    desired_target = actual;
                    anchor_joints = actual;
                    configure_vr_filters(vr_filters_left_, current_cmd);
                    write_left_joint_command(dc, current_cmd);
                }
            }
        }

        if (left_home_active &&
            max_abs_joint_diff(read_left_joints_actual(dc, ar5_arm_driver), home) <= kHomeReachTolRad) {
            left_home_active = false;
            const auto actual = read_left_joints_actual(dc, ar5_arm_driver);
            current_cmd = actual;
            anchor_joints = actual;
            last_success_target = actual;
            desired_target = actual;
            configure_vr_filters(vr_filters_left_, current_cmd);

            if (vr_teleop_log_.is_open()) {
                vr_teleop_log_ << "[" << now_string_ms() << "] X_HOME_DONE"
                                << " tick=" << tick
                                << " actual_deg=" << fmt_joint_deg(actual)
                                << std::endl;
            }
        }

        if (left_home_active || left_action) {
            current_cmd = read_left_joints_from_arm_in(dc);
            if (!joints_are_finite(current_cmd)) {
                current_cmd = read_left_joints_actual(dc, ar5_arm_driver);
            }
            if (!joints_are_finite(current_cmd)) {
                current_cmd = desired_target;
            }

            const std::array<double, kArmDof> cmd_before_filter = current_cmd;
            current_cmd = filter_next_command(vr_filters_left_, current_cmd, desired_target);
            write_left_joint_command(dc, current_cmd);
            const auto actual_after_write = read_left_joints_actual(dc, ar5_arm_driver);
            rokae::CartesianPosition actual_pose_after_write{};
            int actual_fk_code = 0;
            std::string actual_fk_message;
            const bool actual_fk_ok = ar5_arm_driver->calcFkLeft(
                actual_after_write, actual_pose_after_write, actual_fk_code, actual_fk_message);
            const VrPoseDebug vr_debug =
                make_vr_pose_debug(remote_data, left_anchor_raw_pos_m, left_anchor_vrhandler_pos_m);

            if (vr_teleop_log_.is_open() && ((tick % 10) == 0 || left_action_rising || x_rising)) {
                write_log_separator(vr_teleop_log_, "CMD", tick);
                vr_teleop_log_ << "[" << now_string_ms() << "] CMD"
                                << " tick=" << tick
                                << " source=" << (vr_teleop_sim_udp_ ? "SIM_UDP" : "VR")
                                << " sim_sample=" << sim_udp_name
                                << " action=" << (left_action ? 1 : 0)
                                << " home=" << (left_home_active ? 1 : 0)
                                << " ik_inflight=" << (ik_inflight ? 1 : 0)
                                << " vr_delta_mm=" << fmt_vec3(left_cmd.pos_delta, 2)
                                << "\n";
                vr_teleop_log_ << "    udp_raw_abs_pos_m="
                                << (vr_debug.valid ? fmt_vec3(vr_debug.raw_pos_m, 6) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    udp_raw_delta_mm_from_LB_anchor="
                                << (vr_debug.valid ? fmt_vec3(vr_debug.raw_delta_mm, 2) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    udp_raw_rotvec_deg="
                                << (vr_debug.valid ? fmt_rotvec_deg(vr_debug.raw_rot, 2) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    vrhandler_abs_pos_m="
                                << (vr_debug.valid ? fmt_vec3(vr_debug.vrhandler_pos_m, 6) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    vrhandler_delta_mm_from_LB_anchor="
                                << (vr_debug.valid ? fmt_vec3(vr_debug.vrhandler_delta_mm, 2) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    vrhandler_rotvec_deg="
                                << (vr_debug.valid ? fmt_rotvec_deg(vr_debug.vrhandler_rot, 2) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    arm_node_ik_delta_mm=["
                                << last_ik_delta(0, 3) << ", "
                                << last_ik_delta(1, 3) << ", "
                                << last_ik_delta(2, 3) << "]\n";
                vr_teleop_log_ << "    arm_node_ik_delta_meaning=VRHandler pos_delta -> make_rokae_delta_from_vr() -> official IK base-frame target delta\n";
                vr_teleop_log_ << "    target_deg=" << fmt_joint_deg(desired_target) << "\n";
                vr_teleop_log_ << "    target_deg_meaning=latest accepted official IK solution; not directly sent until filtered\n";
                vr_teleop_log_ << "    cmd_before_filter_deg=" << fmt_joint_deg(cmd_before_filter) << "\n";
                vr_teleop_log_ << "    shm_cmd_deg=" << fmt_joint_deg(current_cmd) << "\n";
                vr_teleop_log_ << "    shm_cmd_meaning=8ms filter output written to shmArmIn.left_arm_joints; RT thread sends this with sendCommand()\n";
                vr_teleop_log_ << "    actual_deg=" << fmt_joint_deg(actual_after_write) << "\n";
                vr_teleop_log_ << "    actual_pose="
                                << (actual_fk_ok ? fmt_pose_m_rad(actual_pose_after_write) : actual_fk_message)
                                << "\n";
                vr_teleop_log_ << "    target_pose_from_last_ik="
                                << (last_ik_target_pose_valid ? fmt_pose_m_rad(last_ik_target_pose) : std::string("nan"))
                                << "\n";
                vr_teleop_log_ << "    anchor_pose_from_last_ik="
                                << (last_ik_anchor_pose_valid ? fmt_pose_m_rad(last_ik_anchor_pose) : std::string("nan"))
                                << "\n";
                vr_teleop_log_.flush();
            }

            if (vr_teleop_cycle_log_.is_open()) {
                vr_teleop_cycle_log_
                    << now_string_ms()
                    << "," << tick
                    << "," << (left_home_active ? "home" : "teleop")
                    << "," << (vr_teleop_sim_udp_ ? "SIM_UDP" : "VR")
                    << "," << sim_udp_name;
                csv_bool(vr_teleop_cycle_log_, have_vr);
                csv_bool(vr_teleop_cycle_log_, left_action);
                csv_bool(vr_teleop_cycle_log_, left_action_rising);
                csv_bool(vr_teleop_cycle_log_, left_home_active);
                csv_bool(vr_teleop_cycle_log_, ik_inflight);
                vr_teleop_cycle_log_
                    << "," << ik_generation
                    << "," << accepted_ik_generation;
                csv_bool(vr_teleop_cycle_log_, last_ik_success);
                vr_teleop_cycle_log_ << "," << last_ik_solver_code;
                csv_vec3(vr_teleop_cycle_log_, left_cmd.pos_delta);
                csv_delta_xyz_mm(vr_teleop_cycle_log_, last_ik_delta);
                csv_joint_deg(vr_teleop_cycle_log_, actual_after_write);
                csv_joint_deg(vr_teleop_cycle_log_, cmd_before_filter);
                csv_joint_deg(vr_teleop_cycle_log_, desired_target);
                csv_joint_deg(vr_teleop_cycle_log_, current_cmd);
                csv_joint_deg(vr_teleop_cycle_log_, last_ik_anchor);
                csv_joint_deg(vr_teleop_cycle_log_, last_ik_seed);
                csv_joint_deg(vr_teleop_cycle_log_, last_ik_solution);
                csv_pose_or_nan(vr_teleop_cycle_log_, last_ik_anchor_pose, last_ik_anchor_pose_valid);
                csv_pose_or_nan(vr_teleop_cycle_log_, last_ik_target_pose, last_ik_target_pose_valid);
                csv_bool(vr_teleop_cycle_log_, last_ik_anchor_pose_valid);
                csv_bool(vr_teleop_cycle_log_, last_ik_target_pose_valid);
                std::string sanitized_msg = last_ik_message;
                std::replace(sanitized_msg.begin(), sanitized_msg.end(), ',', ';');
                std::replace(sanitized_msg.begin(), sanitized_msg.end(), '\n', ' ');
                vr_teleop_cycle_log_ << "," << sanitized_msg << std::endl;
            }
        }

        left_action_was_active = left_action;
        x_was_pressed = x_pressed;
        ++tick;

        const auto elapsed = std::chrono::steady_clock::now() - cycle_begin;
        const auto period = std::chrono::milliseconds(kVrWriterPeriodMs);
        if (elapsed < period) {
            std::this_thread::sleep_for(period - elapsed);
        }
    }

    RCLCPP_INFO(this->get_logger(), "arm-node VR teleop planner stopped");
}

// void RokaeArmDriverNode::vr_control_loop() {

//     std::cout << "servo move mode  in vr_control_loop" << std::endl;
//     std::vector<float> act_joint(7, 0.0f);
//     std::vector<float> act_cart(6, 0.0f);
//     std::vector<float> act_quat(7, 0.0f);
//     std::error_code ec;
//     const auto cycle = std::chrono::milliseconds(8);

//     while (rclcpp::ok() && vr_control_active_.load()) {
//         const auto cycle_begin = std::chrono::steady_clock::now();
//         Data::armStruct arm_in{};
//         Data::armStruct arm_out{};

//         dc.shmArmIn.get(&arm_in);

//         if (!ar5_arm_driver->setJointServo(arm_in.left_arm_joints, arm_in.right_arm_joints)) {
//             std::this_thread::sleep_for(cycle);
//             continue;
//         }
//         ec.clear();

//         if (ar5_arm_driver->getMotorActual(act_joint, act_cart, act_quat, ec)) {
//             for (int i = 0; i < 7; ++i) {
//                 arm_out.left_arm_joints[i] = act_joint[i];
//                 arm_out.right_arm_joints[i] = 0.0;
//             }
//             for (int i = 0; i < 6; ++i) {
//                 arm_out.left_arm_cart[i] = act_cart[i];
//                 arm_out.right_arm_cart[i] = 0.0;
//             }
//             dc.shmArmOut.set(&arm_out);
//         }

//         const auto elapsed = std::chrono::steady_clock::now() - cycle_begin;
//         if (elapsed < cycle) {
//             std::this_thread::sleep_for(cycle - elapsed);
//         }
//     }
// }

/**
 * @brief 处理伺服运动使能服务请求
 */
// void RokaeArmDriverNode::handle_servo_move_enable(
//     const std::shared_ptr<arm_common::srv::ServoMoveEnable::Request> req,
//     std::shared_ptr<arm_common::srv::ServoMoveEnable::Response> res){
        
//     if (!arm_driver_initialized_ || ar5_arm_driver == nullptr) {
//                 res->error_code = 1;
//                 res->error_msg = "arm driver not initialized";
//                 return;
//     }
//     // 修改：切进伺服前先同步当前关节到 shmArmIn，避免第一帧读到旧值或 0 值
//     if (req->enable) {
//         Data::armStruct arm_now{};
//         Data::armStruct arm_cmd{};

//         dc.shmArmOut.get(&arm_now);
//         std::memcpy(arm_cmd.left_arm_joints, arm_now.left_arm_joints, sizeof(arm_now.left_arm_joints));
//         std::memset(arm_cmd.right_arm_joints, 0, sizeof(arm_cmd.right_arm_joints));
//         std::memset(arm_cmd.left_arm_cart, 0, sizeof(arm_cmd.left_arm_cart));
//         std::memset(arm_cmd.right_arm_cart, 0, sizeof(arm_cmd.right_arm_cart));
//         dc.shmArmIn.set(&arm_cmd);
//     }

//     const bool ok = ar5_arm_driver->switchServoMode(req->enable);

//     res->error_code = ok ? 0u : 1u;
//     res->error_msg = ok
//         ? (req->enable ? "servo mode enabled" : "servo mode disabled")
//         : (req->enable ? "failed to enable servo mode" : "failed to disable servo mode");
// }
void RokaeArmDriverNode::handle_servo_move_enable(
    const std::shared_ptr<arm_common::srv::ServoMoveEnable::Request> req,
    std::shared_ptr<arm_common::srv::ServoMoveEnable::Response> res) {

    if (!arm_driver_initialized_ || ar5_arm_driver == nullptr) {
        res->error_code = 1;
        res->error_msg = "arm driver not initialized";
        return;
    }

    // 修改：servo 使能不再改写目标关节，目标值以上一次 /arm/set_joint 或外部 shm 写入为准

    const bool ok = ar5_arm_driver->switchServoMode(req->enable);

    res->error_code = ok ? 0u : 1u;
    res->error_msg = ok
        ? (req->enable ? "servo mode enabled" : "servo mode disabled")
        : (req->enable ? "failed to enable servo mode" : "failed to disable servo mode");
}

void RokaeArmDriverNode::handle_solve_rokae_delta_ik(
    const std::shared_ptr<arm_common::srv::SolveRokaeDeltaIk::Request> request,
    std::shared_ptr<arm_common::srv::SolveRokaeDeltaIk::Response> response) {
    if (!arm_driver_initialized_ || ar5_arm_driver == nullptr) {
        response->success = false;
        response->solver_code = -1;
        response->message = "arm driver not initialized";
        return;
    }

    std::array<double, 7> seed{};
    std::array<double, 7> anchor{};
    std::array<double, 3> delta_pos{};
    std::array<double, 9> delta_rot{};
    std::array<double, 7> solved{};

    for (size_t i = 0; i < 7; ++i) {
        seed[i] = request->seed_joints[i];
        anchor[i] = request->anchor_joints[i];
    }
    for (size_t i = 0; i < 3; ++i) {
        delta_pos[i] = request->delta_pos_mm[i];
    }
    for (size_t i = 0; i < 9; ++i) {
        delta_rot[i] = request->delta_rot[i];
    }

    int solver_code = 0;
    std::string message;
    const bool ok = ar5_arm_driver->solveDeltaIkLeft(
        seed, anchor, delta_pos, delta_rot, solved, solver_code, message);

    response->success = ok;
    response->solver_code = solver_code;
    response->message = message;
    for (size_t i = 0; i < 7; ++i) {
        response->joints[i] = solved[i];
    }
}



// bool RokaeArmDriverNode::ensure_servo_state(int robot_index, bool target_enable, std::string & error_msg)
// {
//   return robohub_->ensureServoModeByCommandFlag(target_enable, robot_index, error_msg);
// }


void RokaeArmDriverNode::initialize_arm_driver(){
    try
    {
        RCLCPP_INFO(this->get_logger(), "Initializing AR5 arm driver...");
        ar5_arm_driver = new AR5();
        arm_driver_initialized_ = true;
        RCLCPP_INFO(this->get_logger(), "AR5 arm driver initialized successfully.");
    }
    catch (const std::exception &e)
    {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize AR5 arm driver: %s", e.what());
        // arm_driver_initialized_ 保持 false
    }
}

void RokaeArmDriverNode::publish_arm_info_callback()
{
    try
    {
        // 锁定写锁，保护共享数据
        std::unique_lock<std::shared_timed_mutex> lock(data_mutex_);

        if (!arm_driver_initialized_)
        {
            // 未初始化时发布全零数据
            for (size_t i = 0; i < 7; ++i)
            {
                arm_info_msg->joints_left[i] = 0.0f;
                arm_info_msg->joints_right[i] = 0.0f;
                arm_info_msg->pose_quat_left[i] = 0.0f;
                arm_info_msg->pose_quat_right[i] = 0.0f;
                arm_info_msg->command_joints_left[i] = 0.0f;
                arm_info_msg->command_joints_right[i] = 0.0f;
                arm_info_msg->command_pose_quat_left[i] = 0.0f;
                arm_info_msg->command_pose_quat_right[i] = 0.0f;
            }

            for (size_t i = 0; i < 6; ++i)
            {
                arm_info_msg->pose_left[i] = 0.0f;
                arm_info_msg->pose_right[i] = 0.0f;
            }

            arm_info_msg->error_code_l = 0;
            //arm_info_msg->error_code_r = 0;
            arm_info_msg->online = false;
            //arm_info_msg->online = (ar5_arm_driver->getLoginResult() == 0);

            arm_info_msg->enable = false;
            arm_info_msg->arm_mode = 0;
            //arm_info_msg->emergency_stop_l = false;
            //arm_info_msg->emergency_stop_r = false;
        }
        else{
            // 获取指令
            //cmd_joints_dual = predefines::ErProDragPosture; // 直接使用预定义的拖拽位姿作为指令
            std::error_code ec;

            ar5_arm_driver->getMotorCommand(cmd_joints_dual, cmd_quat_dual, ec);
            for (size_t i = 0; i < 7; ++i){
                arm_info_msg->command_joints_left[i] = cmd_joints_dual[i];      // 前7个元素给左手臂
                // arm_info_msg->command_joints_right[i] = cmd_joints_dual[i + 7]; // 后7个元素给右手臂

                arm_info_msg->command_pose_quat_left[i] = cmd_quat_dual[i];      // 前7个元素给左手臂
                // arm_info_msg->command_pose_quat_right[i] = cmd_quat_dual[i + 7]; // 后7个元素给右手臂
            }

            // 获取当前
            ar5_arm_driver->getMotorActual(act_joints_dual, act_cart_dual, act_quat_dual, ec);
            ar5_arm_driver->getMotorStatus(arm_status_l, ec);
            for (size_t i = 0; i < 7; ++i){
                arm_info_msg->joints_left[i] = act_joints_dual[i];      // 前7个元素给左手臂
                //arm_info_msg->joints_right[i] = act_joints_dual[i + 7]; // 后7个元素给右手臂

                arm_info_msg->pose_quat_left[i] = act_quat_dual[i];      // 前7个元素给左手臂
                //arm_info_msg->pose_quat_right[i] = act_quat_dual[i + 7]; // 后7个元素给右手臂
            }

            for (size_t i = 0; i < 6; ++i){
                arm_info_msg->pose_left[i] = act_cart_dual[i];      // 前6个元素给左手臂
                //arm_info_msg->pose_right[i] = act_cart_dual[i + 6]; // 后6个元素给右手臂
            }

            ar5_arm_driver->getError(errorCode_l);
            arm_info_msg->error_code_l = errorCode_l;
            arm_info_msg->online = (ar5_arm_driver->getLoginResult() == 0);
            arm_info_msg->enable = (ar5_arm_driver->getEnableResult() == 1);
            arm_info_msg->arm_mode = ar5_arm_driver->getServoMode();
            //arm_info_msg->emergency_stop_l = arm_status_l.emergency_stop;
            // arm_info_msg->emergency_stop_r = arm_status_r.emergency_stop;
        }

        arm_info_pub_->publish(*arm_info_msg);
    }
    catch (const std::exception &e){
        RCLCPP_ERROR(this->get_logger(), "Failed to publish arm info: %s", e.what());
    }
}

void RokaeArmDriverNode::handle_arm_set_joints(
    const shared_ptr<arm_common::srv::SetJoints::Request> request,
    shared_ptr<arm_common::srv::SetJoints::Response> response){

    if (!arm_driver_initialized_){
        response->success = false;
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }

    // 检查参数范围是否合法
    if (request->zone < 0.0f){
        RCLCPP_ERROR(this->get_logger(), "Invalid zone value. It must be ≥ 0.");
        response->success = false;
        return;
    }

    if (request->joints_left.size() != 7){
        RCLCPP_ERROR(this->get_logger(), "Invalid joint count. Expected 7 joints per arm.");
        response->success = false;
        return;
    }

    vector<float> tar_joints_left(7);
    vector<float> cur_joints_left(7);
    zoneMet = false;

    for (size_t i = 0; i < 7; i++){
        // /arm/set_joint now accepts degree inputs; the AR5 driver and SDK still use radians.
        tar_joints_left[i] = static_cast<float>(deg2rad(request->joints_left[i]));
        //tar_joints_right[i] = request->joints_right[i];
    }

    if (request->zone == 0.0f){
        std::atomic<bool> result_left{false};

        std::thread left_thread([&](){ 
            result_left = ar5_arm_driver->setJoint_left(tar_joints_left, true); 
        });

        // std::thread right_thread([&]()
        //                          { result_right = arm_driver->setJoint_right(tar_joints_right, true); });

        // 等待两个线程执行完毕
        // std::this_thread::sleep_for(std::chrono::seconds(2));
        // errno_t ret = arm_driver->holdOnArm();
        // std::cout << "motion abort ret = " << ret << std::endl;

        left_thread.join();
        //right_thread.join();

        zoneMet = result_left.load(); //&& result_right;
    }

    else
    {
        bool result_left = ar5_arm_driver->setJoint_left(tar_joints_left, false);
        //bool result_right = arm_driver->setJoint_right(tar_joints_right, false);

        if (!result_left)
        {
            RCLCPP_ERROR(this->get_logger(), "Failed to start joint movement");
            response->success = false;
            return;
        }

        const int wait_ms = 8000;
        const int interval = 40;
        int waited = 0;

        while (waited < wait_ms){
            { // 加读锁读取当前关节值
                std::shared_lock<std::shared_timed_mutex> lock(data_mutex_);
                for (size_t i = 0; i < 7; ++i)
                {
                    cur_joints_left[i] = act_joints_dual[i];
                    //cur_joints_right[i] = act_joints_dual[i + 7];
                }
            } // 锁释放

            float leftDist = ar5_arm_driver->calJointsDistances(cur_joints_left, tar_joints_left);
            // RCLCPP_INFO(this->get_logger(), "Joint distances - Left: %.4f, Right: %.4f",
            //             leftDist, rightDist);
            bool leftOk = (leftDist <= request->zone) || (leftDist <= MIN_THRESHOLD_JOINTS);
            //bool rightOk = (rightDist <= request->zone) || (rightDist <= MIN_THRESHOLD_JOINTS);
            if (leftOk){
                zoneMet = true;
                break;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(interval));
            waited += interval;
        }
    }
    response->success = zoneMet;

    if (zoneMet) {
        Data::armStruct arm_cmd{};

        std::vector<float> actual_joints(14, 0.0f);
        std::vector<float> actual_cart(12, 0.0f);
        std::vector<float> actual_quat(14, 0.0f);
        std::error_code ec;

        if (ar5_arm_driver->getMotorActual(actual_joints, actual_cart, actual_quat, ec)) {
            for (size_t i = 0; i < 7; ++i) {
                arm_cmd.left_arm_joints[i] = actual_joints[i];
                arm_cmd.right_arm_joints[i] = 0.0;
            }

            std::memset(arm_cmd.left_arm_cart, 0, sizeof(arm_cmd.left_arm_cart));
            std::memset(arm_cmd.right_arm_cart, 0, sizeof(arm_cmd.right_arm_cart));
            dc.shmArmIn.set(&arm_cmd);
        }
    }


    RCLCPP_INFO(this->get_logger(), "Service returned with zone_met=%s", zoneMet ? "true" : "false");
}

// void RokaeArmDriverNode::handle_arm_set_cart(
//     const std::shared_ptr<arm_common::srv::SetCartesion::Request> request,
//     std::shared_ptr<arm_common::srv::SetCartesion::Response> response) {
//     (void)request;
//     response->success = false;
//     response->message =
//         "ROKAE 7-axis MoveL requires elbow. Use /arm/set_cart_rokae.";
//     RCLCPP_ERROR(this->get_logger(),
//                  "Legacy /arm/set_cart is unsupported on ROKAE 7-axis. "
//                  "Use /arm/set_cart_rokae.");
// }


void RokaeArmDriverNode::handle_arm_set_cart(
    const std::shared_ptr<arm_common::srv::SetCartesianWithElbow::Request> request,
    std::shared_ptr<arm_common::srv::SetCartesianWithElbow::Response> response){
    
    if (!arm_driver_initialized_){
        response->success = false;
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }

    if(request->zone < 0.0f){
        RCLCPP_ERROR(this->get_logger(), "Invalid zone value. It must be ≥ 0.");
        response->success = false;
        return;
    }

    if(request->pose_left.size() != 6){
        RCLCPP_ERROR(this->get_logger(), "Invalid pose size. Expected 6 values (x, y, z, roll, pitch, yaw) per arm.");
        response->success = false;
        return;
    }

    std::vector<float> tar_xyz_left(3), curt_xyz_left(3);
    std::vector<float> tar_cart_left(6);

    zoneMet = false;

    for(size_t i = 0; i < 6; i++){
        tar_cart_left[i] = request->pose_left[i];
        //tar_xyz_right[i] = request->pose_right[i];
    }
    
    for(size_t i = 0; i < 3; i++){
        tar_xyz_left[i] = tar_cart_left[i];
        //tar_rpy_right[i] = request->pose_right[i + 3];
    }

    if(request->zone == 0.0f){
        std::atomic<bool> result_left{false};
        std::thread left_thread([&](){
            result_left = ar5_arm_driver->setCartesian_left(tar_cart_left,
                request->elbow_left, request->has_elbow_left, request->zone == 0.0f);
        });

        left_thread.join();

        zoneMet = result_left.load();
    }else{
        bool result_left = ar5_arm_driver->setCartesian_left(tar_cart_left, request->elbow_left, request->has_elbow_left, false);
    
        if(!result_left){
            RCLCPP_ERROR(this->get_logger(), "Failed to start Cartesian movement");
            response->success = false;
            return;
        }

        const int wait_ms = 8000;
        const int interval = 40;
        int waited = 0;

        while(waited < wait_ms){
            { // 加读锁读取当前笛卡尔值
                std::shared_lock<std::shared_timed_mutex> lock(data_mutex_);
                for(size_t i = 0; i < 6; ++i){
                    curt_xyz_left[i] = act_cart_dual[i];
                    //curt_xyz_right[i] = act_cart_dual[i + 6];
                }
            } // 锁释放

            float leftDist = ar5_arm_driver->calCartesionDistances(curt_xyz_left, tar_xyz_left);
            // RCLCPP_INFO(this->get_logger(), "Cartesian distances - Left: %.4f, Right: %.4f",
            //             leftDist, rightDist);
            bool leftOk = (leftDist <= request->zone) || (leftDist <= MIN_THRESHOLD_CARTESIAN);
            //bool rightOk = (rightDist <= request->zone) || (rightDist <= MIN_THRESHOLD_CARTESIAN);
            if(leftOk){
                zoneMet = true;
                break;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(interval));
            waited += interval;
        }
    }

    response->success = zoneMet;
    RCLCPP_INFO(this->get_logger(), "Service returned with zone_met=%s", zoneMet ? "true" : "false");

}

// void RokaeArmDriverNode::handle_arm_set_circular(
//     const std::shared_ptr<arm_common::srv::SetCircular::Request> request,
//     std::shared_ptr<arm_common::srv::SetCircular::Response> response) {
//     (void)request;
//     response->success = false;
//     response->message =
//         "ROKAE 7-axis MoveC requires elbow. Use /arm/set_circular_rokae.";
//     RCLCPP_ERROR(this->get_logger(),
//                  "Legacy /arm/set_circular is unsupported on ROKAE 7-axis. "
//                  "Use /arm/set_circular_rokae.");
// }


void RokaeArmDriverNode::handle_arm_set_circular(
    const std::shared_ptr<arm_common::srv::SetCircularWithElbow::Request> request,
    std::shared_ptr<arm_common::srv::SetCircularWithElbow::Response> response){
    if (!arm_driver_initialized_){
        response->success = false;
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }

    if (request->zone < 0.0f){
        RCLCPP_ERROR(this->get_logger(), "Invalid zone value. It must be ≥ 0.");
        response->success = false;
        return;
    }

    if(request->end_left.size() != 6 || request->end_right.size() != 6 || request->mid_left.size() != 6 || request->mid_right.size() != 6){
        RCLCPP_ERROR(this->get_logger(), "Invalid pose size. Expected 6 values (x, y, z, roll, pitch, yaw) for each pose.");
        response->success = false;
        return;
    }

    vector<float> tar_xyz_left(3),cur_xyz_left(3);
    vector<float> tar_car_left(6),mid_cart_left(6);

    zoneMet = false;
    
    for(size_t i= 0; i<6; ++i){
        tar_car_left[i] = request->end_left[i];
        mid_cart_left[i] = request->mid_left[i];
        //tar_xyz_right[i] = request->end_right[i];
        //mid_xyz_right[i] = request->mid_right[i];
    }
    for(size_t i = 0; i < 3; ++i){
        tar_xyz_left[i] = tar_car_left[i];
        //tar_xyz_left[i] = mid_cart_left[i];
        //tar_rpy_right[i] = request->end_right[i + 3];
        //mid_rpy_right[i] = request->mid_right[i + 3];
    }

    if(request->zone == 0.0f){
        std::atomic<bool> result_left{false};

        std::thread left_thread([&](){
            result_left = ar5_arm_driver->setCircularMove_left(tar_car_left, request->end_elbow_left, request->end_has_elbow_left,
                mid_cart_left, request->mid_elbow_left, request->mid_has_elbow_left, request->zone == 0.0f);
        });

        left_thread.join();
        zoneMet = result_left.load();
    }else{
        bool result_left = ar5_arm_driver->setCircularMove_left(tar_car_left, request->end_elbow_left, request->end_has_elbow_left,
            mid_cart_left, request->mid_elbow_left, request->mid_has_elbow_left, request->zone == 0.0f);

        if(!result_left){
            RCLCPP_ERROR(this->get_logger(), "Failed to start circular movement");
            response->success = false;
            return;
        }

        const int wait_ms = 8000;
        const int interval = 40;
        int waited = 0;

        while(waited < wait_ms){
            { // 加读锁读取当前笛卡尔值
                std::shared_lock<std::shared_timed_mutex> lock(data_mutex_);
                for(size_t i = 0; i < 3; ++i){
                    cur_xyz_left[i] = act_cart_dual[i];
                    //cur_xyz_right[i] = act_cart_dual[i + 6];
                }
            } // 锁释放

            float leftDist = ar5_arm_driver->calCartesionDistances(cur_xyz_left, tar_xyz_left);
            // RCLCPP_INFO(this->get_logger(), "Circular move Cartesian distances - Left: %.4f, Right: %.4f",
            //             leftDist, rightDist);
            bool leftOk = (leftDist <= request->zone) || (leftDist <= MIN_THRESHOLD_CARTESIAN);
            //bool rightOk = (rightDist <= request->zone) || (rightDist <= MIN_THRESHOLD_CARTESIAN);
            if(leftOk){
                zoneMet = true;
                break;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(interval));
            waited += interval;
        }
    }
}

void RokaeArmDriverNode::handle_arm_enable(
    const std::shared_ptr<arm_common::srv::SetEnable::Request> request,
    std::shared_ptr<arm_common::srv::SetEnable::Response> response){
    
    if (!arm_driver_initialized_){
        response->success = false;
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }

    RCLCPP_INFO(this->get_logger(), "starting enable");
    bool res = false;
    
    if(request->enable){
        res = ar5_arm_driver->enableMunip();
    }else{
        res = ar5_arm_driver->disableMunip();
    }

    response->success = res;
    RCLCPP_INFO(this->get_logger(), "Arm %s successfully", request->enable ? "enabled" : "disabled");

}    

void RokaeArmDriverNode::handle_arm_hold(
    const std::shared_ptr<arm_common::srv::HoldOn::Request> request,
    std::shared_ptr<arm_common::srv::HoldOn::Response> response){
    
    if (!arm_driver_initialized_){
        response->success = false;
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }
    RCLCPP_INFO(this->get_logger(), "Holding arm start...");

    if (!request->hold_on){
        response->success = true;
        response->message = "hold_on=false is treated as no-op";
    }

    response->success = ar5_arm_driver->holdOnArm();
    response->message = response->success ? "motion stopped" : "failed to stop motion";

}

void RokaeArmDriverNode::handle_arm_set_speed(
    const std::shared_ptr<arm_common::srv::SetSpeed::Request> request,
    std::shared_ptr<arm_common::srv::SetSpeed::Response> response){
    if (!arm_driver_initialized_){
        response->success = false;
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }

    response->success = ar5_arm_driver->setSpeed(
        request->vel_cart,
        request->acc_cart,
        request->vel_joint,
        request->acc_joint);
    response->message = response->success ? "speed updated" : "failed to update speed";

}

// void RokaeArmDriverNode::handle_arm_switch_servo(
//     const std::shared_ptr<arm_common::srv::SwitchServo::Request> request,
//     std::shared_ptr<arm_common::srv::SwitchServo::Response> response) {

//     if (!arm_driver_initialized_) {
//         response->success = false;
//         response->message = "arm driver not initialized";
//         RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
//         return;
//     }

//     if (request->servo_mode) {
//         Data::armStruct arm_now{};
//         Data::armStruct arm_cmd{};

//         dc.shmArmOut.get(&arm_now);
//         std::memcpy(arm_cmd.left_arm_joints, arm_now.left_arm_joints, sizeof(arm_now.left_arm_joints));
//         std::memcpy(arm_cmd.right_arm_joints, arm_now.right_arm_joints, sizeof(arm_now.right_arm_joints));
//         dc.shmArmIn.set(&arm_cmd);

//         if (!ar5_arm_driver->switchServoMode(true)) {
//             response->success = false;
//             response->message = "failed to enable servo mode";
//             return;
//         }

//         if (!vr_control_active_.exchange(true)) {
//             if (vr_control_thread_.joinable()) {
//                 vr_control_thread_.join();
//             }
//             vr_control_thread_ = std::thread(&RokaeArmDriverNode::vr_control_loop, this);
//         }

//         response->success = true;
//         response->message = "servo mode enabled";
//         return;
//     }

//     vr_control_active_ = false;
//     if (vr_control_thread_.joinable()) {
//         vr_control_thread_.join();
//     }

//     response->success = ar5_arm_driver->switchServoMode(false);
//     response->message = response->success ? "servo mode disabled" : "failed to disable servo mode";
// }
void RokaeArmDriverNode::handle_arm_switch_servo(
    const std::shared_ptr<arm_common::srv::SwitchServo::Request> request,
    std::shared_ptr<arm_common::srv::SwitchServo::Response> response) {

    if (!arm_driver_initialized_) {
        response->success = false;
        response->message = "arm driver not initialized";
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }

    std::string servo_impl = "v1";
    this->get_parameter("switch_servo_impl", servo_impl);

    bool ok = false;
    if (servo_impl == "v3") {
        ok = ar5_arm_driver->switchServoMode_v3(request->servo_mode);
    } else if (servo_impl == "v4") {
        ok = ar5_arm_driver->switchServoMode_v4(request->servo_mode);
    } else if (servo_impl == "v5") {
        ok = ar5_arm_driver->switchServoMode_v5(request->servo_mode);
    } else if (servo_impl == "v6") {
        ok = ar5_arm_driver->switchServoMode_v6(request->servo_mode);
    } else if (servo_impl == "v7") {
        ok = ar5_arm_driver->switchServoMode_v7(request->servo_mode);
    } else {
        ok = ar5_arm_driver->switchServoMode(request->servo_mode);
    }

    response->success = ok;
    response->message = ok
        ? (request->servo_mode
               ? ("servo mode enabled (" + servo_impl + ")")
               : ("servo mode disabled (" + servo_impl + ")"))
        : (request->servo_mode
               ? ("failed to enable servo mode (" + servo_impl + ")")
               : ("failed to disable servo mode (" + servo_impl + ")"));
}

// VLA 专用伺服模式服务：始终走 switchServoMode_VLA(40ms 周期)，与 /arm/switch_servo(默认 v4, 8ms)
// 完全独立，互不影响。VLA 推理节点(execute_openpi_rokae.py)调用本服务而非 /arm/switch_servo。
void RokaeArmDriverNode::handle_arm_switch_servo_vla(
    const std::shared_ptr<arm_common::srv::SwitchServo::Request> request,
    std::shared_ptr<arm_common::srv::SwitchServo::Response> response) {

    if (!arm_driver_initialized_) {
        response->success = false;
        response->message = "arm driver not initialized";
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }

    bool ok = ar5_arm_driver->switchServoMode_VLA(request->servo_mode);

    response->success = ok;
    response->message = ok
        ? (request->servo_mode ? "servo mode enabled (VLA)" : "servo mode disabled (VLA)")
        : (request->servo_mode ? "failed to enable servo mode (VLA)"
                               : "failed to disable servo mode (VLA)");
}

// RL 调试专用伺服服务：始终走 switchServoMode_RL(暂同 v4 8ms)。和 /arm/switch_servo、/arm/switch_servo_vla 独立。
void RokaeArmDriverNode::handle_arm_switch_servo_rl(
    const std::shared_ptr<arm_common::srv::SwitchServo::Request> request,
    std::shared_ptr<arm_common::srv::SwitchServo::Response> response) {

    if (!arm_driver_initialized_) {
        response->success = false;
        response->message = "arm driver not initialized";
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }

    bool ok = ar5_arm_driver->switchServoMode_RL(request->servo_mode);

    response->success = ok;
    response->message = ok
        ? (request->servo_mode ? "servo mode enabled (RL)" : "servo mode disabled (RL)")
        : (request->servo_mode ? "failed to enable servo mode (RL)"
                               : "failed to disable servo mode (RL)");
}

void RokaeArmDriverNode::handle_arm_servo_move(
    const std::shared_ptr<arm_common::srv::ServoMove::Request> request,
    std::shared_ptr<arm_common::srv::ServoMove::Response> response){
    if (!arm_driver_initialized_){
        response->success = false;
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }

    (void)request;
    response->success = true;
    response->message = "servo move compatibility noop; /arm/switch_servo now owns the v1 servoj loop";
}


// void RokaeArmDriverNode::handle_arm_clear_error(
//     const std::shared_ptr<arm_common::srv::ClearError::Request> request,
//     std::shared_ptr<arm_common::srv::ClearError::Response> response){
//     (void)request;
//     response->success = false;
//     response->message = "handle_arm_clear_error is not implemented";
// }
void RokaeArmDriverNode::handle_arm_clear_error(
    const std::shared_ptr<arm_common::srv::ClearError::Request> request,
    std::shared_ptr<arm_common::srv::ClearError::Response> response) {
    (void)request;

    if (!arm_driver_initialized_) {
        response->success = false;
        response->message = "arm driver not initialized yet";
        RCLCPP_WARN(this->get_logger(), "Arm driver not initialized yet.");
        return;
    }

    response->success = ar5_arm_driver->clearError();
    response->message = response->success ? "arm error cleared" : "failed to clear arm error";
}
