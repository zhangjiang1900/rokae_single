#include "remote_plan_rokae_hil_intervention.h"

#include "timing/period_config_provider.hpp"
#include "yaml-cpp/yaml.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace Plan
{
    namespace
    {
        constexpr int kArmDof = 7;
        constexpr int kCartesianDof = 6;
        constexpr double kGripperToggleThreshold = 0.5;
        constexpr double kHomePositionToleranceMm = 1.0;
        constexpr double kHomeOrientationToleranceDeg = 0.5;
        constexpr double kHomeElbowToleranceDeg = 0.5;
        constexpr double kHomeElbowMaxSpeedDegS = 10.0;
        constexpr double kHomeSettleDurationS = 1.0;
        constexpr double kMinimumHomeTimeoutS = 15.0;
        constexpr double kMaximumHomeTimeoutS = 300.0;
        constexpr double kDiagnosticLogPeriodS = 2.5;
        constexpr double kHomeTimeoutMarginS = 1.0;
        constexpr double kSynchronizedTimeoutSpeedFactor = 0.80;
        constexpr const char *kCartFilterConfigFileName = "cart_filter_rl.json";
        constexpr const char *kHomeFilterConfigFileName =
            "cart_filter_home_rl.json";
        constexpr const char *kCartesianGuardConfigFileName =
            "cart_kinematic_guard.json";
        constexpr const char *kDefaultArmConfigDirectory =
            "/home/zj/rokae_single/src/config/arm_config";

        using CartesianPose = se3_online_filter::CartesianPose;
        using CartesianFilter = se3_online_filter::SE3CartesianPathPlanner;

        double filterPeriodS()
        {
            return system_timing::activeControlPeriodSeconds();
        }

        int homeSettleCycles()
        {
            return system_timing::cyclesForDuration(
                kHomeSettleDurationS, filterPeriodS());
        }

        int minimumHomeTimeoutCycles()
        {
            return system_timing::cyclesForDuration(
                kMinimumHomeTimeoutS, filterPeriodS());
        }

        int diagnosticLogCycles()
        {
            return system_timing::cyclesForDuration(
                kDiagnosticLogPeriodS, filterPeriodS());
        }

        CartesianFilter::Config makeDefaultCartesianFilterConfig()
        {
            CartesianFilter::Config config;
            config.period_s = filterPeriodS();
            config.controller_max_tcp_linear_speed_mm_s = 7000.0;
            config.controller_max_tcp_angular_speed_deg_s = 500.0;
            config.linear_speed_ratio = 0.01;
            config.angular_speed_ratio = 0.06;
            config.acceleration_rise_time_s = 0.09;
            config.stop_acceleration_rise_time_s = 0.17;
            config.speed_smoothing_factor = 1.0;
            config.linear_time_constant_s = 0.10;
            config.angular_time_constant_s = 0.10;
            config.position_tolerance_mm = 0.10;
            config.orientation_tolerance_deg = 0.10;
            return config;
        }

        std::string cartFilterConfigPath(const char *file_name)
        {
            const char *config_home = std::getenv("WHEEL_CONFIG_HOME");
            if (config_home == nullptr || config_home[0] == '\0')
            {
                return std::string(kDefaultArmConfigDirectory) + "/" +
                       file_name;
            }

            std::string path(config_home);
            if (path.back() != '/')
            {
                path.push_back('/');
            }
            return path + "config/arm_config/" + file_name;
        }

        double requireConfigDouble(
            const YAML::Node &root,
            const char *key,
            double minimum,
            double maximum)
        {
            const YAML::Node value_node = root[key];
            if (!value_node || !value_node.IsScalar())
            {
                throw std::runtime_error(
                    std::string("missing numeric field: ") + key);
            }

            const double value = value_node.as<double>();
            if (!std::isfinite(value) || value < minimum || value > maximum)
            {
                throw std::runtime_error(
                    std::string("field out of range: ") + key);
            }
            return value;
        }

        bool requireConfigBool(
            const YAML::Node &root,
            const char *key)
        {
            const YAML::Node value_node = root[key];
            if (!value_node || !value_node.IsScalar())
            {
                throw std::runtime_error(
                    std::string("missing boolean field: ") + key);
            }
            return value_node.as<bool>();
        }

        std::array<double, kArmDof> requireConfigArray7(
            const YAML::Node &root,
            const char *key,
            double minimum,
            double maximum)
        {
            const YAML::Node values = root[key];
            if (!values || !values.IsSequence() ||
                values.size() != static_cast<std::size_t>(kArmDof))
            {
                throw std::runtime_error(
                    std::string("field must contain seven numbers: ") + key);
            }

            std::array<double, kArmDof> result{};
            for (int i = 0; i < kArmDof; ++i)
            {
                const double value = values[i].as<double>();
                if (!std::isfinite(value) ||
                    value < minimum || value > maximum)
                {
                    throw std::runtime_error(
                        std::string("array field out of range: ") + key);
                }
                result[i] = value;
            }
            return result;
        }

        CartesianFilter::Config loadCartesianFilterConfig(
            const char *file_name,
            const char *profile_name)
        {
            CartesianFilter::Config config =
                makeDefaultCartesianFilterConfig();
            const std::string path = cartFilterConfigPath(file_name);

            try
            {
                const YAML::Node root = YAML::LoadFile(path);
                if (!root.IsMap())
                {
                    throw std::runtime_error("JSON root must be an object");
                }

                config.controller_max_tcp_linear_speed_mm_s =
                    requireConfigDouble(
                        root,
                        "controller_max_tcp_linear_speed_mm_s",
                        1e-6,
                        std::numeric_limits<double>::max());
                config.controller_max_tcp_angular_speed_deg_s =
                    requireConfigDouble(
                        root,
                        "controller_max_tcp_angular_speed_deg_s",
                        1e-6,
                        std::numeric_limits<double>::max());
                config.linear_speed_ratio = requireConfigDouble(
                    root, "linear_speed_ratio", 1e-5, 1.0);
                config.angular_speed_ratio = requireConfigDouble(
                    root, "angular_speed_ratio", 1e-5, 1.0);
                config.acceleration_rise_time_s = requireConfigDouble(
                    root, "acceleration_rise_time_s", 1e-4, 10.0);
                config.stop_acceleration_rise_time_s = requireConfigDouble(
                    root, "stop_acceleration_rise_time_s", 1e-4, 10.0);
                config.speed_smoothing_factor = requireConfigDouble(
                    root, "speed_smoothing_factor", 1.0, 10.0);
                config.linear_time_constant_s = requireConfigDouble(
                    root, "linear_time_constant_s", 1e-4, 10.0);
                config.angular_time_constant_s = requireConfigDouble(
                    root, "angular_time_constant_s", 1e-4, 10.0);
                config.position_tolerance_mm = requireConfigDouble(
                    root, "position_tolerance_mm", 1e-6, 100.0);
                config.orientation_tolerance_deg = requireConfigDouble(
                    root, "orientation_tolerance_deg", 1e-6, 180.0);

                if (config.stop_acceleration_rise_time_s <
                    config.acceleration_rise_time_s)
                {
                    throw std::runtime_error(
                        "stop_acceleration_rise_time_s must be >= "
                        "acceleration_rise_time_s");
                }

                std::cout
                    << "[RemoteHil] loaded " << profile_name
                    << " Cartesian filter config: "
                    << path
                    << " linear_limit_mm_s="
                    << config.controller_max_tcp_linear_speed_mm_s *
                           config.linear_speed_ratio
                    << " angular_limit_deg_s="
                    << config.controller_max_tcp_angular_speed_deg_s *
                           config.angular_speed_ratio
                    << std::endl;
            }
            catch (const std::exception &error)
            {
                std::cerr
                    << "[RemoteHil] failed to load " << profile_name
                    << " Cartesian filter config: "
                    << path << " (" << error.what()
                    << "); using built-in defaults"
                    << std::endl;
            }

            return config;
        }

        cartesian_jacobian_guard::CartesianJacobianGuard::Config
        loadCartesianGuardConfig()
        {
            using CartesianGuard =
                cartesian_jacobian_guard::CartesianJacobianGuard;
            CartesianGuard::Config config;
            config.period_s = filterPeriodS();
            const std::string path =
                cartFilterConfigPath(kCartesianGuardConfigFileName);

            try
            {
                const YAML::Node root = YAML::LoadFile(path);
                if (!root.IsMap())
                {
                    throw std::runtime_error("JSON root must be an object");
                }

                config.enabled = requireConfigBool(root, "enabled");
                config.shadow_mode = requireConfigBool(root, "shadow_mode");
                config.finite_difference_step_rad = requireConfigDouble(
                    root, "finite_difference_step_rad", 1e-8, 1e-3);
                config.svd_relative_tolerance = requireConfigDouble(
                    root, "svd_relative_tolerance", 1e-12, 0.1);
                config.max_joint_velocity_deg_s = requireConfigArray7(
                    root, "max_joint_velocity_deg_s", 1e-3, 1000.0);
                config.joint_velocity_safety_ratio = requireConfigDouble(
                    root, "joint_velocity_safety_ratio", 1e-3, 1.0);
                config.joint_position_min_deg = requireConfigArray7(
                    root, "joint_position_min_deg", -3600.0, 3600.0);
                config.joint_position_max_deg = requireConfigArray7(
                    root, "joint_position_max_deg", -3600.0, 3600.0);
                config.joint_position_margin_deg = requireConfigDouble(
                    root, "joint_position_margin_deg", 0.0, 180.0);
                for (int i = 0; i < kArmDof; ++i)
                {
                    const double range_deg =
                        config.joint_position_max_deg[i] -
                        config.joint_position_min_deg[i];
                    if (range_deg <= 0.0 ||
                        2.0 * config.joint_position_margin_deg >= range_deg)
                    {
                        throw std::runtime_error(
                            "invalid joint position range or margin at joint " +
                            std::to_string(i + 1));
                    }
                }
                config.max_linear_reconstruction_error_mm_s =
                    requireConfigDouble(
                        root,
                        "max_linear_reconstruction_error_mm_s",
                        1e-6,
                        1000.0);
                config.max_angular_reconstruction_error_deg_s =
                    requireConfigDouble(
                        root,
                        "max_angular_reconstruction_error_deg_s",
                        1e-6,
                        1000.0);
                config.max_fk_position_error_mm = requireConfigDouble(
                    root, "max_fk_position_error_mm", 1e-6, 1000.0);
                config.max_fk_orientation_error_deg = requireConfigDouble(
                    root,
                    "max_fk_orientation_error_deg",
                    1e-6,
                    180.0);

                std::cout
                    << "[RemoteHil] loaded Cartesian Jacobian guard: "
                    << path
                    << " enabled=" << config.enabled
                    << " shadow_mode=" << config.shadow_mode
                    << " joint_velocity_safety_ratio="
                    << config.joint_velocity_safety_ratio
                    << " joint_position_margin_deg="
                    << config.joint_position_margin_deg
                    << std::endl;
            }
            catch (const std::exception &error)
            {
                // The built-in values are the same user-confirmed limits as
                // the runtime profile.  A missing/malformed file therefore
                // fails closed into active protection instead of silently
                // reverting to report-only behavior.
                config.enabled = true;
                config.shadow_mode = false;
                std::cerr
                    << "[RemoteHil] failed to load Cartesian Jacobian guard: "
                    << path << " (" << error.what()
                    << "); using built-in active defaults"
                    << std::endl;
            }
            return config;
        }

        bool allFinite(const double *values, int count)
        {
            for (int i = 0; i < count; ++i)
            {
                if (!std::isfinite(values[i]))
                {
                    return false;
                }
            }
            return true;
        }

        bool cartFeedbackValid(const double *cart_mm_deg)
        {
            if (!allFinite(cart_mm_deg, kCartesianDof))
            {
                return false;
            }

            double absolute_sum = 0.0;
            for (int i = 0; i < kCartesianDof; ++i)
            {
                absolute_sum += std::abs(cart_mm_deg[i]);
            }
            return absolute_sum > 1e-6;
        }

        bool transformValid(const Eigen::Matrix4d &tf)
        {
            if (!tf.allFinite())
            {
                return false;
            }
            const Eigen::Matrix3d rotation = tf.block<3, 3>(0, 0);
            return std::abs(rotation.determinant() - 1.0) < 1e-2 &&
                   (rotation.transpose() * rotation - Eigen::Matrix3d::Identity()).norm() < 1e-2;
        }

        Eigen::Matrix4d cartToTransform(const double *cart_mm_deg)
        {
            double cart_mm_rad[kCartesianDof] = {
                cart_mm_deg[0],
                cart_mm_deg[1],
                cart_mm_deg[2],
                deg2rad(cart_mm_deg[3]),
                deg2rad(cart_mm_deg[4]),
                deg2rad(cart_mm_deg[5])};
            return getEuler2Matrix(cart_mm_rad, XYZ);
        }

        CartesianPose transformToPose(const Eigen::Matrix4d &tf)
        {
            Eigen::Quaterniond quaternion(tf.block<3, 3>(0, 0));
            quaternion.normalize();
            return {
                tf(0, 3), tf(1, 3), tf(2, 3),
                quaternion.x(), quaternion.y(), quaternion.z(), quaternion.w()};
        }

        Eigen::Matrix4d poseToTransform(const CartesianPose &pose)
        {
            const CartesianPose normalized_pose = pose.normalized();
            Eigen::Quaterniond quaternion(
                normalized_pose.qw,
                normalized_pose.qx,
                normalized_pose.qy,
                normalized_pose.qz);

            Eigen::Matrix4d tf = Eigen::Matrix4d::Identity();
            tf.block<3, 3>(0, 0) = quaternion.normalized().toRotationMatrix();
            tf(0, 3) = normalized_pose.x_mm;
            tf(1, 3) = normalized_pose.y_mm;
            tf(2, 3) = normalized_pose.z_mm;
            return tf;
        }

        Eigen::Vector3d rotationToRpyXyz(const Eigen::Matrix3d &rotation)
        {
            const double cos_pitch = std::hypot(rotation(2, 1), rotation(2, 2));
            const double pitch = std::atan2(-rotation(2, 0), cos_pitch);

            double roll = 0.0;
            double yaw = 0.0;
            if (cos_pitch > 1e-9)
            {
                roll = std::atan2(rotation(2, 1), rotation(2, 2));
                yaw = std::atan2(rotation(1, 0), rotation(0, 0));
            }
            else if (rotation(2, 0) < 0.0)
            {
                // pitch = +pi/2: choose yaw=0 and preserve roll-yaw.
                roll = std::atan2(rotation(0, 1), rotation(0, 2));
            }
            else
            {
                // pitch = -pi/2: choose yaw=0 and preserve roll+yaw.
                roll = std::atan2(-rotation(0, 1), -rotation(0, 2));
            }
            return {roll, pitch, yaw};
        }

        double unwrapDegreesNear(double value_deg, double reference_deg)
        {
            while (value_deg - reference_deg > 180.0)
            {
                value_deg -= 360.0;
            }
            while (value_deg - reference_deg < -180.0)
            {
                value_deg += 360.0;
            }
            return value_deg;
        }

        void poseToCart(
            const CartesianPose &pose,
            const double *reference_cart,
            double *cart_mm_deg)
        {
            const Eigen::Matrix4d tf = poseToTransform(pose);
            const Eigen::Vector3d rpy = rotationToRpyXyz(tf.block<3, 3>(0, 0));

            cart_mm_deg[0] = pose.x_mm;
            cart_mm_deg[1] = pose.y_mm;
            cart_mm_deg[2] = pose.z_mm;
            cart_mm_deg[3] = rad2deg(rpy.x());
            cart_mm_deg[4] = rad2deg(rpy.y());
            cart_mm_deg[5] = rad2deg(rpy.z());

            if (reference_cart != nullptr)
            {
                for (int i = 3; i < kCartesianDof; ++i)
                {
                    cart_mm_deg[i] = unwrapDegreesNear(cart_mm_deg[i], reference_cart[i]);
                }
            }
        }

        double posePositionErrorMm(
            const CartesianPose &target,
            const CartesianPose &actual)
        {
            return (target.position() - actual.position()).norm();
        }

        double poseOrientationErrorDeg(
            const CartesianPose &target,
            const CartesianPose &actual)
        {
            return se3_online_filter::Quaternion::rotationVector(
                       target.orientation(), actual.orientation()).norm() *
                   se3_online_filter::kRadToDeg;
        }

        int calculateHomeTimeoutCycles(
            const CartesianPose &target,
            const CartesianPose &actual,
            const CartesianFilter::Config &config)
        {
            const double max_linear_speed_mm_s = std::max(
                config.controller_max_tcp_linear_speed_mm_s *
                    config.linear_speed_ratio *
                    kSynchronizedTimeoutSpeedFactor,
                1e-9);
            const double max_angular_speed_deg_s = std::max(
                config.controller_max_tcp_angular_speed_deg_s *
                    config.angular_speed_ratio *
                    kSynchronizedTimeoutSpeedFactor,
                1e-9);

            // The synchronized planner reserves speed headroom so its
            // acceleration can return to zero without a hard speed clamp.
            // Use 80% of the configured speed for timeout estimation, then add
            // explicit rise, feedback-settle, and normal ServoL lag margins.
            const double effective_rise_time_s =
                std::max(config.acceleration_rise_time_s,
                         config.stop_acceleration_rise_time_s) *
                std::clamp(config.speed_smoothing_factor, 1.0, 10.0);
            const double translation_time_s =
                posePositionErrorMm(target, actual) / max_linear_speed_mm_s;
            const double rotation_time_s =
                poseOrientationErrorDeg(target, actual) /
                max_angular_speed_deg_s;
            const double requested_timeout_s =
                std::max(translation_time_s, rotation_time_s) +
                4.0 * effective_rise_time_s + kHomeSettleDurationS +
                kHomeTimeoutMarginS;
            const double bounded_timeout_s = std::clamp(
                requested_timeout_s,
                kMinimumHomeTimeoutS,
                kMaximumHomeTimeoutS);

            return system_timing::cyclesForDuration(
                bounded_timeout_s, filterPeriodS());
        }
    }

    RemotePlanRokaeHilInterventionClass::RemotePlanRokaeHilInterventionClass()
        : PlanBaseClass(),
          teleop_filter_config_(loadCartesianFilterConfig(
              kCartFilterConfigFileName,
              "teleoperation")),
          home_filter_config_(loadCartesianFilterConfig(
              kHomeFilterConfigFileName,
              "home")),
          teleop_filter_(teleop_filter_config_),
          home_filter_(home_filter_config_),
          cartesian_guard_config_(loadCartesianGuardConfig()),
          cartesian_guard_(cartesian_guard_config_)
    {
    }

    RemotePlanRokaeHilInterventionClass::~RemotePlanRokaeHilInterventionClass() = default;

    bool RemotePlanRokaeHilInterventionClass::configureHomeRetargeting()
    {
        reference_home_tf_ = qm_.getFwdKineT_rokae(
            reference_home_joint_.data(), false);
        active_home_tf_ = qm_.getFwdKineT_rokae(
            active_home_joint_.data(), false);

        if (!transformValid(reference_home_tf_) ||
            !transformValid(active_home_tf_) ||
            !home_retarget_.configure(reference_home_tf_, active_home_tf_))
        {
            std::cerr
                << "[RemoteHil] invalid reference/active home FK; "
                << "Cartesian home retargeting disabled"
                << std::endl;
            return false;
        }

        const Eigen::Matrix4d &retarget_tf =
            home_retarget_.activeFromReference();
        const Eigen::Quaterniond retarget_rotation(
            retarget_tf.block<3, 3>(0, 0));
        const double retarget_rotation_deg = rad2deg(
            Eigen::Quaterniond::Identity().angularDistance(
                retarget_rotation.normalized()));
        std::cout
            << std::fixed << std::setprecision(3)
            << "[RemoteHil] home retarget configured: translation_mm=["
            << retarget_tf(0, 3) << ", "
            << retarget_tf(1, 3) << ", "
            << retarget_tf(2, 3) << "] rotation_deg="
            << retarget_rotation_deg
            << (retarget_tf.isApprox(Eigen::Matrix4d::Identity(), 1e-12)
                    ? " (identity)"
                    : "")
            << std::endl;
        return true;
    }

    Eigen::Matrix4d
    RemotePlanRokaeHilInterventionClass::buildRetargetedDesiredTcp(
        const Eigen::Matrix4d &active_anchor_tf,
        const Eigen::Matrix4d &vr_delta_tf) const
    {
        return home_retarget_.applyDelta(active_anchor_tf, vr_delta_tf);
    }

    bool RemotePlanRokaeHilInterventionClass::readCurrentTcp(
        Eigen::Matrix4d &tcp_tf,
        CartesianPose &tcp_pose)
    {
        dc.shmArmOut.get(&dc.armOut);

        if (cartFeedbackValid(dc.armOut.left_arm_cart))
        {
            tcp_tf = cartToTransform(dc.armOut.left_arm_cart);
            if (transformValid(tcp_tf))
            {
                tcp_pose = transformToPose(tcp_tf);
                return tcp_pose.isValid();
            }
        }

        // Never synthesize actual TCP feedback from joint FK or from the last
        // command: callers must distinguish live feedback from a command hold.
        return false;
    }

    bool RemotePlanRokaeHilInterventionClass::readCurrentCartesianCommand(
        Eigen::Matrix4d &command_tf,
        CartesianPose &command_pose,
        double *raw_command_cart)
    {
        dc.shmArmIn.get(&dc.armIn, true);

        if (!cartFeedbackValid(dc.armIn.left_arm_cart))
        {
            return false;
        }

        command_tf = cartToTransform(dc.armIn.left_arm_cart);
        if (!transformValid(command_tf))
        {
            return false;
        }

        command_pose = transformToPose(command_tf);
        if (!command_pose.isValid())
        {
            return false;
        }

        std::copy_n(
            dc.armIn.left_arm_cart,
            kCartesianDof,
            raw_command_cart);
        return true;
    }

    bool RemotePlanRokaeHilInterventionClass::readCurrentJoints(
        Vector7d &joints) const
    {
        constexpr double kPlausibleJointMagnitudeRad =
            4.0 * 3.14159265358979323846;
        for (int i = 0; i < kArmDof; ++i)
        {
            const double value = dc.armOut.left_arm_joints[i];
            if (!std::isfinite(value) ||
                std::abs(value) > kPlausibleJointMagnitudeRad)
            {
                joints.setConstant(
                    std::numeric_limits<double>::quiet_NaN());
                return false;
            }
            joints(i) = value;
        }
        return true;
    }

    bool RemotePlanRokaeHilInterventionClass::acceptCartesianCandidate(
        const CartesianPose &candidate_pose,
        const Eigen::Matrix4d &current_tf,
        const Vector7d &current_joints,
        const char *motion_phase)
    {
        last_guard_result_ = cartesian_guard_.evaluate(
            poseToTransform(last_command_pose_),
            poseToTransform(candidate_pose),
            current_tf,
            current_joints,
            false);

        if (last_guard_result_.would_reject)
        {
            ++guard_reject_count_;
            if (guard_reject_count_ <= 5 ||
                guard_reject_count_ %
                    static_cast<uint64_t>(diagnosticLogCycles()) == 0)
            {
                std::cerr
                    << std::fixed << std::setprecision(3)
                    << "[RemoteHil][JacobianGuard] "
                    << (cartesian_guard_.config().shadow_mode
                            ? "SHADOW_REJECT"
                            : "REJECT")
                    << " phase=" << motion_phase
                    << " reason="
                    << CartesianGuard::reasonName(
                           last_guard_result_.reason)
                    << " tcp_v_mm_s="
                    << last_guard_result_.requested_linear_speed_mm_s
                    << " tcp_w_deg_s="
                    << last_guard_result_.requested_angular_speed_deg_s
                    << " worst_joint="
                    << (last_guard_result_.worst_joint_index >= 0
                            ? last_guard_result_.worst_joint_index + 1
                            : 0)
                    << " qd_deg_s="
                    << last_guard_result_.worst_joint_velocity_deg_s
                    << " qd_limit_deg_s="
                    << last_guard_result_.worst_joint_velocity_limit_deg_s
                    << " utilization="
                    << last_guard_result_.joint_velocity_utilization
                    << " position_limit_joint="
                    << (last_guard_result_.position_limit_joint_index >= 0
                            ? last_guard_result_.position_limit_joint_index + 1
                            : 0)
                    << " q_deg="
                    << last_guard_result_.current_joint_position_deg
                    << " q_next_deg="
                    << last_guard_result_.predicted_joint_position_deg
                    << " q_safe_min_deg="
                    << last_guard_result_.protected_joint_min_deg
                    << " q_safe_max_deg="
                    << last_guard_result_.protected_joint_max_deg
                    << " residual_linear_mm_s="
                    << last_guard_result_.linear_reconstruction_error_mm_s
                    << " residual_angular_deg_s="
                    << last_guard_result_.angular_reconstruction_error_deg_s
                    << " fk_pos_err_mm="
                    << last_guard_result_.fk_position_error_mm
                    << " fk_rot_err_deg="
                    << last_guard_result_.fk_orientation_error_deg
                    << " sigma_min="
                    << last_guard_result_.minimum_singular_value
                    << " condition="
                    << last_guard_result_.condition_number
                    << std::endl;
            }
        }
        return last_guard_result_.accepted;
    }

    void RemotePlanRokaeHilInterventionClass::resetCartesianTracker(
        const Eigen::Matrix4d &tcp_tf,
        const CartesianPose &tcp_pose)
    {
        teleop_filter_.reset(tcp_pose);
        anchor_tcp_tf_ = tcp_tf;
        desired_tcp_tf_ = tcp_tf;
        desired_pose_ = tcp_pose;
        last_command_pose_ = tcp_pose;
        desired_pose_valid_ = true;

        poseToCart(tcp_pose, nullptr, last_command_cart_);
        last_command_cart_valid_ = true;
    }

    void RemotePlanRokaeHilInterventionClass::updateRobotTelemetry(
        QWheel::outputStruct &outRef)
    {
        for (int i = 0; i < kArmDof; ++i)
        {
            outRef.rob.arm_joints_left[i] =
                std::isfinite(dc.armOut.left_arm_joints[i])
                    ? dc.armOut.left_arm_joints[i]
                    : 0.0;
        }
        std::fill_n(outRef.rob.arm_joints_right, kArmDof, 0.0);

        // Cartesian ServoL has no joint-space command target.  These are live
        // measured joints used only by the Cas Jacobian guard and telemetry;
        // the output command remains a six-dimensional Cartesian pose.
        std::copy_n(
            outRef.rob.arm_joints_left,
            kArmDof,
            outRef.rob.arm_joints_left_exp);
        std::fill_n(outRef.rob.arm_joints_right_exp, kArmDof, 0.0);

        if (cartFeedbackValid(dc.armOut.left_arm_cart))
        {
            std::copy_n(dc.armOut.left_arm_cart, kCartesianDof, outRef.rob.arm_pose_left);
        }
        else if (last_command_cart_valid_)
        {
            std::copy_n(last_command_cart_, kCartesianDof, outRef.rob.arm_pose_left);
        }
        else
        {
            std::fill_n(outRef.rob.arm_pose_left, kCartesianDof, 0.0);
        }
        std::fill_n(outRef.rob.arm_pose_right, kCartesianDof, 0.0);
        std::fill_n(outRef.rob.arm_pose_right_exp, kCartesianDof, 0.0);
    }

    void RemotePlanRokaeHilInterventionClass::writeCartesianCommand(
        const CartesianPose &command_pose,
        QWheel::outputStruct &outRef)
    {
        double command_cart[kCartesianDof] = {};
        poseToCart(
            command_pose,
            last_command_cart_valid_ ? last_command_cart_ : nullptr,
            command_cart);

        dc.shmArmIn.get(&dc.armIn, true);
        // ServoL consumes only left_arm_cart. Preserve all joint command fields;
        // the Cas-only measured joints live in armOut and are never written as
        // ServoJ targets here.
        std::copy_n(command_cart, kCartesianDof, dc.armIn.left_arm_cart);
        std::fill_n(dc.armIn.right_arm_cart, kCartesianDof, 0.0);
        dc.armIn.elbow_left = home_elbow_command_rad_;
        dc.armIn.elbow_right = 0.0;
        dc.armIn.elbow_left_enabled = left_back_home_ && home_elbow_active_;
        dc.armIn.elbow_right_enabled = false;
        dc.shmArmIn.set(&dc.armIn);

        std::copy_n(command_cart, kCartesianDof, outRef.rob.arm_pose_left_exp);
        std::copy_n(command_cart, kCartesianDof, last_command_cart_);
        last_command_cart_valid_ = true;
        last_command_pose_ = command_pose;
    }

    void RemotePlanRokaeHilInterventionClass::writeGripper(QWheel::outputStruct &outRef)
    {
        outRef.rob.gripper_pose[0] = dc.gripperOut.gripper[0];
        outRef.rob.gripper_pose[1] = 0.0;
        outRef.rob.gripper_pose_exp[0] = left_gripper_open_ ? 1.0 : 0.0;
        outRef.rob.gripper_pose_exp[1] = 0.0;

        dc.effectorCtrl.getFromShm();
        dc.effectorCtrl.j[0][0] = static_cast<float>(outRef.rob.gripper_pose_exp[0]);
        dc.effectorCtrl.w[0][0] = 0.0f;
        if (dc.effectorDof > 0)
        {
            dc.effectorCtrl.j[1][0] = 0.0f;
            dc.effectorCtrl.w[1][0] = 0.0f;
        }
        dc.effectorCtrl.setToShm();

        dc.gripperIn.gripper[0] = outRef.rob.gripper_pose_exp[0];
        dc.gripperIn.gripper[1] = 0.0;
        dc.shmGripperIn.set(&dc.gripperIn);
    }

    bool RemotePlanRokaeHilInterventionClass::hey(
        const QWheel::inputStruct &inRef,
        QWheel::outputStruct &outRef)
    {
        PlanBaseClass::hey(inRef, outRef);
        (void)inRef;
        quitFlag = false;
        running_state = RUNNING;

        first_ = true;
        left_back_home_ = false;
        desired_pose_valid_ = false;
        last_command_cart_valid_ = false;
        left_action_was_active_ = false;
        suppress_action_until_release_ = false;
        release_settling_ = false;
        prev_init_flag_ = false;
        left_grab_was_active_ = false;
        home_settle_cnt_ = 0;
        home_active_cnt_ = 0;
        home_timeout_cycles_ = minimumHomeTimeoutCycles();
        home_elbow_active_ = false;
        home_elbow_command_rad_ = 0.0;
        debug_tick_ = 0;
        guard_reject_count_ = 0;
        last_guard_result_ = CartesianGuard::Result{};

        left_remote_cmd_.init_flag = false;
        left_remote_cmd_.action_flag = false;
        left_remote_cmd_.pos_delta.setZero();
        left_remote_cmd_.rot_delta.setIdentity();
        left_remote_cmd_.grab = 0.0;
        left_remote_cmd_.joystick = 0.0;
        left_remote_cmd_.enable = false;
        right_remote_cmd_ = left_remote_cmd_;

        if (!configureHomeRetargeting())
        {
            return false;
        }

        dc.shmGripperOut.get(&dc.gripperOut);
        left_gripper_open_ =
            dc.gripperOut.gripper[0] >= kGripperToggleThreshold;

        Eigen::Matrix4d current_tf = Eigen::Matrix4d::Identity();
        CartesianPose current_pose;
        if (!readCurrentTcp(current_tf, current_pose))
        {
            // Cartesian feedback is primed by switchServoModeRlCart().  Allow
            // the System node to enter HIL before that service is called, but
            // remain fail-closed: run() keeps first_ set and writes neither
            // arm nor gripper until valid live feedback becomes available.
            updateRobotTelemetry(outRef);
            outRef.sys.msg =
                "HIL waiting for valid Cartesian feedback / RL ServoL; read-only";
            outRef.sys.running_mode = running_state;
            std::cout
                << "[RemoteHil] entered read-only waiting state; enable "
                   "/arm/switch_servo_rl_cart before intervention"
                << std::endl;
            return true;
        }

        resetCartesianTracker(current_tf, current_pose);
        // Enter HIL mode as an observer.  Until LB is held, the Python policy
        // owns shmArmIn and shmGripperIn; writing a hold target here would race
        // the first policy step.
        updateRobotTelemetry(outRef);

        outRef.sys.msg = "remote rokae HIL intervention ready; policy owns control";
        outRef.sys.running_mode = running_state;
        return true;
    }

    bool RemotePlanRokaeHilInterventionClass::run(
        const QWheel::inputStruct &inRef,
        QWheel::outputStruct &outRef)
    {
        ++debug_tick_;
        dc.shmGripperOut.get(&dc.gripperOut);

        Eigen::Matrix4d current_tf = Eigen::Matrix4d::Identity();
        CartesianPose current_pose;
        if (!readCurrentTcp(current_tf, current_pose))
        {
            home_elbow_active_ = false;
            updateRobotTelemetry(outRef);
            // Fail closed without becoming a second command writer.  The arm
            // realtime loop keeps its last accepted target.
            outRef.sys.msg = "HIL invalid arm feedback; no intervention command written";
            outRef.sys.running_mode = running_state;
            return quitFlag;
        }

        updateRobotTelemetry(outRef);

        Vector7d current_joints;
        if (!readCurrentJoints(current_joints))
        {
            current_joints.setConstant(
                std::numeric_limits<double>::quiet_NaN());
        }

        if (first_)
        {
            first_ = false;
            resetCartesianTracker(current_tf, current_pose);
            outRef.sys.msg = "enter remote rokae HIL intervention observer";
            outRef.sys.running_mode = running_state;
            return quitFlag;
        }

        if (!inRef.remote.online)
        {
            resetCartesianTracker(current_tf, current_pose);
            left_back_home_ = false;
            home_settle_cnt_ = 0;
            home_active_cnt_ = 0;
            home_timeout_cycles_ = minimumHomeTimeoutCycles();
            left_action_was_active_ = false;
            suppress_action_until_release_ = false;
            release_settling_ = false;
            prev_init_flag_ = false;
            left_grab_was_active_ = false;
            home_elbow_active_ = false;

            // Keep the final filtered ServoL command untouched. Live feedback
            // can lag that target while the arm is moving; copying armOut back
            // into armIn here would create an abrupt reverse target step.
            outRef.sys.msg = "HIL remote offline; intervention plan is read-only";
            outRef.sys.running_mode = running_state;
            return quitFlag;
        }

        vr_handler_.processRawData(
            inRef.remote.data, left_remote_cmd_, right_remote_cmd_);

        // Episode reset is owned by RokaeEnv and uses the accurate SetJoint
        // sequence.  X/Home remains available only in the unchanged RemoteCas
        // recording plan, never in this HIL ownership arbiter.
        left_remote_cmd_.init_flag = false;

        const bool left_grab_active =
            left_remote_cmd_.grab >= kGripperToggleThreshold;
        if (left_remote_cmd_.action_flag && !left_action_was_active_)
        {
            // Synchronize the HIL gripper latch with the policy's latest
            // physical result before applying an optional LT toggle.
            left_gripper_open_ =
                dc.gripperOut.gripper[0] >= kGripperToggleThreshold;
        }
        if (left_remote_cmd_.action_flag &&
            left_grab_active &&
            !left_grab_was_active_)
        {
            left_gripper_open_ = !left_gripper_open_;
        }

        if (left_remote_cmd_.init_flag && !prev_init_flag_)
        {
            const Eigen::Matrix4d &home_tf = active_home_tf_;
            const CartesianPose home_pose = transformToPose(home_tf);
            if (transformValid(home_tf) && home_pose.isValid())
            {
                desired_tcp_tf_ = home_tf;
                desired_pose_ = home_pose;
                desired_pose_valid_ = true;
                left_back_home_ = true;
                home_elbow_active_ = std::isfinite(current_joints(2));
                if (home_elbow_active_)
                {
                    home_elbow_command_rad_ = current_joints(2);
                }
                home_settle_cnt_ = 0;
                home_active_cnt_ = 0;
                // Home has independent tuning/state. Start it from the last
                // command so the first home sample cannot jump even if live
                // TCP feedback is following slightly behind the command.
                home_filter_.reset(last_command_pose_);
                // The Home filter starts from the last command while the
                // hardware follows from live feedback. Cover both distances
                // so command/feedback lag cannot underestimate the budget.
                home_timeout_cycles_ = std::max(
                    calculateHomeTimeoutCycles(
                        home_pose,
                        last_command_pose_,
                        home_filter_config_),
                    calculateHomeTimeoutCycles(
                        home_pose,
                        current_pose,
                        home_filter_config_));
                if (home_elbow_active_)
                {
                    const int elbow_timeout_cycles = static_cast<int>(std::ceil(
                        std::abs(rad2deg(
                            active_home_joint_[2] - current_joints(2))) /
                        (kHomeElbowMaxSpeedDegS * filterPeriodS()))) +
                        homeSettleCycles();
                    home_timeout_cycles_ = std::max(
                        home_timeout_cycles_, elbow_timeout_cycles);
                }
                release_settling_ = false;
                // A gesture that was already active when X was pressed has a
                // delta anchored before home. Require LB release before that
                // delta can control the arm again.
                suppress_action_until_release_ = left_remote_cmd_.action_flag;
                std::cout << "[RemoteHil] X rising edge: start Cartesian home"
                          << ", pos_err_mm="
                          << posePositionErrorMm(home_pose, current_pose)
                          << ", rot_err_deg="
                          << poseOrientationErrorDeg(home_pose, current_pose)
                          << ", timeout_s="
                          << home_timeout_cycles_ * filterPeriodS()
                          << std::endl;
            }
            else
            {
                std::cerr << "[RemoteHil] rejected invalid Cartesian home FK"
                          << std::endl;
            }
        }
        prev_init_flag_ = left_remote_cmd_.init_flag;

        if (!left_remote_cmd_.action_flag)
        {
            suppress_action_until_release_ = false;
        }

        CartesianPose command_pose = last_command_pose_;
        CartesianFilter::Point filter_point;
        bool write_intervention_command = false;

        if (left_back_home_)
        {
            qm_.resetCache(true, false);
            suppress_action_until_release_ =
                suppress_action_until_release_ ||
                left_remote_cmd_.action_flag;

            CartesianFilter trial_home_filter = home_filter_;
            filter_point = trial_home_filter.updateFixedTarget(
                desired_pose_, current_pose);
            command_pose = filter_point.pose;

            if (!acceptCartesianCandidate(
                    command_pose,
                    current_tf,
                    current_joints,
                    "home"))
            {
                // Do not commit the trial filter.  Abort this X edge at the
                // last accepted Cartesian command and require a new X edge.
                command_pose = last_command_pose_;
                filter_point = CartesianFilter::Point{};
                filter_point.pose = command_pose;
                home_filter_.reset(command_pose);
                teleop_filter_.reset(command_pose);
                left_back_home_ = false;
                home_settle_cnt_ = 0;
                home_active_cnt_ = 0;
                home_timeout_cycles_ = minimumHomeTimeoutCycles();
                left_action_was_active_ = false;
                release_settling_ = false;
                suppress_action_until_release_ =
                    suppress_action_until_release_ ||
                    left_remote_cmd_.action_flag;
                const Eigen::Matrix4d safe_command_tf =
                    poseToTransform(command_pose);
                anchor_tcp_tf_ = safe_command_tf;
                desired_tcp_tf_ = safe_command_tf;
                desired_pose_ = command_pose;
                desired_pose_valid_ = true;
                outRef.sys.msg =
                    "Cartesian home blocked by Jacobian guard; hold last safe pose";
            }
            else
            {
                home_filter_ = trial_home_filter;
                ++home_active_cnt_;

                if (std::isfinite(current_joints(2)))
                {
                    const double max_elbow_step_rad =
                        deg2rad(kHomeElbowMaxSpeedDegS) * filterPeriodS();
                    const double elbow_error_rad =
                        active_home_joint_[2] - current_joints(2);
                    home_elbow_command_rad_ = current_joints(2) + std::clamp(
                        elbow_error_rad,
                        -max_elbow_step_rad,
                        max_elbow_step_rad);
                    home_elbow_active_ = true;
                }
                else
                {
                    home_elbow_active_ = false;
                }

                const double actual_position_error_mm =
                    posePositionErrorMm(desired_pose_, current_pose);
                const double actual_orientation_error_deg =
                    poseOrientationErrorDeg(desired_pose_, current_pose);
                const bool actual_at_home =
                    actual_position_error_mm <= kHomePositionToleranceMm &&
                    actual_orientation_error_deg <=
                        kHomeOrientationToleranceDeg;
                home_settle_cnt_ =
                    filter_point.reached ? home_settle_cnt_ + 1 : 0;

                const bool command_home_settled =
                    home_settle_cnt_ >= homeSettleCycles();
                const bool actual_elbow_at_home =
                    !home_elbow_active_ ||
                    std::abs(rad2deg(
                        current_joints(2) - active_home_joint_[2])) <=
                        kHomeElbowToleranceDeg;
                const bool home_timed_out =
                    home_active_cnt_ >= home_timeout_cycles_;
                const bool home_done =
                    ((actual_at_home || command_home_settled) &&
                     actual_elbow_at_home) ||
                    home_timed_out;

                if (home_done)
                {
                    const bool completed_by_timeout =
                        !actual_at_home &&
                        !command_home_settled &&
                        home_timed_out;
                    const char *completion_reason =
                        actual_at_home
                            ? "actual TCP entered tolerance"
                            : (command_home_settled
                                   ? "filtered command settled"
                                   : "bounded timeout accepted");
                    const double elapsed_s =
                        home_active_cnt_ * filterPeriodS();
                    left_back_home_ = false;
                    home_elbow_active_ = false;
                    home_settle_cnt_ = 0;
                    home_active_cnt_ = 0;
                    home_timeout_cycles_ = minimumHomeTimeoutCycles();
                    left_action_was_active_ = false;
                    release_settling_ = false;

                    // Keep the accepted Home command continuous while moving
                    // normal teleoperation state onto the same safe pose.
                    const Eigen::Matrix4d completion_command_tf =
                        poseToTransform(command_pose);
                    teleop_filter_.reset(command_pose);
                    anchor_tcp_tf_ = completion_command_tf;
                    desired_tcp_tf_ = completion_command_tf;
                    desired_pose_ = command_pose;
                    desired_pose_valid_ = true;
                    filter_point = teleop_filter_.update(
                        command_pose, command_pose);
                    command_pose = filter_point.pose;
                    std::cout
                        << "[RemoteHil] Cartesian home complete, reason="
                        << completion_reason
                        << " elapsed_s=" << elapsed_s
                        << " pos_err_mm=" << actual_position_error_mm
                        << " rot_err_deg=" << actual_orientation_error_deg
                        << std::endl;
                    outRef.sys.msg = completed_by_timeout
                        ? "left arm Cartesian home complete by timeout"
                        : "left arm Cartesian home complete";
                }
                else
                {
                    outRef.sys.msg = "left arm Cartesian back home";
                }
            }
        }
        else if (left_remote_cmd_.action_flag &&
                 !suppress_action_until_release_)
        {
            write_intervention_command = true;
            if (!left_action_was_active_)
            {
                Eigen::Matrix4d command_tf = Eigen::Matrix4d::Identity();
                CartesianPose command_anchor_pose;
                double command_cart[kCartesianDof] = {};
                if (!readCurrentCartesianCommand(
                        command_tf,
                        command_anchor_pose,
                        command_cart))
                {
                    // A takeover without a valid command-side anchor could
                    // step armIn. Refuse this LB hold and require a fresh edge.
                    write_intervention_command = false;
                    suppress_action_until_release_ = true;
                    release_settling_ = false;
                    outRef.sys.msg =
                        "HIL invalid armIn command; release LB before retry";
                    std::cerr
                        << "[RemoteHil] LB rising rejected: invalid armIn "
                           "Cartesian command; no intervention command written, "
                           "release LB before retry"
                        << std::endl;
                }
                else
                {
                    // Preserve command continuity across the policy/VR
                    // ownership boundary. armOut remains the actual state used
                    // below by the filter feedback and Jacobian guard.
                    resetCartesianTracker(command_tf, command_anchor_pose);
                    // Preserve the exact shared-memory Euler branch as the
                    // reference for the next [mm, deg] command conversion.
                    std::copy_n(
                        command_cart,
                        kCartesianDof,
                        last_command_cart_);
                    last_command_cart_valid_ = true;

                    // VRHandler normally establishes a fresh controller anchor
                    // on every LB edge. Enforce that contract again at the
                    // ownership boundary so no stale controller delta reaches
                    // the first command.
                    left_remote_cmd_.pos_delta.setZero();
                    left_remote_cmd_.rot_delta.setIdentity();
                    qm_.resetCache(true, false);
                    release_settling_ = false;
                    std::cout
                        << std::fixed << std::setprecision(3)
                        << "[RemoteHil] LB rising command-continuity anchor "
                           "from armIn xyz_mm=["
                        << command_anchor_pose.x_mm << ", "
                        << command_anchor_pose.y_mm << ", "
                        << command_anchor_pose.z_mm
                        << "] armOut_command_position_gap_mm="
                        << posePositionErrorMm(
                               command_anchor_pose, current_pose)
                        << "; first VR delta forced to zero"
                        << std::endl;
                }
            }

            if (write_intervention_command)
            {
                const Eigen::Matrix4d tf_delta_vr =
                    qm_.getDeltaVR(left_remote_cmd_, false);
                desired_tcp_tf_ =
                    buildRetargetedDesiredTcp(anchor_tcp_tf_, tf_delta_vr);
                desired_pose_ = transformToPose(desired_tcp_tf_);
                desired_pose_valid_ = desired_pose_.isValid();

                CartesianFilter trial_teleop_filter = teleop_filter_;
                filter_point = trial_teleop_filter.update(
                    desired_pose_, current_pose);
                command_pose = filter_point.pose;
                if (acceptCartesianCandidate(
                        command_pose,
                        current_tf,
                        current_joints,
                        "teleop"))
                {
                    teleop_filter_ = trial_teleop_filter;
                    outRef.sys.msg =
                        "single-arm remote rokae Cartesian active";
                }
                else
                {
                    // Keep publishing the last accepted pose. Resetting only
                    // this Cas filter clears its dynamic state without touching
                    // joint teleoperation or any arm-side ServoJ planner.
                    command_pose = last_command_pose_;
                    filter_point = CartesianFilter::Point{};
                    filter_point.pose = command_pose;
                    teleop_filter_.reset(command_pose);
                    anchor_tcp_tf_ = poseToTransform(command_pose);
                    desired_tcp_tf_ = anchor_tcp_tf_;
                    desired_pose_ = command_pose;
                    desired_pose_valid_ = true;
                    suppress_action_until_release_ = true;
                    release_settling_ = false;
                    outRef.sys.msg =
                        "Cartesian teleop blocked by Jacobian guard; release LB";
                }
            }
        }
        else
        {
            // LB released: preserve the final filtered ServoL target and stop
            // writing immediately. armOut is still used to refresh only this
            // plan's local tracker; it must not be copied into armIn because
            // feedback can lag the target and cause a high-speed reverse step.
            resetCartesianTracker(current_tf, current_pose);
            release_settling_ = false;
            outRef.sys.msg =
                "HIL LB released; final ServoL target preserved, plan is read-only";
        }

        left_action_was_active_ =
            !left_back_home_ &&
            !suppress_action_until_release_ &&
            left_remote_cmd_.action_flag;
        left_grab_was_active_ =
            left_remote_cmd_.action_flag && left_grab_active;

        if (write_intervention_command)
        {
            writeCartesianCommand(command_pose, outRef);
            writeGripper(outRef);
        }

        if (debug_tick_ %
            static_cast<uint64_t>(diagnosticLogCycles()) == 0)
        {
            std::cout << std::fixed << std::setprecision(3)
                      << "[RemoteHil] target_xyz_mm=["
                      << desired_pose_.x_mm << ", "
                      << desired_pose_.y_mm << ", "
                      << desired_pose_.z_mm << "] command_xyz_mm=["
                      << command_pose.x_mm << ", "
                      << command_pose.y_mm << ", "
                      << command_pose.z_mm << "] v_mm_s="
                      << filter_point.linear_speed_mm_s
                      << " w_deg_s=" << filter_point.angular_speed_deg_s
                      << " reached=" << filter_point.reached
                      << std::endl;
        }

        outRef.sys.running_mode = running_state;
        return quitFlag;
    }

    bool RemotePlanRokaeHilInterventionClass::bye(QWheel::inputStruct &inRef)
    {
        PlanBaseClass::bye(inRef);
        (void)inRef;

        Eigen::Matrix4d current_tf = Eigen::Matrix4d::Identity();
        CartesianPose current_pose = last_command_pose_;
        if (readCurrentTcp(current_tf, current_pose))
        {
            resetCartesianTracker(current_tf, current_pose);
        }

        // Do not write a final hold target when leaving HIL mode.  The next
        // owner (policy/reset/another FSM plan) is responsible for priming its
        // own command from live feedback.

        first_ = true;
        left_back_home_ = false;
        desired_pose_valid_ = false;
        left_action_was_active_ = false;
        suppress_action_until_release_ = false;
        release_settling_ = false;
        prev_init_flag_ = false;
        left_grab_was_active_ = false;
        home_elbow_active_ = false;
        return true;
    }
}
