#pragma once

#include <Eigen/Geometry>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>

namespace rokae_arm
{

constexpr double kQuaternionEpsilon = 1e-12;

struct CartesianSe3Pose
{
    Eigen::Vector3d translation_m{Eigen::Vector3d::Zero()};
    Eigen::Quaterniond orientation_wxyz{Eigen::Quaterniond::Identity()};
};

struct RlCartesianInterpolationSample
{
    CartesianSe3Pose pose{};
    double alpha{0.0};
    std::uint64_t generation{0};
};

struct RlCartesianInterpolationToggle
{
    bool enabled{true};
    bool recognized{true};
};

inline Eigen::Quaterniond normalizeCanonicalQuaternion(
    const Eigen::Quaterniond &input)
{
    const double norm = input.norm();
    if (!input.coeffs().allFinite() || !std::isfinite(norm) ||
        norm <= kQuaternionEpsilon) {
        throw std::invalid_argument("invalid Cartesian interpolation quaternion");
    }

    Eigen::Quaterniond result = input.normalized();
    bool negate = result.w() < 0.0;
    if (std::abs(result.w()) <= kQuaternionEpsilon) {
        const Eigen::Vector3d vector = result.vec();
        Eigen::Index largest_index = 0;
        vector.cwiseAbs().maxCoeff(&largest_index);
        negate = vector[largest_index] < 0.0;
    }
    if (negate) {
        result.coeffs() *= -1.0;
    }
    return result;
}

inline Eigen::Quaterniond slerpShortestPath(
    const Eigen::Quaterniond &start,
    const Eigen::Quaterniond &target,
    const double alpha)
{
    const Eigen::Quaterniond q0 = normalizeCanonicalQuaternion(start);
    Eigen::Quaterniond q1 = normalizeCanonicalQuaternion(target);
    double dot = q0.dot(q1);
    if (dot < 0.0) {
        q1.coeffs() *= -1.0;
        dot = -dot;
    }
    dot = std::clamp(dot, -1.0, 1.0);
    const double weight = std::clamp(alpha, 0.0, 1.0);
    if (dot > 0.9995) {
        const Eigen::Vector4d blended =
            q0.coeffs() + weight * (q1.coeffs() - q0.coeffs());
        return normalizeCanonicalQuaternion(Eigen::Quaterniond(
            blended[3], blended[0], blended[1], blended[2]));
    }

    const double theta = std::acos(dot);
    const double denominator = std::sin(theta);
    const double start_weight = std::sin((1.0 - weight) * theta) / denominator;
    const double target_weight = std::sin(weight * theta) / denominator;
    const Eigen::Vector4d blended =
        start_weight * q0.coeffs() + target_weight * q1.coeffs();
    return normalizeCanonicalQuaternion(Eigen::Quaterniond(
        blended[3], blended[0], blended[1], blended[2]));
}

inline RlCartesianInterpolationToggle parseRlCartesianInterpolationToggle(
    const char *raw_value)
{
    if (raw_value == nullptr) {
        return {true, true};
    }

    std::string value(raw_value);
    value.erase(
        value.begin(),
        std::find_if(value.begin(), value.end(), [](const unsigned char ch) {
            return !std::isspace(ch);
        }));
    value.erase(
        std::find_if(value.rbegin(), value.rend(), [](const unsigned char ch) {
            return !std::isspace(ch);
        }).base(),
        value.end());
    std::transform(
        value.begin(), value.end(), value.begin(), [](const unsigned char ch) {
            return static_cast<char>(std::tolower(ch));
        });

    if (value == "1" || value == "true" || value == "on" || value == "yes") {
        return {true, true};
    }
    if (value == "0" || value == "false" || value == "off" || value == "no") {
        return {false, true};
    }
    return {true, false};
}

class RlCartesianSe3Interpolator
{
public:
    explicit RlCartesianSe3Interpolator(const double segment_duration_s)
        : segment_duration_s_(segment_duration_s)
    {
        if (!std::isfinite(segment_duration_s_) || segment_duration_s_ <= 0.0) {
            throw std::invalid_argument(
                "Cartesian interpolation segment duration must be finite and > 0");
        }
    }

    void reset(const CartesianSe3Pose &initial_pose, const double now_s)
    {
        validateTimestamp(now_s);
        start_ = validatedPose(initial_pose);
        target_ = start_;
        started_at_s_ = now_s;
        generation_ = 0;
        initialized_ = true;
    }

    bool setTarget(const CartesianSe3Pose &target_pose, const double now_s)
    {
        requireInitialized();
        validateTimestamp(now_s);
        const CartesianSe3Pose validated_target = validatedPose(target_pose);
        if (posesNear(target_, validated_target)) {
            return false;
        }

        start_ = sample(now_s).pose;
        target_ = validated_target;
        started_at_s_ = now_s;
        ++generation_;
        return true;
    }

    RlCartesianInterpolationSample sample(const double now_s) const
    {
        requireInitialized();
        validateTimestamp(now_s);
        const double alpha = std::clamp(
            (now_s - started_at_s_) / segment_duration_s_, 0.0, 1.0);
        CartesianSe3Pose result;
        result.translation_m =
            start_.translation_m + alpha * (target_.translation_m - start_.translation_m);
        result.orientation_wxyz = slerpShortestPath(
            start_.orientation_wxyz, target_.orientation_wxyz, alpha);
        return {result, alpha, generation_};
    }

    bool targetMatches(const CartesianSe3Pose &candidate) const
    {
        requireInitialized();
        return posesNear(target_, validatedPose(candidate));
    }

    std::uint64_t generation() const noexcept
    {
        return generation_;
    }

    bool initialized() const noexcept
    {
        return initialized_;
    }

private:
    static CartesianSe3Pose validatedPose(const CartesianSe3Pose &pose)
    {
        if (!pose.translation_m.allFinite()) {
            throw std::invalid_argument(
                "invalid Cartesian interpolation translation");
        }
        return {
            pose.translation_m,
            normalizeCanonicalQuaternion(pose.orientation_wxyz)};
    }

    static bool posesNear(
        const CartesianSe3Pose &lhs,
        const CartesianSe3Pose &rhs)
    {
        constexpr double kTranslationToleranceM = 1e-9;
        constexpr double kRotationToleranceRad = 1e-9;
        if ((lhs.translation_m - rhs.translation_m).norm() >
            kTranslationToleranceM) {
            return false;
        }
        const double dot = std::clamp(
            std::abs(lhs.orientation_wxyz.dot(rhs.orientation_wxyz)),
            0.0,
            1.0);
        return 2.0 * std::acos(dot) <= kRotationToleranceRad;
    }

    static void validateTimestamp(const double now_s)
    {
        if (!std::isfinite(now_s)) {
            throw std::invalid_argument(
                "Cartesian interpolation timestamp must be finite");
        }
    }

    void requireInitialized() const
    {
        if (!initialized_) {
            throw std::logic_error("Cartesian interpolator is not initialized");
        }
    }

    double segment_duration_s_{0.1};
    CartesianSe3Pose start_{};
    CartesianSe3Pose target_{};
    double started_at_s_{0.0};
    std::uint64_t generation_{0};
    bool initialized_{false};
};

}  // namespace rokae_arm
