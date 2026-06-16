#include "mink/rokae_minc_left_arm_adapter.h"

#include <array>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>

#include <Eigen/Geometry>

namespace {

constexpr double kPi = 3.14159265358979323846;

double deg_to_rad(double deg)
{
    return deg * kPi / 180.0;
}

double rad_to_deg(double rad)
{
    return rad * 180.0 / kPi;
}

Eigen::Quaterniond quat_from_tf(const Eigen::Matrix4d& tf)
{
    Eigen::Quaterniond q(tf.block<3, 3>(0, 0));
    q.normalize();
    return q;
}

double quaternion_distance(const Eigen::Quaterniond& a, const Eigen::Quaterniond& b)
{
    const double dot = std::abs(a.w() * b.w() + a.x() * b.x() + a.y() * b.y() + a.z() * b.z());
    return std::abs(1.0 - std::min(1.0, dot));
}

std::string fmt_vec3_mm(const Eigen::Vector3d& xyz_m)
{
    std::ostringstream oss;
    oss << "["
        << std::fixed << std::setprecision(6)
        << xyz_m.x() * 1000.0 << ", "
        << xyz_m.y() * 1000.0 << ", "
        << xyz_m.z() * 1000.0 << "]";
    return oss.str();
}

std::string fmt_quat_wxyz(const Eigen::Quaterniond& q)
{
    std::ostringstream oss;
    oss << "["
        << std::fixed << std::setprecision(6)
        << q.w() << ", " << q.x() << ", " << q.y() << ", " << q.z() << "]";
    return oss.str();
}

std::string fmt_q_deg(const std::array<double, 7>& q)
{
    std::ostringstream oss;
    oss << "[";
    for (size_t i = 0; i < q.size(); ++i) {
        if (i > 0) {
            oss << ", ";
        }
        oss << std::fixed << std::setprecision(3) << rad_to_deg(q[i]);
    }
    oss << "]";
    return oss.str();
}

}  // namespace

int main()
{
    const std::array<double, 7> fk_q = {
        deg_to_rad(130.001),
        deg_to_rad(74.880),
        deg_to_rad(-105.022),
        deg_to_rad(99.919),
        deg_to_rad(-5.093),
        deg_to_rad(30.015),
        deg_to_rad(-0.005),
    };
    const Eigen::Vector3d fk_xyz_expect_mm(143.820230, 358.870981, 323.162269);
    const Eigen::Quaterniond fk_quat_expect(0.574395, -0.392881, 0.558994, -0.450822);

    const Eigen::Vector3d ik_xyz_target_m(143.822 / 1000.0, 358.871 / 1000.0, 465.204684 / 1000.0);
    const Eigen::Quaterniond ik_quat_target(0.717458, 0.031094, 0.695884, -0.005664);

    rokae::arm_minc::LeftArmMincAdapter adapter;
    std::string init_error;
    if (!adapter.initialize(&init_error)) {
        std::cerr << "MINC initialize failed: " << init_error << std::endl;
        return 1;
    }

    std::cout << "minc_model_path=" << adapter.model_path() << std::endl;

    Eigen::Matrix4d fk_tf = Eigen::Matrix4d::Identity();
    std::string fk_error;
    const auto fk_begin = std::chrono::steady_clock::now();
    if (!adapter.fk_tool(fk_q, fk_tf, &fk_error)) {
        std::cerr << "fk_tool failed: " << fk_error << std::endl;
        return 1;
    }
    const auto fk_us = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - fk_begin).count();

    const Eigen::Vector3d fk_xyz_mm = fk_tf.block<3, 1>(0, 3) * 1000.0;
    Eigen::Quaterniond fk_quat = quat_from_tf(fk_tf);
    if (fk_quat.coeffs().dot(fk_quat_expect.coeffs()) < 0.0) {
        fk_quat.coeffs() *= -1.0;
    }

    const double fk_xyz_err_mm = (fk_xyz_mm - fk_xyz_expect_mm).cwiseAbs().maxCoeff();
    const double fk_quat_err = quaternion_distance(fk_quat, fk_quat_expect);

    std::cout << "fk_tool_us=" << fk_us << std::endl;
    std::cout << "fk_xyz_mm=" << fmt_vec3_mm(fk_tf.block<3, 1>(0, 3)) << std::endl;
    std::cout << "fk_quat_wxyz=" << fmt_quat_wxyz(fk_quat) << std::endl;
    std::cout << "fk_xyz_max_err_mm=" << std::fixed << std::setprecision(6) << fk_xyz_err_mm << std::endl;
    std::cout << "fk_quat_err=" << std::fixed << std::setprecision(9) << fk_quat_err << std::endl;

    if (fk_xyz_err_mm > 1e-3 || fk_quat_err > 1e-5) {
        std::cerr << "FK validation failed" << std::endl;
        return 2;
    }

    Eigen::Matrix4d ik_target_tf = Eigen::Matrix4d::Identity();
    ik_target_tf.block<3, 3>(0, 0) = ik_quat_target.normalized().toRotationMatrix();
    ik_target_tf.block<3, 1>(0, 3) = ik_xyz_target_m;

    std::array<double, 7> ik_q{};
    std::string ik_error;
    const auto ik_begin = std::chrono::steady_clock::now();
    if (!adapter.ik_tool(ik_target_tf, fk_q, ik_q, &ik_error)) {
        std::cerr << "ik_tool failed: " << ik_error << std::endl;
        return 3;
    }
    const auto ik_us = std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now() - ik_begin).count();

    Eigen::Matrix4d ik_fk_tf = Eigen::Matrix4d::Identity();
    std::string ik_fk_error;
    if (!adapter.fk_tool(ik_q, ik_fk_tf, &ik_fk_error)) {
        std::cerr << "fk_tool on ik result failed: " << ik_fk_error << std::endl;
        return 4;
    }

    const Eigen::Vector3d ik_xyz_mm = ik_fk_tf.block<3, 1>(0, 3) * 1000.0;
    Eigen::Quaterniond ik_quat = quat_from_tf(ik_fk_tf);
    if (ik_quat.coeffs().dot(ik_quat_target.coeffs()) < 0.0) {
        ik_quat.coeffs() *= -1.0;
    }

    const double ik_xyz_err_mm = (ik_xyz_mm - ik_xyz_target_m * 1000.0).cwiseAbs().maxCoeff();
    const double ik_quat_err = quaternion_distance(ik_quat, ik_quat_target);

    std::cout << "ik_tool_us=" << ik_us << std::endl;
    std::cout << "ik_q_deg=" << fmt_q_deg(ik_q) << std::endl;
    std::cout << "ik_fk_xyz_mm=" << fmt_vec3_mm(ik_fk_tf.block<3, 1>(0, 3)) << std::endl;
    std::cout << "ik_fk_quat_wxyz=" << fmt_quat_wxyz(ik_quat) << std::endl;
    std::cout << "ik_xyz_max_err_mm=" << std::fixed << std::setprecision(6) << ik_xyz_err_mm << std::endl;
    std::cout << "ik_quat_err=" << std::fixed << std::setprecision(9) << ik_quat_err << std::endl;

    if (ik_xyz_err_mm > 5e-2 || ik_quat_err > 1e-5) {
        std::cerr << "IK validation failed" << std::endl;
        return 5;
    }

    return 0;
}
