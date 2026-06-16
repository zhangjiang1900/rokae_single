#include "robot_kinematic_pure.h"

#include <array>
#include <cmath>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <stdexcept>
#include <string>

namespace {

constexpr double kDegToRad = M_PI / 180.0;
constexpr double kRadToDeg = 180.0 / M_PI;

struct Sample {
    std::string name;
    std::array<double, 7> joint_deg{};
};

struct Config {
    bool arm_side = false;  // false = left, true = right
    bool run_builtin = true;
    bool has_joint = false;
    bool has_cart = false;
    bool has_seed = false;
    bool has_expected_cart = false;
    bool print_matrix = false;
    std::array<double, 7> joint_deg{};
    std::array<double, 7> seed_deg{};
    std::array<double, 6> cart_xyzabc_deg{};
    std::array<double, 6> expected_cart_xyzabc_deg{};
};

std::array<Sample, 3> builtin_samples() {
    return {
        Sample{"safe_pose_a", {10.0, 10.0, 0.0, 20.0, 0.0, 10.0, 0.0}},
        Sample{"safe_pose_b", {20.0, 15.0, 5.0, 15.0, -10.0, 10.0, 5.0}},
        Sample{"safe_pose_c", {30.0, 20.0, 10.0, 10.0, -15.0, 5.0, -5.0}},
    };
}

double deg_to_rad(double deg) {
    return deg * kDegToRad;
}

double rad_to_deg(double rad) {
    return rad * kRadToDeg;
}

std::string fmt_bool(bool value) {
    return value ? "true" : "false";
}

std::string arm_side_name(bool arm_side) {
    return arm_side ? "right" : "left";
}

template <std::size_t N>
std::array<double, N> parse_csv_or_die(const std::string &text, const std::string &name) {
    std::array<double, N> out{};
    std::string normalized = text;
    for (char &ch : normalized) {
        if (ch == ',') {
            ch = ' ';
        }
    }

    std::stringstream ss(normalized);
    std::size_t idx = 0;
    double value = 0.0;
    while (ss >> value) {
        if (idx >= N) {
            throw std::runtime_error(name + " expects exactly " + std::to_string(N) + " values: " + text);
        }
        out[idx++] = value;
    }
    if (idx != N) {
        throw std::runtime_error(name + " expects exactly " + std::to_string(N) + " values: " + text);
    }
    return out;
}

std::array<double, 7> deg7_to_rad7(const std::array<double, 7> &deg) {
    std::array<double, 7> out{};
    for (std::size_t i = 0; i < out.size(); ++i) {
        out[i] = deg_to_rad(deg[i]);
    }
    return out;
}

Vector7d array7_to_vector7d(const std::array<double, 7> &values) {
    Vector7d out = Vector7d::Zero();
    for (int i = 0; i < 7; ++i) {
        out(i) = values[static_cast<std::size_t>(i)];
    }
    return out;
}

std::array<double, 7> vector7_to_deg_array(const Vector7d &q) {
    std::array<double, 7> out{};
    for (std::size_t i = 0; i < out.size(); ++i) {
        out[i] = rad_to_deg(q(static_cast<int>(i)));
    }
    return out;
}

template <std::size_t N>
void print_array(const std::string &label, const std::array<double, N> &values, int precision = 6) {
    std::cout << label << "[";
    for (std::size_t i = 0; i < values.size(); ++i) {
        std::cout << std::fixed << std::setprecision(precision) << values[i];
        if (i + 1 != values.size()) {
            std::cout << ", ";
        }
    }
    std::cout << "]" << std::endl;
}

std::array<double, 6> matrix_to_xyzabc_deg(const Matrix4d &pose) {
    double xyzabc_rad[6]{};
    getMatrix2Euler(pose, xyzabc_rad, RotationOrder::XYZ);
    return {
        xyzabc_rad[0],
        xyzabc_rad[1],
        xyzabc_rad[2],
        rad_to_deg(xyzabc_rad[3]),
        rad_to_deg(xyzabc_rad[4]),
        rad_to_deg(xyzabc_rad[5]),
    };
}

Matrix4d xyzabc_deg_to_matrix(const std::array<double, 6> &xyzabc_deg) {
    double xyzabc_rad[6] = {
        xyzabc_deg[0],
        xyzabc_deg[1],
        xyzabc_deg[2],
        deg_to_rad(xyzabc_deg[3]),
        deg_to_rad(xyzabc_deg[4]),
        deg_to_rad(xyzabc_deg[5]),
    };
    return getEuler2Matrix(xyzabc_rad, RotationOrder::XYZ);
}

std::array<double, 4> matrix_to_quat_wxyz(const Matrix4d &pose) {
    Eigen::Quaterniond quat(pose.block<3, 3>(0, 0));
    quat.normalize();
    return {quat.w(), quat.x(), quat.y(), quat.z()};
}

double rotation_error_deg(const Matrix4d &a, const Matrix4d &b) {
    Matrix3d r = a.block<3, 3>(0, 0).transpose() * b.block<3, 3>(0, 0);
    double c = (r.trace() - 1.0) * 0.5;
    c = std::max(-1.0, std::min(1.0, c));
    return rad_to_deg(std::acos(c));
}

double position_error_mm(const Matrix4d &a, const Matrix4d &b) {
    return (a.block<3, 1>(0, 3) - b.block<3, 1>(0, 3)).norm();
}

double joint_error_deg_l1(const Vector7d &a, const Vector7d &b) {
    double sum = 0.0;
    for (int i = 0; i < 7; ++i) {
        double diff = a(i) - b(i);
        while (diff > M_PI) {
            diff -= 2.0 * M_PI;
        }
        while (diff < -M_PI) {
            diff += 2.0 * M_PI;
        }
        sum += std::abs(rad_to_deg(diff));
    }
    return sum;
}

void print_pose_block(const std::string &label, const Matrix4d &pose, bool print_matrix) {
    print_array(label + " xyzABC[mm,deg] = ", matrix_to_xyzabc_deg(pose), 6);
    print_array(label + " quat[w,x,y,z] = ", matrix_to_quat_wxyz(pose), 6);
    if (print_matrix) {
        std::cout << label << " rotation matrix R =" << std::endl;
        std::cout << std::fixed << std::setprecision(6)
                  << pose.block<3, 3>(0, 0) << std::endl;
    }
}

void run_inverse_roundtrip(
    const Matrix4d &target_pose,
    const Vector7d &seed,
    bool arm_side,
    const Vector7d *joint_reference = nullptr) {
    IKSolution sol = ik7dof_slover(target_pose, seed, arm_side);
    std::cout << "IK ik_success = " << fmt_bool(sol.ik_success)
              << ", solution_count = " << sol.q_all.size();
    if (!sol.err_msg.empty()) {
        std::cout << ", err = " << sol.err_msg;
    }
    std::cout << std::endl;

    if (!sol.ik_success) {
        return;
    }

    print_array("IK q_end deg = ", vector7_to_deg_array(sol.q_end), 6);
    std::cout << "IK arm angle deg = "
              << std::fixed << std::setprecision(6)
              << rad_to_deg(compute_arm_angle_from_q(sol.q_end))
              << ", getPsi deg = "
              << rad_to_deg(getPsi(sol.q_end.data(), arm_side))
              << std::endl;
    std::cout << "IK joint L1 delta from seed deg = "
              << std::fixed << std::setprecision(6)
              << joint_error_deg_l1(sol.q_end, seed) << std::endl;

    if (joint_reference != nullptr) {
        std::cout << "IK joint L1 delta from reference deg = "
                  << std::fixed << std::setprecision(6)
                  << joint_error_deg_l1(sol.q_end, *joint_reference) << std::endl;
    }

    Matrix4d fk_after_ik = getFwdKineT_rokae(sol.q_end.data(), arm_side);
    std::cout << "IK->FK position error mm = "
              << std::fixed << std::setprecision(6)
              << position_error_mm(fk_after_ik, target_pose)
              << ", rotation error deg = "
              << rotation_error_deg(fk_after_ik, target_pose)
              << std::endl;
}

void run_sample(const Sample &sample, bool arm_side, bool print_matrix) {
    std::cout << "\n===== " << sample.name << " (" << arm_side_name(arm_side) << ") =====" << std::endl;
    print_array("input joint deg = ", sample.joint_deg, 6);

    const std::array<double, 7> q_rad_array = deg7_to_rad7(sample.joint_deg);
    const Vector7d q_rad = array7_to_vector7d(q_rad_array);
    const Matrix4d flange_pose = getFwdKineT_rokae(q_rad_array.data(), arm_side);

    print_pose_block("pure FK flange", flange_pose, print_matrix);
    std::cout << "FK arm angle deg = "
              << std::fixed << std::setprecision(6)
              << rad_to_deg(compute_arm_angle_from_q(q_rad))
              << ", getPsi deg = "
              << rad_to_deg(getPsi(q_rad_array.data(), arm_side))
              << std::endl;

    std::cout << "-- IK on pure FK target, seeded by original joint --" << std::endl;
    run_inverse_roundtrip(flange_pose, q_rad, arm_side, &q_rad);
}

void run_builtin_report(bool arm_side, bool print_matrix) {
    std::cout << "ROKAE pure kinematics validation tool" << std::endl;
    std::cout << "Model: pure flange FK/IK only, no TCP offset, no flange compensation." << std::endl;
    std::cout << "Units: joint input/output = deg, Cartesian xyz = mm, Euler XYZ = deg." << std::endl;
    std::cout << "arm_side = " << arm_side_name(arm_side)
              << " (bool " << fmt_bool(arm_side) << ")" << std::endl;

    for (const auto &sample : builtin_samples()) {
        run_sample(sample, arm_side, print_matrix);
    }
}

void run_custom(const Config &cfg) {
    std::cout << "ROKAE pure custom kinematics validation" << std::endl;
    std::cout << "Model: pure flange FK/IK only, no TCP offset, no flange compensation." << std::endl;
    std::cout << "arm_side = " << arm_side_name(cfg.arm_side)
              << " (bool " << fmt_bool(cfg.arm_side) << ")" << std::endl;

    Vector7d seed = Vector7d::Zero();
    if (cfg.has_seed) {
        seed = array7_to_vector7d(deg7_to_rad7(cfg.seed_deg));
    } else if (cfg.has_joint) {
        seed = array7_to_vector7d(deg7_to_rad7(cfg.joint_deg));
    }

    if (cfg.has_joint) {
        const auto q_rad_array = deg7_to_rad7(cfg.joint_deg);
        const Vector7d q_rad = array7_to_vector7d(q_rad_array);
        const Matrix4d flange_pose = getFwdKineT_rokae(q_rad_array.data(), cfg.arm_side);

        std::cout << "\n-- FK from --joint-deg --" << std::endl;
        print_array("input joint deg = ", cfg.joint_deg, 6);
        print_pose_block("pure FK flange", flange_pose, cfg.print_matrix);
        std::cout << "FK arm angle deg = "
                  << std::fixed << std::setprecision(6)
                  << rad_to_deg(compute_arm_angle_from_q(q_rad))
                  << ", getPsi deg = "
                  << rad_to_deg(getPsi(q_rad_array.data(), cfg.arm_side))
                  << std::endl;

        if (cfg.has_expected_cart) {
            const Matrix4d expected_pose = xyzabc_deg_to_matrix(cfg.expected_cart_xyzabc_deg);
            print_array("expected flange xyzABC[mm,deg] = ", cfg.expected_cart_xyzabc_deg, 6);
            std::cout << "FK vs expected position error mm = "
                      << std::fixed << std::setprecision(6)
                      << position_error_mm(flange_pose, expected_pose)
                      << ", rotation error deg = "
                      << rotation_error_deg(flange_pose, expected_pose)
                      << std::endl;
        }

        std::cout << "-- IK on pure FK target --" << std::endl;
        run_inverse_roundtrip(flange_pose, seed, cfg.arm_side, &q_rad);
    }

    if (cfg.has_cart) {
        const Matrix4d target_pose = xyzabc_deg_to_matrix(cfg.cart_xyzabc_deg);
        std::cout << "\n-- IK from --cart --" << std::endl;
        print_array("input flange xyzABC[mm,deg] = ", cfg.cart_xyzabc_deg, 6);
        print_pose_block("pure IK target", target_pose, cfg.print_matrix);
        run_inverse_roundtrip(target_pose, seed, cfg.arm_side);
    }
}

void print_usage(const char *argv0) {
    std::cout
        << "Usage:\n"
        << "  " << argv0 << " [--builtin] [--arm-side left|right] [--print-matrix]\n"
        << "  " << argv0 << " --joint-deg j1,...,j7 [--expected-cart x,y,z,A,B,C] [--seed-deg j1,...,j7]\n"
        << "  " << argv0 << " --cart x,y,z,A,B,C [--seed-deg j1,...,j7]\n"
        << "\n"
        << "Notes:\n"
        << "  All Cartesian poses are pure flange poses.\n"
        << "  This tool does not apply TCP/tool offsets or flange compensation.\n"
        << "\n"
        << "Options:\n"
        << "  --arm-side left|right    left=false, right=true. Default: left.\n"
        << "  --print-matrix           Also print the 3x3 rotation matrix R.\n"
        << "  --help                   Show this help.\n"
        << "\n"
        << "Examples:\n"
        << "  ros2 run rokae_arm rokae_kinematics_verify\n"
        << "  ros2 run rokae_arm rokae_kinematics_verify --joint-deg 10,10,0,20,0,10,0 --print-matrix\n"
        << "  ros2 run rokae_arm rokae_kinematics_verify --joint-deg 20,15,5,15,-10,10,5 --expected-cart 263.1325,94.0515,790.5113,0.1978,39.6641,13.0889\n"
        << "  ros2 run rokae_arm rokae_kinematics_verify --cart 263.1325,94.0515,790.5113,0.1978,39.6641,13.0889 --seed-deg 20,15,5,15,-10,10,5\n";
}

Config parse_args(int argc, char **argv) {
    Config cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        auto require_single_value = [&](const std::string &option) -> std::string {
            if (i + 1 >= argc) {
                throw std::runtime_error(option + " requires a value");
            }
            return argv[++i];
        };
        auto collect_list_value = [&](const std::string &option) -> std::string {
            if (i + 1 >= argc) {
                throw std::runtime_error(option + " requires a value");
            }

            std::string value;
            while (i + 1 < argc) {
                const std::string next = argv[i + 1];
                if (next.rfind("--", 0) == 0) {
                    break;
                }
                if (!value.empty()) {
                    value += " ";
                }
                value += next;
                ++i;
            }
            if (value.empty()) {
                throw std::runtime_error(option + " requires a value");
            }
            return value;
        };

        if (arg == "--help" || arg == "-h") {
            print_usage(argv[0]);
            std::exit(0);
        } else if (arg == "--builtin") {
            cfg.run_builtin = true;
        } else if (arg == "--arm-side") {
            const std::string side = require_single_value(arg);
            if (side == "left") {
                cfg.arm_side = false;
            } else if (side == "right") {
                cfg.arm_side = true;
            } else {
                throw std::runtime_error("--arm-side expects left or right");
            }
        } else if (arg == "--joint-deg") {
            cfg.joint_deg = parse_csv_or_die<7>(collect_list_value(arg), arg);
            cfg.has_joint = true;
            cfg.run_builtin = false;
        } else if (arg == "--seed-deg") {
            cfg.seed_deg = parse_csv_or_die<7>(collect_list_value(arg), arg);
            cfg.has_seed = true;
            cfg.run_builtin = false;
        } else if (arg == "--cart") {
            cfg.cart_xyzabc_deg = parse_csv_or_die<6>(collect_list_value(arg), arg);
            cfg.has_cart = true;
            cfg.run_builtin = false;
        } else if (arg == "--expected-cart") {
            cfg.expected_cart_xyzabc_deg = parse_csv_or_die<6>(collect_list_value(arg), arg);
            cfg.has_expected_cart = true;
            cfg.run_builtin = false;
        } else if (arg == "--print-matrix") {
            cfg.print_matrix = true;
        } else {
            throw std::runtime_error("Unknown argument: " + arg);
        }
    }
    return cfg;
}

}  // namespace

int main(int argc, char **argv) {
    try {
        const Config cfg = parse_args(argc, argv);
        if (cfg.run_builtin) {
            run_builtin_report(cfg.arm_side, cfg.print_matrix);
        } else {
            run_custom(cfg);
        }
    } catch (const std::exception &e) {
        std::cerr << "rokae_kinematics_verify error: " << e.what() << std::endl;
        std::cerr << "Use --help for usage." << std::endl;
        return 2;
    }
    return 0;
}
