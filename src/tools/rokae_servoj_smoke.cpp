#include "rokae/common.h"
#include "rokae/robot.h"
#include "rokae/utility.h"

#include <array>
#include <any>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <string>
#include <thread>

namespace {

struct Config {
    std::string remote_ip = IP_0;
    std::string local_ip = HOST_IP;
    int joint_index = 4;          // 1-based for CLI, converted later.
    double amp_deg = 1.0;
    double duration_s = 12.0;
    double wave_period_s = 4.0;
    double plan_period_s = 0.02;
    double kp = 1.0;
    int warmup_cycles = 10;
};

double deg2rad_local(double deg) {
    return deg * M_PI / 180.0;
}

double rad2deg_local(double rad) {
    return rad * 180.0 / M_PI;
}

void print_usage() {
    std::cout
        << "Usage: ros2 run rokae_arm rokae_servoj_smoke [options]\n"
        << "  --remote-ip <ip>       robot ip, default " << IP_0 << "\n"
        << "  --local-ip <ip>        local host ip, default " << HOST_IP << "\n"
        << "  --joint <1-7>          moving joint index, default 4\n"
        << "  --amp-deg <deg>        sine amplitude in deg, default 2.0\n"
        << "  --duration-s <sec>     total servo time, default 12.0\n"
        << "  --wave-period-s <sec>  sine period, default 4.0\n"
        << "  --plan-period-ms <ms>  user send period, default 20\n"
        << "  --kp <value>           servoJ kp, default 1.0\n"
        << "  --warmup-cycles <n>    send current joint for n cycles before moving, default 10\n";
}

Config parse_args(int argc, char **argv) {
    Config cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if ((arg == "--help") || (arg == "-h")) {
            print_usage();
            std::exit(0);
        } else if (arg == "--remote-ip" && i + 1 < argc) {
            cfg.remote_ip = argv[++i];
        } else if (arg == "--local-ip" && i + 1 < argc) {
            cfg.local_ip = argv[++i];
        } else if (arg == "--joint" && i + 1 < argc) {
            cfg.joint_index = std::stoi(argv[++i]);
        } else if (arg == "--amp-deg" && i + 1 < argc) {
            cfg.amp_deg = std::stod(argv[++i]);
        } else if (arg == "--duration-s" && i + 1 < argc) {
            cfg.duration_s = std::stod(argv[++i]);
        } else if (arg == "--wave-period-s" && i + 1 < argc) {
            cfg.wave_period_s = std::stod(argv[++i]);
        } else if (arg == "--plan-period-ms" && i + 1 < argc) {
            cfg.plan_period_s = static_cast<double>(std::stoi(argv[++i])) / 1000.0;
        } else if (arg == "--kp" && i + 1 < argc) {
            cfg.kp = std::stod(argv[++i]);
        } else if (arg == "--warmup-cycles" && i + 1 < argc) {
            cfg.warmup_cycles = std::max(0, std::stoi(argv[++i]));
        } else {
            std::cerr << "Unknown argument: " << arg << std::endl;
            print_usage();
            std::exit(1);
        }
    }

    if (cfg.joint_index < 1 || cfg.joint_index > 7) {
        std::cerr << "--joint must be in [1, 7]" << std::endl;
        std::exit(1);
    }
    if (cfg.plan_period_s <= 0.0 || cfg.wave_period_s <= 0.0 || cfg.duration_s <= 0.0) {
        std::cerr << "time parameters must be positive" << std::endl;
        std::exit(1);
    }
    if (cfg.amp_deg < 0.0) {
        std::cerr << "--amp-deg must be >= 0" << std::endl;
        std::exit(1);
    }
    return cfg;
}

void busy_wait_ms(int milliseconds) {
    const auto start = std::chrono::high_resolution_clock::now();
    const auto deadline = start + std::chrono::milliseconds(milliseconds);
    while (std::chrono::high_resolution_clock::now() < deadline) {
    }
}

void print_joint_deg(const char *label, const std::array<double, 7> &q) {
    std::cout << label << "=[";
    for (size_t i = 0; i < q.size(); ++i) {
        std::cout << std::fixed << std::setprecision(3) << rad2deg_local(q[i]);
        if (i + 1 != q.size()) {
            std::cout << ", ";
        }
    }
    std::cout << "]" << std::endl;
}

std::string query_move_execution(rokae::xMateErProRobot &robot) {
    std::error_code event_ec;
    auto info = robot.queryEventInfo(rokae::Event::moveExecution, event_ec);
    if (event_ec) {
        return std::string("queryEventInfo failed: ") + event_ec.message();
    }
    if (!info.count(rokae::EventInfoKey::MoveExecution::Error)) {
        return "moveExecution error field not found";
    }

    try {
        const auto rt_ec = std::any_cast<std::error_code>(
            info.at(rokae::EventInfoKey::MoveExecution::Error));
        std::ostringstream oss;
        oss << rt_ec.value() << ":" << rt_ec.message();
        const auto remark_it = info.find(rokae::EventInfoKey::MoveExecution::Remark);
        if (remark_it != info.end()) {
            const auto remark = std::any_cast<std::string>(remark_it->second);
            if (!remark.empty()) {
                oss << " remark=" << remark;
            }
        }
        return oss.str();
    } catch (const std::exception &e) {
        return std::string("moveExecution parse failed: ") + e.what();
    }
}

}  // namespace

int main(int argc, char **argv) {
    const Config cfg = parse_args(argc, argv);
    const int joint_idx0 = cfg.joint_index - 1;
    const double amp_rad = deg2rad_local(cfg.amp_deg);

    rokae::xMateErProRobot robot;
    std::error_code ec;

    try {
        robot.connectToRobot(cfg.remote_ip, cfg.local_ip);
        std::cout << "Connected to robot. type=" << robot.robotInfo(ec).type << std::endl;
    } catch (const std::exception &e) {
        std::cerr << "connectToRobot failed: " << e.what() << std::endl;
        return 1;
    }

    try {
        std::cout << "[stage] setOperateMode(automatic)" << std::endl;
        robot.setOperateMode(rokae::OperateMode::automatic, ec);
        if (ec) {
            std::cerr << "setOperateMode(automatic) failed: " << ec.message() << std::endl;
            return 1;
        }

        std::cout << "[stage] setMotionControlMode(RtCommand)" << std::endl;
        robot.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
        if (ec) {
            std::cerr << "setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
            return 1;
        }

        std::cout << "[stage] setPowerState(true)" << std::endl;
        robot.setPowerState(true, ec);
        if (ec) {
            std::cerr << "setPowerState(true) failed: " << ec.message() << std::endl;
            return 1;
        }

        std::cout << "[stage] getRtMotionController" << std::endl;
        auto rtCon = robot.getRtMotionController().lock();
        if (!rtCon) {
            std::cerr << "getRtMotionController failed" << std::endl;
            return 1;
        }

        std::cout << "[stage] startReceiveRobotState(1ms, jointPos_m)" << std::endl;
        try {
            robot.startReceiveRobotState(
                std::chrono::milliseconds(1),
                {rokae::RtSupportedFields::jointPos_m});
        } catch (const std::exception &e) {
            std::cerr << "startReceiveRobotState failed: " << e.what() << std::endl;
            std::cerr << "moveExecution=" << query_move_execution(robot) << std::endl;
            return 1;
        }

        std::cout << "[stage] initial updateRobotState drain" << std::endl;
        try {
            while (robot.updateRobotState(std::chrono::steady_clock::duration::zero())) {
            }
        } catch (const std::exception &e) {
            std::cerr << "initial updateRobotState failed: " << e.what() << std::endl;
            std::cerr << "moveExecution=" << query_move_execution(robot) << std::endl;
            return 1;
        }

        std::cout << "[stage] jointPos before servo" << std::endl;
        const auto q_center_vec = robot.jointPos(ec);
        if (ec) {
            std::cerr << "jointPos before servo failed: " << ec.message() << std::endl;
            return 1;
        }

        std::array<double, 7> q_center{};
        std::copy_n(q_center_vec.begin(), 7, q_center.begin());

        std::cout << "ServoJ smoke start" << std::endl;
        std::cout << "remote_ip=" << cfg.remote_ip
                  << " local_ip=" << cfg.local_ip
                  << " joint=" << cfg.joint_index
                  << " amp_deg=" << cfg.amp_deg
                  << " duration_s=" << cfg.duration_s
                  << " wave_period_s=" << cfg.wave_period_s
                  << " plan_period_s=" << cfg.plan_period_s
                  << " kp=" << cfg.kp
                  << " warmup_cycles=" << cfg.warmup_cycles << std::endl;
        print_joint_deg("q_center_deg", q_center);

        std::cout << "[stage] setServoJoint"
                  << " T=" << cfg.plan_period_s
                  << " lookahead=" << (cfg.plan_period_s * 3.0)
                  << " kp=" << cfg.kp << std::endl;
        rtCon->setServoJoint(cfg.plan_period_s, cfg.plan_period_s * 3.0, cfg.kp, ec);
        if (ec) {
            std::cerr << "setServoJoint failed: " << ec.message() << std::endl;
            std::cerr << "moveExecution=" << query_move_execution(robot) << std::endl;
            return 1;
        }

        std::cout << "[stage] startMove(jointPosition)" << std::endl;
        try {
            rtCon->startMove(rokae::RtControllerMode::jointPosition);
        } catch (const std::exception &e) {
            std::cerr << "startMove(jointPosition) failed: " << e.what() << std::endl;
            std::cerr << "moveExecution=" << query_move_execution(robot) << std::endl;
            return 1;
        }

        const int plan_period_ms = std::max(1, static_cast<int>(std::lround(cfg.plan_period_s * 1000.0)));

        std::cout << "[stage] warmup sendCommand cycles=" << cfg.warmup_cycles << std::endl;
        for (int i = 0; i < cfg.warmup_cycles; ++i) {
            try {
                robot.updateRobotState(std::chrono::milliseconds(1));
            } catch (const std::exception &e) {
                std::cerr << "warmup updateRobotState failed at cycle " << i
                          << ": " << e.what() << std::endl;
                std::cerr << "moveExecution=" << query_move_execution(robot) << std::endl;
                return 1;
            }
            rokae::JointPosition hold_cmd(7, 0.0);
            for (int j = 0; j < 7; ++j) {
                hold_cmd.joints[j] = q_center[j];
            }
            try {
                rtCon->sendCommand(hold_cmd);
            } catch (const std::exception &e) {
                std::cerr << "warmup sendCommand failed at cycle " << i
                          << ": " << e.what() << std::endl;
                std::cerr << "moveExecution=" << query_move_execution(robot) << std::endl;
                return 1;
            }
            busy_wait_ms(plan_period_ms);
        }

        std::cout << "[stage] servo streaming loop" << std::endl;
        const auto start = std::chrono::steady_clock::now();
        uint64_t tick = 0;

        while (true) {
            const auto now = std::chrono::steady_clock::now();
            const double t = std::chrono::duration<double>(now - start).count();
            if (t > cfg.duration_s) {
                break;
            }

            try {
                robot.updateRobotState(std::chrono::milliseconds(1));
            } catch (const std::exception &e) {
                std::cerr << "updateRobotState failed at tick " << tick
                          << ": " << e.what() << std::endl;
                std::cerr << "moveExecution=" << query_move_execution(robot) << std::endl;
                return 1;
            }

            const double phase = 2.0 * M_PI * t / cfg.wave_period_s;
            const double delta = amp_rad * std::sin(phase);

            rokae::JointPosition cmd(7, 0.0);
            for (int i = 0; i < 7; ++i) {
                cmd.joints[i] = q_center[i];
            }
            cmd.joints[joint_idx0] = q_center[joint_idx0] + delta;

            try {
                rtCon->sendCommand(cmd);
            } catch (const std::exception &e) {
                std::cerr << "sendCommand failed at tick " << tick
                          << ": " << e.what() << std::endl;
                std::cerr << "target_joint_deg=" << rad2deg_local(cmd.joints[joint_idx0]) << std::endl;
                std::cerr << "moveExecution=" << query_move_execution(robot) << std::endl;
                return 1;
            }

            if (tick % 100 == 0) {
                std::array<double, 7> q_actual{};
                bool got_actual = false;
                if (robot.getStateData(rokae::RtSupportedFields::jointPos_m, q_actual) == 0) {
                    got_actual = true;
                }

                std::cout << "[tick=" << tick << "] target_joint_deg="
                          << rad2deg_local(cmd.joints[joint_idx0]);
                if (got_actual) {
                    std::cout << " actual_joint_deg=" << rad2deg_local(q_actual[joint_idx0]);
                }
                std::cout << std::endl;
            }

            ++tick;
            busy_wait_ms(plan_period_ms);
        }

        rokae::JointPosition finish_cmd(7, 0.0);
        for (int i = 0; i < 7; ++i) {
            finish_cmd.joints[i] = q_center[i];
        }
        finish_cmd.setFinished();
        std::cout << "[stage] finish sendCommand + stopServoJoint" << std::endl;
        try {
            rtCon->sendCommand(finish_cmd);
        } catch (const std::exception &e) {
            std::cerr << "finish sendCommand failed: " << e.what() << std::endl;
            std::cerr << "moveExecution=" << query_move_execution(robot) << std::endl;
            return 1;
        }
        try {
            rtCon->stopServoJoint();
        } catch (const std::exception &e) {
            std::cerr << "stopServoJoint failed: " << e.what() << std::endl;
            std::cerr << "moveExecution=" << query_move_execution(robot) << std::endl;
            return 1;
        }

        robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        robot.setOperateMode(rokae::OperateMode::manual, ec);
        std::cout << "ServoJ smoke finished." << std::endl;
        return 0;
    } catch (const std::exception &e) {
        std::cerr << "ServoJ smoke failed: " << e.what() << std::endl;
        return 1;
    }
}
