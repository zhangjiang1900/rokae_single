#include "rokae/common.h"
#include "rokae/robot.h"
#include "rokae/utility.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {

struct Config {
    std::string remote_ip = IP_0;
    std::string local_ip = HOST_IP;
    double movej_speed = 0.3;
    double update_period_s = 0.6;
    double follow_scale = 2.0;
    double startup_delay_s = 2.0;
};

std::atomic_bool g_running{true};

void print_usage() {
    std::cout
        << "Usage: ros2 run rokae_arm rokae_follow_joint_position [options]\n"
        << "  --remote-ip <ip>         robot ip, default " << IP_0 << "\n"
        << "  --local-ip <ip>          local host ip, default " << HOST_IP << "\n"
        << "  --movej-speed <0~1>      MoveJ speed factor, default 0.3\n"
        << "  --update-period-ms <ms>  follow target update period, default 600\n"
        << "  --follow-scale <value>   FollowPosition scale, default 2.0\n"
        << "  --startup-delay-ms <ms>  wait before updates, default 2000\n";
}

Config parse_args(int argc, char **argv) {
    Config cfg;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            print_usage();
            std::exit(0);
        } else if (arg == "--remote-ip" && i + 1 < argc) {
            cfg.remote_ip = argv[++i];
        } else if (arg == "--local-ip" && i + 1 < argc) {
            cfg.local_ip = argv[++i];
        } else if (arg == "--movej-speed" && i + 1 < argc) {
            cfg.movej_speed = std::stod(argv[++i]);
        } else if (arg == "--update-period-ms" && i + 1 < argc) {
            cfg.update_period_s = static_cast<double>(std::stoi(argv[++i])) / 1000.0;
        } else if (arg == "--follow-scale" && i + 1 < argc) {
            cfg.follow_scale = std::stod(argv[++i]);
        } else if (arg == "--startup-delay-ms" && i + 1 < argc) {
            cfg.startup_delay_s = static_cast<double>(std::stoi(argv[++i])) / 1000.0;
        } else {
            std::cerr << "Unknown argument: " << arg << std::endl;
            print_usage();
            std::exit(1);
        }
    }

    if (cfg.movej_speed <= 0.0 || cfg.movej_speed > 1.0) {
        std::cerr << "--movej-speed must be in (0, 1]" << std::endl;
        std::exit(1);
    }
    if (cfg.update_period_s <= 0.0 || cfg.startup_delay_s < 0.0) {
        std::cerr << "time parameters must be positive" << std::endl;
        std::exit(1);
    }
    return cfg;
}

void print_joint_rad(const char *label, const std::array<double, 7> &q) {
    std::cout << label << "=[";
    for (size_t i = 0; i < q.size(); ++i) {
        std::cout << q[i];
        if (i + 1 != q.size()) {
            std::cout << ", ";
        }
    }
    std::cout << "]" << std::endl;
}

std::vector<std::array<double, 7>> points_xMateERPro() {
    return {
        {0, M_PI/6, 0, M_PI/3, 0, 0, 0},
        {0.001087, 0.430407, 0.002760, 1.278343, 0.000676, 1.499255, 0.010660},
        {0.001694, 0.320941, 0.003562, 1.542440, 0.001012, 1.178651, 0.013161},
        {0.002277, 0.228501, 0.004270, 1.726288, 0.001349, 0.819890, 0.015110},
        {0.002821, 0.156280, 0.004857, 1.824432, 0.001631, 0.434055, 0.016393},
        {0.003263, 0.106858, 0.005281, 1.834633, 0.001840, 0.032686, 0.016947},
        {0.003584, 0.081957, 0.005514, 1.757699, 0.001962, -0.371498, 0.016752},
        {0.003766, 0.082260, 0.005548, 1.597272, 0.001992, -0.764552, 0.015839},
        {0.003803, 0.107316, 0.005388, 1.359528, 0.001931, -1.131267, 0.014293},
        {0.003696, 0.155512, 0.005059, 1.052803, 0.001786, -1.455350, 0.012252}
    };
}

}  // namespace

int main(int argc, char **argv) {
    const Config cfg = parse_args(argc, argv);

    rokae::xMateErProRobot robot;
    std::error_code ec;

    try {
        robot.connectToRobot(cfg.remote_ip, cfg.local_ip);
        const auto info = robot.robotInfo(ec);
        std::cout << "Connected to robot. type=" << info.type << std::endl;
    } catch (const std::exception &e) {
        std::cerr << "connectToRobot failed: " << e.what() << std::endl;
        return 1;
    }

    try {
        robot.setRtNetworkTolerance(20, ec);
        if (ec) {
            std::cerr << "setRtNetworkTolerance failed: " << ec.message() << std::endl;
            return 1;
        }

        robot.setMotionControlMode(rokae::MotionControlMode::RtCommand, ec);
        if (ec) {
            std::cerr << "setMotionControlMode(RtCommand) failed: " << ec.message() << std::endl;
            return 1;
        }

        robot.setOperateMode(rokae::OperateMode::automatic, ec);
        if (ec) {
            std::cerr << "setOperateMode(automatic) failed: " << ec.message() << std::endl;
            return 1;
        }

        robot.setPowerState(true, ec);
        if (ec) {
            std::cerr << "setPowerState(true) failed: " << ec.message() << std::endl;
            return 1;
        }

        auto rtCon = robot.getRtMotionController().lock();
        if (!rtCon) {
            std::cerr << "getRtMotionController failed" << std::endl;
            return 1;
        }

        robot.startReceiveRobotState(std::chrono::milliseconds(1),
                                     {rokae::RtSupportedFields::jointPos_m});

        const auto points = points_xMateERPro();
        const auto &start_jnt = points.front();
        print_joint_rad("start_jnt_rad", start_jnt);

        std::cout << "[stage] MoveJ to start point" << std::endl;
        rtCon->MoveJ(cfg.movej_speed, robot.jointPos(ec), start_jnt);
        std::this_thread::sleep_for(std::chrono::seconds(1));

        auto model = robot.model();
        rokae::FollowPosition<7> follow_pose(robot, model);
        follow_pose.start(start_jnt);

        std::cout << "[stage] FollowPosition started" << std::endl;
        std::cout << "remote_ip=" << cfg.remote_ip
                  << " local_ip=" << cfg.local_ip
                  << " movej_speed=" << cfg.movej_speed
                  << " update_period_s=" << cfg.update_period_s
                  << " follow_scale=" << cfg.follow_scale
                  << " startup_delay_s=" << cfg.startup_delay_s
                  << std::endl;
        std::cout << "Press q + Enter to stop" << std::endl;

        std::thread updater([&]() {
            std::this_thread::sleep_for(
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::duration<double>(cfg.startup_delay_s)));
            follow_pose.setScale(cfg.follow_scale);

            auto it = points.begin();
            while (g_running) {
                while (g_running) {
                    follow_pose.update(*it);
                    print_joint_rad("follow_target_rad", *it);
                    std::this_thread::sleep_for(
                        std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::duration<double>(cfg.update_period_s)));
                    ++it;
                    if (it == points.end()) {
                        --it;
                        break;
                    }
                }
                while (g_running) {
                    follow_pose.update(*it);
                    print_joint_rad("follow_target_rad", *it);
                    std::this_thread::sleep_for(
                        std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::duration<double>(cfg.update_period_s)));
                    if (it == points.begin()) {
                        break;
                    }
                    --it;
                }
            }
        });

        std::thread console_input([]() {
            char ch = 0;
            while (std::cin.get(ch)) {
                if (ch == 'q' || ch == 'Q') {
                    g_running = false;
                    break;
                }
            }
        });

        while (g_running) {
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }

        follow_pose.stop();
        if (updater.joinable()) {
            updater.join();
        }
        if (console_input.joinable()) {
            console_input.detach();
        }

        robot.setMotionControlMode(rokae::MotionControlMode::Idle, ec);
        robot.setPowerState(false, ec);
        std::cout << "FollowPosition demo finished" << std::endl;
    } catch (const std::exception &e) {
        std::cerr << "follow demo failed: " << e.what() << std::endl;
        robot.setMotionControlMode(rokae::MotionControlMode::Idle, ec);
        robot.setPowerState(false, ec);
        return 1;
    }

    return 0;
}
