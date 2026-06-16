#include <cerrno>
#include <chrono>
#include <cmath>
#include <ctime>
#include <iostream>
#include <thread>

#include "rokae/common.h"
#include "rokae/robot.h"
#include "rokae/utility.h"

using namespace rokae;

// 用户指令下发周期(s)
constexpr double planPeriod = 0.02;

// 延迟发送函数
void busy_wait(int milliseconds) {
    auto start = std::chrono::high_resolution_clock::now();
    auto end = start + std::chrono::milliseconds(milliseconds);
    while (std::chrono::high_resolution_clock::now() < end) {
    }
}

int main() {
    using namespace std;

    rokae::xMateErProRobot robot;
    std::error_code ec;

    try {
        robot.connectToRobot(IP_0, HOST_IP);
        auto info = robot.robotInfo(ec);
        std::cout << "robot type: " << info.type << std::endl;
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        return 0;
    }
    robot.setRtNetworkTolerance(20,ec);
    if(ec){
        std::cerr << "setRtsetRtNetworkTolerance faild " << ec.message();
        return false;

    }
    ec.clear();
    
    robot.setOperateMode(rokae::OperateMode::automatic, ec);
    

    robot.setMotionControlMode(MotionControlMode::RtCommand, ec);
    robot.setPowerState(true, ec);
    

    try {
        auto rtCon = robot.getRtMotionController().lock();
        robot.startReceiveRobotState(std::chrono::milliseconds(1),
                                     {RtSupportedFields::jointPos_m});

        std::array<double, 7> jntPos{};
        std::array<double, 7> q_drag_xm7p = {
            0, M_PI / 6, 0, M_PI / 3, 0, 0, 0};
        std::array<double, 7> q2_drag_xm7p = {
            0, 0, 0, 0, 0, 0, 0};

        while (robot.updateRobotState(std::chrono::steady_clock::duration::zero())) {
        }

        jntPos = robot.jointPos(ec);
        rtCon->MoveJ(0.3, robot.jointPos(ec), q_drag_xm7p);
        rtCon->setServoJoint(planPeriod, planPeriod, 0, ec);
        jntPos = robot.jointPos(ec);
        rtCon->startMove(RtControllerMode::jointPosition);

        auto start = std::chrono::steady_clock::now();

        while (true) {
            robot.updateRobotState(std::chrono::milliseconds(1));
            auto now = std::chrono::steady_clock::now();
            double elapsed_seconds =
                std::chrono::duration<double>(now - start).count();

            double delta_angle =
                M_PI / 30.0 * (1 - std::cos(M_PI / 2.5 * elapsed_seconds));
            JointPosition cmd = {{
                jntPos[0] + delta_angle,
                jntPos[1] + delta_angle,
                jntPos[2] - delta_angle,
                jntPos[3] + delta_angle,
                jntPos[4] - delta_angle,
                jntPos[5] + delta_angle,
                jntPos[6] - delta_angle,
            }};
            //  JointPosition cmd = {{
            //     jntPos[0] ,
            //     jntPos[1] ,
            //     jntPos[2],
            //     jntPos[3] ,
            //     jntPos[4] ,
            //     jntPos[5],
            //     jntPos[6],
            // }};

            rtCon->sendCommand(cmd);
            busy_wait(planPeriod * 1000);

            // if (elapsed_seconds > 30000000000) {
            //     std::cout << "over" <<std::endl;
            //     cmd.setFinished();
            //     rtCon->sendCommand(cmd);
            //     rtCon->stopServoJoint();
            //     break;
            // }
        }

        while (robot.updateRobotState(std::chrono::steady_clock::duration::zero())) {
        }
        rtCon->MoveJ(0.3, robot.jointPos(ec), q2_drag_xm7p);
        std::cout << "控制结束" << std::endl;

        robot.setMotionControlMode(rokae::MotionControlMode::NrtCommand, ec);
        robot.setOperateMode(rokae::OperateMode::manual, ec);

    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
    }

    return 0;
}