#pragma once

#include "arm_common/srv/set_joints.hpp"
#include "arm_common/srv/switch_servo.hpp"
#include "rclcpp/rclcpp.hpp"

#include <atomic>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

namespace cartesian_home
{
    class CartesianServoHomeCoordinator
    {
    public:
        CartesianServoHomeCoordinator(
            rclcpp::Node &node,
            const rclcpp::CallbackGroup::SharedPtr &callback_group,
            std::string servo_profile,
            std::string switch_servo_service);
        ~CartesianServoHomeCoordinator();

        CartesianServoHomeCoordinator(
            const CartesianServoHomeCoordinator &) = delete;
        CartesianServoHomeCoordinator &operator=(
            const CartesianServoHomeCoordinator &) = delete;

        bool request();
        bool active() const;
        bool faulted() const;
        bool holdRequired() const;

    private:
        using SwitchServo = arm_common::srv::SwitchServo;
        using SetJoints = arm_common::srv::SetJoints;

        enum class SetJointResult
        {
            succeeded,
            failed,
            timed_out
        };

        void workerLoop();
        void executeHome();
        bool callSwitchServo(bool enabled);
        SetJointResult callSetJointHome();

        rclcpp::Logger logger_;
        std::string servo_profile_;
        std::string switch_servo_service_;
        rclcpp::Client<SwitchServo>::SharedPtr switch_servo_client_;
        rclcpp::Client<SetJoints>::SharedPtr set_joint_client_;
        std::atomic<bool> active_{false};
        std::atomic<bool> faulted_{false};
        std::mutex worker_mutex_;
        std::condition_variable worker_cv_;
        bool request_pending_{false};
        bool stop_requested_{false};
        std::thread worker_;
    };
}
