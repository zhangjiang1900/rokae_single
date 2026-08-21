#include "cartesian_servo_home_coordinator.hpp"

#include "cartesian_home_definition.hpp"

#include <chrono>
#include <future>
#include <utility>

namespace cartesian_home
{
    namespace
    {
        constexpr auto kServiceDiscoveryTimeout = std::chrono::seconds(3);
        constexpr auto kSwitchResponseTimeout = std::chrono::seconds(8);
        constexpr auto kHomeResponseTimeout = std::chrono::seconds(20);
        constexpr auto kServoRestartSettleTime = std::chrono::milliseconds(400);
    }

    CartesianServoHomeCoordinator::CartesianServoHomeCoordinator(
        rclcpp::Node &node,
        const rclcpp::CallbackGroup::SharedPtr &callback_group,
        std::string servo_profile,
        std::string switch_servo_service)
        : logger_(node.get_logger()),
          servo_profile_(std::move(servo_profile)),
          switch_servo_service_(std::move(switch_servo_service))
    {
        switch_servo_client_ = node.create_client<SwitchServo>(
            switch_servo_service_,
            rmw_qos_profile_services_default,
            callback_group);
        set_joint_client_ = node.create_client<SetJoints>(
            "/arm/set_joint",
            rmw_qos_profile_services_default,
            callback_group);
        worker_ = std::thread(
            &CartesianServoHomeCoordinator::workerLoop, this);
    }

    CartesianServoHomeCoordinator::~CartesianServoHomeCoordinator()
    {
        {
            std::lock_guard<std::mutex> lock(worker_mutex_);
            stop_requested_ = true;
        }
        worker_cv_.notify_all();
        if (worker_.joinable())
        {
            worker_.join();
        }
    }

    bool CartesianServoHomeCoordinator::request()
    {
        bool expected = false;
        if (faulted_.load() ||
            !active_.compare_exchange_strong(expected, true))
        {
            return false;
        }

        {
            std::lock_guard<std::mutex> lock(worker_mutex_);
            request_pending_ = true;
        }
        worker_cv_.notify_one();
        return true;
    }

    bool CartesianServoHomeCoordinator::active() const
    {
        return active_.load();
    }

    bool CartesianServoHomeCoordinator::faulted() const
    {
        return faulted_.load();
    }

    bool CartesianServoHomeCoordinator::holdRequired() const
    {
        return active() || faulted();
    }

    void CartesianServoHomeCoordinator::workerLoop()
    {
        while (true)
        {
            {
                std::unique_lock<std::mutex> lock(worker_mutex_);
                worker_cv_.wait(lock, [this]() {
                    return stop_requested_ || request_pending_;
                });
                if (stop_requested_)
                {
                    return;
                }
                request_pending_ = false;
            }

            executeHome();
            active_.store(false);
        }
    }

    void CartesianServoHomeCoordinator::executeHome()
    {
        RCLCPP_INFO(
            logger_,
            "[CartesianHome] start: profile=%s service=%s; ServoL off -> MoveAbsJ Home -> ServoL on",
            servo_profile_.c_str(),
            switch_servo_service_.c_str());

        if (!callSwitchServo(false))
        {
            faulted_.store(true);
            RCLCPP_ERROR(
                logger_,
                "[CartesianHome] failed to stop profile=%s ServoL; planner remains held offline",
                servo_profile_.c_str());
            return;
        }

        const SetJointResult home_result = callSetJointHome();
        if (home_result == SetJointResult::timed_out)
        {
            // A ROS service timeout does not cancel the remote MoveAbsJ call.
            // Restarting ServoL here could therefore overlap an NRT motion.
            faulted_.store(true);
            RCLCPP_ERROR(
                logger_,
                "[CartesianHome] MoveAbsJ response timed out; ServoL will not be restarted because the remote motion state is unknown");
            return;
        }

        const bool home_ok = home_result == SetJointResult::succeeded;
        if (!home_ok)
        {
            RCLCPP_ERROR(
                logger_,
                "[CartesianHome] MoveAbsJ Home failed; attempting to restore profile=%s ServoL",
                servo_profile_.c_str());
        }

        if (!callSwitchServo(true))
        {
            faulted_.store(true);
            RCLCPP_ERROR(
                logger_,
                "[CartesianHome] failed to restart profile=%s ServoL; planner remains held offline",
                servo_profile_.c_str());
            return;
        }

        std::this_thread::sleep_for(kServoRestartSettleTime);
        if (home_ok)
        {
            RCLCPP_INFO(
                logger_,
                "[CartesianHome] exact joint Home complete; release X and LB to resume teleoperation");
        }
        else
        {
            RCLCPP_WARN(
                logger_,
                "[CartesianHome] profile=%s ServoL restored after failed Home; release X and LB to resume",
                servo_profile_.c_str());
        }
    }

    bool CartesianServoHomeCoordinator::callSwitchServo(bool enabled)
    {
        if (!switch_servo_client_->wait_for_service(kServiceDiscoveryTimeout))
        {
            RCLCPP_ERROR(
                logger_,
                "[CartesianHome] %s unavailable for profile=%s",
                switch_servo_service_.c_str(),
                servo_profile_.c_str());
            return false;
        }

        auto request = std::make_shared<SwitchServo::Request>();
        request->servo_mode = enabled;
        auto future = switch_servo_client_->async_send_request(request);
        if (future.wait_for(kSwitchResponseTimeout) != std::future_status::ready)
        {
            RCLCPP_ERROR(
                logger_,
                "[CartesianHome] %s(%s) timed out for profile=%s",
                switch_servo_service_.c_str(),
                enabled ? "true" : "false",
                servo_profile_.c_str());
            return false;
        }

        const auto response = future.get();
        if (!response || !response->success)
        {
            RCLCPP_ERROR(
                logger_,
                "[CartesianHome] %s(%s) failed for profile=%s: %s",
                switch_servo_service_.c_str(),
                enabled ? "true" : "false",
                servo_profile_.c_str(),
                response ? response->message.c_str() : "empty response");
            return false;
        }
        return true;
    }

    CartesianServoHomeCoordinator::SetJointResult
    CartesianServoHomeCoordinator::callSetJointHome()
    {
        if (!set_joint_client_->wait_for_service(kServiceDiscoveryTimeout))
        {
            RCLCPP_ERROR(logger_, "[CartesianHome] /arm/set_joint unavailable");
            return SetJointResult::failed;
        }

        auto request = std::make_shared<SetJoints::Request>();
        request->key = 0;
        request->start = true;
        request->joints_left = kJointDegrees;
        request->joints_right.fill(0.0);
        request->zone = 0.0;

        auto future = set_joint_client_->async_send_request(request);
        if (future.wait_for(kHomeResponseTimeout) != std::future_status::ready)
        {
            RCLCPP_ERROR(logger_, "[CartesianHome] /arm/set_joint timed out");
            return SetJointResult::timed_out;
        }

        const auto response = future.get();
        if (!response || !response->success)
        {
            RCLCPP_ERROR(
                logger_,
                "[CartesianHome] /arm/set_joint failed: %s",
                response ? response->message.c_str() : "empty response");
            return SetJointResult::failed;
        }
        return SetJointResult::succeeded;
    }
}
