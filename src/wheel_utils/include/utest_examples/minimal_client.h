/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/01/14
 */

#pragma once

#include "rclcpp/rclcpp.hpp"
#include "example_interfaces/srv/add_two_ints.hpp"

#include <memory>
#include <chrono>

using namespace std::chrono_literals;

class MinimalClient : public rclcpp::Node
{
public:
    MinimalClient();
    
    void async_send_request(int a, int b);
    bool is_result_ready();
    long long get_result();

private:
    rclcpp::Client<example_interfaces::srv::AddTwoInts>::SharedPtr client_;
    
    std::shared_future<std::shared_ptr<example_interfaces::srv::AddTwoInts::Response>> result_future_;
};
