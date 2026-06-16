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

class MinimalServer : public rclcpp::Node
{
public:
    MinimalServer();

private:
    void add(const std::shared_ptr<example_interfaces::srv::AddTwoInts::Request> request,
             std::shared_ptr<example_interfaces::srv::AddTwoInts::Response> response);

    rclcpp::Service<example_interfaces::srv::AddTwoInts>::SharedPtr service_;
};
