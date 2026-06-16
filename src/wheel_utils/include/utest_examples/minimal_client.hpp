/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/01/14
 */

#pragma once

#include <chrono>
#include <cstdint>
#include <memory>

#include "example_interfaces/srv/add_two_ints.hpp"
#include "rclcpp/rclcpp.hpp"

using std::chrono_literals::operator""ms;

class MinimalClient : public rclcpp::Node
{
public:
  MinimalClient();

  void async_send_request(int a, int b);
  bool is_result_ready();
  int64_t get_result();

private:
  rclcpp::Client<example_interfaces::srv::AddTwoInts>::SharedPtr client_;

  std::shared_future<std::shared_ptr<example_interfaces::srv::AddTwoInts::Response>> result_future_;
};
