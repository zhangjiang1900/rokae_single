/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/01/14
 */

#include "utest_examples/minimal_client.hpp"

MinimalClient::MinimalClient()
: Node("minimal_client")
{
  client_ = this->create_client<example_interfaces::srv::AddTwoInts>("/utest/add_two_ints");
}

void MinimalClient::async_send_request(int a, int b)
{
  if (!client_->wait_for_service(std::chrono::seconds(1))) {
    if (!rclcpp::ok()) {
      std::cerr << "Interrupted while waiting for the service. Exiting." << std::endl;
      return;
    }

    std::cerr << "service not available, waiting again..." << std::endl;
    return;
  }

  auto request = std::make_shared<example_interfaces::srv::AddTwoInts::Request>();
  request->a = a;
  request->b = b;

  result_future_ = client_->async_send_request(request).future.share();
}

bool MinimalClient::is_result_ready()
{
  if (!result_future_.valid()) {
    return false;
  }
  return result_future_.wait_for(std::chrono::seconds(0)) == std::future_status::ready;
}

int64_t MinimalClient::get_result()  // NOLINT(runtime/int)
{
  if (is_result_ready()) {
    return result_future_.get()->sum;
  }
  return -1;  // Or throw exception
}
