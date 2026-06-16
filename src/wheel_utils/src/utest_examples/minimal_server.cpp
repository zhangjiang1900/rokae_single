/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/01/14
 */

#include "utest_examples/minimal_server.hpp"

using std::placeholders::_1;
using std::placeholders::_2;

MinimalServer::MinimalServer()
: Node("minimal_server")
{
  service_ = this->create_service<example_interfaces::srv::AddTwoInts>(
    "/utest/add_two_ints", std::bind(&MinimalServer::add, this, _1, _2));
}

void MinimalServer::add(
  const std::shared_ptr<example_interfaces::srv::AddTwoInts::Request> request,
  std::shared_ptr<example_interfaces::srv::AddTwoInts::Response> response)
{
  response->sum = request->a + request->b;
}
