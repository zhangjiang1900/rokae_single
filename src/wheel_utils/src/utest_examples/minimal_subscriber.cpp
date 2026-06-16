/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/01/14
 */

#include "utest_examples/minimal_subscriber.hpp"

using std::placeholders::_1;

MinimalSubscriber::MinimalSubscriber()
: Node("minimal_subscriber"), last_message_("")
{
  subscription_ = this->create_subscription<std_msgs::msg::String>(
    "/utest/minimal_topic", 10, std::bind(&MinimalSubscriber::topic_callback, this, _1));
}

void MinimalSubscriber::topic_callback(const std_msgs::msg::String::SharedPtr msg)
{
  last_message_ = msg->data;
}

std::string MinimalSubscriber::get_last_message() const {return last_message_;}
