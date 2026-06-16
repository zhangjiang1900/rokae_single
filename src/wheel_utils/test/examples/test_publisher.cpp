#include <gtest/gtest.h>

#include <iostream>

#include "utest_examples/minimal_publisher.hpp"
#include "utest_examples/minimal_subscriber.hpp"

class TestMinimalPublisher : public ::testing::Test
{
protected:
  /**
   * @brief Set up the test fixture before each test
   *
   */
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    public_node = std::make_shared<MinimalPublisher>();
    std::cout << "TestMinimalPublisher SetUp completed." << std::endl;
  }

  /**
   * @brief Clean up after each test completes
   *
   */
  void TearDown() override
  {
    public_node.reset();
    rclcpp::shutdown();
    std::cout << "TestMinimalPublisher TearDown completed." << std::endl;
  }

  std::shared_ptr<MinimalPublisher> public_node;
};

TEST_F(TestMinimalPublisher, TestNodeCreation)
{
  EXPECT_EQ(std::string(public_node->get_name()), std::string("minimal_publisher"));

  auto pub_endpoints = public_node->get_publishers_info_by_topic("/utest/minimal_topic");
  EXPECT_EQ(pub_endpoints.size(), 1u);
}

TEST_F(TestMinimalPublisher, TestMessageContent)
{
  std::shared_ptr<std_msgs::msg::String> received_msg;

  auto subscription = public_node->create_subscription<std_msgs::msg::String>(
    "/utest/minimal_topic", 10, [&received_msg](const std_msgs::msg::String::SharedPtr msg) {
      received_msg = std::make_shared<std_msgs::msg::String>(*msg);
    });

  public_node->timer_callback();

  rclcpp::spin_some(public_node);

  EXPECT_EQ(received_msg->data.substr(0, 13), "Hello, world!");
}

class TestMinimalSubscriber : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    publisher_node = std::make_shared<MinimalPublisher>();
    subscriber_node = std::make_shared<MinimalSubscriber>();
    std::cout << "TestMinimalSubscriber SetUp completed." << std::endl;
  }

  void TearDown() override
  {
    publisher_node.reset();
    subscriber_node.reset();
    rclcpp::shutdown();
    std::cout << "TestMinimalSubscriber TearDown completed." << std::endl;
  }

  std::shared_ptr<MinimalPublisher> publisher_node;
  std::shared_ptr<MinimalSubscriber> subscriber_node;
};

TEST_F(TestMinimalSubscriber, PublisherAndSubscriberCommunication)
{
  publisher_node->timer_callback();

  // Give subscriber time to receive
  rclcpp::spin_some(publisher_node);
  rclcpp::spin_some(subscriber_node);

  // Verify subscriber node exists and is listening on correct topic
  auto sub_endpoints = subscriber_node->get_subscriptions_info_by_topic("/utest/minimal_topic");
  EXPECT_EQ(sub_endpoints.size(), 1u);

  // Verify publisher node name
  EXPECT_EQ(std::string(publisher_node->get_name()), std::string("minimal_publisher"));

  // Verify subscriber node name
  EXPECT_EQ(std::string(subscriber_node->get_name()), std::string("minimal_subscriber"));

  // Verify subscriber received the message
  std::string received = subscriber_node->get_last_message();
  EXPECT_TRUE(received.find("Hello, world!") != std::string::npos);
  std::cout << "Subscriber received: " << received << std::endl;
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
