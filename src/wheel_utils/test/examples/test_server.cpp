#include <gtest/gtest.h>

#include <iostream>

#include "utest_examples/minimal_client.hpp"
#include "utest_examples/minimal_server.hpp"

class TestServiceWrapper : public ::testing::Test
{
protected:
  void SetUp() override
  {
    rclcpp::init(0, nullptr);
    server_node = std::make_shared<MinimalServer>();
    client_node = std::make_shared<MinimalClient>();
    std::cout << "TestServiceWrapper SetUp completed." << std::endl;
  }

  void TearDown() override
  {
    server_node.reset();
    client_node.reset();
    rclcpp::shutdown();
    std::cout << "TestServiceWrapper TearDown completed." << std::endl;
  }

  std::shared_ptr<MinimalServer> server_node;
  std::shared_ptr<MinimalClient> client_node;
};

TEST_F(TestServiceWrapper, ServerAndClientCommunication)
{
  client_node->async_send_request(41, 1);

  auto start = std::chrono::steady_clock::now();
  while (std::chrono::steady_clock::now() - start < std::chrono::seconds(2)) {
    rclcpp::spin_some(server_node);
    rclcpp::spin_some(client_node);
    if (client_node->is_result_ready()) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }

  EXPECT_TRUE(client_node->is_result_ready());
  EXPECT_EQ(client_node->get_result(), 42);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
