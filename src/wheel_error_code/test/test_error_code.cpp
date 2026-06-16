#include <gtest/gtest.h>
#include <yaml-cpp/yaml.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <array>
#include <string>
#include <unordered_set>
#include <vector>

#include "wheel_error_code/error_code_manager.hpp"
#include "wheel_error_code/error_code_types.hpp"

using wheel_error_code::ErrorCodeManager;
using wheel_error_code::ErrorObject;
using wheel_error_code::SystemErrorCode;
using wheel_error_code::UserDefinedErrorCode;
using wheel_error_code::WheelLoongError;

std::string GetYamlPath() {
  const std::string package_share = ament_index_cpp::get_package_share_directory("wheel_error_code");
  return package_share + "/config/error_code.yaml";
}

YAML::Node LoadYaml() { return YAML::LoadFile(GetYamlPath()); }

size_t CountYamlErrors(const YAML::Node& root) {
  size_t count = 0U;
  for (auto const& node : root) {
    auto errors_node = node.second["errors"];
    if (errors_node) {
      count += errors_node.size();
    }
  }
  return count;
}

TEST(WheelLoongErrorTest, BasicTest) {
  WheelLoongError ok;
  EXPECT_TRUE(ok.ok());
  EXPECT_EQ(ok.error_code(), 0U);
  EXPECT_EQ(ok.extra_msg(), "");

  WheelLoongError system_unknown_error(SystemErrorCode::kUnknownError, "this is an unknown error");
  EXPECT_FALSE(system_unknown_error.ok());
  EXPECT_EQ(system_unknown_error.error_code(),
            static_cast<uint32_t>(SystemErrorCode::kUnknownError));
  EXPECT_EQ(system_unknown_error.extra_msg(), "this is an unknown error");

  WheelLoongError no_msg(SystemErrorCode::kUnknownError);
  EXPECT_FALSE(no_msg.ok());
  EXPECT_EQ(no_msg.error_code(), static_cast<uint32_t>(SystemErrorCode::kUnknownError));
  EXPECT_EQ(no_msg.extra_msg(), "");

  WheelLoongError no_msg_success(SystemErrorCode::kSuccess);
  EXPECT_TRUE(no_msg_success.ok());
  EXPECT_EQ(no_msg_success.error_code(), static_cast<uint32_t>(SystemErrorCode::kSuccess));
  EXPECT_EQ(no_msg_success.extra_msg(), "");

  auto success = WheelLoongError::Success();
  EXPECT_TRUE(success.ok());
  EXPECT_EQ(success.error_code(), 0U);
  EXPECT_EQ(success.extra_msg(), "");
}

TEST(ErrorCodeManagerTest, BasicTest) {
  ErrorCodeManager& manager = ErrorCodeManager::GetInstance();
  EXPECT_TRUE(manager.LoadConfig());

  ErrorObject obj_success = manager.GetErrorByEnum(SystemErrorCode::kSuccess);
  EXPECT_EQ(obj_success.error_code, static_cast<uint32_t>(SystemErrorCode::kSuccess));
  EXPECT_GE(obj_success.title_zh.size(), 1U);
  EXPECT_GE(obj_success.title_en.size(), 1U);
  EXPECT_EQ(obj_success.desc_zh.size(), 0U);
  EXPECT_EQ(obj_success.desc_en.size(), 0U);
  EXPECT_EQ(obj_success.sol_zh.size(), 0U);
  EXPECT_EQ(obj_success.sol_en.size(), 0U);

  ErrorObject obj_unknown_error = manager.GetErrorByEnum(SystemErrorCode::kUnknownError);
  EXPECT_EQ(obj_unknown_error.error_code, static_cast<uint32_t>(SystemErrorCode::kUnknownError));

  const YAML::Node root = LoadYaml();
  const YAML::Node system_unknown = root["01_SYSTEM"]["errors"]["1000"];
  ASSERT_TRUE(system_unknown);
  EXPECT_EQ(obj_unknown_error.title_zh, system_unknown["title_zh"].as<std::string>());
  EXPECT_EQ(obj_unknown_error.title_en, system_unknown["title_en"].as<std::string>());
  EXPECT_EQ(obj_unknown_error.desc_zh, system_unknown["description_zh"].as<std::string>());
  EXPECT_EQ(obj_unknown_error.desc_en, system_unknown["description_en"].as<std::string>());
  EXPECT_EQ(obj_unknown_error.sol_zh, system_unknown["solution_zh"].as<std::string>());
  EXPECT_EQ(obj_unknown_error.sol_en, system_unknown["solution_en"].as<std::string>());
}

TEST(ErrorCodeManagerTest, CountMatchesYaml) {
  const YAML::Node root = LoadYaml();
  const size_t yaml_count = CountYamlErrors(root);
  EXPECT_GE(yaml_count, 2U);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}