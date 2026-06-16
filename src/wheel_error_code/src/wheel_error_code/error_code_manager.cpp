/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 */

#include "wheel_error_code/error_code_manager.hpp"

#include <yaml-cpp/yaml.h>
#include <iostream>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include "wheel_error_code/error_code_types.hpp"

namespace wheel_error_code
{

bool ErrorCodeManager::LoadAndParse(const std::string & yaml_path)
{
  if (initialized_) {
    return true;  // Already initialized
  }

  try {
    YAML::Node config = YAML::LoadFile(yaml_path);

    for (auto const & node : config) {
      std::string mod_key = node.first.as<std::string>();
      size_t sep_pos = mod_key.find('_');
      if (sep_pos == std::string::npos) {
        continue;
      }

      uint32_t mod_id = std::stoul(mod_key.substr(0, sep_pos));
      std::string mod_name = mod_key.substr(sep_pos + 1);

      auto errors_node = node.second["errors"];
      if (!errors_node) {
        continue;
      }

      for (auto it = errors_node.begin(); it != errors_node.end(); ++it) {
        uint32_t err_id = it->first.as<uint32_t>();
        uint32_t error_code = mod_id * 10000 + err_id;

        auto val = it->second;
        ErrorObject obj;
        obj.error_code = error_code;
        obj.key = val["key"].as<std::string>();
        obj.title_zh = val["title_zh"].as<std::string>();
        obj.title_en = val["title_en"].as<std::string>();
        obj.desc_zh = val["description_zh"].as<std::string>();
        obj.desc_en = val["description_en"].as<std::string>();
        obj.sol_zh = val["solution_zh"].as<std::string>();
        obj.sol_en = val["solution_en"].as<std::string>();

        error_map_[error_code] = std::move(obj);
      }
    }
    initialized_ = true;
    return true;
  } catch (const std::exception & e) {
    // TODO(min.wu): use logger
    // 这里抛异常更好我觉得
    std::cerr << "[ErrorCodeManager] Failed to load yaml: " << e.what() << std::endl;
    return false;
  }
}

bool ErrorCodeManager::LoadConfig()
{
  const std::string package_share =
    ament_index_cpp::get_package_share_directory("wheel_error_code");
  const std::string yaml_path = package_share + "/config/error_code.yaml";
  return LoadAndParse(yaml_path);
}

ErrorObject ErrorCodeManager::GetErrorById(uint32_t error_code) const
{
  if (error_code == 0) {
    ErrorObject ok_obj;
    ok_obj.error_code = 0;
    ok_obj.title_zh = "无错误";
    ok_obj.title_en = "No Error";
    return ok_obj;
  }

  auto it = error_map_.find(error_code);
  if (it != error_map_.end()) {
    return it->second;
  }

  ErrorObject unknown_obj;
  unknown_obj.error_code = error_code;
  unknown_obj.title_zh = "未知错误码";
  unknown_obj.title_en = "Unknown Error";
  unknown_obj.desc_zh = "该错误码未在errors.yaml中预定义。";
  unknown_obj.desc_en = "The error code is not defined in errors.yaml.";
  return unknown_obj;
}

}  // namespace wheel_error_code
