/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/01/07
 */

#include "wheel_config/config.hpp"

#include <yaml-cpp/yaml.h>

#include <cstdlib>
#include <fstream>
#include <sstream>

namespace wheel_utils::wheel_config
{

namespace
{

// NOTE: json涉及EscapeJsonString，没有严格测试过，这个版本推荐使用yaml

constexpr char kWheelConfigRootEnv[] = "WHEELLOONG_CONFIG_ROOT";

std::filesystem::path ExpandUserPath(const std::filesystem::path & path)
{
  std::string path_str = path.string();
  if (!path_str.empty() && path_str[0] == '~') {
    const char * home = std::getenv("HOME");
    if (home != nullptr) {
      path_str = std::string(home) + path_str.substr(1);
      return std::filesystem::path(path_str);
    }
  }
  return path;
}

ConfigValue FromYamlNode(const YAML::Node & node)
{
  if (!node || node.IsNull()) {
    return ConfigValue(nullptr);
  }

  if (node.IsSequence()) {
    ConfigValue::Array array;
    array.reserve(node.size());
    for (const auto & item : node) {
      array.push_back(FromYamlNode(item));
    }
    return ConfigValue(std::move(array));
  }

  if (node.IsMap()) {
    ConfigValue::Object object;
    for (const auto & item : node) {
      object.emplace(item.first.as<std::string>(), FromYamlNode(item.second));
    }
    return ConfigValue(std::move(object));
  }

  const std::string scalar = node.Scalar();
  if (scalar == "true") {
    return ConfigValue(true);
  }
  if (scalar == "false") {
    return ConfigValue(false);
  }

  try {
    std::size_t used = 0;
    const std::int64_t int_value = std::stoll(scalar, &used);
    if (used == scalar.size()) {
      return ConfigValue(int_value);
    }
  } catch (...) {
  }

  try {
    std::size_t used = 0;
    const double double_value = std::stod(scalar, &used);
    if (used == scalar.size()) {
      return ConfigValue(double_value);
    }
  } catch (...) {
  }

  // TODO(min.wu): 这个版本有个问题
  // 就是如果 yaml 中的字符串恰好是一个整数或浮点数的文本形式
  // 那么就会被解析成数字类型，而不是字符串类型
  // 例如 "2024" 会被解析成整数 2024，而不是字符串 "2024"
  return ConfigValue(scalar);
}

YAML::Node ToYamlNode(const ConfigValue & value)
{
  if (value.isNull()) {
    return YAML::Node();
  }
  if (value.isBool()) {
    return YAML::Node(std::get<bool>(value.storage()));
  }
  if (value.isInt()) {
    return YAML::Node(std::get<std::int64_t>(value.storage()));
  }
  if (value.isDouble()) {
    return YAML::Node(std::get<double>(value.storage()));
  }
  if (value.isString()) {
    return YAML::Node(std::get<std::string>(value.storage()));
  }
  if (value.isArray()) {
    YAML::Node node(YAML::NodeType::Sequence);
    for (const auto & item : value.asArray()) {
      node.push_back(ToYamlNode(item));
    }
    return node;
  }

  YAML::Node node(YAML::NodeType::Map);
  for (const auto & item : value.asObject()) {
    node[item.first] = ToYamlNode(item.second);
  }
  return node;
}

std::string EscapeJsonString(const std::string & value)
{
  std::ostringstream out;
  for (const char ch : value) {
    switch (ch) {
      case '\\':
        out << "\\\\";
        break;
      case '"':
        out << "\\\"";
        break;
      case '\n':
        out << "\\n";
        break;
      case '\r':
        out << "\\r";
        break;
      case '\t':
        out << "\\t";
        break;
      default:
        out << ch;
        break;
    }
  }
  return out.str();
}

void WriteJsonValue(std::ostream & out, const ConfigValue & value, const std::size_t indent)
{
  const std::string indent_text(indent, ' ');
  const std::string child_indent(indent + 2, ' ');

  if (value.isNull()) {
    out << "null";
    return;
  }
  if (value.isBool()) {
    out << (std::get<bool>(value.storage()) ? "true" : "false");
    return;
  }
  if (value.isInt()) {
    out << std::get<std::int64_t>(value.storage());
    return;
  }
  if (value.isDouble()) {
    out << std::get<double>(value.storage());
    return;
  }
  if (value.isString()) {
    out << '"' << EscapeJsonString(std::get<std::string>(value.storage())) << '"';
    return;
  }
  if (value.isArray()) {
    const auto & array = value.asArray();
    out << "[";
    if (!array.empty()) {
      out << "\n";
      for (std::size_t i = 0; i < array.size(); ++i) {
        out << child_indent;
        WriteJsonValue(out, array[i], indent + 2);
        if (i + 1 != array.size()) {
          out << ",";
        }
        out << "\n";
      }
      out << indent_text;
    }
    out << "]";
    return;
  }

  const auto & object = value.asObject();
  out << "{";
  if (!object.empty()) {
    out << "\n";
    std::size_t index = 0;
    for (const auto & item : object) {
      out << child_indent << '"' << EscapeJsonString(item.first) << "\": ";
      WriteJsonValue(out, item.second, indent + 2);
      if (++index != object.size()) {
        out << ",";
      }
      out << "\n";
    }
    out << indent_text;
  }
  out << "}";
}

std::string ToJsonString(const ConfigValue & value)
{
  std::ostringstream out;
  WriteJsonValue(out, value, 0);
  return out.str();
}

}  // namespace

const ConfigValue::Array & ConfigValue::asArray() const
{
  if (!isArray()) {
    throw ConfigTypeError("Config value is not an array");
  }
  return std::get<Array>(value_);
}

ConfigValue::Array & ConfigValue::asArray()
{
  if (!isArray()) {
    throw ConfigTypeError("Config value is not an array");
  }
  return std::get<Array>(value_);
}

const ConfigValue::Object & ConfigValue::asObject() const
{
  if (!isObject()) {
    throw ConfigTypeError("Config value is not an object");
  }
  return std::get<Object>(value_);
}

ConfigValue::Object & ConfigValue::asObject()
{
  if (!isObject()) {
    throw ConfigTypeError("Config value is not an object");
  }
  return std::get<Object>(value_);
}

WheelConfig::WheelConfig(const std::string & file_path)
: file_path_(resolveConfigPath(file_path).lexically_normal()), format_(detectFormat(file_path_))
{
  load();
}

WheelConfig & WheelConfig::load()
{
  if (!std::filesystem::exists(file_path_)) {
    throw ConfigError("Config file not found: " + file_path_.string());
  }

  const YAML::Node root = YAML::LoadFile(file_path_.string());
  data_ = FromYamlNode(root);
  if (data_.isNull()) {
    data_ = ConfigValue(ConfigValue::Object{});
  }
  return *this;
}

void WheelConfig::save(const std::string & file_path) const
{
  const std::filesystem::path target =
    file_path.empty() ? file_path_ : resolveConfigPath(file_path).lexically_normal();
  const std::string target_format = detectFormat(target);

  if (!target.parent_path().empty()) {
    std::filesystem::create_directories(target.parent_path());
  }

  const std::filesystem::path tmp_path = target.string() + ".tmp";
  std::ofstream out(tmp_path);
  if (!out.good()) {
    throw ConfigError("Failed to open temp config file for write: " + tmp_path.string());
  }

  if (target_format == "json") {
    out << ToJsonString(data_) << std::endl;
  } else {
    out << ToYamlNode(data_);
  }
  out.close();

  std::filesystem::rename(tmp_path, target);
}

void WheelConfig::setRoot(const ConfigValue & value) {data_ = value;}

bool WheelConfig::exists(const std::string & path) const
{
  try {
    (void)read(path);
    return true;
  } catch (const ConfigPathError &) {
    return false;
  }
}

void WheelConfig::setValue(const std::string & path, const ConfigValue & value)
{
  const auto tokens = parsePath(path);
  if (tokens.empty()) {
    setRoot(value);
    return;
  }

  ConfigValue * parent = &data_;
  // 先找到path对应的ConfigValue节点的父节点，然后根据最后一个token设置值
  for (std::size_t i = 0; i + 1 < tokens.size(); ++i) {
    const auto & token = tokens[i];
    if (token.isKey()) {
      if (!parent->isObject()) {
        throw ConfigPathError("Path not found: " + path);
      }
      auto & object = parent->asObject();
      const auto found = object.find(token.key());
      if (found == object.end()) {
        throw ConfigPathError("Path not found: " + path);
      }
      parent = &found->second;
      continue;
    }

    if (!parent->isArray()) {
      throw ConfigPathError("Path is not a list for index access: " + path);
    }
    auto & array = parent->asArray();
    if (token.index() >= array.size()) {
      throw ConfigPathError("List index out of range at path: " + path);
    }
    parent = &array[token.index()];
  }

  const auto & last = tokens.back();
  if (last.isKey()) {
    if (!parent->isObject()) {
      throw ConfigPathError("Path not found: " + path);
    }
    auto & object = parent->asObject();
    const auto found = object.find(last.key());
    if (found == object.end()) {
      throw ConfigPathError("Path not found: " + path);
    }
    found->second = value;
    return;
  }

  if (!parent->isArray()) {
    throw ConfigPathError(
            "Cannot set index [" + std::to_string(last.index()) + "] on non-list node");
  }
  auto & array = parent->asArray();
  if (last.index() >= array.size()) {
    throw ConfigPathError("List index out of range: [" + std::to_string(last.index()) + "]");
  }
  array[last.index()] = value;
}

void WheelConfig::appendValue(const std::string & path, const ConfigValue & value)
{
  ConfigValue * target = &data_;
  if (!path.empty()) {
    target = const_cast<ConfigValue *>(&read(path));
  }
  if (!target->isArray()) {
    throw ConfigPathError("Path is not a list for append: " + path);
  }
  target->asArray().push_back(value);
}

const ConfigValue & WheelConfig::read(const std::string & path) const
{
  const auto tokens = parsePath(path);
  // node: 当前节点，会一步步索引下去，直到最后一个 token 定位到目标节点
  const ConfigValue * node = &data_;

  for (const auto & token : tokens) {
    if (token.isKey()) {
      // 对应的节点必须是个map(Object)，才能用字符串键访问
      if (!node->isObject()) {
        throw ConfigPathError("Path not found: " + path);
      }
      const auto & object = node->asObject();
      const auto found = object.find(token.key());
      if (found == object.end()) {
        throw ConfigPathError("Path not found: " + path);
      }
      node = &found->second;
      continue;
    }

    if (!node->isArray()) {
      // 对应的节点必须是个数组(Array)，才能用索引访问
      throw ConfigPathError("Path is not a list for index access: " + path);
    }
    const auto & array = node->asArray();
    if (token.index() >= array.size()) {
      throw ConfigPathError("List index out of range at path: " + path);
    }
    node = &array[token.index()];
  }

  return *node;
}

std::string WheelConfig::detectFormat(const std::filesystem::path & path)
{
  const std::string ext = path.extension().string();
  if (ext == ".json") {
    return "json";
  }
  if (ext == ".yaml" || ext == ".yml") {
    return "yaml";
  }
  throw ConfigError("Unsupported config extension: " + ext);
}

std::filesystem::path WheelConfig::resolveConfigPath(const std::filesystem::path & path)
{
  const auto expanded_path = ExpandUserPath(path);
  if (expanded_path.is_absolute()) {
    return expanded_path;
  }

  const char * config_root = std::getenv(kWheelConfigRootEnv);
  if (config_root == nullptr || std::string(config_root).empty()) {
    const std::filesystem::path default_root("/home/zj/rokae_single/src/config");
    if (std::filesystem::exists(default_root)) {
      return default_root / expanded_path;
    }
    throw ConfigError(
      std::string(kWheelConfigRootEnv) +
      " is not set. Use an absolute config path or set it to the config root directory.");
  }

  const auto expanded_config_root = ExpandUserPath(config_root);
  if (!expanded_config_root.is_absolute()) {
    throw ConfigError(
            std::string(kWheelConfigRootEnv) +
            " must be an absolute path: " + expanded_config_root.string());
  }

  return expanded_config_root / expanded_path;
}

std::vector<WheelConfig::PathToken> WheelConfig::parsePath(const std::string & path)
{
  if (path.empty()) {
    return {};
  }

  std::vector<PathToken> tokens;
  std::size_t i = 0;

  while (i < path.size()) {
    if (path[i] == '.') {
      ++i;
      continue;
    }

    if (path[i] == '[') {
      const std::size_t j = path.find(']', i);
      if (j == std::string::npos) {
        throw ConfigPathError("Invalid path, missing ']': " + path);
      }
      const std::string index_text = path.substr(i + 1, j - i - 1);
      if (index_text.empty()) {
        throw ConfigPathError("Invalid list index '' in path: " + path);
      }
      for (const char ch : index_text) {
        if (ch < '0' || ch > '9') {
          throw ConfigPathError("Invalid list index '" + index_text + "' in path: " + path);
        }
      }
      tokens.push_back(PathToken{std::stoull(index_text)});
      i = j + 1;
      continue;
    }

    std::size_t j = i;
    while (j < path.size() && path[j] != '.' && path[j] != '[') {
      ++j;
    }
    const std::string key = path.substr(i, j - i);
    if (key.empty()) {
      throw ConfigPathError("Invalid path near position " + std::to_string(i) + ": " + path);
    }
    tokens.push_back(PathToken{key});
    i = j;
  }

  return tokens;
}

}  // namespace wheel_utils::wheel_config
