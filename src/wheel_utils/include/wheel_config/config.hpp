/*
 * Copyright (c) WheelLoong - All Rights Reserved
 * Unauthorized copying of this file, via any medium is strictly prohibited
 * Proprietary and confidential
 * Author: Min.Wu <wumin@openloong.net>, 2026/01/07
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <map>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

namespace wheel_utils::wheel_config
{

class ConfigError : public std::runtime_error
{
public:
  explicit ConfigError(const std::string & message)
  : std::runtime_error(message) {}
};

class ConfigPathError : public ConfigError
{
public:
  explicit ConfigPathError(const std::string & message)
  : ConfigError(message) {}
};

class ConfigTypeError : public ConfigError
{
public:
  explicit ConfigTypeError(const std::string & message)
  : ConfigError(message) {}
};

class ConfigValue;

namespace detail
{

// 把C++ 里的常见类型和 yaml中支持的类型(见ConfigValue) 进行转换

template<typename T>
struct IsVector : std::false_type
{
};

template<typename T, typename Allocator>
struct IsVector<std::vector<T, Allocator>>: std::true_type
{
};

template<typename T>
struct IsStringKeyMap : std::false_type
{
};

template<typename T, typename Compare, typename Allocator>
struct IsStringKeyMap<std::map<std::string, T, Compare, Allocator>>: std::true_type
{
};

template<typename T>
struct DependentFalse : std::false_type
{
};

/// @brief 把C++ 里的常见类型转换为 ConfigValue
/// @tparam T
/// @param value
/// @return
template<typename T>
ConfigValue ToConfigValue(const T & value);

/// @brief 把 ConfigValue 转换为 C++ 里的常见类型
/// @tparam T
/// @param value
/// @return
template<typename T>
T FromConfigValue(const ConfigValue & value);

}  // namespace detail

class ConfigValue
{
  // ConfigValue 是一个通用的配置值类型，可以表示 null、bool、int、double、string、array 和 object
  // 同时yaml或json本身也是一个树形结构（ConfigValue）
  // 所以 ConfigValue 也可以包含嵌套的 ConfigValue 来表示复杂的配置结构

public:
  using Array = std::vector<ConfigValue>;
  using Object = std::map<std::string, ConfigValue>;
  // 在编写编译器或 JSON 解析器时，一个“节点”可能是数字、字符串、布尔值或数组
  using Storage =
    std::variant<std::monostate, bool, std::int64_t, double, std::string, Array, Object>;

  ConfigValue() = default;
  explicit ConfigValue(std::nullptr_t)
  : value_(std::monostate{}) {}
  explicit ConfigValue(bool value)
  : value_(value) {}
  explicit ConfigValue(std::int32_t value)
  : value_(static_cast<std::int64_t>(value)) {}
  explicit ConfigValue(std::uint32_t value)
  : value_(static_cast<std::int64_t>(value)) {}
  explicit ConfigValue(std::int64_t value)
  : value_(value) {}
  explicit ConfigValue(double value)
  : value_(value) {}
  explicit ConfigValue(const char * value)
  : value_(std::string(value)) {}
  explicit ConfigValue(std::string value)
  : value_(std::move(value)) {}
  explicit ConfigValue(Array value)
  : value_(std::move(value)) {}
  explicit ConfigValue(Object value)
  : value_(std::move(value)) {}

  [[nodiscard]] bool isNull() const noexcept
  {
    return std::holds_alternative<std::monostate>(value_);
  }
  [[nodiscard]] bool isBool() const noexcept {return std::holds_alternative<bool>(value_);}
  [[nodiscard]] bool isInt() const noexcept {return std::holds_alternative<std::int64_t>(value_);}
  [[nodiscard]] bool isDouble() const noexcept {return std::holds_alternative<double>(value_);}
  [[nodiscard]] bool isString() const noexcept
  {
    return std::holds_alternative<std::string>(value_);
  }
  [[nodiscard]] bool isArray() const noexcept {return std::holds_alternative<Array>(value_);}
  [[nodiscard]] bool isObject() const noexcept {return std::holds_alternative<Object>(value_);}

  [[nodiscard]] const Storage & storage() const noexcept {return value_;}

  [[nodiscard]] const Array & asArray() const;
  /// @brief 为了支持链式修改（如 v.asArray().clear()）
  /// @return
  [[nodiscard]] Array & asArray();
  [[nodiscard]] const Object & asObject() const;
  [[nodiscard]] Object & asObject();

  template<typename T>
  [[nodiscard]] T as() const
  {
    return detail::FromConfigValue<T>(*this);
  }

  template<typename T>
  static ConfigValue From(const T & value)
  {
    return detail::ToConfigValue(value);
  }

private:
  Storage value_;
};

class WheelConfig
{
public:
  /// @brief 加载配置文件
  /// @param file_path 配置文件路径；相对路径会拼接 WHEELLOONG_CONFIG_ROOT
  explicit WheelConfig(const std::string & file_path);

  [[nodiscard]] const std::filesystem::path & filePath() const noexcept {return file_path_;}
  [[nodiscard]] const std::string & format() const noexcept {return format_;}
  [[nodiscard]] const ConfigValue & data() const noexcept {return data_;}
  [[nodiscard]] const ConfigValue & getRoot() const noexcept {return data_;}

  WheelConfig & load();
  /// @brief
  /// @param file_path 如果不指定 file_path，则覆盖原文件；相对路径会拼接 WHEELLOONG_CONFIG_ROOT
  void save(const std::string & file_path = "") const;
  void setRoot(const ConfigValue & value);
  bool exists(const std::string & path) const;

  template<typename T>
  [[nodiscard]] T get(const std::string & path, const T & default_value) const
  {
    try {
      return require<T>(path);
    } catch (const ConfigPathError &) {
      return default_value;
    } catch (const ConfigTypeError &) {
      return default_value;
    }
  }

  template<typename T>
  [[nodiscard]] T require(const std::string & path) const
  {
    return read(path).template as<T>();
  }

  template<typename T>
  void set(const std::string & path, const T & value)
  {
    setValue(path, ConfigValue::From(value));
  }

  void setValue(const std::string & path, const ConfigValue & value);

  template<typename T>
  void append(const std::string & path, const T & value)
  {
    appendValue(path, ConfigValue::From(value));
  }

  void appendValue(const std::string & path, const ConfigValue & value);

private:
  struct PathToken
  {
    // path中的每个 token 可能是一个对象键（如 "foo"）或一个数组索引（如 [0]）
    std::variant<std::string, std::size_t> value;

    [[nodiscard]] bool isKey() const noexcept {return std::holds_alternative<std::string>(value);}

    [[nodiscard]] const std::string & key() const {return std::get<std::string>(value);}

    [[nodiscard]] std::size_t index() const {return std::get<std::size_t>(value);}
  };

  /// @brief
  /// @param path e.g. "foo.bar[0].baz"
  /// @return
  [[nodiscard]] const ConfigValue & read(const std::string & path) const;

  /// @brief 检测配置文件的格式，支持 yaml 和 json，根据文件扩展名判断
  /// @param path
  /// @return yaml、json 或抛出异常
  [[nodiscard]] static std::string detectFormat(const std::filesystem::path & path);
  [[nodiscard]] static std::filesystem::path resolveConfigPath(const std::filesystem::path & path);
  [[nodiscard]] static std::vector<PathToken> parsePath(const std::string & path);

  std::filesystem::path file_path_;
  std::string format_;
  ConfigValue data_;
};

namespace detail
{

template<typename T>
ConfigValue ToConfigValue(const T & value)
{
  using Decayed = std::decay_t<T>;

  if constexpr (std::is_same_v<Decayed, ConfigValue>) {
    return value;
  } else if constexpr (std::is_same_v<Decayed, bool>) {
    return ConfigValue(value);
  } else if constexpr (std::is_integral_v<Decayed>) {
    return ConfigValue(static_cast<std::int64_t>(value));
  } else if constexpr (std::is_floating_point_v<Decayed>) {
    return ConfigValue(static_cast<double>(value));
  } else if constexpr (std::is_same_v<Decayed, std::string>) {
    return ConfigValue(value);
  } else if constexpr (std::is_same_v<Decayed, const char *>|| std::is_same_v<Decayed, char *>) {
    return ConfigValue(std::string(value));
  } else if constexpr (IsVector<Decayed>::value) {
    typename ConfigValue::Array array;
    array.reserve(value.size());
    for (const auto & item : value) {
      array.push_back(ToConfigValue(item));
    }
    return ConfigValue(std::move(array));
  } else if constexpr (IsStringKeyMap<Decayed>::value) {
    typename ConfigValue::Object object;
    for (const auto & item : value) {
      object.emplace(item.first, ToConfigValue(item.second));
    }
    return ConfigValue(std::move(object));
  } else {
    static_assert(DependentFalse<Decayed>::value, "Unsupported config value type");
  }
}

template<typename T>
T FromConfigValue(const ConfigValue & value)
{
  using Decayed = std::decay_t<T>;

  if constexpr (std::is_same_v<Decayed, ConfigValue>) {
    return value;
  } else if constexpr (std::is_same_v<Decayed, bool>) {
    if (!value.isBool()) {
      throw ConfigTypeError("Config value is not a bool");
    }
    return std::get<bool>(value.storage());
  } else if constexpr (std::is_integral_v<Decayed>&& !std::is_same_v<Decayed, bool>) {
    if (value.isInt()) {
      return static_cast<Decayed>(std::get<std::int64_t>(value.storage()));
    }
    if (value.isDouble()) {
      return static_cast<Decayed>(std::get<double>(value.storage()));
    }
    throw ConfigTypeError("Config value is not numeric");
  } else if constexpr (std::is_floating_point_v<Decayed>) {
    if (value.isDouble()) {
      return static_cast<Decayed>(std::get<double>(value.storage()));
    }
    if (value.isInt()) {
      return static_cast<Decayed>(std::get<std::int64_t>(value.storage()));
    }
    throw ConfigTypeError("Config value is not numeric");
  } else if constexpr (std::is_same_v<Decayed, std::string>) {
    if (!value.isString()) {
      throw ConfigTypeError("Config value is not a string");
    }
    return std::get<std::string>(value.storage());
  } else if constexpr (IsVector<Decayed>::value) {
    if (!value.isArray()) {
      throw ConfigTypeError("Config value is not an array");
    }
    Decayed out;
    for (const auto & item : value.asArray()) {
      out.push_back(FromConfigValue<typename Decayed::value_type>(item));
    }
    return out;
  } else if constexpr (IsStringKeyMap<Decayed>::value) {
    if (!value.isObject()) {
      throw ConfigTypeError("Config value is not an object");
    }
    Decayed out;
    for (const auto & item : value.asObject()) {
      out.emplace(item.first, FromConfigValue<typename Decayed::mapped_type>(item.second));
    }
    return out;
  } else {
    static_assert(DependentFalse<Decayed>::value, "Unsupported config read type");
  }
}

}  // namespace detail

}  // namespace wheel_utils::wheel_config
