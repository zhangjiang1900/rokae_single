#pragma once

#include <type_traits>

namespace loong_utility
{
template <typename Enum>
constexpr auto enumToInt(Enum value) noexcept -> std::underlying_type_t<Enum>
{
  static_assert(std::is_enum_v<Enum>, "enumToInt requires an enum type");
  return static_cast<std::underlying_type_t<Enum>>(value);
}
}  // namespace loong_utility
