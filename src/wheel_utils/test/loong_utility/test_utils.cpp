#include <gtest/gtest.h>

#include <cstdint>
#include <type_traits>

#include "loong_utility/type_utils.hpp"

namespace
{

enum class UserDefinedErrorCode : int32_t
{
  kSuccess = 0,
  kHeartbeatError = 990001,
  kUserDefinedError1 = 990002,
  kUserDefinedError2 = 990003,
  kUserDefinedError3 = 990004,
  kUserDefinedError4 = 990005,
  kUserDefinedError5 = 990006,
  kUnknownError = 991000,
};

}  // namespace

TEST(TypeUtilsTest, EnumToIntReturnsUnderlyingType)
{
  using ReturnType = decltype(loong_utility::enumToInt(UserDefinedErrorCode::kSuccess));
  static_assert(std::is_same_v<ReturnType, std::int32_t>);

  EXPECT_EQ(loong_utility::enumToInt(UserDefinedErrorCode::kSuccess), 0);
  EXPECT_EQ(loong_utility::enumToInt(UserDefinedErrorCode::kHeartbeatError), 990001);
  EXPECT_EQ(loong_utility::enumToInt(UserDefinedErrorCode::kUserDefinedError1), 990002);
  EXPECT_EQ(loong_utility::enumToInt(UserDefinedErrorCode::kUserDefinedError2), 990003);
  EXPECT_EQ(loong_utility::enumToInt(UserDefinedErrorCode::kUserDefinedError3), 990004);
  EXPECT_EQ(loong_utility::enumToInt(UserDefinedErrorCode::kUserDefinedError4), 990005);
  EXPECT_EQ(loong_utility::enumToInt(UserDefinedErrorCode::kUserDefinedError5), 990006);
  EXPECT_EQ(loong_utility::enumToInt(UserDefinedErrorCode::kUnknownError), 991000);
}
