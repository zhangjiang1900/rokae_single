#pragma once

#include "wheel_config/period_config.hpp"

#include <string>

namespace system_timing
{

using PeriodProfile = wheel_utils::wheel_config::PeriodConfig::Profile;

[[nodiscard]] const wheel_utils::wheel_config::PeriodConfig & periodConfig();
[[nodiscard]] PeriodProfile resolvePeriodProfile(
  const std::string & requested_profile,
  const std::string & remote_plan_type);
[[nodiscard]] PeriodProfile configurePeriodProfile(
  const std::string & requested_profile,
  const std::string & remote_plan_type);
[[nodiscard]] PeriodProfile activePeriodProfile() noexcept;
[[nodiscard]] const char * activePeriodProfileName();
[[nodiscard]] double activeControlPeriodSeconds();
[[nodiscard]] std::string armServoServiceForProfile(PeriodProfile profile);
[[nodiscard]] double vrJointPeriodSeconds();
[[nodiscard]] double cartesianPeriodSeconds();
[[nodiscard]] double periodForRemotePlanType(const std::string & remote_plan_type);
[[nodiscard]] int cyclesForDuration(double duration_s, double period_s);

}  // namespace system_timing
