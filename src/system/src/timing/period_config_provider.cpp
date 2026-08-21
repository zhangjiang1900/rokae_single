#include "timing/period_config_provider.hpp"

#include "wheel_config/config.hpp"

#include <algorithm>
#include <cmath>

namespace system_timing
{

namespace
{

PeriodProfile g_active_profile = PeriodProfile::VrJoint;

bool IsLegacyCartesianRemotePlan(const std::string & remote_plan_type)
{
  return remote_plan_type == "cartesian" ||
         remote_plan_type == "cas" ||
         remote_plan_type == "remote_cas";
}

}  // namespace

const wheel_utils::wheel_config::PeriodConfig & periodConfig()
{
  static const auto config =
    wheel_utils::wheel_config::PeriodConfig::LoadDefault();
  return config;
}

double vrJointPeriodSeconds()
{
  return periodConfig().systemProfile(PeriodProfile::VrJoint).control_period_s;
}

double cartesianPeriodSeconds()
{
  return periodConfig().systemProfile(
    PeriodProfile::CartesianLegacy).control_period_s;
}

PeriodProfile resolvePeriodProfile(
  const std::string & requested_profile,
  const std::string & remote_plan_type)
{
  bool cartesian_plan = false;
  PeriodProfile default_profile = PeriodProfile::VrJoint;
  if (remote_plan_type == "joint") {
    cartesian_plan = false;
  } else if (IsLegacyCartesianRemotePlan(remote_plan_type)) {
    cartesian_plan = true;
    default_profile = PeriodProfile::CartesianLegacy;
  } else if (remote_plan_type == "rl_cart") {
    cartesian_plan = true;
    default_profile = PeriodProfile::RlCart;
  } else {
    throw wheel_utils::wheel_config::ConfigError(
            "Unsupported System remote_plan_type: " + remote_plan_type);
  }

  const PeriodProfile profile = requested_profile.empty() ?
    default_profile :
    wheel_utils::wheel_config::PeriodConfig::profileFromName(requested_profile);

  if (remote_plan_type == "rl_cart" && profile != PeriodProfile::RlCart) {
    throw wheel_utils::wheel_config::ConfigError(
            "System rl_cart plan requires period_profile=rl_cart, got " +
            std::string(
              wheel_utils::wheel_config::PeriodConfig::profileName(profile)));
  }

  const bool geometry_matches = cartesian_plan ?
    wheel_utils::wheel_config::PeriodConfig::isCartesianProfile(profile) :
    wheel_utils::wheel_config::PeriodConfig::isJointProfile(profile);
  if (!geometry_matches) {
    throw wheel_utils::wheel_config::ConfigError(
            "System period_profile geometry mismatch: profile=" +
            std::string(
              wheel_utils::wheel_config::PeriodConfig::profileName(profile)) +
            " remote_plan_type=" + remote_plan_type);
  }
  return profile;
}

PeriodProfile configurePeriodProfile(
  const std::string & requested_profile,
  const std::string & remote_plan_type)
{
  g_active_profile = resolvePeriodProfile(requested_profile, remote_plan_type);
  return g_active_profile;
}

PeriodProfile activePeriodProfile() noexcept
{
  return g_active_profile;
}

const char * activePeriodProfileName()
{
  return wheel_utils::wheel_config::PeriodConfig::profileName(g_active_profile);
}

double activeControlPeriodSeconds()
{
  return periodConfig().systemProfile(g_active_profile).control_period_s;
}

std::string armServoServiceForProfile(const PeriodProfile profile)
{
  switch (profile) {
    case PeriodProfile::VrCart:
      return "/arm/switch_servo_vr_cart";
    case PeriodProfile::VlaCart:
      return "/arm/switch_servo_vla_cart";
    case PeriodProfile::RlCart:
      return "/arm/switch_servo_rl_cart";
    case PeriodProfile::CartesianLegacy:
      return "/arm/switch_servo_rl";
    default:
      throw wheel_utils::wheel_config::ConfigError(
              "No Cartesian Arm servo service for System period profile: " +
              std::string(
                wheel_utils::wheel_config::PeriodConfig::profileName(profile)));
  }
}

double periodForRemotePlanType(const std::string & remote_plan_type)
{
  const PeriodProfile profile = resolvePeriodProfile("", remote_plan_type);
  return periodConfig().systemProfile(profile).control_period_s;
}

int cyclesForDuration(const double duration_s, const double period_s)
{
  return std::max(
    1,
    static_cast<int>(std::ceil(duration_s / period_s)));
}

}  // namespace system_timing
