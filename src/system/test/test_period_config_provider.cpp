#include "timing/period_config_provider.hpp"

#include "wheel_config/config.hpp"

#include <gtest/gtest.h>

using wheel_utils::wheel_config::ConfigError;
using wheel_utils::wheel_config::PeriodConfig;

TEST(SystemPeriodProfileTest, PreservesLegacyDefaults)
{
  EXPECT_EQ(
    system_timing::resolvePeriodProfile("", "joint"),
    PeriodConfig::Profile::VrJoint);
  EXPECT_EQ(
    system_timing::resolvePeriodProfile("", "cartesian"),
    PeriodConfig::Profile::CartesianLegacy);
}

TEST(SystemPeriodProfileTest, RlCartPlanDefaultsToRlCartProfile)
{
  EXPECT_EQ(
    system_timing::resolvePeriodProfile("", "rl_cart"),
    PeriodConfig::Profile::RlCart);
}

TEST(SystemPeriodProfileTest, AcceptsMatchingExplicitProfiles)
{
  EXPECT_EQ(
    system_timing::resolvePeriodProfile("rl_joint", "joint"),
    PeriodConfig::Profile::RlJoint);
  EXPECT_EQ(
    system_timing::resolvePeriodProfile("vla_cart", "cartesian"),
    PeriodConfig::Profile::VlaCart);
  EXPECT_EQ(
    system_timing::resolvePeriodProfile("rl_cart", "rl_cart"),
    PeriodConfig::Profile::RlCart);
}

TEST(SystemPeriodProfileTest, RejectsGeometryMismatch)
{
  EXPECT_THROW(
    static_cast<void>(system_timing::resolvePeriodProfile("rl_cart", "joint")),
    ConfigError);
  EXPECT_THROW(
    static_cast<void>(system_timing::resolvePeriodProfile("rl_joint", "rl_cart")),
    ConfigError);
  EXPECT_THROW(
    static_cast<void>(system_timing::resolvePeriodProfile("vr_cart", "rl_cart")),
    ConfigError);
  EXPECT_THROW(
    static_cast<void>(system_timing::resolvePeriodProfile("", "hil")),
    ConfigError);
  EXPECT_THROW(
    static_cast<void>(system_timing::resolvePeriodProfile("", "remote_hil")),
    ConfigError);
}

TEST(SystemPeriodProfileTest, RlCartPlanUsesRlCartSystemPeriod)
{
  EXPECT_DOUBLE_EQ(
    system_timing::periodForRemotePlanType("rl_cart"),
    system_timing::periodConfig()
    .systemProfile(PeriodConfig::Profile::RlCart).control_period_s);
  EXPECT_THROW(
    static_cast<void>(system_timing::periodForRemotePlanType("hil")),
    ConfigError);
}

TEST(SystemPeriodProfileTest, MapsCartesianProfilesToExactArmServices)
{
  EXPECT_EQ(
    system_timing::armServoServiceForProfile(PeriodConfig::Profile::VrCart),
    "/arm/switch_servo_vr_cart");
  EXPECT_EQ(
    system_timing::armServoServiceForProfile(PeriodConfig::Profile::VlaCart),
    "/arm/switch_servo_vla_cart");
  EXPECT_EQ(
    system_timing::armServoServiceForProfile(PeriodConfig::Profile::RlCart),
    "/arm/switch_servo_rl_cart");
  EXPECT_EQ(
    system_timing::armServoServiceForProfile(
      PeriodConfig::Profile::CartesianLegacy),
    "/arm/switch_servo_rl");
  EXPECT_THROW(
    static_cast<void>(system_timing::armServoServiceForProfile(
      PeriodConfig::Profile::VrJoint)),
    ConfigError);
}
