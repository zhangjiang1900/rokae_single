#include "wheel_config/config.hpp"
#include "wheel_config/period_config.hpp"

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <string>
#include <unistd.h>

namespace
{

using wheel_utils::wheel_config::ConfigError;
using wheel_utils::wheel_config::PeriodConfig;

std::filesystem::path MakeTempConfig(const std::string & json)
{
  static int sequence = 0;
  const auto path =
    std::filesystem::temp_directory_path() /
    ("rokae_period_config_test_" + std::to_string(::getpid()) + "_" +
    std::to_string(sequence++) + ".json");
  std::ofstream output(path);
  output << json;
  output.close();
  return path;
}

std::string ValidConfig()
{
  return R"json({
    "schema_version": 2,
    "revision": "test",
    "arm": {
      "vr_joint": {"sdk": {"servo_period_s": 0.008, "lookahead_s": 0.008, "gain": 0.0}},
      "vr_cart": {"sdk": {"servo_period_s": 0.009, "lookahead_s": 0.008, "gain": 0.0}},
      "vla_joint": {"sdk": {"servo_period_s": 0.008, "lookahead_s": 0.008, "gain": 0.0}},
      "vla_cart": {"sdk": {"servo_period_s": 0.008, "lookahead_s": 0.008, "gain": 0.0}},
      "rl_joint": {"sdk": {"servo_period_s": 0.008, "lookahead_s": 0.008, "gain": 0.0}},
      "rl_cart": {"sdk": {"servo_period_s": 0.008, "lookahead_s": 0.008, "gain": 0.0}},
      "cartesian": {"sdk": {"servo_period_s": 0.020, "lookahead_s": 0.060, "gain": 0.0}},
      "runtime": {"state_receive_period_s": 0.001, "state_publish_period_s": 0.008}
    },
    "system": {
      "vr_joint": {"control_period_s": 0.011},
      "vr_cart": {"control_period_s": 0.012},
      "vla_joint": {"control_period_s": 0.013},
      "vla_cart": {"control_period_s": 0.014},
      "rl_joint": {"control_period_s": 0.015},
      "rl_cart": {"control_period_s": 0.016},
      "cartesian": {"control_period_s": 0.020}
    },
    "vla": {
      "inference": {
        "action_period_s": 0.0333333333333,
        "joint_writer_period_s": 0.008,
        "cart_writer_period_s": 0.008,
        "interpolation_period_s": 0.008
      }
    },
    "rl": {
      "inference": {"transition_period_s": 0.1},
      "data_transformer": {
        "demo_transition_period_s": 0.1,
        "classifier_sample_period_s": 0.1
      }
    }
  })json";
}

class TempPath
{
public:
  explicit TempPath(std::string content)
  : path_(MakeTempConfig(content))
  {
  }

  ~TempPath()
  {
    std::error_code error;
    std::filesystem::remove(path_, error);
  }

  [[nodiscard]] const std::filesystem::path & get() const noexcept {return path_;}

private:
  std::filesystem::path path_;
};

}  // namespace

TEST(PeriodConfigTest, LoadsCurrentTimingShape)
{
  const TempPath file(ValidConfig());
  const auto config = PeriodConfig::Load(file.get());

  EXPECT_EQ(config.schemaVersion(), 2);
  EXPECT_EQ(config.revision(), "test");
  EXPECT_DOUBLE_EQ(
    config.armProfile(PeriodConfig::Profile::VrCart).servo_period_s, 0.009);
  EXPECT_DOUBLE_EQ(
    config.systemProfile(PeriodConfig::Profile::VrJoint).control_period_s, 0.011);
  EXPECT_DOUBLE_EQ(
    config.systemProfile(PeriodConfig::Profile::RlCart).control_period_s, 0.016);
  EXPECT_DOUBLE_EQ(config.armStateReceivePeriodSeconds(), 0.001);
  EXPECT_DOUBLE_EQ(config.vlaInference().joint_writer_period_s, 0.008);
  EXPECT_DOUBLE_EQ(config.rlInference().transition_period_s, 0.1);
  EXPECT_DOUBLE_EQ(
    config.rlDataTransformer().classifier_sample_period_s, 0.1);
  EXPECT_DOUBLE_EQ(config.vrJoint().servo_period_s, 0.008);
  EXPECT_DOUBLE_EQ(config.vrJoint().lookahead_s, 0.008);
  EXPECT_DOUBLE_EQ(config.vrJoint().gain, 0.0);
  EXPECT_DOUBLE_EQ(config.vlaJoint().servo_period_s, 0.008);
  EXPECT_DOUBLE_EQ(config.cartesian().servo_period_s, 0.020);
  EXPECT_DOUBLE_EQ(config.cartesian().lookahead_s, 0.060);
  EXPECT_DOUBLE_EQ(config.vlaActionPeriodSeconds(), 0.0333333333333);
  EXPECT_DOUBLE_EQ(config.rlTransitionPeriodSeconds(), 0.1);
  EXPECT_DOUBLE_EQ(config.armStatePublishPeriodSeconds(), 0.008);
  EXPECT_FALSE(config.fingerprint().empty());
}

TEST(PeriodConfigTest, RejectsSchemaVersionOne)
{
  std::string json = ValidConfig();
  json.replace(json.find("\"schema_version\": 2"), 19, "\"schema_version\": 1");
  const TempPath file(json);
  EXPECT_THROW(static_cast<void>(PeriodConfig::Load(file.get())), ConfigError);
}

TEST(PeriodConfigTest, RejectsUnsupportedSchema)
{
  std::string json = ValidConfig();
  json.replace(json.find("\"schema_version\": 2"), 19, "\"schema_version\": 3");
  const TempPath file(json);
  EXPECT_THROW(static_cast<void>(PeriodConfig::Load(file.get())), ConfigError);
}

TEST(PeriodConfigTest, RejectsNonPositiveServoPeriod)
{
  std::string json = ValidConfig();
  json.replace(json.find("\"servo_period_s\": 0.008"), 23, "\"servo_period_s\": 0.0");
  const TempPath file(json);
  EXPECT_THROW(static_cast<void>(PeriodConfig::Load(file.get())), ConfigError);
}

TEST(PeriodConfigTest, DefaultPathUsesWheelConfigHome)
{
  const auto root =
    std::filesystem::temp_directory_path() /
    ("rokae_period_root_" + std::to_string(::getpid()));
  setenv("WHEEL_CONFIG_HOME", root.c_str(), 1);
  EXPECT_EQ(
    PeriodConfig::DefaultPath(),
    root / "config/period_config/period_config.json");
  unsetenv("WHEEL_CONFIG_HOME");
}
