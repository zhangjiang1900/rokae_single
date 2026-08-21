#include "wheel_config/period_config.hpp"

#include "wheel_config/config.hpp"

#include <cmath>
#include <array>
#include <cstdint>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>

namespace wheel_utils::wheel_config
{

namespace
{

constexpr char kConfigRootEnvironment[] = "WHEEL_CONFIG_HOME";
constexpr char kRepositoryConfigRoot[] = "/home/zj/rokae_single/src";
constexpr char kRelativeConfigPath[] = "config/period_config/period_config.json";
constexpr double kMaximumPeriodS = 1.0;
constexpr double kMaximumLookaheadS = 10.0;

void RequireFiniteRange(
  const double value,
  const double minimum,
  const double maximum,
  const std::string & field)
{
  if (!std::isfinite(value) || value < minimum || value > maximum) {
    std::ostringstream message;
    message << "Invalid " << field << "=" << value
            << "; expected finite value in [" << minimum << ", " << maximum << "]";
    throw ConfigError(message.str());
  }
}

constexpr std::array<const char *, PeriodConfig::kProfileCount> kProfileNames = {
  "vr_joint", "vr_cart", "vla_joint", "vla_cart",
  "rl_joint", "rl_cart", "cartesian"};

std::size_t ProfileIndex(const PeriodConfig::Profile profile)
{
  const auto index = static_cast<std::size_t>(profile);
  if (index >= PeriodConfig::kProfileCount) {
    throw ConfigError("Invalid period profile enum value");
  }
  return index;
}

ServoSdkTiming LoadSdkTiming(
  const WheelConfig & config,
  const std::string & root,
  const std::string & profile)
{
  const std::string prefix = root + "." + profile + ".sdk.";
  ServoSdkTiming timing;
  timing.servo_period_s = config.require<double>(prefix + "servo_period_s");
  timing.lookahead_s = config.require<double>(prefix + "lookahead_s");
  timing.gain = config.require<double>(prefix + "gain");

  RequireFiniteRange(
    timing.servo_period_s, 0.000001, kMaximumPeriodS,
    prefix + "servo_period_s");
  RequireFiniteRange(
    timing.lookahead_s, 0.0, kMaximumLookaheadS,
    prefix + "lookahead_s");
  RequireFiniteRange(
    timing.gain, 0.0, std::numeric_limits<double>::max(),
    prefix + "gain");
  return timing;
}

SystemControlTiming LoadSystemTiming(
  const WheelConfig & config,
  const std::string & profile)
{
  const std::string field = "system." + profile + ".control_period_s";
  SystemControlTiming timing;
  timing.control_period_s = config.require<double>(field);
  RequireFiniteRange(
    timing.control_period_s, 0.000001, kMaximumPeriodS, field);
  return timing;
}

std::string FileFingerprint(const std::filesystem::path & path)
{
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    throw ConfigError("Failed to open period config for fingerprint: " + path.string());
  }

  // Stable FNV-1a content fingerprint. This is an operational revision check,
  // not a cryptographic signature.
  std::uint64_t hash = 14695981039346656037ULL;
  char byte = '\0';
  while (input.get(byte)) {
    hash ^= static_cast<unsigned char>(byte);
    hash *= 1099511628211ULL;
  }

  std::ostringstream output;
  output << std::hex << std::setfill('0') << std::setw(16) << hash;
  return output.str();
}

std::string FormatSdk(const char * name, const ServoSdkTiming & timing)
{
  std::ostringstream output;
  output << name
         << "{servo_period_s=" << timing.servo_period_s
         << ", lookahead_s=" << timing.lookahead_s
         << ", gain=" << timing.gain << "}";
  return output.str();
}

}  // namespace

std::filesystem::path PeriodConfig::DefaultPath()
{
  const char * root = std::getenv(kConfigRootEnvironment);
  const std::filesystem::path config_root =
    (root != nullptr && root[0] != '\0') ?
    std::filesystem::path(root) :
    std::filesystem::path(kRepositoryConfigRoot);
  return (config_root / kRelativeConfigPath).lexically_normal();
}

PeriodConfig PeriodConfig::LoadDefault()
{
  return Load(DefaultPath());
}

PeriodConfig::Profile PeriodConfig::profileFromName(const std::string_view name)
{
  for (std::size_t index = 0; index < kProfileNames.size(); ++index) {
    if (name == kProfileNames[index]) {
      return static_cast<Profile>(index);
    }
  }
  throw ConfigError("Unknown period profile: " + std::string(name));
}

const char * PeriodConfig::profileName(const Profile profile)
{
  return kProfileNames.at(ProfileIndex(profile));
}

bool PeriodConfig::isJointProfile(const Profile profile) noexcept
{
  return profile == Profile::VrJoint ||
         profile == Profile::VlaJoint ||
         profile == Profile::RlJoint;
}

bool PeriodConfig::isCartesianProfile(const Profile profile) noexcept
{
  return profile == Profile::VrCart ||
         profile == Profile::VlaCart ||
         profile == Profile::RlCart ||
         profile == Profile::CartesianLegacy;
}

const ServoSdkTiming & PeriodConfig::armProfile(const Profile profile) const
{
  return arm_profiles_.at(ProfileIndex(profile));
}

const SystemControlTiming & PeriodConfig::systemProfile(const Profile profile) const
{
  return system_profiles_.at(ProfileIndex(profile));
}

PeriodConfig PeriodConfig::Load(const std::filesystem::path & path)
{
  const std::filesystem::path absolute_path =
    std::filesystem::absolute(path).lexically_normal();
  WheelConfig config(absolute_path.string());

  PeriodConfig result;
  result.source_path_ = absolute_path;
  result.fingerprint_ = FileFingerprint(absolute_path);
  result.schema_version_ = config.require<int>("schema_version");
  result.revision_ = config.require<std::string>("revision");

  if (result.schema_version_ != kSupportedSchemaVersion) {
    std::ostringstream message;
    message << "Unsupported period config schema_version=" << result.schema_version_
            << "; expected " << kSupportedSchemaVersion;
    throw ConfigError(message.str());
  }
  if (result.revision_.empty()) {
    throw ConfigError("period config revision must not be empty");
  }

  for (std::size_t index = 0; index < kProfileNames.size(); ++index) {
    result.arm_profiles_[index] =
      LoadSdkTiming(config, "arm", kProfileNames[index]);
    result.system_profiles_[index] =
      LoadSystemTiming(config, kProfileNames[index]);
  }

  result.arm_state_receive_period_s_ =
    config.require<double>("arm.runtime.state_receive_period_s");
  result.arm_state_publish_period_s_ =
    config.require<double>("arm.runtime.state_publish_period_s");

  result.vla_inference_.action_period_s =
    config.require<double>("vla.inference.action_period_s");
  result.vla_inference_.joint_writer_period_s =
    config.require<double>("vla.inference.joint_writer_period_s");
  result.vla_inference_.cart_writer_period_s =
    config.require<double>("vla.inference.cart_writer_period_s");
  result.vla_inference_.interpolation_period_s =
    config.require<double>("vla.inference.interpolation_period_s");
  result.rl_inference_.transition_period_s =
    config.require<double>("rl.inference.transition_period_s");
  result.rl_data_transformer_.demo_transition_period_s =
    config.require<double>("rl.data_transformer.demo_transition_period_s");
  result.rl_data_transformer_.classifier_sample_period_s =
    config.require<double>("rl.data_transformer.classifier_sample_period_s");

  RequireFiniteRange(
    result.arm_state_receive_period_s_, 0.000001, kMaximumPeriodS,
    "arm.runtime.state_receive_period_s");
  RequireFiniteRange(
    result.arm_state_publish_period_s_, 0.000001, kMaximumPeriodS,
    "arm.runtime.state_publish_period_s");
  RequireFiniteRange(
    result.vla_inference_.action_period_s, 0.000001, kMaximumPeriodS,
    "vla.inference.action_period_s");
  RequireFiniteRange(
    result.vla_inference_.joint_writer_period_s, 0.000001, kMaximumPeriodS,
    "vla.inference.joint_writer_period_s");
  RequireFiniteRange(
    result.vla_inference_.cart_writer_period_s, 0.000001, kMaximumPeriodS,
    "vla.inference.cart_writer_period_s");
  RequireFiniteRange(
    result.vla_inference_.interpolation_period_s, 0.000001, kMaximumPeriodS,
    "vla.inference.interpolation_period_s");
  RequireFiniteRange(
    result.rl_inference_.transition_period_s, 0.000001, kMaximumPeriodS,
    "rl.inference.transition_period_s");
  RequireFiniteRange(
    result.rl_data_transformer_.demo_transition_period_s, 0.000001, kMaximumPeriodS,
    "rl.data_transformer.demo_transition_period_s");
  RequireFiniteRange(
    result.rl_data_transformer_.classifier_sample_period_s, 0.000001, kMaximumPeriodS,
    "rl.data_transformer.classifier_sample_period_s");

  return result;
}

std::string PeriodConfig::summary() const
{
  std::ostringstream output;
  output << "period_config"
         << " path=" << source_path_.string()
         << " schema=" << schema_version_
         << " revision=" << revision_
         << " fingerprint=" << fingerprint_
         << " arm{";
  for (std::size_t index = 0; index < kProfileNames.size(); ++index) {
    if (index > 0) {
      output << " ";
    }
    output << FormatSdk(kProfileNames[index], arm_profiles_[index]);
  }
  output << " state_receive_period_s=" << arm_state_receive_period_s_
         << " state_publish_period_s=" << arm_state_publish_period_s_ << "}"
         << " system{";
  for (std::size_t index = 0; index < kProfileNames.size(); ++index) {
    if (index > 0) {
      output << " ";
    }
    output << kProfileNames[index] << "=" << system_profiles_[index].control_period_s;
  }
  output << "} vla{action_period_s=" << vla_inference_.action_period_s
         << " joint_writer_period_s=" << vla_inference_.joint_writer_period_s
         << " cart_writer_period_s=" << vla_inference_.cart_writer_period_s
         << " interpolation_period_s=" << vla_inference_.interpolation_period_s
         << "} rl{transition_period_s=" << rl_inference_.transition_period_s
         << " demo_transition_period_s="
         << rl_data_transformer_.demo_transition_period_s
         << " classifier_sample_period_s="
         << rl_data_transformer_.classifier_sample_period_s << "}";
  return output.str();
}

}  // namespace wheel_utils::wheel_config
