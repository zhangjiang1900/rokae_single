#pragma once

#include <array>
#include <filesystem>
#include <string>
#include <string_view>

namespace wheel_utils::wheel_config
{

struct ServoSdkTiming
{
  double servo_period_s{0.0};
  double lookahead_s{0.0};
  double gain{0.0};
};

struct SystemControlTiming
{
  double control_period_s{0.0};
};

struct VlaInferenceTiming
{
  double action_period_s{0.0};
  double joint_writer_period_s{0.0};
  double cart_writer_period_s{0.0};
  double interpolation_period_s{0.0};
};

struct RlInferenceTiming
{
  double transition_period_s{0.0};
};

struct RlDataTransformerTiming
{
  double demo_transition_period_s{0.0};
  double classifier_sample_period_s{0.0};
};

class PeriodConfig
{
public:
  static constexpr int kSupportedSchemaVersion = 2;

  enum class Profile
  {
    VrJoint = 0,
    VrCart,
    VlaJoint,
    VlaCart,
    RlJoint,
    RlCart,
    CartesianLegacy,
    Count
  };

  static constexpr std::size_t kProfileCount =
    static_cast<std::size_t>(Profile::Count);

  [[nodiscard]] static PeriodConfig Load(const std::filesystem::path & path);
  [[nodiscard]] static PeriodConfig LoadDefault();
  [[nodiscard]] static std::filesystem::path DefaultPath();

  [[nodiscard]] int schemaVersion() const noexcept {return schema_version_;}
  [[nodiscard]] const std::string & revision() const noexcept {return revision_;}
  [[nodiscard]] const std::filesystem::path & sourcePath() const noexcept {return source_path_;}
  [[nodiscard]] const std::string & fingerprint() const noexcept {return fingerprint_;}

  [[nodiscard]] static Profile profileFromName(std::string_view name);
  [[nodiscard]] static const char * profileName(Profile profile);
  [[nodiscard]] static bool isJointProfile(Profile profile) noexcept;
  [[nodiscard]] static bool isCartesianProfile(Profile profile) noexcept;

  [[nodiscard]] const ServoSdkTiming & armProfile(Profile profile) const;
  [[nodiscard]] const SystemControlTiming & systemProfile(Profile profile) const;
  [[nodiscard]] const VlaInferenceTiming & vlaInference() const noexcept
  {
    return vla_inference_;
  }
  [[nodiscard]] const RlInferenceTiming & rlInference() const noexcept
  {
    return rl_inference_;
  }
  [[nodiscard]] const RlDataTransformerTiming & rlDataTransformer() const noexcept
  {
    return rl_data_transformer_;
  }

  [[nodiscard]] const ServoSdkTiming & vrJoint() const
  {
    return armProfile(Profile::VrJoint);
  }
  [[nodiscard]] const ServoSdkTiming & vlaJoint() const
  {
    return armProfile(Profile::VlaJoint);
  }
  [[nodiscard]] const ServoSdkTiming & cartesian() const
  {
    return armProfile(Profile::CartesianLegacy);
  }

  [[nodiscard]] double vlaActionPeriodSeconds() const noexcept
  {
    return vla_inference_.action_period_s;
  }
  [[nodiscard]] double rlTransitionPeriodSeconds() const noexcept
  {
    return rl_inference_.transition_period_s;
  }
  [[nodiscard]] double armStateReceivePeriodSeconds() const noexcept
  {
    return arm_state_receive_period_s_;
  }
  [[nodiscard]] double armStatePublishPeriodSeconds() const noexcept
  {
    return arm_state_publish_period_s_;
  }

  [[nodiscard]] std::string summary() const;

private:
  int schema_version_{0};
  std::string revision_;
  std::filesystem::path source_path_;
  std::string fingerprint_;
  std::array<ServoSdkTiming, kProfileCount> arm_profiles_{};
  std::array<SystemControlTiming, kProfileCount> system_profiles_{};
  VlaInferenceTiming vla_inference_;
  RlInferenceTiming rl_inference_;
  RlDataTransformerTiming rl_data_transformer_;
  double arm_state_receive_period_s_{0.0};
  double arm_state_publish_period_s_{0.0};
};

}  // namespace wheel_utils::wheel_config
