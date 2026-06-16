/*
Copyright 2025 国家地方共建人形机器人创新中心/人形机器人(上海)有限公司, https://www.openloong.net
Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
this version was revised by Lizihan and is applicable to the Wheelloong robot.
Email: lizihan@openloong.net
============ ***doc description @ lizihan/majiachen*** ============
=====================================================*/
#include "manipulation.hpp"

#include <algorithm>
#include <array>
#include <cmath>

namespace Task
{
namespace
{
constexpr std::array<float, 7> kArmMaxVelocity = {0.3f, 0.3f, 0.35f, 0.35f, 0.35f, 0.4f, 0.4f};
constexpr std::array<float, 7> kArmMaxAcceleration = {1.0f, 1.0f, 1.8f, 1.8f, 2.0f, 2.8f, 2.8f};
constexpr std::array<float, 7> kArmMaxJerk = {50.0f, 54.0f, 50.0f, 56.0f, 54.0f, 56.0f, 56.0f};
constexpr std::array<float, 7> kArmTrackingTau = {0.05f, 0.05f, 0.05f, 0.05f, 0.05f, 0.05f, 0.05f};
constexpr float kIkTargetStepLimitScale = 2.0f;
constexpr float kDefaultPlannerPeriod = 0.01f;
}  // namespace

class maniTaskClass::impClass
{
public:
  explicit impClass(periodicTaskClass * omp);
  ~impClass();
  void init(float dt);
  void update();
  void work();
  void dwdate();
  bool loadToolConfig();

private:
  float dt;
  periodicTaskClass & omp;
  std::unique_ptr<ArmBase> arm;
  Data::dataCenterClass & dc = Data::dataCenterClass::instance();
  unordered_map<std::string, array<vec7f, 2>> toolsLocalPos, armBasePos;
  vec7f _curArmJoints[2], _tarArmJoint[2];
  float _curLumbarJoints[2], _tarLumbarJoints[2];
  float _curNeckJoints[2], _tarNeckJoints[2];

  std::array<CspEasyPlanner, 2> neckPlanner = {
    CspEasyPlanner(0.45f, 1.20f, kDefaultPlannerPeriod),
    CspEasyPlanner(0.55f, 1.50f, kDefaultPlannerPeriod)};
  std::array<CspEasyPlanner, 2> lumbarPlanner = {
    CspEasyPlanner(0.25f, 0.45f, kDefaultPlannerPeriod),
    CspEasyPlanner(40.0f, 200.0f, kDefaultPlannerPeriod)};
  std::array<std::array<ArmVelPlanner, 7>, 2> armPlanner = {};
  ArmVelPlanner LumbarVelPlanner = {};

  void resetArmPlannersToCurrent();
  void resetArmPlannerIfModeChanged(int arm_index);
  void resetNeckPlannersToCurrent();
  void resetNeckPlannerIfModeChanged();
  void resetLumbarControllersToCurrent();
  void resetLumbarControllerIfModeChanged();
  void constrainArmTargetStep(int arm_index, vec7f & target) const;
  int lastArmMode[2] = {-1, -1};
  int lastNeckMode = -1;
  int lastLumbarMode = -1;
  int lastUseCoordinate = -1;
  void stopModulesMotion();
};

maniTaskClass::maniTaskClass()
: imp(std::make_unique<impClass>(this)) {}

maniTaskClass::~maniTaskClass() = default;

void maniTaskClass::init(const string & name, float dt, int argc, char * argv[])
{
  taskName = name;
  this->dt = dt;
  imp->init(dt);
}

bool maniTaskClass::step()
{
  imp->update();
  imp->work();
  imp->dwdate();
  return running;
}
bool maniTaskClass::loadToolConfig() {return imp->loadToolConfig();}

maniTaskClass::impClass::impClass(periodicTaskClass * omp)
: omp(*omp)
{
  if (!wheel_utils::common::g_wheel_logger) {
    wheel_utils::common::SpdlogHelper log_helper{};
    log_helper.SetLogPath("motion", "manipulation");
    wheel_utils::common::InitializeWheelLogger(&log_helper);
  }
}
maniTaskClass::impClass::~impClass() = default;

void maniTaskClass::impClass::init(float dt)
{
  this->dt = dt;
  for (int arm_index = 0; arm_index < 2; ++arm_index) {
    for (int joint_index = 0; joint_index < 7; ++joint_index) {
      _tarArmJoint[arm_index][joint_index] = 0.0f;
      armPlanner[arm_index][joint_index].configure(
        kArmMaxVelocity[joint_index], kArmMaxAcceleration[joint_index], kArmMaxJerk[joint_index],
        kArmTrackingTau[joint_index], dt);
    }
  }
  neckPlanner[0].configure(CspEasyPlanner::Config{0.45f, 1.20f, dt});
  neckPlanner[1].configure(CspEasyPlanner::Config{0.55f, 1.50f, dt});
  lumbarPlanner[0].configure(CspEasyPlanner::Config{0.25f, 0.35f, dt});
  lumbarPlanner[1].configure(CspEasyPlanner::Config{40.0f, 200.0f, dt});

  // LumbarVelPlanner.configure(65, 280, 700, 0.05, dt);
  loadToolConfig();
}

void maniTaskClass::impClass::update()
{
  dc.shmManiCtrl.get(&dc.maniCtrl);
  dc.jntSens.getFromShm();
  dc.armCtrl.getFromShm();
  dc.armSens.getFromShm();
  dc.jntCtrl.getFromShm();
  dc.effectorSens.getFromShm();
  // dc.effectorCtrl.getFromShm();
  dc.maniInfo.refCoordinate = dc.maniCtrl.useCoordinate;
  For(7)
  {
    _curArmJoints[0][i] = dc.armSens.j[0][i];
    _curArmJoints[1][i] = dc.armSens.j[1][i];
  }
  For(2)
  {
    _curNeckJoints[i] = static_cast<float>(dc.jntSens.j[i]);
    _curLumbarJoints[i] = static_cast<float>(dc.jntSens.j[i + 2]);
  }
  // 正解计算当前当前位姿态--显示
  for (int i = 0; i < 2; i++) {
    vec7f poseRefToTool = arm->fk(
      armBasePos[dc.maniCtrl.armBasePosDisplay][i],
      toolsLocalPos[dc.maniCtrl.toolLocalPosDisplay][i], _curArmJoints[i], i);
    Eigen::Map<vec7f>(dc.maniInfo.realEffector[i]) = poseRefToTool;
  }
  dc.shmManiInfo.set(&dc.maniInfo);
}

void maniTaskClass::impClass::work()
{
  if (lastUseCoordinate != dc.maniCtrl.useCoordinate) {
    resetArmPlannersToCurrent();
    resetNeckPlannersToCurrent();
    resetLumbarControllersToCurrent();
    lastArmMode[0] = -1;
    lastArmMode[1] = -1;
    lastNeckMode = -1;
    lastLumbarMode = -1;
    lastUseCoordinate = dc.maniCtrl.useCoordinate;
  }
  switch (dc.maniCtrl.useCoordinate) {
    case 0: {
        resetArmPlannersToCurrent();
        stopModulesMotion();
        break;
      }
    case 1: {
        for (int i = 0; i < 2; i++) {
          resetArmPlannerIfModeChanged(i);
          switch (dc.maniCtrl.armMode[i]) {
            case 2: {
                const vec7f ikReference = _tarArmJoint[i];
                ArmBase::IKSolution ikResult = arm->ik(
                  dc.maniCtrl.armCmd[i], armBasePos[dc.maniCtrl.armBasePosUsed][i],
                  toolsLocalPos[dc.maniCtrl.toolLocalPosUsed][i], ikReference, i);
                if (ikResult.ik_success) {
                  constrainArmTargetStep(i, ikResult.q_end);
                  for (int j = 0; j < 7; j++) {
                    _tarArmJoint[i][j] = ikResult.q_end[j];
                  }
                }
                break;
              }
            case 3: {
                vec7f target = dc.maniCtrl.armCmd[i];
                constrainArmTargetStep(i, target);
                for (int j = 0; j < 7; j++) {
                  _tarArmJoint[i][j] = target[j];
                }
                break;
              }
            case 4: {
                break;
              }
            default:
              // WHEEL_LOG_ERROR("未知的armMode: {}", dc.maniCtrl.armMode[i]);
              break;
          }
        }
        switch (dc.maniCtrl.neckMode) {
          case 2:
            // TODO(MJC): 颈部逆解
            break;
          case 3:
            resetNeckPlannerIfModeChanged();
            For(2) {
              _tarNeckJoints[i] = dc.maniCtrl.neckCmd[i];
            }
            break;
          default:
            resetNeckPlannerIfModeChanged();
            break;
        }
        switch (dc.maniCtrl.lumbarMode) {
          case 2:
            // TODO(MJC): 腰部逆解
            break;
          case 3:
            resetLumbarControllerIfModeChanged();
            For(2) {
              _tarLumbarJoints[i] = dc.maniCtrl.lumbarCmd[i];
            }
            break;
          default:
            resetLumbarControllerIfModeChanged();
            break;
        }

        // for (int i = 0; i < 2; i++) {
        //   dc.effectorCtrl.j[i][0] = dc.maniCtrl.effectorCmd[i];
        // }
        switch (dc.maniCtrl.chassisMode) {
          case 6:
            // 4T4D
            dc.chassisCtrl.cmdGear = 6;
            dc.chassisCtrl.cmdXLinear = dc.maniCtrl.chassisCmd[0];
            dc.chassisCtrl.cmdZAngular = dc.maniCtrl.chassisCmd[2];
            break;
          case 8:
            // 横移
            dc.chassisCtrl.cmdGear = 8;
            dc.chassisCtrl.cmdXLinear = dc.maniCtrl.chassisCmd[0];
            dc.chassisCtrl.cmdYLinear = dc.maniCtrl.chassisCmd[1];
            break;
          default:
            break;
        }
      }  //  case 1 END
      break;
    case 2: {
        // TODO(MJC): 半身式坐标系控制
      }  //  case 2 END
      break;
    case 3: {
        // TODO(MJC): 全身式坐标系控制
      }  //  case 3 END
      break;
    case 4: {
      }  //  case 4 END
    default:
      WHEEL_LOG_ERROR("未知的控制坐标系: {}", dc.maniCtrl.useCoordinate);
      break;
  }
}

void maniTaskClass::impClass::dwdate()
{
  if (dc.maniCtrl.useCoordinate != 0) {
    for (int i = 0; i < 2; i++) {
      arm->jointsClip(_tarArmJoint[i], i);
      for (int j = 0; j < 7; j++) {
        dc.armCtrl.j[i][j] =
          armPlanner[i][j].update(_tarArmJoint[i][j], static_cast<float>(dc.armSens.j[i][j]));
      }
    }
    For(2)
    {
      dc.jntCtrl.j[i] = neckPlanner[i].update(
        static_cast<float>(_tarNeckJoints[i]), static_cast<float>(dc.jntSens.j[i]));
    }
    dc.jntCtrl.j[2] = lumbarPlanner[0].update(
      static_cast<float>(_tarLumbarJoints[0]), static_cast<float>(dc.jntSens.j[2]));
    // dc.jntCtrl.j[3] = lumbarPlanner[1].update(
    //   static_cast<float>(_tarLumbarJoints[1]), static_cast<float>(dc.jntSens.j[3]));
    dc.jntCtrl.j[3] = _tarLumbarJoints[1];
    dc.armCtrl.setToShm();
    dc.jntCtrl.setToShm();
    // dc.effectorCtrl.setToShm();
    dc.shmChassisCtrl.set(&dc.chassisCtrl);
    dc.shmManiInfo.set(&dc.maniInfo);
  }
}

void maniTaskClass::impClass::resetLumbarControllersToCurrent()
{
  lumbarPlanner[0].reset(static_cast<float>(dc.jntSens.j[2]));
  lumbarPlanner[1].reset(static_cast<float>(dc.jntSens.j[3]));
  // LumbarVelPlanner.reset(static_cast<float>(dc.jntSens.j[3]));
  _tarLumbarJoints[0] = static_cast<float>(dc.jntSens.j[2]);
  // _tarLumbarJoints[1] = static_cast<float>(dc.jntSens.j[3]);
}

void maniTaskClass::impClass::resetLumbarControllerIfModeChanged()
{
  if (lastLumbarMode == dc.maniCtrl.lumbarMode) {
    return;
  }
  resetLumbarControllersToCurrent();
  lastLumbarMode = dc.maniCtrl.lumbarMode;
}

void maniTaskClass::impClass::resetNeckPlannersToCurrent()
{
  For(2)
  {
    neckPlanner[i].reset(static_cast<float>(dc.jntSens.j[i]));
    _tarNeckJoints[i] = static_cast<float>(dc.jntSens.j[i]);
  }
}

void maniTaskClass::impClass::resetNeckPlannerIfModeChanged()
{
  if (lastNeckMode == dc.maniCtrl.neckMode) {
    return;
  }
  resetNeckPlannersToCurrent();
  lastNeckMode = dc.maniCtrl.neckMode;
}

void maniTaskClass::impClass::constrainArmTargetStep(int arm_index, vec7f & target) const
{
  if (arm_index < 0 || arm_index >= 2) {
    return;
  }

  const float period = (std::isfinite(dt) && dt > 0.0f) ? dt : kDefaultPlannerPeriod;
  for (int joint_index = 0; joint_index < 7; ++joint_index) {
    if (!std::isfinite(target[joint_index])) {
      target[joint_index] = _tarArmJoint[arm_index][joint_index];
      continue;
    }
    const float max_step = kIkTargetStepLimitScale * kArmMaxVelocity[joint_index] * period;
    const float delta = target[joint_index] - _tarArmJoint[arm_index][joint_index];
    target[joint_index] =
      _tarArmJoint[arm_index][joint_index] + std::clamp(delta, -max_step, max_step);
  }
}

void maniTaskClass::impClass::resetArmPlannersToCurrent()
{
  for (int arm_index = 0; arm_index < 2; ++arm_index) {
    for (int joint_index = 0; joint_index < 7; ++joint_index) {
      armPlanner[arm_index][joint_index].reset(_curArmJoints[arm_index][joint_index]);
      _tarArmJoint[arm_index][joint_index] = _curArmJoints[arm_index][joint_index];
    }
  }
}

void maniTaskClass::impClass::resetArmPlannerIfModeChanged(int arm_index)
{
  if (arm_index < 0 || arm_index >= 2) {
    return;
  }
  if (lastArmMode[arm_index] == dc.maniCtrl.armMode[arm_index]) {
    return;
  }
  for (int joint_index = 0; joint_index < 7; ++joint_index) {
    armPlanner[arm_index][joint_index].reset(_curArmJoints[arm_index][joint_index]);
    _tarArmJoint[arm_index][joint_index] = _curArmJoints[arm_index][joint_index];
  }
  lastArmMode[arm_index] = dc.maniCtrl.armMode[arm_index];
}

void maniTaskClass::impClass::stopModulesMotion()
{
  for (int arm_index = 0; arm_index < 2; ++arm_index) {
    for (int joint_index = 0; joint_index < 7; ++joint_index) {
      dc.armCtrl.j[arm_index][joint_index] = dc.armSens.j[arm_index][joint_index];
    }
  }
  dc.chassisCtrl.cmdGear = 6;
  dc.chassisCtrl.cmdXLinear = 0.0f;
  dc.chassisCtrl.cmdYLinear = 0.0f;
  dc.chassisCtrl.cmdZAngular = 0.0f;
  dc.jntCtrl.j[0] = dc.jntSens.j[0];
  dc.jntCtrl.j[1] = dc.jntSens.j[1];
  dc.jntCtrl.j[2] = dc.jntSens.j[2];
  dc.jntCtrl.j[3] = dc.jntSens.j[3];
  resetArmPlannersToCurrent();
  resetNeckPlannersToCurrent();
  resetLumbarControllersToCurrent();
  lastArmMode[0] = -1;
  lastArmMode[1] = -1;
  lastNeckMode = -1;
  lastLumbarMode = -1;
  // dc.effectorCtrl.j[0][0] = dc.effectorSens.j[0][0];
  // dc.effectorCtrl.j[1][0] = dc.effectorSens.j[1][0];
}

bool maniTaskClass::impClass::loadToolConfig()
{
  WheelConfig config("motion_config/motion_config.yaml");
  const auto armName = config.require<std::string>("armName");
  arm = ArmBase::creat(armName);
  if (!arm) {
    WHEEL_LOG_ERROR("Failed to create arm instance!");
    return false;
  }
  auto tool = config.require<wheel_utils::wheel_config::ConfigValue>("toolsLocalPos");
  auto tool_obj = tool.asObject();
  toolsLocalPos.clear();
  for (const auto & [key, value] : tool_obj) {
    std::string tool_key = "toolsLocalPos." + key;
    auto tool_value = config.require<std::vector<std::vector<float>>>(tool_key);
    for (int i = 0; i < 7; i++) {
      toolsLocalPos[key][0][i] = static_cast<float>(tool_value[0][i]);
      toolsLocalPos[key][1][i] = static_cast<float>(tool_value[1][i]);
    }
  }
  const auto refp = config.require<wheel_utils::wheel_config::ConfigValue>("armBasePos");
  auto refp_obj = refp.asObject();
  armBasePos.clear();
  for (const auto & [key, value] : refp_obj) {
    std::string refp_key = "armBasePos." + key;
    auto refp_value = config.require<std::vector<std::vector<float>>>(refp_key);
    for (int i = 0; i < 7; i++) {
      armBasePos[key][0][i] = static_cast<float>(refp_value[0][i]);
      armBasePos[key][1][i] = static_cast<float>(refp_value[1][i]);
    }
  }
  return true;
}
}  // namespace Task
