/*
Copyright 2026 国家地方共建人形机器人创新中心/人形机器人(上海)有限公司, https://www.openloong.net
Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
this version was revised by Lizihan and is applicable to the Wheelloong robot.
Email: lizihan@openloong.net
============ ***doc description @ lizihan/majiachen*** ============
=====================================================*/

#include "arm_base.hpp"

#include <algorithm>
#include <cctype>
#include <memory>

#include "jaka/jaka_vfa.hpp"
#include "rokae/rokae_erpro.hpp"

namespace
{

std::string NormalizeArmName(std::string arm_name)
{
  std::transform(
    arm_name.begin(), arm_name.end(), arm_name.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
  return arm_name;
}

}  // namespace

std::unique_ptr<ArmBase> ArmBase::creat(const std::string & arm_name)
{
  const std::string normalized_name = NormalizeArmName(arm_name);

  if (normalized_name == "jaka_vfa") {
    auto arm = std::make_unique<JakaVFA>();
    if (!arm->init()) {
      return nullptr;
    }
    arm->setJointsLimits();
    return arm;
  }
  if (normalized_name == "rokae_erpro") {
    auto arm = std::make_unique<RokaeErpro>();
    if (!arm->init()) {
      return nullptr;
    }
    arm->setJointsLimits();
    return arm;
  }
  return nullptr;
}

mat4f ArmBase::getRefToTool(
  const mat4f & tfRef2Shoulder, const mat4f & tfShoulder2Flange, const mat4f & tfFlange2Tool)
{
  // std::cout << "=======tfRef2Shoulder: \n" << tfRef2Shoulder << std::endl;
  // std::cout << "=======tfShoulder2Flange: \n" << tfShoulder2Flange << std::endl;
  // std::cout << "=======tfFlange2Tool: \n" << tfFlange2Tool << std::endl;
  return tfRef2Shoulder * tfShoulder2Flange * tfFlange2Tool;
}

vec7f ArmBase::getRefToTool(
  const vec7f & poseRef2Shoulder, const vec7f & poseShoulder2Flange, const vec7f & poseFlange2Tool)
{
  mat4f tfRef2Shoulder = Ei::quat2mat(poseRef2Shoulder);
  mat4f tfShoulder2Flange = Ei::quat2mat(poseShoulder2Flange);
  mat4f tfFlange2Tool = Ei::quat2mat(poseFlange2Tool);
  mat4f tfRef2Tool = getRefToTool(tfRef2Shoulder, tfShoulder2Flange, tfFlange2Tool);
  vec7f RefToTool = Ei::mat2quat(tfRef2Tool);
  return RefToTool;
}

vec7f ArmBase::getRefToTool(
  const vec7f & poseRef2Shoulder, const mat4f & tfShoulder2Flange, const vec7f & poseFlange2Tool)
{
  mat4f tfRef2Shoulder = Ei::quat2mat(poseRef2Shoulder);
  mat4f tfFlange2Tool = Ei::quat2mat(poseFlange2Tool);
  mat4f tfRef2Tool = getRefToTool(tfRef2Shoulder, tfShoulder2Flange, tfFlange2Tool);
  vec7f RefToTool = Ei::mat2quat(tfRef2Tool);
  return RefToTool;
}

mat4f ArmBase::getShoulderToFlange(
  const mat4f & tfRef2Tool, const mat4f & tfRef2Shoulder, const mat4f & tfFlange2Tool)
{
  return tfRef2Shoulder.inverse() * tfRef2Tool * tfFlange2Tool.inverse();
}

mat4f ArmBase::getShoulderToFlange(
  const vec7f & poseRef2Tool, const vec7f & poseRef2Shoulder, const vec7f & poseFlange2Tool)
{
  mat4f tfRef2ToTool = Ei::quat2mat(poseRef2Tool);
  mat4f tfRef2Shoulder = Ei::quat2mat(poseRef2Shoulder);
  mat4f tfFlange2Tool = Ei::quat2mat(poseFlange2Tool);
  return getShoulderToFlange(tfRef2ToTool, tfRef2Shoulder, tfFlange2Tool);
}

mat4f ArmBase::getShoulderToFlange(
  const vec7f & poseRef2Tool, const mat4f & tfRef2Shoulder, const mat4f & tfFlange2Tool)
{
  mat4f tfRef2ToTool = Ei::quat2mat(poseRef2Tool);
  return getShoulderToFlange(tfRef2ToTool, tfRef2Shoulder, tfFlange2Tool);
}

ArmBase::IKSolution ArmBase::ik(
  const vec7f & poseRef2Tool, const vec7f & poseRef2Shoulder, const vec7f & poseFlange2Tool,
  const vec7f & j, bool index)
{
  mat4f tfShoulder2Flange = getShoulderToFlange(poseRef2Tool, poseRef2Shoulder, poseFlange2Tool);
  // std::cout << "=======tfShoulder2Flange: \n" << tfShoulder2Flange << std::endl;
  float armAngle = this->getArmAngle(j, index);
  IKSolution result = this->ik(tfShoulder2Flange, armAngle, j, index);
  // std::cout << "=======res.ik_success: " << result.ik_success << std::endl;
  return result;
}

vec7f ArmBase::fk(
  const vec7f & poseRef2Shoulder, const vec7f & poseFlange2Tool, const vec7f & j, bool index)
{
  mat4f tfShoulder2Flange = this->fk(j, index);
  return getRefToTool(poseRef2Shoulder, tfShoulder2Flange, poseFlange2Tool);
}

void ArmBase::jointsClip(vec7f & j, bool index)
{
  if (
    limits.l[0].isZero() && limits.l[1].isZero() && limits.r[0].isZero() && limits.r[1].isZero())
  {
    // WHEEL_LOG_ERROR("关节限位未设置！子类必须重写 setJointsLimits 并赋值非0限位");
    throw std::runtime_error("关节限位未设置！子类必须重写 setJointsLimits 并赋值非0限位");
  }
  if (index == 0) {
    // 左手臂：用 l[0] min, l[1] max
    for (int i = 0; i < 7; ++i) {
      j[i] = std::clamp(j[i], this->limits.l[0][i], this->limits.l[1][i]);
    }
  } else {
    // 右手臂：用 r[0] min, r[1] max
    for (int i = 0; i < 7; ++i) {
      j[i] = std::clamp(j[i], this->limits.r[0][i], this->limits.r[1][i]);
    }
  }
}
