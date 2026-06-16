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
#include "jaka_vfa.hpp"

JakaVFA::JakaVFA() {}
JakaVFA::~JakaVFA() {}
bool JakaVFA::init()
{
  // 补充实际初始化逻辑（如加载DH参数、校验模型）
  vfa7_set_mount_enabled(false);
  return true;  // 临时返回true，避免空指针
}

mat4f JakaVFA::fk(const vec7f & q, bool index)
{
  Vector7d q_d = q.template cast<double>();
  mat4d T_d = vfa7_fk_tool(q_d, index);
  return T_d.template cast<float>();
}

ArmBase::IKSolution JakaVFA::ik(const mat4f & T, float phi, const vec7f & q, bool index)
{
  (void)phi;
  mat4d T_d = T.template cast<double>();
  Vector7d q_d = q.template cast<double>();
  VFA7IKSolution res = vfa7_ik_tool(T_d, q_d, index);
  IKSolution result;
  result.q_end = res.q_end.template cast<float>();
  for (const auto & q7d : res.q_all) {
    result.q_all.push_back(q7d.template cast<float>());
  }
  result.ik_success = res.ik_success;
  result.err_msg = res.err_msg;
  return result;
}

float JakaVFA::getArmAngle(const vec7f & q, bool index)
{
  (void)index;
  Vector7d q_d = q.template cast<double>();
  double angle = vfa7_compute_arm_angle_from_q(q_d);
  return static_cast<float>(angle);
}

// void JakaVFA::setJointsLimits()
// {
//   this->limits.l[0] = vec7f(
//     -6.28318531, -1.83259571, -6.28318531,
//     -2.35619449, -6.28318531, -1.04719755, -1.57079633);                          // 左臂最小值
//   this->limits.l[1] = vec7f(
//     6.28318531, 1.83259571, 6.28318531,
//     0.52359878, 6.28318531, 1.04719755, 1.57079633);                              // 左臂最大值
//   this->limits.r[0] = vec7f(
//     -6.28318531, -1.83259571, -6.28318531,
//     -2.35619449, -6.28318531, -1.04719755, -1.57079633);                          // 左臂最小值
//   this->limits.r[1] = vec7f(
//     6.28318531, 1.83259571, 6.28318531,
//     0.52359878, 6.28318531, 1.04719755, 1.57079633);                              // 左臂最大值
// }
void JakaVFA::setJointsLimits()
{
  this->limits.l[0] = vec7f(-6.2, -1.5, -6.2, -2.33, -6.2, -1.02, -1.55);  // 左臂最小值
  this->limits.l[1] = vec7f(6.2, 1.5, 6.2, 0.50, 6.2, 1.02, 1.55);         // 左臂最大值
  this->limits.r[0] = vec7f(-6.2, -1.5, -6.2, -2.33, -6.2, -1.02, -1.55);  // 左臂最小值
  this->limits.r[1] = vec7f(6.2, 1.5, 6.2, 0.50, 6.2, 1.02, 1.55);         // 左臂最大值
}

void JakaVFA::jointsClip(vec7f & j, bool index)
{
  ArmBase::jointsClip(j, index);
  Vector7d q = j.template cast<double>();
  vfa7_clamp_dynamic_wrist_limits(q, get_vfa7_geom());
  j = q.template cast<float>();
}
