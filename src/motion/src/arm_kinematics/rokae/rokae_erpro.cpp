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
#include "rokae_erpro.hpp"

RokaeErpro::RokaeErpro() {}
RokaeErpro::~RokaeErpro() {}
bool RokaeErpro::init()
{
  // 补充实际初始化逻辑（如加载DH参数、校验模型）
  return true;  // 临时返回true，避免空指针
}

mat4f RokaeErpro::fk(const vec7f & q, bool index)
{
  (void)q;
  (void)index;
  mat4f mat = mat4f::Identity();
  return mat;
}

ArmBase::IKSolution RokaeErpro::ik(const mat4f & T, float phi, const vec7f & q, bool index)
{
  IKSolution res;
  res.q_end = {0, 0, 0, 0, 0, 0, 0};
  res.q_all = {{0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0}, {0, 0, 0, 0, 0, 0, 0}};
  res.ik_success = 1;
  res.err_msg = "success";
  return res;
}

float RokaeErpro::getArmAngle(const vec7f & q, bool index)
{
  (void)q;
  (void)index;
  return 1.0;
}
void RokaeErpro::setJointsLimits()
{
  this->limits.l[0] = vec7f(
    -6.28318531, -1.83259571, -6.28318531, -2.35619449, -6.28318531, -1.04719755,
    -1.57079633);  // 左臂最小值
  this->limits.l[1] = vec7f(
    6.28318531, 1.83259571, 6.28318531, 0.52359878, 6.28318531, 1.04719755,
    1.57079633);  // 左臂最大值
  this->limits.r[0] = vec7f(
    -6.28318531, -1.83259571, -6.28318531, -2.35619449, -6.28318531, -1.04719755,
    -1.57079633);  // 左臂最小值
  this->limits.r[1] = vec7f(
    6.28318531, 1.83259571, 6.28318531, 0.52359878, 6.28318531, 1.04719755,
    1.57079633);  // 左臂最大值
}
