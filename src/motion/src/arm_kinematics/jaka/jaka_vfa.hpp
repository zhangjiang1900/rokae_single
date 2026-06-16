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
#pragma once

#include "arm_kinematics/arm_base.hpp"
#include "vfa7_kinematic_solver.hpp"

class JakaVFA final : public ArmBase
{
public:
  JakaVFA();
  ~JakaVFA();

  bool init() override;
  mat4f fk(const vec7f & q, bool index) override;
  ArmBase::IKSolution ik(const mat4f & T, float phi, const vec7f & q, bool index) override;
  float getArmAngle(const vec7f & q, bool index) override;
  void setJointsLimits() override;
  void jointsClip(vec7f & j, bool index) override;
};
