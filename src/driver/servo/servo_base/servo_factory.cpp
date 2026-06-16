/*
Copyright 2025 国家地方共建人形机器人创新中心/人形机器人（上海）有限公司, https://www.openloong.net
Unless required by applicable law or agreed to in writing, software
distributed under the License is distributed on an "AS IS" BASIS,
WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
See the License for the specific language governing permissions and
limitations under the License.
this version was revised by Lizihan and is applicable to the Wheelloong robot.
Email: lizihan@openloong.net
============ ***doc description @ lizihan*** ============
=====================================================*/

#include "servo_factory.hpp"

#include "eyou_servo.hpp"
#include "kinco_servo.hpp"
#include "zeroerr_servo.hpp"
#include "leadshine_servo.hpp"


std::vector<std::shared_ptr<ServoBase>> ServoFactory::CreateServos()
{
#ifdef WHEELLOONG
  std::vector<std::shared_ptr<ServoBase>> servos;
  servos.push_back(std::make_shared<EYouServo>(EYOU1_NODE_ID, 1, E1_MIN_POS, E1_MAX_POS));

  servos.push_back(std::make_shared<EYouServo>(EYOU0_NODE_ID, 0, E0_MIN_POS, E0_MAX_POS));

  servos.push_back(std::make_shared<ZeroErrServo>(ZEROERR_NODE_ID));

  servos.push_back(std::make_shared<KincoServo>(KINCO_NODE_ID));
  return servos;
#endif
#ifdef BULTER
  std::vector<std::shared_ptr<ServoBase>> servos;
  servos.push_back(std::make_shared<LeadshineServo>(0, LS_HP_MIN_POS, LS_HP_MAX_POS));
  servos.push_back(std::make_shared<LeadshineServo>(1, LS_HR_MIN_POS, LS_HR_MAX_POS));
  servos.push_back(std::make_shared<LeadshineServo>(2, LS_WP_MIN_POS, LS_WP_MAX_POS));
  servos.push_back(std::make_shared<LeadshineServo>(3, LS_WL_MIN_POS, LS_WL_MAX_POS));
  return servos;
#endif
}

