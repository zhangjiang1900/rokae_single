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

#include "kinco_servo.hpp"

#include <algorithm>

extern "C" {
#include "motors.h"
}

KincoServo::KincoServo(uint8_t node_id)
{
  node_id_ = node_id;
  mov_threshold_ = KINCO_MOV_THRESHOLD;
  limit_min_pos_ = KINCO_ZERO_POS;
  limit_max_pos_ = KINCO_MAX_POS;
}

void KincoServo::BindCANPort()
{

}

void KincoServo::MasterInit()
{

}

bool KincoServo::Init()
{
  if (SetupCSPMode() == false) {
    return false;
  }

  if (Kinco_ResetPos_SDO() == false) {
    return false;
  }

  return true;
}

bool KincoServo::Enable()
{
  if (Kinco_Enable_PDO() == ENABLE_OK) {
    SetEnableStatus();
    return true;
  } else {
    ResetEnableStatus();
    return false;
  }
}

bool KincoServo::DisableSDO()
{
  if (Kinco_Disable_SDO() == DISABLE_OK) {
    ResetEnableStatus();
    return true;
  } else {
    return false;
  }
}

bool KincoServo::Disable()
{
  if (Kinco_Disable_PDO() == DISABLE_OK) {
    ResetEnableStatus();
    return true;
  } else {
    return false;
  }
}

void KincoServo::ClearFault() {Kinco_Clr_Fault_CWord_SDO();}

bool KincoServo::SetupPPMode() {return false;}

bool KincoServo::SetupCSPMode() {return Kinco_CSP_Setup() == true;}

void KincoServo::MovPos(int32_t pos)
{
  pos = std::clamp(pos, limit_min_pos_, limit_max_pos_);
  int32_t delta_dec = abs(pos - Kinco_RealPos_Get());
  if (delta_dec >= mov_threshold_) {
    Kinco_CSP_Mov_PDO(pos);
  }
}

Servo_Status_t KincoServo::GetStatus() {return Analysis_StatusWord(Kinco_StatusWord_Get());}

void KincoServo::MasterSendSync()
{
  
}
