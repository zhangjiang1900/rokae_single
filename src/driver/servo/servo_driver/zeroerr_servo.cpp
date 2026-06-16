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

#include "zeroerr_servo.hpp"

#include <algorithm>

extern "C" {
#include "motors.h"
}

ZeroErrServo::ZeroErrServo(uint8_t node_id)
{
  node_id_ = node_id;
  mov_threshold_ = ZEROERR_MOV_THRESHOLD;
  limit_min_pos_ = ZEROERR_ZERO_POS;
  limit_max_pos_ = ZEROERR_MAX_POS;
}

void ZeroErrServo::MasterInit()
{

}

void ZeroErrServo::BindCANPort()
{

}

bool ZeroErrServo::Init()
{
  if (SetupPPMode() == false) {
    return false;
  }

  if (ZeroErr_ResetPos_SDO() == false) {
    return false;
  }

  return true;
}

bool ZeroErrServo::Enable()
{
  if (ZeroErr_Enable_PDO() == ENABLE_OK) {
    SetEnableStatus();
    return true;
  } else {
    ResetEnableStatus();
    return false;
  }
}

bool ZeroErrServo::Disable()
{
  if (ZeroErr_Disable_PDO() == DISABLE_OK) {
    ResetEnableStatus();
    return true;
  } else {
    return false;
  }
}

bool ZeroErrServo::DisableSDO()
{
  if (ZeroErr_Disable_SDO() == DISABLE_OK) {
    ResetEnableStatus();
    return true;
  } else {
    return false;
  }
}

void ZeroErrServo::ClearFault() {ZeroErr_Clr_Fault_CWord_SDO();}

bool ZeroErrServo::SetupPPMode() {return ZeroErr_PP_Setup() == true;}

bool ZeroErrServo::SetupCSPMode() {return false;}

void ZeroErrServo::MovPos(int32_t pos)
{
  pos = std::clamp(pos, limit_min_pos_, limit_max_pos_);
  ZeroErr_MovPosPlus_PDO(pos);
}

Servo_Status_t ZeroErrServo::GetStatus() {return Analysis_StatusWord(ZeroErr_StatusWord_Get());}

void ZeroErrServo::MasterSendSync()
{
  
}
