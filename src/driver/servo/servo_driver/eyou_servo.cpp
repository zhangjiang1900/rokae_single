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

#include "eyou_servo.hpp"

#include <algorithm>

extern "C" {
#include "motors.h"
}

EYouServo::EYouServo(uint8_t node_id, uint8_t index, int32_t min_pos, int32_t max_pos)
{
  node_id_ = node_id;

  index_ = index;

  mov_threshold_ = EYOU_MOV_THRESHOLD;

  limit_min_pos_ = min_pos;

  limit_max_pos_ = max_pos;
}

void EYouServo::BindCANPort()
{

}

void EYouServo::MasterInit()
{

}

bool EYouServo::Init()
{
  if (SetupCSPMode() == false) {
    return false;
  }

  if (EYou_ResetPos_SDO(index_) == false) {
    return false;
  }

  return true;
}

bool EYouServo::Enable()
{
  if (Eyou_Enable_CSP_PDO(index_) == ENABLE_OK) {
    SetEnableStatus();
    return true;
  } else {
    ResetEnableStatus();
    return false;
  }
}

bool EYouServo::Disable()
{
  if (Eyou_Disable_CSP_PDO(index_) == DISABLE_OK) {
    ResetEnableStatus();
    return true;
  } else {
    return false;
  }
}

bool EYouServo::DisableSDO()
{
  if (Eyou_Disable_SDO(index_) == DISABLE_OK) {
    ResetEnableStatus();
    return true;
  } else {
    return false;
  }
}

void EYouServo::ClearFault() {
  // EYou_Clr_Fault_CWord_SDO(index_);
}

bool EYouServo::SetupPPMode() {return false;}

bool EYouServo::SetupCSPMode() {return EYou_CSP_Setup(index_) == true;}

void EYouServo::MovPos(int32_t pos)
{
  pos = std::clamp(pos, limit_min_pos_, limit_max_pos_);

  if (index_ == 0) {
    EYou0_CSP_Mov_PDO(pos);
  } else {
    EYou1_CSP_Mov_PDO(pos);
  }
}

Servo_Status_t EYouServo::GetStatus()
{
  if (index_ == 0) {
    return Analysis_StatusWord(EYou0_StatusWord_Get());
  } else {
    return Analysis_StatusWord(EYou1_StatusWord_Get());
  }
}

float EYouServo::GetRealPosActual()
{
  return static_cast<float>(GetRealPosDec() * 2.0f * PI_F / EYOU_RESOLUTION);
}

int32_t EYouServo::GetRealPosDec()
{
  if (index_ == 0) {
    return EYou0_RealPos_Get();
  }

  return EYou1_RealPos_Get();
}

float EYouServo::GetRealVelActual()
{
  return static_cast<float>(
    GetRealVelDec() * 0.00005439f);  // deg/s = dec * 360 / (EYOU_RESOLUTION)
}

int32_t EYouServo::GetRealVelDec()
{
  if (index_ == 0) {
    return EYou0_RealVel_Get();
  }

  return EYou1_RealVel_Get();
}

float EYouServo::GetRealCurrActual()
{
  return static_cast<float>(
    GetRealCurrDec() * 0.0038f);  // 电机相电流 = 额定电流千分比(0x6078) * 额定电流(3.8A)/1000
}

int32_t EYouServo::GetRealCurrDec()
{
  if (index_ == 0) {
    return EYou0_RealCurr_Get();
  }

  return EYou1_RealCurr_Get();
}

float EYouServo::GetRealTorActual() {return static_cast<float>(GetRealTorDec() * 0.001f);}

int32_t EYouServo::GetRealTorDec()
{
  if (index_ == 0) {
    return EYou0_RealTor_Get();
  }

  return EYou1_RealTor_Get();
}

int16_t EYouServo::GetErrorCode()
{
  if (index_ == 0) {
    return EYou0_ErrCode_Get();
  }

  return EYou1_ErrCode_Get();
}

uint16_t EYouServo::GetStatusWord()
{
  if (index_ == 0) {
    return EYou0_StatusWord_Get();
  }

  return EYou1_StatusWord_Get();
}

int32_t EYouServo::PosShm2Dec(float val)
{
  return static_cast<int32_t>(val * EYOU_RESOLUTION / (2.0f * PI_F));
}

void EYouServo::MasterSendSync()
{
  
}
