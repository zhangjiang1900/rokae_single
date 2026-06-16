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

#include "leadshine_servo.hpp"

#include <algorithm>

extern "C" {
#include "leadshine_drv.h"
#include "motors.h"
}

LeadshineServo::LeadshineServo(uint8_t index, int32_t min_pos, int32_t max_pos) {
  index_ = index;
  mov_threshold_ = LS_MOV_ROTATE_THRESHOLD;
  limit_min_pos_ = min_pos;
  limit_max_pos_ = max_pos;
}

void LeadshineServo::BindCANPort() { Leadshine_bind_port(); }

void LeadshineServo::MasterInit() { Leadshine_master_init(index_); }

bool LeadshineServo::Init() {
  if(index_ == 3)
  {
    if (SetupPPMode() == false) {
      return false;
    }

    if (Leadshine_ResetPos_SDO(index_) == false) {
      return false;
    }
  }
  else
  {
    if (SetupCSPMode() == false) {
      return false;
    }

    if (Leadshine_ResetPos_SDO(index_) == false) {
      return false;
    }
  }
  return true;
}

bool LeadshineServo::Enable() {
  if (Leadshine_Enable_PDO(index_) == ENABLE_OK) {
    SetEnableStatus();
    return true;
  } else {
    ResetEnableStatus();
    return false;
  }
}

bool LeadshineServo::Disable() {
  if (Leadshine_Disable_PDO(index_) == DISABLE_OK) {
    ResetEnableStatus();
    return true;
  } else {
    return false;
  }
}

bool LeadshineServo::DisableSDO() {
  if (Leadshine_Disable_SDO(index_) == DISABLE_OK) {
    ResetEnableStatus();
    return true;
  } else {
    return false;
  }
}

void LeadshineServo::ClearFault() { Leadshine_Clr_Fault_CWord_SDO(index_); }

bool LeadshineServo::SetupPPMode() 
{ 
    if(Leadshine_set_work_mode(index_) ==  false)
    {
        return false;
    }

    if(Leadshine_Setup(index_) == false)
    {
        return false;
    }

    if(Leadshine_PP_Set_Vel(index_, LEADSHINE_WL_DEFAULT_VEL * LEADSHINE_WL_RESOLUTION) == false)
    {
        return false;
    }

    if (Leadshine_PP_Set_Acc(index_, LEADSHINE_WL_DEFAULT_ACC * LEADSHINE_WL_RESOLUTION) == false) 
    {
      return false;
    }
    return true; 
}

bool LeadshineServo::SetupCSPMode() 
{
    if (Leadshine_set_work_mode(index_) == false) {
        return false;
    }
    if (Leadshine_Setup(index_) == false) {
        return false;
    }
    return true;
}

void LeadshineServo::MovPos(int32_t pos) {
  //   pos = std::clamp(pos, limit_min_pos_, limit_max_pos_);

  if (index_ == 0) {
    Leadshine_HP_CSP_Mov_PDO(pos);
  } else if (index_ == 1) {
    Leadshine_HR_CSP_Mov_PDO(pos);
  } else if (index_ == 2) {
    Leadshine_WP_CSP_Mov_PDO(pos);
  } else if (index_ == 3) {
    Leadshine_WL_PP_Mov_PDO(pos);
  }
}

Servo_Status_t LeadshineServo::GetStatus() { return Leadshine_get_status(index_); }

float LeadshineServo::GetRealPosActual() {
  if (index_ == 0 || index_ == 1 || index_ == 2) {
    return static_cast<float>(GetRealPosDec() * 2.0f * PI_F / LEADSHINE_HP_RESOLUTION);
  }
  else 
  {
    return static_cast<float>(GetRealPosDec() * LS_WL_DISTANCE_PER_CIR / LEADSHINE_WL_RESOLUTION);
  }
}

int32_t LeadshineServo::GetRealPosDec() { return Leadshine_get_realpos_dec(index_); }

float LeadshineServo::GetRealVelActual() {
  if (index_ == 0 || index_ == 1 || index_ == 2) {
    return static_cast<float>(GetRealVelDec() * 2.0f * PI_F / LEADSHINE_HP_RESOLUTION);
  }
  else
  {
    return static_cast<float>(GetRealVelDec() * 60 / LEADSHINE_WL_RESOLUTION); // rpm
  }
}

int32_t LeadshineServo::GetRealVelDec() { return Leadshine_get_realvel_dec(index_); }

float LeadshineServo::GetRealCurrActual() { return 0.0f; }

int32_t LeadshineServo::GetRealCurrDec() { return 0; }

float LeadshineServo::GetRealTorActual() { return static_cast<float>(GetRealTorDec() * 0.001f); }

int32_t LeadshineServo::GetRealTorDec() { return Leadshine_get_realtor_dec(index_); }

int16_t LeadshineServo::GetErrorCode() { return Leadshine_get_errorcode(index_); }

uint16_t LeadshineServo::GetStatusWord() { return Leadshine_get_statusword(index_); }

int32_t LeadshineServo::PosShm2Dec(float val) {
  if (index_ == 0 || index_ == 1 || index_ == 2) {
    return static_cast<int32_t>(val * LEADSHINE_HP_RESOLUTION / (2.0f * PI_F));
  }
  else 
  {
    return static_cast<int32_t>(val * LEADSHINE_WL_RESOLUTION/ LS_WL_DISTANCE_PER_CIR);
  }
}

void LeadshineServo::MasterSendSync() { Leadshine_send_sync(); }