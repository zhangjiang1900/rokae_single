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

#pragma once

#include "servo_base.hpp"

constexpr int32_t KINCO_MOV_THRESHOLD = 14;
constexpr int32_t KINCO_ZERO_POS = 0;
constexpr int32_t KINCO_MAX_POS = 7017242;

class KincoServo : public ServoBase
{
public:
  explicit KincoServo(uint8_t node_id);

  void BindCANPort() override;
  
  void MasterInit() override;
  
  bool Init() override;
  
  bool Enable() override;
  
  bool Disable() override;
  
  bool DisableSDO() override;
  
  void ClearFault() override;
  
  bool SetupPPMode() override;
  
  bool SetupCSPMode() override;
  
  void MovPos(int32_t pos) override;
  
  Servo_Status_t GetStatus() override;

  inline float GetRealPosActual() override
  {
    int32_t pos_dec = GetRealPosDec();
    return static_cast<float>(((pos_dec - limit_min_pos_) * 5.0f) / KINCO_RESOLUTION);
  }

  inline int32_t GetRealPosDec() override { return Kinco_RealPos_Get(); }

  inline float GetRealVelActual() override
  {
    int32_t vel_dec = GetRealVelDec();
    return static_cast<float>(vel_dec * 0.00005588f);  // rpm = dec * 1875/(512 * 65536)
  }

  inline int32_t GetRealVelDec() override { return Kinco_RealVel_Get(); }

  inline float GetRealCurrActual() override
  {
    int32_t curr_dec = GetRealCurrDec();
    return static_cast<float>(curr_dec * 0.0345f);  // 1Arms = 2048/(100/1.414) dec
  }

  inline int32_t GetRealCurrDec() override { return Kinco_RealCurr_Get(); }

  inline float GetRealTorActual() override
  {
    int32_t tor_dec = GetRealPosDec();
    return static_cast<float>(tor_dec * 0.1f);
  }

  inline int32_t GetRealTorDec() override { return Kinco_RealTor_Get(); }

  inline int16_t GetErrorCode() override { return Kinco_ErrCode_Get(); }

  inline uint16_t GetStatusWord() override { return Kinco_StatusWord_Get(); }

  inline int32_t PosShm2Dec(float val)
  {
    return static_cast<int32_t>(val * KINCO_RESOLUTION / 5 + KINCO_ZERO_POS);
  }

 void MasterSendSync();

private : 
  uint8_t node_id_;
};