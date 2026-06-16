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

constexpr int32_t ZEROERR_MOV_THRESHOLD = 14;
constexpr int32_t ZEROERR_ZERO_POS = 262144;  // ZeroErr零点编码位置
constexpr int32_t ZEROERR_MAX_POS = 349525;   // ZeroErr上限位：262144 + 1456.4 * 60

class ZeroErrServo : public ServoBase
{
public:
  explicit ZeroErrServo(uint8_t node_id);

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
    return static_cast<float>(((pos_dec - limit_min_pos_) * 2.0f * PI_F) / ZEROERR_RESOLUTION);
  }

  inline int32_t GetRealPosDec() override { return ZeroErr_RealPos_Get(); }

  inline float GetRealVelActual() override
  {
    int32_t vel_dec = GetRealVelDec();
    return static_cast<float>(
      vel_dec * 0.000012f);  // rad/s = dec * 360 * 3.1415926f / (524288 * 180.0f)
  }

  inline int32_t GetRealVelDec() override { return ZeroErr_RealVel_Get(); }

  inline float GetRealCurrActual() override
  {
    int32_t curr_dec = GetRealCurrDec();
    return static_cast<float>(
      curr_dec * 0.038f);  // 实际电流(mA) = 0x6078值 * (0x6075值(38000)) / 1000
  }

  inline int32_t GetRealCurrDec() override { return ZeroErr_RealCurr_Get(); }

  inline float GetRealTorActual() override
  {
    int32_t tor_dec = GetRealTorDec();
    return static_cast<float>(tor_dec * 0.1f);
  }

  inline int32_t GetRealTorDec() override { return ZeroErr_RealTor_Get(); }

  inline int16_t GetErrorCode() override { return ZeroErr_ErrCode_Get(); }

  inline uint16_t GetStatusWord() override { return ZeroErr_StatusWord_Get(); }

  inline int32_t PosShm2Dec(float val) override
  {
    return static_cast<int32_t>(val * ZEROERR_RESOLUTION / (2.0f * PI_F) + limit_min_pos_);
  }

  void MasterSendSync();

private:
  uint8_t node_id_;
};