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

constexpr int32_t E0_MIN_POS = -1654784;     // -90deg -6619136/360*90
constexpr int32_t E0_MAX_POS = 1654784;      // 90deg 6619136/360*90
constexpr int32_t E1_MIN_POS = -533208;      // -29deg 6619136/360*(-29)
constexpr int32_t E1_MAX_POS = 349343;       // 19deg 6619136/360*(19)
constexpr int32_t EYOU_MOV_THRESHOLD = 183;  // 0.01deg => 183.865(dec)

class EYouServo : public ServoBase
{
public:
  EYouServo(uint8_t node_id, uint8_t index, int32_t min_pos, int32_t max_pos);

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

  float GetRealPosActual() override;

  int32_t GetRealPosDec() override;

  float GetRealVelActual() override;

  int32_t GetRealVelDec() override;

  float GetRealCurrActual() override;

  int32_t GetRealCurrDec() override;

  float GetRealTorActual() override;

  int32_t GetRealTorDec() override;

  int16_t GetErrorCode() override;

  uint16_t GetStatusWord() override;

  int32_t PosShm2Dec(float val) override;

  void MasterSendSync();

private : 
  uint8_t index_;
};