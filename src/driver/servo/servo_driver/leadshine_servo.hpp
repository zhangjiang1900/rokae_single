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

constexpr int32_t LS_HP_MIN_POS = -1398101;  // -30deg -16777216/360*30
constexpr int32_t LS_HP_MAX_POS = 932067;    // 20deg 16777216/360*20
constexpr int32_t LS_HR_MIN_POS = -4194304;  // -90deg -16777216/360*90
constexpr int32_t LS_HR_MAX_POS = 4194304;   // 90deg 16777216/360*90
constexpr int32_t LS_WP_MIN_POS = 0;         // 0deg
constexpr int32_t LS_WP_MAX_POS = 2796203;   // 60deg 16777216/360*60
constexpr int32_t LS_MOV_ROTATE_THRESHOLD = 466;  // 0.01deg => 466(dec)
constexpr int32_t LS_WL_MIN_POS = 0;              // 0mm
constexpr int32_t LS_WL_MAX_POS = 600000;        // 300mm (300/5) * 10000
constexpr int32_t LS_MOV_LIFT_THRESHOLD = 200;  // 0.1mm => (按照转动1圈移动5mm,1圈计数10000)
constexpr float LS_WL_DISTANCE_PER_CIR = 1.0f;   // 转动一圈移动1.0mm

class LeadshineServo : public ServoBase {
 public:
  LeadshineServo(uint8_t index, int32_t min_pos, int32_t max_pos);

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

 private:
  uint8_t index_;
};