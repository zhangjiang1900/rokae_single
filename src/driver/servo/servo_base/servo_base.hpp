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

#include <stdint.h>

extern "C" {
#include "servo_driver/motors.h"
}

enum class ServoMode { PP = 1, CSP = 8 };

class ServoBase
{
public:
  virtual ~ServoBase() {}
  virtual void BindCANPort() = 0;
  virtual void MasterInit() = 0;
  virtual bool Init() = 0;
  virtual bool Enable() = 0;
  virtual bool Disable() = 0;
  virtual bool DisableSDO() = 0;
  virtual void ClearFault() = 0;
  virtual bool SetupPPMode() = 0;
  virtual bool SetupCSPMode() = 0;
  virtual void MovPos(int32_t pos) = 0;
  virtual Servo_Status_t GetStatus() = 0;
  virtual float GetRealPosActual() = 0;
  virtual int32_t GetRealPosDec() = 0;
  virtual float GetRealVelActual() = 0;
  virtual int32_t GetRealVelDec() = 0;
  virtual float GetRealCurrActual() = 0;
  virtual int32_t GetRealCurrDec() = 0;
  virtual float GetRealTorActual() = 0;
  virtual int32_t GetRealTorDec() = 0;
  virtual int16_t GetErrorCode() = 0;
  virtual uint16_t GetStatusWord() = 0;
  virtual int32_t PosShm2Dec(float val) = 0;
  virtual void MasterSendSync() = 0;

public : 
  inline int32_t GetMovThresholdDec() const {
    return mov_threshold_;
  }

  inline int32_t GetLimitMinPosDec() const {return limit_min_pos_;}

  inline int32_t GetLimitMaxPosDec() const {return limit_max_pos_;}

  inline void SetCtrlEnable() {ctrl_enable = 1;}

  inline void ResetCtrlEnable() {ctrl_enable = 0;}

  inline int16_t GetCtrlEnable() const {return ctrl_enable;}

  inline void SetEnableStatus() {enable_status = 1;}

  inline void ResetEnableStatus() {enable_status = 0;}

  inline int16_t GetEnableStatus() const {return enable_status;}

protected:
  uint8_t node_id_;
  int32_t mov_threshold_;
  int32_t limit_min_pos_;
  int32_t limit_max_pos_;
  uint16_t ctrl_enable = 0;
  uint16_t enable_status = 0;
};
