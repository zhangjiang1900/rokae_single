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

#ifndef DRIVER__SERVO__MOTORS_H_
#define DRIVER__SERVO__MOTORS_H_
#ifdef __cplusplus
extern "C" {
#endif

#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <sys/time.h>
#include <sys/types.h>
#include <termios.h>
#include <unistd.h>

#include "EYou0_Ctrl.h"
#include "EYou1_Ctrl.h"
#include "Kinco_Ctrl.h"
#include "ZeroErr_Ctrl.h"
#include "canfestival.h"
#include "data.h"
#include "socketCan.h"
#include "timer.h"
#include "timer0.h"
#include "timerscfg.h"

#define SDO_OK 0
#define SDO_ERR_TYPE -1
#define SDO_ERR_SEND -2
#define SDO_ERR_ABORT -3
#define SDO_ERR_TIMEOUT -4

#define MASTER_NODE_ID 0x00
#define ZEROERR_NODE_ID 0x01
#define KINCO_NODE_ID 0x02
#define EYOU0_NODE_ID 0x03
#define EYOU1_NODE_ID 0x04

#define SERVO_WORK_MODE_INDEX 0x6060     // 1 byte (int8_t)
#define VALID_WORK_MODE_INDEX 0x6061     // 1 byte (int8_t)
#define TARGET_POS_INDEX 0x607A          // 4 byte (int32_t)
#define ACTUAL_POS_INDEX 0x6063          // 4 byte (int32_t)
#define ACTUAL_POS_INDEX_ZEROERR 0x6064  // 4 byte (int32_t)
#define PROFILED_VELOCITY_INDEX 0x6081   // 4 byte (int32_t)
#define PROFILED_ACC_INDEX 0x6083        // 4 byte (int32_t)
#define PROFILED_DEC_INDEX 0x6084        // 4 byte (int32_t)
#define TARGET_VELOCITY_INDEX 0x60FF     // 4 byte (int32_t)
#define ACTUAL_VELOCITY_INDEX 0x606C     // 4 byte (int32_t)
#define SERVO_CTRL_WORD_INDEX 0x6040     // 2 byte (unt16_t)
#define SERVO_STATUS_WORD_INDEX 0x6041   // 2 byte (uint16_t)
#define ACTUAL_CURRENT_INDEX 0x6078      // 2 byte (int16_t)
#define STOP_OPTION_INDEX 0x605A         // 2 byte (uint16_t)
#define ERROR_CODE_INDEX 0x603F          // 2 byte (uint16_t)
#define RPDO1_PARAM_INDEX 0x1400         // 2 byte (uint16_t)
#define RPDO2_PARAM_INDEX 0x1401         // 2 byte (uint16_t)
#define RPDO1_MAPPING_INDEX 0x1600       // 2 byte (uint16_t)
#define RPDO2_MAPPING_INDEX 0x1601       // 2 byte (uint16_t)
#define TPDO1_PARAM_INDEX 0x1800         // 2 byte (uint16_t)
#define TPDO2_PARAM_INDEX 0x1801         // 2 byte (uint16_t)
#define TPDO3_PARAM_INDEX 0x1802         // 2 byte (uint16_t)
#define TPDO4_PARAM_INDEX 0x1803         // 2 byte (uint16_t)
#define TPDO1_MAPPING_INDEX 0x1A00       // 2 byte (uint16_t)
#define TPDO2_MAPPING_INDEX 0x1A01       // 2 byte (uint16_t)
#define SYNC_GENERATOR_INDEX 0x1005      // 2 byte (uint16_t)
#define SYNC_PERIOD_INDEX 0x1006         // 2 byte (uint16_t)
#define HEARTBEAT_PERIOD_INDEX 0x1017    // 2 byte (uint16_t)

#define SDO_WRITE_TIMEOUT_MS 200   // 200ms超时，可根据实际调整
#define SDO_READ_TIMEOUT_MS 500    // 500ms超时，可根据实际调整
#define HEARTBEAT_CHK_PERIOD 1000  // 检测心跳包周期为1000ms

#define POSITION_MODE 1
#define CSP_MODE 8
#define KINCO_RESOLUTION 65536
#define KINCO_RPM_TO_DEC_MULT 0.273067
#define KINCO_ACC_DEC_MULT 0.016384
#define KINCO_DEFAULT_PROFILED_VELOCITY 500  // 500 rpm
#define KINCO_DEFAULT_PROFILED_ACC 50        // 200 rpm/s
#define KINCO_DEFAULT_PROFILED_DEC 200       // 200 rpm/s
#define ZEROERR_RESOLUTION 524288
#define ZEROERR_DPS_TO_DEC_MULT 1456.36
#define ZEROERR_ACC_DEC_MULT 1456.36
#define ZEROERR_DEFAULT_PROFILED_VELOCITY 45  // 45 deg/s
#define ZEROERR_DEFAULT_PROFILED_ACC 90       // 60 deg/ss
#define ZEROERR_DEFAULT_PROFILED_DEC 90       // 60 deg/ss
#define EYOU_RESOLUTION 6619136
#define EYOU0_DEFAULT_PROFILED_VELOCITY 120  // 120 deg/s
#define EYOU0_DEFAULT_PROFILED_ACC 60        // 60 deg/s
#define EYOU0_DEFAULT_PROFILED_DEC 60        // 60 deg/s
#define EYOU1_DEFAULT_PROFILED_VELOCITY 120  // 120 deg/s
#define EYOU1_DEFAULT_PROFILED_ACC 60        // 60 deg/s
#define EYOU1_DEFAULT_PROFILED_DEC 60        // 60 deg/s

#define SDO_OK 0            // 成功
#define SDO_ERR_TYPE -1     // 不支持的数据类型
#define SDO_ERR_SEND -2     // 写请求发送失败
#define SDO_ERR_ABORT -3    // 从站返回Abort
#define SDO_ERR_TIMEOUT -4  // 超时未完成

#define ENABLE_FAIL -1
#define DISABLE_FAIL -2
#define ENABLE_OK 0
#define DISABLE_OK 0
#define ENABLE_BUSY 1
#define DISABLE_BUSY 2
#define GET_STATUS_FAILED -1
#define SWITCH_ON_DISABLED_FAILED -2
#define READY_SWITCH_ON_FAILED -3
#define SWITCHED_ON_FAILED -4
#define OPERATION_ENABLED_FAILED -5

#define PERIOD_NS 4000000

#define PI_F 3.1415926f

typedef enum {
  INVALID,
  NOT_READY_TO_SWITCH_ON,
  SWITCH_ON_DISABLED,
  READY_TO_SWITCH_ON,
  SWITCHED_ON,
  OPERATION_ENABLED,
  QUICK_STOP_ACT,
  FAULT_REACTION_ACT,
  FAULT,
} Servo_Status_t;

int SDO_WriteRequest(
  CO_Data * d, uint8_t nodeId, uint16_t index, uint8_t subIndex, void * data, uint8_t dataType);
int SDO_ReadRequest(
  CO_Data * d, uint8_t nodeId, uint16_t index, uint8_t subIndex, void * data, uint8_t dataType);
void Get_Parse_StatusWord(uint8_t servo_type);
Servo_Status_t Get_Curr_Status(uint8_t servo_type);
Servo_Status_t Analysis_StatusWord(uint16_t status_word);
void MasterNode_Init(void);

bool Kinco_CSP_Setup(void);
int Kinco_Enable_PDO(void);
int Kinco_Disable_PDO(void);
int Kinco_Disable_SDO(void);
void Kinco_ClrFlt_PDO(void);
void Kinco_MovPos_PDO(uint32_t pos);
void Kinco_SetVel_PDO(uint32_t vel);
int Kinco_Read_Error_SDO(uint16_t * p_error_code);
int Kinco_Read_ActuclVel_SDO(uint32_t * p_actual_vel);
void Kinco_SetTargetPosPlus_PDO(uint32_t pulse);
void Kinco_SetTargetPosMinus_PDO(uint32_t pulse);
bool Kinco_ResetPos_SDO(void);
void Kinco_Clr_Fault_CWord_SDO(void);
void Kinco_CSP_Mov(int32_t pos, uint32_t pluse);
void Kinco_CSP_Mov_PDO(int32_t pos);

bool ZeroErr_PP_Setup(void);
void ZeroErr_CSP_Setup(void);
void ZeroErr_ClrFlt_PDO(void);
int ZeroErr_Enable_PDO(void);
int ZeroErr_Enable_PDO_Update(void);
int ZeroErr_Disable_PDO(void);
int ZeroErr_Disable_SDO(void);
void ZeroErr_Set_QuickStop_option(uint16_t option);
bool ZeroErr_ResetPos_SDO(void);
void ZeroErr_MovPos_PDO(float degree);
void ZeroErr_MovPosPlus_PDO(int32_t target_pos);
void ZeroErr_SetTargetPosPlus_PDO(uint32_t pulse);
void ZeroErr_SetTargetPosMinus_PDO(uint32_t pulse);
void ZeroErr_SetVel_PDO(uint32_t vel);
void ZeroErr_SetVel_SDO(uint32_t vel);
void ZeroErr_QuickStop_SDO(void);
void ZeroErr_Clr_Fault_CWord_SDO(void);
void ZeroErr_Clr_Zero_CWord_SDO(void);
void ZeroErr_ShutDown_CWord_SDO(void);
void ZeroErr_SwitchOn_CWord_SDO(void);
void ZeroErr_EnOper_CWord_SDO(void);
bool ZeroErr_Wait_Status(Servo_Status_t target_state);
bool ZeroErr_QuickStop_Resume_SDO(void);
int ZeroErr_Read_Error_SDO(uint16_t * p_error_code);
int ZeroErr_Read_ActuclVel_SDO(uint32_t * p_actual_vel);
void ZeroErr_CSP_Mov(int32_t pos, uint32_t pulse);

bool EYou_CSP_Setup(uint8_t index);
void EYou_Setup(uint8_t index, uint8_t mode);
int Eyou_Enable_CSP_PDO(uint8_t index);
int Eyou_Disable_SDO(uint8_t index);
int Eyou_Disable_CSP_PDO(uint8_t index);
void EYou_ClrFlt_PDO(uint8_t index);
void EYou0_MovPos_SDO(float degree);
void EYou0_MovPos_PDO(float degree);
void EYou1_MovPos_PDO(float degree);
bool EYou_ResetPos_SDO(uint8_t index);
void EYou0_SetTargetPosPlus_PDO(uint32_t pulse);
void EYou0_SetTargetPosMinus_PDO(uint32_t pulse);
void EYou0_CSP_Mov(int32_t pos, uint32_t pulse);
void EYou0_CSP_Mov_PDO(int32_t pos);
void EYou1_CSP_Mov(int32_t pos, uint32_t pulse);
void EYou1_CSP_Mov_PDO(int32_t pos);
void EYou_Clr_Fault_CWord_SDO(uint8_t index);
void Master_Send_Sync();
int32_t ZeroErr_RealPos_Get();
int32_t ZeroErr_RealVel_Get();
int16_t ZeroErr_RealCurr_Get();
int16_t ZeroErr_RealTor_Get();
int16_t ZeroErr_ErrCode_Get();
uint16_t ZeroErr_StatusWord_Get();

int32_t Kinco_RealPos_Get();
int32_t Kinco_RealVel_Get();
int16_t Kinco_RealCurr_Get();
int16_t Kinco_RealTor_Get();
int16_t Kinco_ErrCode_Get();
uint16_t Kinco_StatusWord_Get();

int32_t EYou0_RealPos_Get();
int32_t EYou0_RealVel_Get();
int16_t EYou0_RealCurr_Get();
int16_t EYou0_RealTor_Get();
int16_t EYou0_ErrCode_Get();
uint16_t EYou0_StatusWord_Get();

int32_t EYou1_RealPos_Get();
int32_t EYou1_RealVel_Get();
int16_t EYou1_RealCurr_Get();
int16_t EYou1_RealTor_Get();
int16_t EYou1_ErrCode_Get();
uint16_t EYou1_StatusWord_Get();

void heart_beat_error(CO_Data * d, UNS8 nodeId);
void register_heartbeat_error(void);

#ifdef __cplusplus
}
#endif

#endif  // DRIVER__SERVO__MOTORS_H_
