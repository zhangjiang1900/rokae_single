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

#ifndef LEADSHINE_DRV_H_
#define LEADSHINE_DRV_H_
#ifdef __cplusplus
extern "C" {
#endif

#include "motors.h"
#include "Leadshine_HP_Ctrl.h"
#include "Leadshine_HR_Ctrl.h"
#include "Leadshine_WP_Ctrl.h"
#include "Leadshine_WL_Ctrl.h"

#define LS_HP_NODE_ID   1
#define LS_HR_NODE_ID   3
#define LS_WP_NODE_ID   2
#define LS_WL_NODE_ID   4
#define CSP_SYNC_PERIOD 4000 // 单位:us
#define LEADSHINE_HP_RESOLUTION 16777216
#define LEADSHINE_HR_RESOLUTION 16777216
#define LEADSHINE_WP_RESOLUTION 16777216
#define LEADSHINE_WL_RESOLUTION 10000
#define LEADSHINE_WL_DEFAULT_VEL 2000
#define LEADSHINE_WL_DEFAULT_ACC 8000
#define ENABLE_ATTEMPT_NUM  10
#define DISABLE_ATTEMPT_NUM 10

extern UNS16 ls_hp_ctrl_word;  /* Mapped at index 0x2000, subindex 0x00*/
extern UNS32 ls_hp_target_pos; /* Mapped at index 0x2001, subindex 0x00*/
extern UNS32 ls_hp_target_val; /* Mapped at index 0x2002, subindex 0x00*/
extern UNS16 ls_hp_ctrl_mode;  /* Mapped at index 0x2003, subindex 0x00*/

extern UNS16 ls_hp_error_code;                /* Mapped at index 0x603F, subindex 0x00 */
extern UNS16 ls_hp_status_word;               /* Mapped at index 0x6041, subindex 0x00 */
extern INTEGER32 ls_hp_position_actual_value; /* Mapped at index 0x6064, subindex 0x00 */
extern INTEGER16 ls_hp_torque_actual_value;   /* Mapped at index 0x6077, subindex 0x00 */
extern INTEGER16 ls_hp_current_actual_value;  /* Mapped at index 0x6078, subindex 0x00 */
extern INTEGER32 ls_hp_velocity_actual_value; /* Mapped at index 0x606C, subindex 0x00 */

typedef struct servo_ctrl_info {
    char * name;
    uint8_t node_id;
    bool lock;
    CO_Data* p_od;
    uint16_t* p_ctrl_word;
    uint32_t* p_target_pos;
    uint16_t* p_ctrl_mode;
    uint16_t* p_error_code;
    uint16_t* p_status_word;
    int32_t* p_pos_actual_val;
    int16_t* p_torque_actual_val;
    int16_t* p_current_actual_val;
    int32_t* p_vel_actual_val; 
} servo_ctrl_info_t; 

bool set_work_node(CO_Data* d, uint8_t mode, uint8_t node_id);
bool set_heartbeat_period(CO_Data* d, uint8_t node_id);
bool set_sync_id(CO_Data* d, uint8_t node_id);
bool set_sync_period(CO_Data* d, uint8_t node_id);
bool set_rpdo1_cfg(CO_Data* d, uint8_t node_id);
bool set_tpdo1_cfg(CO_Data* d, uint8_t node_id);
bool set_tpdo2_cfg(CO_Data* d, uint8_t node_id);
bool set_tpdo3_cfg(CO_Data* d, uint8_t node_id);
bool set_tpdo4_cfg(CO_Data* d, uint8_t node_id);
void send_sync_msg(CO_Data* d);

void Leadshine_send_sync(void);

void Leadshine_bind_port(void);

bool Leadshine_set_work_mode(uint8_t index);

void Leadshine_master_init(uint8_t index);

bool Leadshine_Setup(uint8_t index);

bool Leadshine_PP_Set_Vel(uint8_t index, uint32_t vel_dec);

bool Leadshine_PP_Set_Acc(uint8_t index, uint32_t acc_dec);

int Leadshine_Enable_CSP_PDO(uint8_t index);

int Leadshine_Enable_PP_PDO(uint8_t index);

int Leadshine_Enable_PDO(uint8_t index);

int Leadshine_Disable_SDO(uint8_t index);

int Leadshine_Disable_CSP_PDO(uint8_t index);

int Leadshine_Disable_PP_PDO(uint8_t index);

int Leadshine_Disable_PDO(uint8_t index);

void Leadshine_ClrFlt_PDO(uint8_t index);

bool Leadshine_ResetPos_SDO(uint8_t index);

void Leadshine_HP_CSP_Mov_PDO(int32_t pos);

void Leadshine_HR_CSP_Mov_PDO(int32_t pos);

void Leadshine_WP_CSP_Mov_PDO(int32_t pos);

void Leadshine_WL_PP_Mov_PDO(int32_t pos);

void Leadshine_Clr_Fault_CWord_SDO(uint8_t index);

Servo_Status_t Leadshine_get_status(uint8_t index);

int32_t Leadshine_get_realpos_dec(uint8_t index);

int32_t Leadshine_get_realvel_dec(uint8_t index);

int32_t Leadshine_get_realcurr_dec(uint8_t index);

int32_t Leadshine_get_realtor_dec(uint8_t index);

int16_t Leadshine_get_errorcode(uint8_t index);

uint16_t Leadshine_get_statusword(uint8_t index);

#ifdef __cplusplus
}
#endif

#endif  // LEADSHINE_DRV_H_