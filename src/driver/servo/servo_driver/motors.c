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

#include "motors.h"

#include <sched.h>
#include <stdint.h>
#include <time.h>
#include <unistd.h>

static Servo_Status_t kinco_curr_status;
static Servo_Status_t zeroerr_curr_status;
static Servo_Status_t eyou0_curr_status;
static Servo_Status_t eyou1_curr_status;
static bool kinco_lock;
static bool zeroerr_lock;
static bool eyou0_lock;
static bool eyou1_lock;

int SDO_WriteRequest(
  CO_Data * d, uint8_t nodeId, uint16_t index, uint8_t subIndex, void * data, uint8_t dataType)
{
  uint8_t count = (dataType == uint8) ? 1 : (dataType == uint16) ? 2 : (dataType == uint32) ? 4 : 0;

  if (count == 0) {
    return SDO_ERR_TYPE;
  }

  uint8_t res = writeNetworkDict(d, nodeId, index, subIndex, count, dataType, data, 0);
  if (res != 0) {
    return SDO_ERR_SEND;
  }

  uint32_t abortCode = 0;
  uint32_t cnt = 0;
  // while (getWriteResultNetworkDict(d, nodeId, &abortCode) != SDO_FINISHED) {
  //   cnt++;
  //   usleep(1000);
  //   if(cnt == 100)
  //   {
  //     return SDO_ERR_TIMEOUT;
  //   }
  // }
  uint8_t write_result = 0;
  uint16_t timeout = 0;
  while (write_result != SDO_FINISHED) {
    write_result = getWriteResultNetworkDict(d, nodeId, &abortCode);
    // printf("write_result:%d, abortCode:%d\n", write_result, abortCode);
    if ((write_result == SDO_ABORTED_RCV) || (write_result == SDO_ABORTED_INTERNAL)) {
      closeSDOtransfer(d, nodeId, SDO_CLIENT);  // 🔸强制关闭SDO会话，防止状态机挂死
      printf("Write register failed, WRITE_ABORTED\n");
      return write_result;
    }
    timeout++;
    usleep(1000);
    if (timeout >= SDO_WRITE_TIMEOUT_MS) {
      closeSDOtransfer(d, nodeId, SDO_CLIENT);  // 🔸强制关闭SDO会话，防止状态机挂死
      printf("Write register failed, TIMEOUT\n");
      return SDO_ERR_TIMEOUT;
    }
  }

  return SDO_OK;
}

int SDO_ReadRequest(
  CO_Data * d, uint8_t nodeId, uint16_t index, uint8_t subIndex, void * data, uint8_t dataType)
{
  uint32_t expectedCount = (dataType == uint8)    ? 1
                           : (dataType == uint16) ? 2
                           : (dataType == uint32) ? 4
                                                  : 0;

  if (expectedCount == 0) {
    return SDO_ERR_TYPE;  // 不支持的数据类型
  }
  uint8_t res = readNetworkDict(d, nodeId, index, subIndex, dataType, 0);
  if (res != 0) {
    return SDO_ERR_SEND;  // 读请求发送失败
  }
  uint32_t abortCode = 0;
  // uint8_t state = 0;
  uint32_t tmpData = 0;  // 临时变量用于 getReadResultNetworkDict
  uint32_t timeout = 0;

  while (getReadResultNetworkDict(d, nodeId, &tmpData, &expectedCount, &abortCode) !=
         SDO_FINISHED) {
    usleep(1000);
    timeout++;

    if (timeout > SDO_READ_TIMEOUT_MS) {
      closeSDOtransfer(d, nodeId, SDO_CLIENT);  // 🔸强制关闭SDO会话，防止状态机挂死
      return SDO_ERR_TIMEOUT;
    }
  }

  switch (dataType) {
    case uint8:
      *(uint8_t *)data = (uint8_t)tmpData;
      break;
    case uint16:
      *(uint16_t *)data = (uint16_t)tmpData;
      break;
    case uint32:
      *(uint32_t *)data = tmpData;
      break;
  }
  return SDO_OK;
}

void Get_Parse_StatusWord(uint8_t servo_type)
{
  if (servo_type == 0) {
    sendSYNC(&Kinco_Ctrl_Data);
    usleep(1000);
    if ((Statusword & 0x004F) == 0x0000) {
      kinco_curr_status = NOT_READY_TO_SWITCH_ON;
    } else if ((Statusword & 0x004F) == 0x0040) {
      kinco_curr_status = SWITCH_ON_DISABLED;
    } else if ((Statusword & 0x006F) == 0x0021) {
      kinco_curr_status = READY_TO_SWITCH_ON;
    } else if ((Statusword & 0x006F) == 0x0023) {
      kinco_curr_status = SWITCHED_ON;
    } else if ((Statusword & 0x006F) == 0x0027) {
      kinco_curr_status = OPERATION_ENABLED;
    } else if ((Statusword & 0x006F) == 0x0007) {
      kinco_curr_status = QUICK_STOP_ACT;
    } else if ((Statusword & 0x004F) == 0x000F) {
      kinco_curr_status = FAULT_REACTION_ACT;
    } else if ((Statusword & 0x004F) == 0x0008) {
      kinco_curr_status = FAULT;
    }
  } else if (servo_type == 1) {
    sendSYNC(&ZeroErr_Ctrl_Data);
    usleep(1000);
    if ((status_word_zeroerr & 0x004F) == 0x0000) {
      zeroerr_curr_status = NOT_READY_TO_SWITCH_ON;
    } else if ((status_word_zeroerr & 0x004F) == 0x0040) {
      zeroerr_curr_status = SWITCH_ON_DISABLED;
    } else if ((status_word_zeroerr & 0x006F) == 0x0021) {
      zeroerr_curr_status = READY_TO_SWITCH_ON;
    } else if ((status_word_zeroerr & 0x006F) == 0x0023) {
      zeroerr_curr_status = SWITCHED_ON;
    } else if ((status_word_zeroerr & 0x006F) == 0x0027) {
      zeroerr_curr_status = OPERATION_ENABLED;
    } else if ((status_word_zeroerr & 0x006F) == 0x0007) {
      zeroerr_curr_status = QUICK_STOP_ACT;
    } else if ((status_word_zeroerr & 0x004F) == 0x000F) {
      zeroerr_curr_status = FAULT_REACTION_ACT;
    } else if ((status_word_zeroerr & 0x004F) == 0x0008) {
      zeroerr_curr_status = FAULT;
    }
  } else if (servo_type == 2) {
    sendSYNC(&EYou0_Ctrl_Data);
    usleep(1000);
    if ((Statusword_eyou0 & 0x004F) == 0x0000) {
      eyou0_curr_status = NOT_READY_TO_SWITCH_ON;
    } else if ((Statusword_eyou0 & 0x004F) == 0x0040) {
      eyou0_curr_status = SWITCH_ON_DISABLED;
    } else if ((Statusword_eyou0 & 0x006F) == 0x0021) {
      eyou0_curr_status = READY_TO_SWITCH_ON;
    } else if ((Statusword_eyou0 & 0x006F) == 0x0023) {
      eyou0_curr_status = SWITCHED_ON;
    } else if ((Statusword_eyou0 & 0x006F) == 0x0027) {
      eyou0_curr_status = OPERATION_ENABLED;
    } else if ((Statusword_eyou0 & 0x006F) == 0x0007) {
      eyou0_curr_status = QUICK_STOP_ACT;
    } else if ((Statusword_eyou0 & 0x004F) == 0x000F) {
      eyou0_curr_status = FAULT_REACTION_ACT;
    } else if ((Statusword_eyou0 & 0x004F) == 0x0008) {
      eyou0_curr_status = FAULT;
    }
  } else if (servo_type == 3) {
    sendSYNC(&EYou1_Ctrl_Data);
    usleep(1000);
    if ((Statusword_eyou1 & 0x004F) == 0x0000) {
      eyou1_curr_status = NOT_READY_TO_SWITCH_ON;
    } else if ((Statusword_eyou1 & 0x004F) == 0x0040) {
      eyou1_curr_status = SWITCH_ON_DISABLED;
    } else if ((Statusword_eyou1 & 0x006F) == 0x0021) {
      eyou1_curr_status = READY_TO_SWITCH_ON;
    } else if ((Statusword_eyou1 & 0x006F) == 0x0023) {
      eyou1_curr_status = SWITCHED_ON;
    } else if ((Statusword_eyou1 & 0x006F) == 0x0027) {
      eyou1_curr_status = OPERATION_ENABLED;
    } else if ((Statusword_eyou1 & 0x006F) == 0x0007) {
      eyou1_curr_status = QUICK_STOP_ACT;
    } else if ((Statusword_eyou1 & 0x004F) == 0x000F) {
      eyou1_curr_status = FAULT_REACTION_ACT;
    } else if ((Statusword_eyou1 & 0x004F) == 0x0008) {
      eyou1_curr_status = FAULT;
    }
  }
}

Servo_Status_t Get_Curr_Status(uint8_t servo_type)
{
  if (servo_type == 0) {
    return kinco_curr_status;
  } else if (servo_type == 1) {
    return zeroerr_curr_status;
  } else if (servo_type == 2) {
    return eyou0_curr_status;
  } else if (servo_type == 3) {
    return eyou1_curr_status;
  }
}

Servo_Status_t Analysis_StatusWord(uint16_t status_word)
{
  if ((status_word & 0x004F) == 0x0000) {
    return NOT_READY_TO_SWITCH_ON;
  } else if ((status_word & 0x004F) == 0x0040) {
    return SWITCH_ON_DISABLED;
  } else if ((status_word & 0x006F) == 0x0021) {
    return READY_TO_SWITCH_ON;
  } else if ((status_word & 0x006F) == 0x0023) {
    return SWITCHED_ON;
  } else if ((status_word & 0x006F) == 0x0027) {
    return OPERATION_ENABLED;
  } else if ((status_word & 0x006F) == 0x0007) {
    return QUICK_STOP_ACT;
  } else if ((status_word & 0x004F) == 0x000F) {
    return FAULT_REACTION_ACT;
  } else if ((status_word & 0x004F) == 0x0008) {
    return FAULT;
  }
  return INVALID;
}

void MasterNode_Init(void)
{
  setState(&Kinco_Ctrl_Data, Initialisation);
  setState(&Kinco_Ctrl_Data, Pre_operational);
  setState(&Kinco_Ctrl_Data, Operational);

  masterSendNMTstateChange(&Kinco_Ctrl_Data, KINCO_NODE_ID, NMT_Stop_Node);
  masterSendNMTstateChange(&Kinco_Ctrl_Data, KINCO_NODE_ID, NMT_Reset_Comunication);
  usleep(200000);

  masterSendNMTstateChange(&Kinco_Ctrl_Data, KINCO_NODE_ID, NMT_Enter_PreOperational);

  usleep(50000);

  setState(&ZeroErr_Ctrl_Data, Initialisation);
  setState(&ZeroErr_Ctrl_Data, Pre_operational);
  setState(&ZeroErr_Ctrl_Data, Operational);

  masterSendNMTstateChange(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, NMT_Stop_Node);
  masterSendNMTstateChange(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, NMT_Reset_Comunication);
  usleep(200000);

  masterSendNMTstateChange(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, NMT_Enter_PreOperational);
  usleep(50000);

  // setState(&EYou0_Ctrl_Data, Initialisation);
  // setState(&EYou0_Ctrl_Data, Pre_operational);
  // setState(&EYou0_Ctrl_Data, Operational);

  // masterSendNMTstateChange(&EYou0_Ctrl_Data, EYOU0_NODE_ID, NMT_Stop_Node);
  // masterSendNMTstateChange(&EYou0_Ctrl_Data, EYOU0_NODE_ID, NMT_Reset_Comunication);
  // usleep(200000);

  // masterSendNMTstateChange(&EYou0_Ctrl_Data, EYOU0_NODE_ID, NMT_Enter_PreOperational);
  // usleep(50000);

  // setState(&EYou1_Ctrl_Data, Initialisation);
  // setState(&EYou1_Ctrl_Data, Pre_operational);
  // setState(&EYou1_Ctrl_Data, Operational);

  // masterSendNMTstateChange(&EYou1_Ctrl_Data, EYOU1_NODE_ID, NMT_Stop_Node);
  // masterSendNMTstateChange(&EYou1_Ctrl_Data, EYOU1_NODE_ID, NMT_Reset_Comunication);
  // usleep(200000);

  // masterSendNMTstateChange(&EYou1_Ctrl_Data, EYOU1_NODE_ID, NMT_Enter_PreOperational);
  // usleep(50000);
}

bool Kinco_CSP_Setup(void)
{
  int result = 0;
  uint8_t work_mode = 7;  // 设置为插补模式
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO write SERVO_WORK_MODE_INDEX failed\n");
    return false;
  }
  usleep(100000);

  work_mode = 0;
  result = SDO_ReadRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO read SERVO_WORK_MODE_INDEX failed\n");
    return false;
  }

  if (work_mode != 7) {
    printf("Kinco set work mode mode failed\n");
    return false;
  }

  usleep(100000);
  uint32_t set_val_u32 = 0;

  uint8_t sync_val = 2;  // 同步周期4ms
  result = SDO_WriteRequest(&Kinco_Ctrl_Data, KINCO_NODE_ID, 0x3011, 0x01, &sync_val, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO write 0x301101 failed\n");
    return false;
  }
  usleep(100000);

  sync_val = 1;
  result = SDO_WriteRequest(&Kinco_Ctrl_Data, KINCO_NODE_ID, 0x3011, 0x02, &sync_val, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO write 0x301102 failed\n");
    return false;
  }
  usleep(100000);

  uint16_t set_val_u16 = HEARTBEAT_CHK_PERIOD;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, HEARTBEAT_PERIOD_INDEX, 0x00, &set_val_u16, uint16);
  if (result != SDO_OK) {
    printf("Kinco SDO Write HEARTBEAT_PERIOD_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x08000021;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO1_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  uint8_t set_val_u8 = 0x01;
  result =
    SDO_WriteRequest(&Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO1_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO1_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x60400010;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO1_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x607A0020;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO1_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0x02;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO1_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x200 + KINCO_NODE_ID;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO1_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x8000021 + KINCO_NODE_ID;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO2_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0x01;
  result =
    SDO_WriteRequest(&Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO2_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0x00;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO2_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x60810020;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO2_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0x01;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO2_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x300 + KINCO_NODE_ID;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, RPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write RPDO2_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x80000180 + KINCO_NODE_ID;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO1_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0x01;
  result =
    SDO_WriteRequest(&Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO1_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0x00;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO1_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x60410010;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO1_MAPPING_INDEX 1st failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x60630020;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO1_MAPPING_INDEX 2nd failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x603F0010;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO1_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO1_MAPPING_INDEX 3rd failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0x03;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO1_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x00000180 + KINCO_NODE_ID;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO1_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x80000280 + KINCO_NODE_ID;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO2_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0x01;
  result =
    SDO_WriteRequest(&Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO2_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0x00;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO2_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x606C0020;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO2_PARAM_INDEX 1st failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x60770010;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO2_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO2_PARAM_INDEX 2nd failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x60780010;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO2_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO2_PARAM_INDEX 3rd failed\n");
    return false;
  }
  usleep(100000);

  set_val_u8 = 0x03;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO2_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);

  set_val_u32 = 0x00000280 + KINCO_NODE_ID;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO Write TPDO2_PARAM_INDEX failed\n");
    return false;
  }
  usleep(100000);
  return true;
}

int Kinco_Enable_PDO(void)
{
  if (kinco_lock) {
    return ENABLE_BUSY;
  }

  kinco_lock = true;
  for (int i = 0; i < 10; i++) {
    Get_Parse_StatusWord(0);
    if (kinco_curr_status != INVALID) {
      break;
    }
  }

  if (kinco_curr_status == INVALID) {
    printf("Kinco enable failed, GET_STATUS_failed.\n");
    kinco_lock = false;
    return GET_STATUS_FAILED;
  } else if (kinco_curr_status == OPERATION_ENABLED) {
    printf("Kinco current status is OPERATION_ENABLED, enable completed.\n");
    kinco_lock = false;
    return ENABLE_OK;
  }

  uint32_t size;
  ctrl_word = 0x06;
  size = 2;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (UNS32 *)&size, RW);
  size = 4;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2001, 0x00, &target_pos, (UNS32 *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
  for (int i = 0; i < 10; i++) {
    Get_Parse_StatusWord(0);
    if (kinco_curr_status == READY_TO_SWITCH_ON) {
      break;
    }
  }

  if (kinco_curr_status != READY_TO_SWITCH_ON) {
    printf("Kinco enable failed, READY_SWITCH_ON_failed.\n");
    kinco_lock = false;
    return READY_SWITCH_ON_FAILED;
  }
  usleep(5000);

  ctrl_word = 0x07;
  size = 2;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (UNS32 *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
  for (int i = 0; i < 10; i++) {
    Get_Parse_StatusWord(0);
    if (kinco_curr_status == SWITCHED_ON) {
      break;
    }
  }

  if (kinco_curr_status != SWITCHED_ON) {
    printf("Kinco enable failed, SWITCHED_ON_failed.\n");
    kinco_lock = false;
    return SWITCHED_ON_FAILED;
  }
  usleep(5000);

  ctrl_word = 0x0F;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (UNS32 *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
  for (int i = 0; i < 10; i++) {
    usleep(50000);
    Get_Parse_StatusWord(0);
    if (kinco_curr_status == OPERATION_ENABLED) {
      break;
    }
  }

  if (kinco_curr_status != OPERATION_ENABLED) {
    printf("Kinco enable failed, OPERATION_ENABLED_failed.\n");
    kinco_lock = false;
    return OPERATION_ENABLED_FAILED;
  } else {
    printf("Kinco current status is OPERATION_ENABLED, enable completed.\n");
  }

  kinco_lock = false;
  return ENABLE_OK;
}

int Kinco_Disable_PDO(void)
{
  if (kinco_lock) {
    return DISABLE_BUSY;
  }

  kinco_lock = true;
  uint32_t size = 2;
  ctrl_word = 0x06;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (uint32_t *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
  for (int i = 0; i < 10; i++) {
    usleep(50000);
    Get_Parse_StatusWord(0);
    if (kinco_curr_status == READY_TO_SWITCH_ON) {
      break;
    }
  }

  if (kinco_curr_status != READY_TO_SWITCH_ON) {
    printf("Kinco enable failed, READY_SWITCH_ON_failed.\n");
    kinco_lock = false;
    return READY_SWITCH_ON_FAILED;
  }
  // usleep(5000);

  ctrl_word = 0x00;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (uint32_t *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
  for (int i = 0; i < 10; i++) {
    Get_Parse_StatusWord(0);
    if (kinco_curr_status == SWITCH_ON_DISABLED) {
      break;
    }
  }

  if (kinco_curr_status != SWITCH_ON_DISABLED) {
    printf("Kinco enable failed, SWITCH_ON_DISABLED_failed.\n");
    kinco_lock = false;
    return SWITCH_ON_DISABLED_FAILED;
  } else {
    printf("Kinco current status is SWITCH_ON_DISABLED, disable completed.\n");
    kinco_lock = false;
    return DISABLE_OK;
  }
}

int Kinco_Disable_SDO(void)
{
  uint16_t ctrl_word = 0x0007;
  int result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("Kinco SDO write SERVO_CTRL_WORD_INDEX 0x07 failed\n");
    return DISABLE_FAIL;
  }
  usleep(50000);

  ctrl_word = 0x0006;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("Kinco SDO write SERVO_CTRL_WORD_INDEX 0x06 failed\n");
    return DISABLE_FAIL;
  }
  usleep(50000);

  ctrl_word = 0x0000;
  result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("Kinco SDO write SERVO_CTRL_WORD_INDEX 0x00 failed\n");
    return DISABLE_FAIL;
  }
  usleep(50000);

  uint16_t status_word = 0;
  result = SDO_ReadRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, SERVO_STATUS_WORD_INDEX, 0x00, &status_word, uint16);
  if (result != SDO_OK) {
    printf("Kinco SDO read SERVO_STATUS_WORD_INDEX failed\n");
    return DISABLE_FAIL;
  }

  if ((status_word & 0x004F) == 0x0040) {
    printf("Kinco disabled\n");
    return DISABLE_OK;
  } else {
    printf("Kinco disable failed\n");
    return DISABLE_FAIL;
  }
}

void Kinco_ClrFlt_PDO(void)
{
  uint32_t size;
  ctrl_word = 0x80;
  size = 2;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (UNS32 *)&size, RW);
  // target_pos_zeroerr = 0x0000;
  // size = 4;
  // writeLocalDict(&ZeroErr_Ctrl_Data, 0x2001, 0x00, &target_pos_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
}

void Kinco_MovPos_PDO(uint32_t pos)
{
  uint32_t size;
  ctrl_word = 0x2F;
  size = 2;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (UNS32 *)&size, RW);
  target_pos = pos;
  size = 4;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2001, 0x00, &target_pos, (UNS32 *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);

  ctrl_word = 0x3F;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (UNS32 *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
  sendSYNC(&Kinco_Ctrl_Data);
  usleep(5000);
}

void Kinco_SetVel_PDO(uint32_t vel)
{
  uint32_t size = 4;
  Profile_velocity = (uint32_t)(vel * (KINCO_RESOLUTION * KINCO_RPM_TO_DEC_MULT));
  writeLocalDict(&Kinco_Ctrl_Data, 0x2002, 0x00, &Profile_velocity, (UNS32 *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
  sendSYNC(&Kinco_Ctrl_Data);
}

int Kinco_Read_Error_SDO(uint16_t * p_error_code)
{
  uint16_t error_code = 0;
  int result =
    SDO_ReadRequest(&Kinco_Ctrl_Data, KINCO_NODE_ID, ERROR_CODE_INDEX, 0x00, &error_code, uint16);
  if (result == SDO_OK) {
    *p_error_code = error_code;
  } else {
    printf("Kinco SDO read ERROR_CODE_INDEX failed\n");
  }
  return result;
}

int Kinco_Read_ActuclVel_SDO(uint32_t * p_actual_vel)
{
  uint32_t vel = 0;
  int result =
    SDO_ReadRequest(&Kinco_Ctrl_Data, KINCO_NODE_ID, ACTUAL_VELOCITY_INDEX, 0x00, &vel, uint32);
  if (result == SDO_OK) {
    *p_actual_vel = vel;
  } else {
    printf("Kinco SDO read ACTUAL_VELOCITY_INDEX failed\n");
  }
  return result;
}

void Kinco_SetTargetPosPlus_PDO(uint32_t pulse)
{
  uint32_t size = 2;
  ctrl_word = 0x1F;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (UNS32 *)&size, RW);

  target_pos += pulse;
  size = 4;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2001, 0x00, &target_pos, (UNS32 *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
  // sendSYNC(&Kinco_Ctrl_Data);
}

void Kinco_SetTargetPosMinus_PDO(uint32_t pulse)
{
  uint32_t size = 2;
  ctrl_word = 0x1F;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (UNS32 *)&size, RW);

  target_pos -= pulse;
  size = 4;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2001, 0x00, &target_pos, (UNS32 *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
  // sendSYNC(&Kinco_Ctrl_Data);
}

bool Kinco_ResetPos_SDO(void)
{
  uint32_t actual_pos = 0;
  int result =
    SDO_ReadRequest(&Kinco_Ctrl_Data, KINCO_NODE_ID, ACTUAL_POS_INDEX, 0x00, &actual_pos, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO read actual position(0x6063) failed\n");
    return false;
  }
  usleep(200000);

  result =
    SDO_WriteRequest(&Kinco_Ctrl_Data, KINCO_NODE_ID, TARGET_POS_INDEX, 0x00, &actual_pos, uint32);
  if (result != SDO_OK) {
    printf("Kinco SDO reset target position(0x607A) failed\n");
    return false;
  }
  target_pos = actual_pos;
  return true;
}

void Kinco_Clr_Fault_CWord_SDO(void)
{
  uint16_t cur_ctrl_word = 0x80;
  int result = SDO_WriteRequest(
    &Kinco_Ctrl_Data, KINCO_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &cur_ctrl_word, uint16);
}

void Kinco_CSP_Mov(int32_t pos, uint32_t pluse)
{
  if (abs(pos - (int32_t)(target_pos)) < 10) {
    return;
  }
  if (pos > (int32_t)(target_pos)) {
    if (pos - (int32_t)(target_pos) > pluse) {
      Kinco_SetTargetPosPlus_PDO(pluse);
    } else {
      Kinco_SetTargetPosPlus_PDO(pos - target_pos);
    }
  } else if (pos < (int32_t)(target_pos)) {
    if ((int32_t)(target_pos)-pos > pluse) {
      Kinco_SetTargetPosMinus_PDO(pluse);
    } else {
      Kinco_SetTargetPosMinus_PDO(target_pos - pos);
    }
  }
}

void Kinco_CSP_Mov_PDO(int32_t pos)
{
  if (abs(pos - (int32_t)(target_pos)) < 10) {
    return;
  }

  uint32_t size = 2;
  ctrl_word = 0x1F;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2000, 0x00, &ctrl_word, (UNS32 *)&size, RW);

  target_pos = pos;
  size = 4;
  writeLocalDict(&Kinco_Ctrl_Data, 0x2001, 0x00, &target_pos, (UNS32 *)&size, RW);
  sendPDOevent(&Kinco_Ctrl_Data);
  // sendSYNC(&Kinco_Ctrl_Data);
}

bool ZeroErr_PP_Setup(void)
{
  int result = 0;
  uint8_t work_mode = POSITION_MODE;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write SERVO_WORK_MODE_INDEX failed\n");
    return false;
  }

  work_mode = 0;
  result = SDO_ReadRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO read SERVO_WORK_MODE_INDEX failed\n");
    return false;
  }

  if (work_mode != POSITION_MODE) {
    printf("ZeroErr set PP_MODE failed\n");
    return false;
  }

  uint32_t set_val_u32 = (uint32_t)(ZEROERR_DEFAULT_PROFILED_VELOCITY * ZEROERR_DPS_TO_DEC_MULT);
  uint32_t profiled_val = set_val_u32;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, PROFILED_VELOCITY_INDEX, 0x00, &profiled_val, uint32);
  if (result != SDO_OK) {
    printf("Zeroerr SDO Write PROFILED_VELOCITY_INDEX failed\n");
    return false;
  }

  set_val_u32 = (uint32_t)(ZEROERR_DEFAULT_PROFILED_VELOCITY * ZEROERR_ACC_DEC_MULT);
  profiled_val = set_val_u32;
  result =
    SDO_WriteRequest(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, 0x6080, 0x00, &profiled_val, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write 0x6080 failed\n");
    return false;
  }

  set_val_u32 = (uint32_t)(ZEROERR_DEFAULT_PROFILED_ACC * ZEROERR_ACC_DEC_MULT);
  profiled_val = set_val_u32;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, PROFILED_ACC_INDEX, 0x00, &profiled_val, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write PROFILED_ACC_INDEX failed\n");
    return false;
  }

  set_val_u32 = (uint32_t)(ZEROERR_DEFAULT_PROFILED_DEC * ZEROERR_ACC_DEC_MULT);
  profiled_val = set_val_u32;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, PROFILED_DEC_INDEX, 0x00, &profiled_val, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write PROFILED_DEC_INDEX failed\n");
    return false;
  }

  set_val_u32 = 0x80;
  result = SDO_WriteRequest(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, 0x1005, 0, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO disable SYNC failed\n");
    return false;
  }

  set_val_u32 = 1000;
  result = SDO_WriteRequest(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, 0x1006, 0, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set comm cycle period failed\n");
    return false;
  }

  uint16_t set_val_u16 = HEARTBEAT_CHK_PERIOD;  // 在线检查心跳包设置为1000ms
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, HEARTBEAT_PERIOD_INDEX, 0, &set_val_u16, uint16);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set HEARTBEAT_PERIOD_INDEX failed\n");
    return false;
  }

  set_val_u32 = 0x80000180 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO disable TPDO1 failed\n");
    return false;
  }

  uint8_t set_val_u8 = 0x01;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set TPDO1 transmission type failed\n");
    return false;
  }

  set_val_u8 = 0x00;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO clear TPDO1 mapping failed\n");
    return false;
  }

  set_val_u32 = 0x60410010;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set TPDO1 1st mapping(0x6041) failed\n");
    return false;
  }

  set_val_u32 = 0x60640020;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set TPDO1 2nd mapping(0x6064) failed\n");
    return false;
  }

  set_val_u32 = 0x603F0010;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set TPDO1 3rd mapping(0x6064) failed\n");
    return false;
  }

  set_val_u8 = 0x03;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set TPDO1 mapping num(2) failed\n");
    return false;
  }

  set_val_u32 = 0x00000180 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO enable TPDO1 failed\n");
    return false;
  }

  // 禁用 TPDO2
  set_val_u32 = 0x80000280 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_PARAM_INDEX failed\n");
    return false;
  }
  usleep(200000);

  // 设置传输类型 = 1（同步发送）
  set_val_u8 = 0x01;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_PARAM_INDEX failed\n");
    return false;
  }
  usleep(200000);

  // 清空映射
  set_val_u8 = 0x00;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(200000);

  // 映射第1个对象：0x606C:00（32-bit）
  set_val_u32 = 0x606C0020;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_MAPPING_INDEX 1st failed\n");
    return false;
  }
  usleep(200000);

  // 映射第2个对象：0x6077:00（16-bit）
  set_val_u32 = 0x60770010;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_MAPPING_INDEX 2nd failed\n");
    return false;
  }
  usleep(200000);

  // 映射第3个对象：0x6078:00（16-bit）
  set_val_u32 = 0x60780010;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_MAPPING_INDEX 2nd failed\n");
    return false;
  }
  usleep(200000);

  // 映射条目数 = 3
  set_val_u8 = 0x03;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_MAPPING_INDEX failed\n");
    return false;
  }
  usleep(200000);

  // 重新启用 TPDO2（COB-ID = 0x280 + NodeID）
  set_val_u32 = 0x00000280 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO1_PARAM_INDEX failed\n");
    return false;
  }

  set_val_u32 = 0x80000200 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO disable RPDO1 failed\n");
    return false;
  }

  set_val_u8 = 0x1;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set RPDO1 transmission type failed\n");
    return false;
  }

  set_val_u8 = 0;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO clear RPDO1 mapping failed\n");
    return false;
  }

  set_val_u32 = 0x60400010;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set RPDO1 1st mapping(0x6040) failed\n");
    return false;
  }

  set_val_u32 = 0x607A0020;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set RPDO1 1st mapping(0x607A) failed\n");
    return false;
  }

  set_val_u8 = 0x02;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set RPDO1 mapping num(2) failed\n");
    return false;
  }

  set_val_u32 = 0x200 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO enable RPDO1 failed\n");
    return false;
  }

  return true;
}

void ZeroErr_CSP_Setup(void)
{
  int result = 0;
  uint8_t work_mode = CSP_MODE;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write SERVO_WORK_MODE_INDEX failed\n");
  }

  work_mode = 0;
  result = SDO_ReadRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO read SERVO_WORK_MODE_INDEX failed\n");
  }
  if (work_mode != CSP_MODE) {
    printf("ZeroErr set CSP_MODE failed\n");
  }

  uint32_t set_val_u32 = 0;
  // uint32_t set_val_u32 = (uint32_t)(ZEROERR_DEFAULT_PROFILED_VELOCITY *
  // ZEROERR_DPS_TO_DEC_MULT); uint32_t profiled_val = set_val_u32; result = SDO_WriteRequest(
  //   &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, PROFILED_VELOCITY_INDEX, 0x00, &profiled_val,
  //   uint32);
  // if (result != SDO_OK) {
  //   printf("Zeroerr SDO Write PROFILED_VELOCITY_INDEX failed\n");
  // }

  // set_val_u32 = (uint32_t)(ZEROERR_DEFAULT_PROFILED_VELOCITY * ZEROERR_ACC_DEC_MULT);
  // profiled_val = set_val_u32;
  // result =
  //   SDO_WriteRequest(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, 0x6080, 0x00, &profiled_val,
  //   uint32);
  // if (result != SDO_OK) {
  //   printf("ZeroErr SDO Write 0x6080 failed\n");
  // }

  // set_val_u32 = (uint32_t)(ZEROERR_DEFAULT_PROFILED_ACC * ZEROERR_ACC_DEC_MULT);
  // profiled_val = set_val_u32;
  // result = SDO_WriteRequest(
  //   &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, PROFILED_ACC_INDEX, 0x00, &profiled_val,
  //   uint32);
  // if (result != SDO_OK) {
  //   printf("ZeroErr SDO Write PROFILED_ACC_INDEX failed\n");
  // }

  // set_val_u32 = (uint32_t)(ZEROERR_DEFAULT_PROFILED_DEC * ZEROERR_ACC_DEC_MULT);
  // profiled_val = set_val_u32;
  // result = SDO_WriteRequest(
  //   &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, PROFILED_DEC_INDEX, 0x00, &profiled_val,
  //   uint32);
  // if (result != SDO_OK) {
  //   printf("ZeroErr SDO Write PROFILED_DEC_INDEX failed\n");
  // }

  set_val_u32 = 0x80;
  result = SDO_WriteRequest(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, 0x1005, 0, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO disable SYNC failed\n");
  }

  set_val_u32 = 4000;
  result = SDO_WriteRequest(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, 0x1006, 0, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set comm cycle period failed\n");
  }

  set_val_u32 = 0x80000180 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO disable TPDO1 failed\n");
  }

  uint8_t set_val_u8 = 0x01;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set TPDO1 transmission type failed\n");
  }

  set_val_u8 = 0x00;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO clear TPDO1 mapping failed\n");
  }

  set_val_u32 = 0x60410010;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set TPDO1 1st mapping(0x6041) failed\n");
  }

  set_val_u32 = 0x60640020;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set TPDO1 2nd mapping(0x6064) failed\n");
  }

  set_val_u8 = 0x02;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set TPDO1 mapping num(2) failed\n");
  }

  set_val_u32 = 0x00000180 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO enable TPDO1 failed\n");
  }

  // 禁用 TPDO2
  set_val_u32 = 0x80000280 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_PARAM_INDEX failed\n");
  }
  usleep(200000);

  // 设置传输类型 = 1（同步发送）
  set_val_u8 = 0x01;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_PARAM_INDEX failed\n");
  }
  usleep(200000);

  // 清空映射
  set_val_u8 = 0x00;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_MAPPING_INDEX failed\n");
  }
  usleep(200000);

  // 映射第1个对象：0x606C:00（32-bit）
  set_val_u32 = 0x606C0020;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_MAPPING_INDEX failed\n");
  }
  usleep(200000);

  // 映射条目数 = 1
  set_val_u8 = 0x01;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO2_MAPPING_INDEX failed\n");
  }
  usleep(200000);

  // 重新启用 TPDO2（COB-ID = 0x181 + NodeID）
  set_val_u32 = 0x00000280 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write TPDO1_PARAM_INDEX failed\n");
  }

  set_val_u32 = 0x80000200 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO disable RPDO1 failed\n");
  }

  set_val_u8 = 0x1;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set RPDO1 transmission type failed\n");
  }

  set_val_u8 = 0;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO clear RPDO1 mapping failed\n");
  }

  set_val_u32 = 0x60400010;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set RPDO1 1st mapping(0x6040) failed\n");
  }

  set_val_u32 = 0x607A0020;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set RPDO1 1st mapping(0x607A) failed\n");
  }

  set_val_u8 = 0x02;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("ZeroErr SDO set RPDO1 mapping num(2) failed\n");
  }

  set_val_u32 = 0x200 + ZEROERR_NODE_ID;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO enable RPDO1 failed\n");
  }
}

void ZeroErr_ClrFlt_PDO(void)
{
  uint32_t size;
  ctrl_word_zeroerr = 0x80;
  size = 2;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);
  // target_pos_zeroerr = 0x0000;
  // size = 4;
  // writeLocalDict(&ZeroErr_Ctrl_Data, 0x2001, 0x00, &target_pos_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
}

int ZeroErr_Enable_PDO(void)
{
  uint32_t size;
  if (zeroerr_lock) {
    return ENABLE_BUSY;
  }

  zeroerr_lock = true;
  for (int i = 0; i < 10; i++) {
    usleep(50000);
    Get_Parse_StatusWord(1);
    if (zeroerr_curr_status != INVALID) {
      break;
    }
  }

  if (zeroerr_curr_status == INVALID) {
    printf("ZeroErr enable failed, GET_STATUS_FAILED.\n");
    zeroerr_lock = false;
    return GET_STATUS_FAILED;
  } else if (zeroerr_curr_status == SWITCH_ON_DISABLED) {
    // printf("ZeroErr current status is SWITCH_ON_DISABLED, continue...\n");
  } else if (zeroerr_curr_status == OPERATION_ENABLED) {
    printf("ZeroErr current status is OPERATION_ENABLED, enable completed.\n");
    zeroerr_lock = false;
    return ENABLE_OK;
  }

  ctrl_word_zeroerr = 0x06;
  size = 2;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);
  target_pos_zeroerr = pos_actual_val_zeroerr;
  size = 4;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2001, 0x00, &target_pos_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
  for (int i = 0; i < 10; i++) {
    usleep(50000);
    Get_Parse_StatusWord(1);
    if (zeroerr_curr_status == READY_TO_SWITCH_ON) {
      break;
    }
  }

  if (zeroerr_curr_status != READY_TO_SWITCH_ON) {
    printf("ZeroErr enable failed, READY_SWITCH_ON_FAILED.\n");
    zeroerr_lock = false;
    return READY_SWITCH_ON_FAILED;
  }
  // usleep(50000);

  ctrl_word_zeroerr = 0x07;
  size = 2;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
  for (int i = 0; i < 10; i++) {
    usleep(50000);
    Get_Parse_StatusWord(1);
    if (zeroerr_curr_status == SWITCHED_ON) {
      break;
    }
  }

  if (zeroerr_curr_status != SWITCHED_ON) {
    printf("ZeroErr enable failed, SWITCHED_ON_FAILED.\n");
    zeroerr_lock = false;
    return SWITCHED_ON_FAILED;
  }
  // else
  // {
  // printf("ZeroErr current status is SWITCHED_ON, continue...\n");
  // }
  // usleep(50000);

  ctrl_word_zeroerr = 0x0F;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);
  target_pos_zeroerr = pos_actual_val_zeroerr;
  size = 4;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2001, 0x00, &target_pos_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
  for (int i = 0; i < 10; i++) {
    usleep(50000);
    Get_Parse_StatusWord(1);
    if (zeroerr_curr_status == OPERATION_ENABLED) {
      break;
    }
  }

  if (zeroerr_curr_status != OPERATION_ENABLED) {
    printf("ZeroErr enable failed, OPERATION_ENABLED_FAILED.\n");
    zeroerr_lock = false;
    return OPERATION_ENABLED_FAILED;
  } else {
    printf("ZeroErr current status is OPERATION_ENABLED, enable completed.\n");
  }

  zeroerr_lock = false;
  return ENABLE_OK;
}

int ZeroErr_Enable_PDO_Update(void)
{
  uint32_t size;
  if (zeroerr_lock) {
    return ENABLE_BUSY;
  }

  for (int i = 0; i < 10; i++) {
    Get_Parse_StatusWord(1);
    if (zeroerr_curr_status != INVALID) {
      break;
    }
  }

  if (zeroerr_curr_status == INVALID) {
    printf("ZeroErr enable failed, GET_STATUS_FAILED.\n");
    zeroerr_lock = false;
    return GET_STATUS_FAILED;
  }

  // target_pos_zeroerr = pos_actual_val_zeroerr;
  target_pos_zeroerr = 0;
  ctrl_word_zeroerr = 0x06;
  size = 2;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);
  // target_pos_zeroerr = 0x0000;
  size = 4;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2001, 0x00, &target_pos_zeroerr, (UNS32 *)&size, RW);
  sendOnePDOevent(&ZeroErr_Ctrl_Data, 0);
  for (int i = 0; i < 10; i++) {
    Get_Parse_StatusWord(1);
    if (zeroerr_curr_status == READY_TO_SWITCH_ON) {
      break;
    }
  }

  if (zeroerr_curr_status != READY_TO_SWITCH_ON) {
    printf("ZeroErr enable failed, READY_SWITCH_ON_FAILED.\n");
    zeroerr_lock = false;
    return READY_SWITCH_ON_FAILED;
  }
  usleep(5000);

  ctrl_word_zeroerr = 0x07;
  size = 2;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);
  sendOnePDOevent(&ZeroErr_Ctrl_Data, 0);
  for (int i = 0; i < 10; i++) {
    Get_Parse_StatusWord(1);
    if (zeroerr_curr_status == SWITCHED_ON) {
      break;
    }
  }

  if (zeroerr_curr_status != SWITCHED_ON) {
    printf("ZeroErr enable failed, SWITCHED_ON_FAILED.\n");
    zeroerr_lock = false;
    return SWITCHED_ON_FAILED;
  }
  usleep(5000);

  size = 2;
  ctrl_word_zeroerr = 0x0F;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);
  target_pos_zeroerr = pos_actual_val_zeroerr;
  size = 4;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2001, 0x00, &target_pos_zeroerr, (UNS32 *)&size, RW);
  // sendPDOevent(&ZeroErr_Ctrl_Data);
  sendOnePDOevent(&ZeroErr_Ctrl_Data, 0);

  zeroerr_lock = false;
  return ENABLE_OK;
}

int ZeroErr_Disable_PDO(void)
{
  if (zeroerr_lock) {
    return DISABLE_BUSY;
  }

  zeroerr_lock = true;
  uint32_t size = 2;
  ctrl_word_zeroerr = 0x06;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (uint32_t *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
  for (int i = 0; i < 10; i++) {
    usleep(100000);
    Get_Parse_StatusWord(1);
    if (
      (zeroerr_curr_status == READY_TO_SWITCH_ON) || (zeroerr_curr_status == SWITCH_ON_DISABLED)) {
      break;
    }
  }

  if ((zeroerr_curr_status != READY_TO_SWITCH_ON) && (zeroerr_curr_status != SWITCH_ON_DISABLED)) {
    printf("ZeroErr disable failed, SWITCHED_ON failed.\n");
    zeroerr_lock = false;
    return READY_SWITCH_ON_FAILED;
  }

  // usleep(5000);

  ctrl_word_zeroerr = 0x00;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (uint32_t *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
  for (int i = 0; i < 10; i++) {
    usleep(100000);
    Get_Parse_StatusWord(1);
    if (zeroerr_curr_status == SWITCH_ON_DISABLED) {
      break;
    }
  }

  if (zeroerr_curr_status != SWITCH_ON_DISABLED) {
    printf("ZeroErr enable failed, SWITCH_ON_DISABLED_FAILED.\n");
    zeroerr_lock = false;
    return SWITCH_ON_DISABLED_FAILED;
  } else {
    printf("ZeroErr current status is SWITCH_ON_DISABLED, disable completed.\n");
    zeroerr_lock = false;
    return DISABLE_OK;
  }
}

int ZeroErr_Disable_SDO(void)
{
  uint16_t ctrl_word = 0x0007;
  int result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("ZeroErr SDO write SERVO_CTRL_WORD_INDEX 0x07 failed\n");
    return DISABLE_FAIL;
  }
  usleep(50000);

  ctrl_word = 0x0006;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("ZeroErr SDO write SERVO_CTRL_WORD_INDEX 0x06 failed\n");
    return DISABLE_FAIL;
  }
  usleep(50000);

  ctrl_word = 0x0000;
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("ZeroErr SDO write SERVO_CTRL_WORD_INDEX 0x00 failed\n");
    return DISABLE_FAIL;
  }
  usleep(50000);

  uint16_t status_word = 0;
  result = SDO_ReadRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_STATUS_WORD_INDEX, 0x00, &status_word, uint16);
  if (result != SDO_OK) {
    printf("ZeroErr SDO read SERVO_STATUS_WORD_INDEX failed\n");
    return DISABLE_FAIL;
  }

  if ((status_word & 0x004F) == 0x0040) {
    printf("ZeroErr disabled\n");
    return DISABLE_OK;
  } else {
    printf("ZeroErr disable failed\n");
    return DISABLE_FAIL;
  }
}

void ZeroErr_Set_QuickStop_option(uint16_t option)
{
  uint16_t set_val_u16 = option;
  int result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, STOP_OPTION_INDEX, 0x00, &set_val_u16, uint16);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write RPDO2_PARAM_INDEX Failed\n");
  }
}

bool ZeroErr_ResetPos_SDO(void)
{
  uint32_t actual_pos = 0;
  int result = SDO_ReadRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, ACTUAL_POS_INDEX_ZEROERR, 0x00, &actual_pos, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO read actual position(0x6064) failed\n");
    return false;
  } else {
    // printf("ZeroErr actual position(0x6064):0x%x\n", actual_pos);
  }
  usleep(200000);

  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, TARGET_POS_INDEX, 0x00, &actual_pos, uint32);
  if (result != SDO_OK) {
    printf("ZeroErr SDO reset target position(0x607A) failed\n");
    return false;
  } else {
    // printf("ZeroErr reset taget position(0x607A):0x%x\n", actual_pos);
  }
  return true;
}

void ZeroErr_MovPos_PDO(float degree)
{
  uint32_t size;
  ctrl_word_zeroerr = 0x2F;
  size = 2;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);

  target_pos_zeroerr = (uint32_t)(degree * ZEROERR_RESOLUTION / 360);
  size = 4;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2001, 0x00, &target_pos_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);

  ctrl_word_zeroerr = 0x3F;
  size = 2;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
  // sendSYNC(&ZeroErr_Ctrl_Data);

  // usleep(5000);
}

void ZeroErr_MovPosPlus_PDO(int32_t target_pos)
{
  uint32_t size;
  ctrl_word_zeroerr = 0x2F;
  size = 2;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);

  target_pos_zeroerr = (uint32_t)(target_pos);
  size = 4;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2001, 0x00, &target_pos_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);

  ctrl_word_zeroerr = 0x3F;
  size = 2;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
  // sendSYNC(&ZeroErr_Ctrl_Data);

  // usleep(5000);
}

void ZeroErr_SetTargetPosPlus_PDO(uint32_t pulse)
{
  uint32_t size = 2;
  ctrl_word_zeroerr = 0x1F;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);

  // target_pos_zeroerr = pos_actual_val_zeroerr;

  target_pos_zeroerr += pulse;
  size = 4;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2001, 0x00, &target_pos_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
  sendSYNC(&ZeroErr_Ctrl_Data);
}

void ZeroErr_SetTargetPosMinus_PDO(uint32_t pulse)
{
  uint32_t size = 2;
  ctrl_word_zeroerr = 0x1F;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2000, 0x00, &ctrl_word_zeroerr, (UNS32 *)&size, RW);

  // target_pos_zeroerr = pos_actual_val_zeroerr;

  target_pos_zeroerr -= pulse;
  size = 4;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2001, 0x00, &target_pos_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
  // sendSYNC(&ZeroErr_Ctrl_Data);
}

void ZeroErr_SetVel_PDO(uint32_t vel)
{
  uint32_t size = 4;
  target_vel_zeroerr = (uint32_t)(vel * ZEROERR_DPS_TO_DEC_MULT);
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x2002, 0x00, &target_vel_zeroerr, (UNS32 *)&size, RW);
  sendPDOevent(&ZeroErr_Ctrl_Data);
  // sendSYNC(&ZeroErr_Ctrl_Data);
}

void ZeroErr_SetVel_SDO(uint32_t vel)
{
  uint32_t set_val_u32 = (uint32_t)(vel * ZEROERR_DPS_TO_DEC_MULT);
  int result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, PROFILED_VELOCITY_INDEX, 0x00, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("Zeroerr SDO Write PROFILED_VELOCITY_INDEX Failed\n");
  }
}

void ZeroErr_QuickStop_SDO(void)
{
  uint16_t cur_ctrl_word = 0;
  int result = SDO_ReadRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &cur_ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("Zeroerr SDO read SERVO_CTRL_WORD_INDEX Failed\n");
  }

  cur_ctrl_word &= ~(1 << 2);
  result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &cur_ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("ZeroErr SDO Write SERVO_CTRL_WORD_INDEX Failed\n");
  }
}

void ZeroErr_Clr_Fault_CWord_SDO(void)
{
  uint16_t cur_ctrl_word = 0x80;
  int result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &cur_ctrl_word, uint16);
}

void ZeroErr_Clr_Zero_CWord_SDO(void)
{
  uint32_t cur_ctrl_word = 0x00;
  int result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &cur_ctrl_word, uint32);
}

void ZeroErr_ShutDown_CWord_SDO(void)
{
  uint32_t cur_ctrl_word = 0x06;
  int result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &cur_ctrl_word, uint32);
}

void ZeroErr_SwitchOn_CWord_SDO(void)
{
  uint32_t cur_ctrl_word = 0x07;
  int result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &cur_ctrl_word, uint32);
}

void ZeroErr_EnOper_CWord_SDO(void)
{
  uint32_t cur_ctrl_word = 0x0F;
  int result = SDO_WriteRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &cur_ctrl_word, uint32);
}

bool ZeroErr_Wait_Status(Servo_Status_t target_state)
{
  for (int i = 0; i < 50; i++) {
    Get_Parse_StatusWord(1);
    if (zeroerr_curr_status == target_state) {
      return true;
    }
    usleep(5000);
  }
  return false;
}

bool ZeroErr_QuickStop_Resume_SDO(void)
{
  Get_Parse_StatusWord(1);
  if (zeroerr_curr_status == FAULT || zeroerr_curr_status == FAULT_REACTION_ACT) {
    ZeroErr_Clr_Fault_CWord_SDO();
    usleep(10000);
    ZeroErr_Clr_Zero_CWord_SDO();
    usleep(10000);
    if (!ZeroErr_Wait_Status(SWITCH_ON_DISABLED)) {
      printf("zeroerr FAULT_RESET failed\n");
      return false;
    }
  }

  ZeroErr_ShutDown_CWord_SDO();
  if (!ZeroErr_Wait_Status(READY_TO_SWITCH_ON)) {
    printf("zeroerr READY_TO_SWITCH_ON failed\n");
    return false;
  }

  ZeroErr_SwitchOn_CWord_SDO();
  if (!ZeroErr_Wait_Status(SWITCHED_ON)) {
    printf("zeroerr SWITCHED_ON failed\n");
    return false;
  }

  ZeroErr_EnOper_CWord_SDO();
  if (!ZeroErr_Wait_Status(OPERATION_ENABLED)) {
    printf("zeroerr OPERATION_ENABLED failed\n");
    return false;
  }

  printf("zeroerr RESUME ok\n");
  return true;
}

int ZeroErr_Read_Error_SDO(uint16_t * p_error_code)
{
  uint16_t error_code = 0;
  int result = SDO_ReadRequest(
    &ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, ERROR_CODE_INDEX, 0x00, &error_code, uint16);
  if (result == SDO_OK) {
    *p_error_code = error_code;
  } else {
    printf("Zeroerr SDO read ERROR_CODE_INDEX Failed\n");
    return SDO_ERR_SEND;
  }
  return SDO_OK;
}

int ZeroErr_Read_ActuclVel_SDO(uint32_t * p_actual_vel)
{
  uint32_t vel = 0;
  int result =
    SDO_ReadRequest(&ZeroErr_Ctrl_Data, ZEROERR_NODE_ID, ACTUAL_VELOCITY_INDEX, 0x00, &vel, uint32);
  if (result == SDO_OK) {
    *p_actual_vel = vel;
  } else {
    printf("Zeroerr SDO read ACTUAL_VELOCITY_INDEX Failed\n");
  }
  return result;
}

void ZeroErr_CSP_Mov(int32_t pos, uint32_t pulse)
{
  // 0.01deg->14.6 plus
  if (abs(pos - (int32_t)(target_pos_zeroerr)) < 5) {
    return;
  }

  if (pos > (int32_t)(target_pos_zeroerr)) {
    if (pos - (int32_t)(target_pos_zeroerr) > pulse) {
      ZeroErr_SetTargetPosPlus_PDO(pulse);
    } else {
      ZeroErr_SetTargetPosPlus_PDO(pos - (int32_t)(target_pos_zeroerr));
    }
  } else if (pos < (int32_t)(target_pos_zeroerr)) {
    if ((int32_t)(target_pos_zeroerr)-pos > pulse) {
      ZeroErr_SetTargetPosMinus_PDO(pulse);
    } else {
      ZeroErr_SetTargetPosMinus_PDO(target_pos_zeroerr - pos);
    }
  }
}

bool EYou_CSP_Setup(uint8_t index)
{
  int result = 0;
  uint32_t set_val_u32;
  uint8_t set_val_u8;
  uint16_t set_val_u16;
  uint32_t profiled_val;
  if (index == 0) {
    set_val_u16 = HEARTBEAT_CHK_PERIOD;
    result = SDO_WriteRequest(&EYou0_Ctrl_Data, EYOU0_NODE_ID, HEARTBEAT_PERIOD_INDEX, 0x00,
                              &set_val_u16, uint16);
    if (result != SDO_OK) {
      printf("EYou0 SDO write HEARTBEAT_PERIOD_INDEX failed\n");
      return false;
    }
    usleep(50000);

    uint8_t work_mode = 8;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO write SERVO_WORK_MODE_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // printf("Get WORK_MODE (0x6060)\n");
    work_mode = 0;
    result = SDO_ReadRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO read SERVO_WORK_MODE_INDEX failed\n");
      return false;
    }

    if (work_mode != 8) {
      printf("EYou0 set CSP mode failed\n");
      return false;
    }
    usleep(50000);

    set_val_u32 = 0x80;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, SYNC_GENERATOR_INDEX, 0x00, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO write SYNC_GENERATOR_INDEX failed\n");
      return false;
    }
    usleep(50000);

    set_val_u32 = 4000;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, SYNC_PERIOD_INDEX, 0x00, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO write SYNC_PERIOD_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 禁用RPDO1
    // printf("Disable RPDO1 (0x1400:01)\n");
    set_val_u32 = 0x80000200 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_PARAM_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 设置RPDO1 trans type
    // printf("Set RPDO1 Trans Type (0x1400:02)\n");
    set_val_u8 = 0x1;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_PARAM_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 设置RDO1 mapping，清空mapping
    // printf("Clear RPDO1 mapping (0x1600:00)\n");
    set_val_u8 = 0;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_MAPPING_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 设置RPDO1 mapping 第一个为控制字(0x60400010)
    // printf("Set RPDO1 1st (0x60400010) \n");
    set_val_u32 = 0x60400010;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_MAPPING_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // printf("Set RPDO1 2nd (0x60600008) \n");
    set_val_u32 = 0x60600008;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_MAPPING_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // printf("Set RPDO1 3rd (0x607A0020) \n");
    set_val_u32 = 0x607A0020;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_MAPPING_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 设置RPDO1 mapping数量为3
    // printf("Set RPDO1 mapping num is 3\n");
    set_val_u8 = 0x03;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_MAPPING_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 使能RPDO1
    // printf("Enable RPDO1 (0x1400:01)\n");
    set_val_u32 = 0x00000200 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_PARAM_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 禁用TPDO1
    // printf("Disable TPDO1 (0x1800:01)\n");
    set_val_u32 = 0x80000180 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_PARAM_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO1 trans type
    // printf("Set TPDO1 trans type (0x1800:02)\n");
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_PARAM_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO1 mapping，清空mapping
    // printf("Clear TPDO1 mapping (0x1A00:00)\n");
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置 TPDO1 mapping 第一个为当前位置(0x60640020)
    // printf("Set TPDO1 1st (0x60640020)\n");
    set_val_u32 = 0x60640020;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX 1st failed\n");
      return false;
    }

    usleep(50000);
    // 设置 TPDO1 mapping 第二个为真实位置(0x60410010)
    // printf("Set TPDO1 2nd (0x60410010)\n");
    set_val_u32 = 0x60410010;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX 2nd failed\n");
      return false;
    }

    usleep(50000);

    // 设置 TPDO1 mapping 第三个为控制模式(0x60610008)
    // printf("Set TPDO1 2nd (0x60610008)\n");
    set_val_u32 = 0x603F0010;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX 3rd failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO1 mapping数量为3
    // printf("Set TPDO1 mapping num is 3 (0x1A00:00)\n");
    set_val_u8 = 0x03;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 使能TPDO1
    // printf("Enable TPDO1 (0x1800:01)\n");
    set_val_u32 = 0x00000180 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_PARAM_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 禁用TPDO2
    // printf("Disable TPDO2 (0x1801:01)\n");
    set_val_u32 = 0x80000280 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_PARAM_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO2 trans type
    // printf("Set TPDO2 trans type (0x1800:02)\n");
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_PARAM_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO2 mapping，清空mapping
    // printf("Clear TPDO2 mapping (0x1A01:00)\n");
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_MAPPING_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置 TPDO2 mapping 第一个为当前速度(0x606C0020)
    // printf("Set TPDO2 1st (0x606C0020)\n");
    set_val_u32 = 0x606C0020;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_MAPPING_INDEX 1st failed\n");
      return false;
    }

    usleep(50000);
    // 设置 TPDO2 mapping 第二个为实际扭矩(0x60770010)
    // printf("Set TPDO2 2nd (0x60770010)\n");
    set_val_u32 = 0x60770010;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_MAPPING_INDEX 2rd failed\n");
      return false;
    }

    usleep(50000);
    // 设置 TPDO2 mapping 第三个为实际电流(0x60780010)
    // printf("Set TPDO2 3rd (0x60780010)\n");
    set_val_u32 = 0x60780010;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_MAPPING_INDEX 3rd failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO2 mapping数量为3
    // printf("Set TPDO2 mapping num is 3 (0x1A00:00)\n");
    set_val_u8 = 0x03;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 使能TPDO2
    // printf("Enable TPDO2 (0x1801:01)\n");
    set_val_u32 = 0x00000280 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_PARAM_INDEX failed\n");
      return false;
    }
    usleep(50000);
    return true;
  } else if (index == 1) {
    uint8_t work_mode = 8;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO write SERVO_WORK_MODE_INDEX failed\n");
      return false;
    }
    usleep(50000);

    work_mode = 0;
    result = SDO_ReadRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO read SERVO_WORK_MODE_INDEX failed\n");
      return false;
    }

    if (work_mode != 8) {
      printf("EYou1 set CSP mode failed\n");
      return false;
    }
    usleep(50000);

    set_val_u16 = HEARTBEAT_CHK_PERIOD;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, HEARTBEAT_PERIOD_INDEX, 0x00, &set_val_u16, uint16);
    if (result != SDO_OK) {
      printf("EYou1 SDO write HEARTBEAT_PERIOD_INDEX failed\n");
      return false;
    }
    usleep(50000);

    set_val_u32 = 0x80;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SYNC_GENERATOR_INDEX, 0x00, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO write SYNC_GENERATOR_INDEX failed\n");
      return false;
    }
    usleep(50000);

    set_val_u32 = 4000;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SYNC_PERIOD_INDEX, 0x00, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO write SYNC_PERIOD_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 禁用RPDO1
    // printf("Disable RPDO1 (0x1400:01)\n");
    set_val_u32 = 0x80000200 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_PARAM_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 设置RPDO1 trans type
    // printf("Set RPDO1 Trans Type (0x1400:02)\n");
    set_val_u8 = 0x1;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_PARAM_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 设置RDO1 mapping，清空mapping
    // printf("Clear RPDO1 mapping (0x1600:00)\n");
    set_val_u8 = 0;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_MAPPING_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 设置RPDO1 mapping 第一个为控制字(0x60400010)
    // printf("Set RPDO1 1st (0x60400010) \n");
    set_val_u32 = 0x60400010;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_MAPPING_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // printf("Set RPDO1 2nd (0x60600008) \n");
    set_val_u32 = 0x60600008;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_MAPPING_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // printf("Set RPDO1 3rd (0x607A0020) \n");
    set_val_u32 = 0x607A0020;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_MAPPING_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 设置RPDO1 mapping数量为3
    // printf("Set RPDO1 mapping num is 3\n");
    set_val_u8 = 0x03;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_MAPPING_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 使能RPDO1
    // printf("Enable RPDO1 (0x1400:01)\n");
    set_val_u32 = 0x00000200 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_PARAM_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 禁用TPDO1
    // printf("Disable TPDO1 (0x1800:01)\n");
    set_val_u32 = 0x80000180 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_PARAM_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO1 trans type
    // printf("Set TPDO1 trans type (0x1800:02)\n");
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_PARAM_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO1 mapping，清空mapping
    // printf("Clear TPDO1 mapping (0x1A00:00)\n");
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_MAPPING_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置 TPDO1 mapping 第一个为当前位置(0x60640020)
    // printf("Set TPDO1 1st (0x60640020)\n");
    set_val_u32 = 0x60640020;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_MAPPING_INDEX 1st failed\n");
      return false;
    }

    usleep(50000);
    // 设置 TPDO1 mapping 第二个为真实位置(0x60410010)
    // printf("Set TPDO1 2nd (0x60410010)\n");
    set_val_u32 = 0x60410010;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_MAPPING_INDEX 2nd failed\n");
      return false;
    }

    usleep(50000);

    // 设置 TPDO1 mapping 第三个为控制模式(0x60610008)
    // printf("Set TPDO1 2nd (0x60610008)\n");
    set_val_u32 = 0x603F0010;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_MAPPING_INDEX 3rd failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO1 mapping数量为3
    // printf("Set TPDO1 mapping num is 3 (0x1A00:00)\n");
    set_val_u8 = 0x03;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_MAPPING_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 使能TPDO1
    // printf("Enable TPDO1 (0x1800:01)\n");
    set_val_u32 = 0x00000180 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_PARAM_INDEX failed\n");
      return false;
    }
    usleep(50000);

    // 禁用TPDO2
    // printf("Disable TPDO2 (0x1801:01)\n");
    set_val_u32 = 0x80000280 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_PARAM_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO2 trans type
    // printf("Set TPDO2 trans type (0x1800:02)\n");
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_PARAM_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO2 mapping，清空mapping
    // printf("Clear TPDO2 mapping (0x1A01:00)\n");
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_MAPPING_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 设置 TPDO2 mapping 第一个为当前速度(0x606C0020)
    // printf("Set TPDO2 1st (0x606C0020)\n");
    set_val_u32 = 0x606C0020;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_MAPPING_INDEX 1st failed\n");
      return false;
    }

    usleep(50000);
    // 设置 TPDO2 mapping 第二个为实际扭矩(0x60770010)
    // printf("Set TPDO2 2nd (0x60770010)\n");
    set_val_u32 = 0x60770010;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_MAPPING_INDEX 2rd failed\n");
      return false;
    }

    usleep(50000);
    // 设置 TPDO2 mapping 第三个为实际电流(0x60780010)
    // printf("Set TPDO2 3rd (0x60780010)\n");
    set_val_u32 = 0x60780010;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_MAPPING_INDEX 3rd failed\n");
      return false;
    }

    usleep(50000);
    // 设置TPDO2 mapping数量为3
    // printf("Set TPDO2 mapping num is 3 (0x1A00:00)\n");
    set_val_u8 = 0x03;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_MAPPING_INDEX failed\n");
      return false;
    }

    usleep(50000);
    // 使能TPDO2
    // printf("Enable TPDO2 (0x1801:01)\n");
    set_val_u32 = 0x00000280 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_PARAM_INDEX failed\n");
      return false;
    }
    usleep(50000);
    return true;
  } else {
    printf("Invalid EYou index\n");
    return false;
  }
}

void EYou_Setup(uint8_t index, uint8_t mode)
{
  int result = 0;
  uint32_t set_val_u32;
  uint8_t set_val_u8;
  uint32_t profiled_val;
  if (index == 0) {
    if (mode == 0) {
      uint8_t work_mode = 1;
      // printf("Set WORK_MODE (0x6060)\n");
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
      if (result != SDO_OK) {
        printf("EYou0 SDO write SERVO_WORK_MODE_INDEX failed\n");
      }
      usleep(50000);

      // printf("Get WORK_MODE (0x6060)\n");
      work_mode = 0;
      result = SDO_ReadRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
      if (result != SDO_OK) {
        printf("EYou0 SDO read SERVO_WORK_MODE_INDEX failed\n");
      }

      if (work_mode != POSITION_MODE) {
        printf("EYou0 set position mode failed\n");
      }
      usleep(50000);

      // printf("Set VELOCITY (0x6081)\n");
      // uint32_t set_val_u32 = (uint32_t)(EYOU0_DEFAULT_PROFILED_VELOCITY * 10000);
      set_val_u32 = 1000000;
      profiled_val = set_val_u32;
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, PROFILED_VELOCITY_INDEX, 0x00, &profiled_val, uint32);
      if (result != SDO_OK) {
        printf("EYou0 SDO Write PROFILED_VELOCITY_INDEX failed\n");
      }
      usleep(50000);

      // printf("Get VELOCITY (0x6081)\n");
      profiled_val = 0;
      result = SDO_ReadRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, PROFILED_VELOCITY_INDEX, 0x00, &profiled_val, uint32);
      if (result != SDO_OK) {
        printf("EYou0 SDO read PROFILED_VELOCITY_INDEX failed\n");
      }

      if (profiled_val != set_val_u32) {
        printf("EYou0 set profiled velocity to %d rpm failed\n", EYOU0_DEFAULT_PROFILED_VELOCITY);
      }
      usleep(50000);
      // printf("Set ACC (0x6083)\n");
      // set_val_u32 = (uint32_t)(EYOU0_DEFAULT_PROFILED_ACC * 10000);
      set_val_u32 = 1000000;
      profiled_val = set_val_u32;
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, PROFILED_ACC_INDEX, 0x00, &profiled_val, uint32);
      if (result != SDO_OK) {
        printf("EYou0 SDO Write PROFILED_ACC_INDEX failed\n");
      }
      usleep(50000);

      // printf("Get ACC (0x6083)");
      profiled_val = 0;
      result = SDO_ReadRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, PROFILED_ACC_INDEX, 0x00, &profiled_val, uint32);
      if (result != SDO_OK) {
        printf("EYou0 SDO read PROFILED_ACC_INDEX failed\n");
      }

      if (profiled_val != set_val_u32) {
        printf("EYou0 set profiled acceleration to %d rpm failed\n", EYOU0_DEFAULT_PROFILED_ACC);
      }
      usleep(50000);
      // printf("Set DEC (0x6084)\n");
      // set_val_u32 = (uint32_t)(EYOU0_DEFAULT_PROFILED_DEC * 10000);
      set_val_u32 = 1000000;
      profiled_val = set_val_u32;
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, PROFILED_DEC_INDEX, 0x00, &profiled_val, uint32);
      if (result != SDO_OK) {
        printf("EYou0 SDO Write PROFILED_DEC_INDEX failed\n");
      }
      usleep(50000);

      // printf("Get DEC (0x6084)\n");
      profiled_val = 0;
      result = SDO_ReadRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, PROFILED_DEC_INDEX, 0x00, &profiled_val, uint32);
      if (result != SDO_OK) {
        printf("EYou0 SDO read PROFILED_DEC_INDEX failed\n");
      }

      if (profiled_val != set_val_u32) {
        printf("EYou0 set profiled deceleration to %d rpm failed\n", EYOU0_DEFAULT_PROFILED_DEC);
      }
      usleep(50000);
    } else if (mode == 1) {
      uint8_t work_mode = 8;
      // printf("Set WORK_MODE (0x6060)\n");
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
      if (result != SDO_OK) {
        printf("EYou0 SDO write SERVO_WORK_MODE_INDEX failed\n");
      }
      usleep(50000);

      // printf("Get WORK_MODE (0x6060)\n");
      work_mode = 0;
      result = SDO_ReadRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
      if (result != SDO_OK) {
        printf("EYou0 SDO read SERVO_WORK_MODE_INDEX failed\n");
      }

      if (work_mode != 8) {
        printf("EYou0 set CSP mode failed\n");
      }
      usleep(50000);

      set_val_u32 = 0x80;
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, SYNC_GENERATOR_INDEX, 0x00, &set_val_u32, uint32);
      if (result != SDO_OK) {
        printf("EYou0 SDO write SYNC_GENERATOR_INDEX failed\n");
      }
      usleep(50000);

      set_val_u32 = 4000;
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, SYNC_PERIOD_INDEX, 0x00, &set_val_u32, uint32);
      if (result != SDO_OK) {
        printf("EYou0 SDO write SYNC_PERIOD_INDEX failed\n");
      }
      usleep(50000);
    } else {
      printf("Invalid work mode.\n");
      return;
    }
    // 禁用RPDO1
    // printf("Disable RPDO1 (0x1400:01)\n");
    set_val_u32 = 0x80000200 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_PARAM_INDEX failed\n");
    }
    usleep(50000);

    if (mode == 0) {
      // 设置RPDO1 trans type
      // printf("Set RPDO1 Trans Type (0x1400:02)\n");
      set_val_u8 = 0xFF;
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
      if (result != SDO_OK) {
        printf("EYou0 SDO Write RPDO1_PARAM_INDEX failed\n");
      }
      usleep(50000);
    } else if (mode == 1) {
      // 设置RPDO1 trans type
      printf("Set RPDO1 Trans Type (0x1400:02)\n");
      set_val_u8 = 0x1;
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
      if (result != SDO_OK) {
        printf("EYou0 SDO Write RPDO1_PARAM_INDEX failed\n");
      }
      usleep(50000);
    }

    // 设置RDO1 mapping，清空mapping
    printf("Clear RPDO1 mapping (0x1600:00)\n");
    set_val_u8 = 0;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_MAPPING_INDEX failed\n");
    }
    usleep(50000);

    // 设置RPDO1 mapping 第一个为控制字(0x60400010)
    printf("Set RPDO1 1st (0x60400010) \n");
    set_val_u32 = 0x60400010;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_MAPPING_INDEX failed\n");
    }
    usleep(50000);

    // 设置RPDO1 mapping数量为1
    printf("Set RPDO1 mapping num is 1\n");
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_MAPPING_INDEX failed\n");
    }
    usleep(50000);

    // 使能RPDO1
    printf("Enable RPDO1 (0x1400:01)\n");
    set_val_u32 = 0x00000200 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO1_PARAM_INDEX failed\n");
    }
    usleep(50000);

    // 禁用 RPDO2
    printf("Disable RPDO2 (0x1401:01)\n");
    set_val_u32 = 0x80000300 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO2_PARAM_INDEX failed\n");
    }
    usleep(50000);

    if (mode == 0) {
      // 设置RPDO2 trans type
      printf("Set RPDO2 Trans Type (0x1401:02)\n");
      set_val_u8 = 0xFF;
      // set_val_u8 = 1;
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
      if (result != SDO_OK) {
        printf("EYou0 SDO Write RPDO2_PARAM_INDEX failed\n");
      }
    } else if (mode == 1) {
      // 设置RPDO2 trans type
      printf("Set RPDO2 Trans Type (0x1401:02)\n");
      set_val_u8 = 1;
      result = SDO_WriteRequest(
        &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
      if (result != SDO_OK) {
        printf("EYou0 SDO Write RPDO2_PARAM_INDEX failed\n");
      }
    }

    usleep(50000);
    // 设置RPDO2 mapping，清空mapping
    printf("Clear RPDO2 mapping (0x1601:00)\n");
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO2_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置RPDO2 mapping 第一个为目标位置(0x60810020)
    printf("Set RPDO2 1st (0x607A0020) \n");
    set_val_u32 = 0x607A0020;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO2_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置RPDO2 mapping 第二个为目标速度(0x60810020)
    printf("Set RPDO2 2nd (0x60810020) \n");
    set_val_u32 = 0x60810020;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO2_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO2_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置RPDO2 mapping数量为2
    printf("Set RPDO2 mapping num is 2 \n");
    set_val_u8 = 0x02;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO2_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 使能RPDO2
    printf("Enable RPDO2 (0x1401:01)\n");
    set_val_u32 = 0x00000300 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, RPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write RPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    // 禁用TPDO1
    printf("Disable TPDO1 (0x1800:01)\n");
    set_val_u32 = 0x80000180 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_PARAM_INDEX failed\n");
    }

    usleep(50000);
    // 设置TPDO1 trans type
    printf("Set TPDO1 trans type (0x1800:02)\n");
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_PARAM_INDEX failed\n");
    }

    usleep(50000);
    // 设置TPDO1 mapping，清空mapping
    printf("Clear TPDO1 mapping (0x1A00:00)\n");
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置 TPDO1 mapping 第一个为状态字(0x60410010)
    printf("Set TPDO1 1st (0x60410010)\n");
    set_val_u32 = 0x60410010;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置 TPDO1 mapping 第二个为真实位置(0x6064020)
    printf("Set TPDO1 1st (0x60640020)\n");
    set_val_u32 = 0x60640020;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置TPDO1 mapping数量为2
    printf("Set TPDO1 mapping num is 2 (0x1A00:00)\n");
    set_val_u8 = 0x02;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 使能TPDO1
    printf("Enable TPDO1 (0x1800:01)\n");
    set_val_u32 = 0x00000180 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u32 = 0x80000280 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u32 = 0x606C0020;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u32 = 0x00000280 + EYOU0_NODE_ID;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO2_PARAM_INDEX failed\n");
    }
  } else if (index == 1) {
    // printf("Set WORK_MODE (0x6060)\n");
    uint8_t work_mode = 1;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO write SERVO_WORK_MODE_INDEX failed\n");
    }
    usleep(50000);

    // printf("Get WORK_MODE (0x6060)\n");
    work_mode = 0;
    result = SDO_ReadRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO read SERVO_WORK_MODE_INDEX failed\n");
    }

    if (work_mode != POSITION_MODE) {
      printf("EYou1 set position mode failed\n");
    }
    usleep(50000);

    // printf("Set VELOCITY (0x6081)\n");
    // uint32_t set_val_u32 = (uint32_t)(EYOU0_DEFAULT_PROFILED_VELOCITY * 10000);
    uint32_t set_val_u32 = 1000000;
    uint32_t profiled_val = set_val_u32;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, PROFILED_VELOCITY_INDEX, 0x00, &profiled_val, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write PROFILED_VELOCITY_INDEX failed\n");
    }
    usleep(50000);

    // printf("Get VELOCITY (0x6081)\n");
    profiled_val = 0;
    result = SDO_ReadRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, PROFILED_VELOCITY_INDEX, 0x00, &profiled_val, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO read PROFILED_VELOCITY_INDEX failed\n");
    }

    if (profiled_val != set_val_u32) {
      printf("EYou1 set profiled velocity to %d rpm failed\n", EYOU1_DEFAULT_PROFILED_VELOCITY);
    }
    usleep(50000);
    // printf("Set ACC (0x6083)\n");
    // set_val_u32 = (uint32_t)(EYOU0_DEFAULT_PROFILED_ACC * 10000);
    set_val_u32 = 1000000;
    profiled_val = set_val_u32;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, PROFILED_ACC_INDEX, 0x00, &profiled_val, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write PROFILED_ACC_INDEX failed\n");
    }
    usleep(50000);

    // printf("Get ACC (0x6083)");
    profiled_val = 0;
    result = SDO_ReadRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, PROFILED_ACC_INDEX, 0x00, &profiled_val, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO read PROFILED_ACC_INDEX failed\n");
    }

    if (profiled_val != set_val_u32) {
      printf("EYou1 set profiled acceleration to %d rpm failed\n", EYOU1_DEFAULT_PROFILED_ACC);
    }
    usleep(50000);
    // printf("Set DEC (0x6084)\n");
    // set_val_u32 = (uint32_t)(EYOU0_DEFAULT_PROFILED_DEC * 10000);
    set_val_u32 = 1000000;
    profiled_val = set_val_u32;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, PROFILED_DEC_INDEX, 0x00, &profiled_val, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write PROFILED_DEC_INDEX failed\n");
    }
    usleep(50000);

    // printf("Get DEC (0x6084)\n");
    profiled_val = 0;
    result = SDO_ReadRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, PROFILED_DEC_INDEX, 0x00, &profiled_val, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO read PROFILED_DEC_INDEX failed\n");
    }

    if (profiled_val != set_val_u32) {
      printf("EYou1 set profiled deceleration to %d rpm failed\n", EYOU1_DEFAULT_PROFILED_DEC);
    }
    usleep(50000);

    // 禁用RPDO1
    // printf("Disable RPDO1 (0x1400:01)\n");
    set_val_u32 = 0x80000200 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_PARAM_INDEX failed\n");
    }
    usleep(50000);

    // 设置RPDO1 trans type
    // printf("Set RPDO1 Trans Type (0x1400:02)\n");
    uint8_t set_val_u8 = 0xFF;
    // uint8_t set_val_u8 = 0x1;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_PARAM_INDEX failed\n");
    }
    usleep(50000);

    // 设置RDO1 mapping，清空mapping
    printf("Clear RPDO1 mapping (0x1600:00)\n");
    set_val_u8 = 0;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_MAPPING_INDEX failed\n");
    }
    usleep(50000);

    // 设置RPDO1 mapping 第一个为控制字(0x60400010)
    printf("Set RPDO1 1st (0x60400010) \n");
    set_val_u32 = 0x60400010;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_MAPPING_INDEX failed\n");
    }
    usleep(50000);

    // 设置RPDO1 mapping数量为2
    printf("Set RPDO1 mapping num is 1\n");
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_MAPPING_INDEX failed\n");
    }
    usleep(50000);

    // 使能RPDO1
    printf("Enable RPDO1 (0x1400:01)\n");
    set_val_u32 = 0x00000200 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO1_PARAM_INDEX failed\n");
    }
    usleep(50000);

    // 禁用 RPDO2
    printf("Disable RPDO2 (0x1401:01)\n");
    set_val_u32 = 0x80000300 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO2_PARAM_INDEX failed\n");
    }
    usleep(50000);
    // 设置RPDO2 trans type
    printf("Set RPDO2 Trans Type (0x1401:02)\n");
    set_val_u8 = 0xFF;

    // set_val_u8 = 1;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    // 设置RPDO2 mapping，清空mapping
    printf("Clear RPDO2 mapping (0x1601:00)\n");
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO2_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置RPDO2 mapping 第一个为目标位置(0x60810020)
    printf("Set RPDO2 1st (0x607A0020) \n");
    set_val_u32 = 0x607A0020;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO2_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置RPDO2 mapping 第二个为目标速度(0x60810020)
    printf("Set RPDO2 2nd (0x60810020) \n");
    set_val_u32 = 0x60810020;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO2_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO2_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置RPDO2 mapping数量为2
    printf("Set RPDO2 mapping num is 2 \n");
    set_val_u8 = 0x02;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO2_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 使能RPDO2
    printf("Enable RPDO2 (0x1401:01)\n");
    set_val_u32 = 0x00000300 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, RPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write RPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    // 禁用TPDO1
    printf("Disable TPDO1 (0x1800:01)\n");
    set_val_u32 = 0x80000180 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_PARAM_INDEX failed\n");
    }

    usleep(50000);
    // 设置TPDO1 trans type
    printf("Set TPDO1 trans type (0x1800:02)\n");
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_PARAM_INDEX failed\n");
    }

    usleep(50000);
    // 设置TPDO1 mapping，清空mapping
    printf("Clear TPDO1 mapping (0x1A00:00)\n");
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置 TPDO1 mapping 第一个为状态字(0x60410010)
    printf("Set TPDO1 1st (0x60410010)\n");
    set_val_u32 = 0x60410010;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置 TPDO1 mapping 第二个为真实位置(0x6064020)
    printf("Set TPDO1 1st (0x60640020)\n");
    set_val_u32 = 0x60640020;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 设置TPDO1 mapping数量为2
    printf("Set TPDO1 mapping num is 2 (0x1A00:00)\n");
    set_val_u8 = 0x02;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou0 SDO Write TPDO1_MAPPING_INDEX failed\n");
    }

    usleep(50000);
    // 使能TPDO1
    printf("Enable TPDO1 (0x1800:01)\n");
    set_val_u32 = 0x00000180 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO1_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u32 = 0x80000280 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u32 = 0x606C0020;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u8 = 0x01;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_PARAM_INDEX failed\n");
    }

    usleep(50000);
    set_val_u32 = 0x00000280 + EYOU1_NODE_ID;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO Write TPDO2_PARAM_INDEX failed\n");
    }
  } else {
    printf("Invalid EYou index\n");
  }
}

int Eyou_Enable_PDO(uint8_t index)
{
  if (index == 0) {
    if (eyou0_lock) {
      return ENABLE_BUSY;
    }

    eyou0_lock = true;
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status != INVALID) {
        break;
      }
    }

    if (eyou0_curr_status == INVALID) {
      printf("EYou0 enable failed, GET_STATUS_failed.\n");
      eyou0_lock = false;
      return GET_STATUS_FAILED;
    }

    uint32_t size;
    ctrl_word_eyou0 = 0x06;
    size = 2;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);
    sendPDOevent(&EYou0_Ctrl_Data);
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status == READY_TO_SWITCH_ON) {
        break;
      }
    }

    if (eyou0_curr_status != READY_TO_SWITCH_ON) {
      printf("EYou0 enable failed, READY_SWITCH_ON_failed.\n");
      eyou0_lock = false;
      return READY_SWITCH_ON_FAILED;
    }
    usleep(5000);

    ctrl_word_eyou0 = 0x07;
    size = 2;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);
    sendPDOevent(&EYou0_Ctrl_Data);
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status == SWITCHED_ON) {
        break;
      }
    }

    if (eyou0_curr_status != SWITCHED_ON) {
      printf("EYou0 enable failed, SWITCHED_ON_failed.\n");
      eyou0_lock = false;
      return SWITCHED_ON_FAILED;
    }
    usleep(5000);

    ctrl_word_eyou0 = 0x0F;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);
    sendPDOevent(&EYou0_Ctrl_Data);
    for (int i = 0; i < 10; i++) {
      usleep(50000);
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status == OPERATION_ENABLED) {
        break;
      }
    }

    if (eyou0_curr_status != OPERATION_ENABLED) {
      printf("EYou0 enable failed, OPERATION_ENABLED_failed.\n");
      eyou0_lock = false;
      return OPERATION_ENABLED_FAILED;
    } else {
      printf("EYou0 current status is OPERATION_ENABLED, enable completed.\n");
    }

    eyou0_lock = false;
    return ENABLE_OK;
  } else if (index == 1) {
    if (eyou1_lock) {
      return ENABLE_BUSY;
    }

    eyou1_lock = true;
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status != INVALID) {
        break;
      }
    }

    if (eyou1_curr_status == INVALID) {
      printf("EYou1 enable failed, GET_STATUS_failed.\n");
      eyou1_lock = false;
      return GET_STATUS_FAILED;
    }

    uint32_t size;
    ctrl_word_eyou1 = 0x06;
    size = 2;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);
    sendPDOevent(&EYou1_Ctrl_Data);
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status == READY_TO_SWITCH_ON) {
        break;
      }
    }

    if (eyou1_curr_status != READY_TO_SWITCH_ON) {
      printf("EYou1 enable failed, READY_SWITCH_ON_failed.\n");
      eyou1_lock = false;
      return READY_SWITCH_ON_FAILED;
    }
    usleep(5000);

    ctrl_word_eyou1 = 0x07;
    size = 2;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);
    sendPDOevent(&EYou1_Ctrl_Data);
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status == SWITCHED_ON) {
        break;
      }
    }

    if (eyou1_curr_status != SWITCHED_ON) {
      printf("EYou1 enable failed, SWITCHED_ON_failed.\n");
      eyou0_lock = false;
      return SWITCHED_ON_FAILED;
    }
    usleep(5000);

    ctrl_word_eyou1 = 0x0F;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);
    sendPDOevent(&EYou1_Ctrl_Data);
    for (int i = 0; i < 10; i++) {
      usleep(50000);
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status == OPERATION_ENABLED) {
        break;
      }
    }

    if (eyou1_curr_status != OPERATION_ENABLED) {
      printf("EYou1 enable failed, OPERATION_ENABLED_failed.\n");
      eyou1_lock = false;
      return OPERATION_ENABLED_FAILED;
    } else {
      printf("EYou1 current status is OPERATION_ENABLED, enable completed.\n");
    }

    eyou1_lock = false;
    return ENABLE_OK;
  } else {
    printf("Invalid EYou index\n");
    return ENABLE_FAIL;
  }
}

int Eyou_Enable_CSP_PDO(uint8_t index)
{
  if (index == 0) {
    if (eyou0_lock) {
      return ENABLE_BUSY;
    }

    eyou0_lock = true;
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status != INVALID) {
        break;
      }
    }

    if (eyou0_curr_status == INVALID) {
      printf("EYou0 enable failed, GET_STATUS_failed.\n");
      eyou0_lock = false;
      return GET_STATUS_FAILED;
    }

    uint32_t size;
    ctrl_word_eyou0 = 0x06;
    size = 2;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS16 *)&size, RW);

    ctrl_mode_eyou0 = 0x08;
    size = 1;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2003, 0x00, &ctrl_mode_eyou0, (UNS8 *)&size, RW);
    sendOnePDOevent(&EYou0_Ctrl_Data, 0);
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status == READY_TO_SWITCH_ON) {
        break;
      }
    }

    if (eyou0_curr_status != READY_TO_SWITCH_ON) {
      printf("EYou0 enable failed, READY_SWITCH_ON_failed.\n");
      eyou0_lock = false;
      return READY_SWITCH_ON_FAILED;
    }
    usleep(5000);

    ctrl_word_eyou0 = 0x07;
    size = 2;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);
    // sendPDOevent(&EYou0_Ctrl_Data);
    sendOnePDOevent(&EYou0_Ctrl_Data, 0);
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status == SWITCHED_ON) {
        break;
      }
    }

    if (eyou0_curr_status != SWITCHED_ON) {
      printf("EYou0 enable failed, SWITCHED_ON_failed.\n");
      eyou0_lock = false;
      return SWITCHED_ON_FAILED;
    }
    usleep(5000);

    ctrl_word_eyou0 = 0x0F;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);
    // sendPDOevent(&EYou0_Ctrl_Data);
    sendOnePDOevent(&EYou0_Ctrl_Data, 0);
    for (int i = 0; i < 10; i++) {
      usleep(50000);
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status == OPERATION_ENABLED) {
        break;
      }
    }

    if (eyou0_curr_status != OPERATION_ENABLED) {
      printf("EYou0 enable failed, OPERATION_ENABLED_failed.\n");
      eyou0_lock = false;
      return OPERATION_ENABLED_FAILED;
    } else {
      printf("EYou0 current status is OPERATION_ENABLED, enable completed.\n");
    }

    eyou0_lock = false;
    return ENABLE_OK;
  } else if (index == 1) {
    if (eyou1_lock) {
      return ENABLE_BUSY;
    }

    eyou1_lock = true;
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status != INVALID) {
        break;
      }
    }

    if (eyou1_curr_status == INVALID) {
      printf("EYou1 enable failed, GET_STATUS_failed.\n");
      eyou1_lock = false;
      return GET_STATUS_FAILED;
    }

    uint32_t size;
    ctrl_word_eyou1 = 0x06;
    size = 2;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);

    ctrl_mode_eyou1 = 0x08;
    size = 1;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2003, 0x00, &ctrl_mode_eyou1, (UNS8 *)&size, RW);
    // sendPDOevent(&EYou1_Ctrl_Data);
    sendOnePDOevent(&EYou1_Ctrl_Data, 0);
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status == READY_TO_SWITCH_ON) {
        break;
      }
    }

    if (eyou1_curr_status != READY_TO_SWITCH_ON) {
      printf("EYou1 enable failed, READY_SWITCH_ON_failed.\n");
      eyou1_lock = false;
      return READY_SWITCH_ON_FAILED;
    }
    usleep(5000);

    ctrl_word_eyou1 = 0x07;
    size = 2;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);
    // sendPDOevent(&EYou1_Ctrl_Data);
    sendOnePDOevent(&EYou1_Ctrl_Data, 0);
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status == SWITCHED_ON) {
        break;
      }
    }

    if (eyou1_curr_status != SWITCHED_ON) {
      printf("EYou1 enable failed, SWITCHED_ON_failed.\n");
      eyou0_lock = false;
      return SWITCHED_ON_FAILED;
    }
    usleep(5000);

    ctrl_word_eyou1 = 0x0F;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);
    // sendPDOevent(&EYou1_Ctrl_Data);
    sendOnePDOevent(&EYou1_Ctrl_Data, 0);
    for (int i = 0; i < 10; i++) {
      usleep(50000);
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status == OPERATION_ENABLED) {
        break;
      }
    }

    if (eyou1_curr_status != OPERATION_ENABLED) {
      printf("EYou1 enable failed, OPERATION_ENABLED_failed.\n");
      eyou1_lock = false;
      return OPERATION_ENABLED_FAILED;
    } else {
      printf("EYou1 current status is OPERATION_ENABLED, enable completed.\n");
    }

    eyou1_lock = false;
    return ENABLE_OK;
  } else {
    printf("Invalid EYou index\n");
    return ENABLE_FAIL;
  }
}

int Eyou_Disable_SDO(uint8_t index)
{
  if (index == 0) {
    uint16_t ctrl_word = 0x0007;
    int result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
    if (result != SDO_OK) {
      printf("EYou0 SDO write SERVO_CTRL_WORD_INDEX 0x07 failed\n");
      return DISABLE_FAIL;
    }
    usleep(50000);

    ctrl_word = 0x0006;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
    if (result != SDO_OK) {
      printf("EYou0 SDO write SERVO_CTRL_WORD_INDEX 0x06 failed\n");
      return DISABLE_FAIL;
    }
    usleep(50000);

    ctrl_word = 0x0000;
    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
    if (result != SDO_OK) {
      printf("EYou0 SDO write SERVO_CTRL_WORD_INDEX 0x00 failed\n");
      return DISABLE_FAIL;
    }
    usleep(50000);

    uint16_t status_word = 0;
    result = SDO_ReadRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_STATUS_WORD_INDEX, 0x00, &status_word, uint16);
    if (result != SDO_OK) {
      printf("EYou0 SDO read SERVO_STATUS_WORD_INDEX failed\n");
      return DISABLE_FAIL;
    }

    if ((status_word & 0x004F) == 0x0040) {
      printf("EYou0 disabled\n");
      return DISABLE_OK;
    } else {
      printf("EYou0 disable failed\n");
      return DISABLE_FAIL;
    }
  } else if (index == 1) {
    uint16_t ctrl_word = 0x0007;
    int result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
    if (result != SDO_OK) {
      printf("EYou1 SDO write SERVO_CTRL_WORD_INDEX 0x07 failed\n");
      return DISABLE_FAIL;
    }
    usleep(50000);

    ctrl_word = 0x0006;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
    if (result != SDO_OK) {
      printf("EYou1 SDO write SERVO_CTRL_WORD_INDEX 0x06 failed\n");
      return DISABLE_FAIL;
    }
    usleep(50000);

    ctrl_word = 0x0000;
    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
    if (result != SDO_OK) {
      printf("EYou1 SDO write SERVO_CTRL_WORD_INDEX 0x00 failed\n");
      return DISABLE_FAIL;
    }
    usleep(50000);

    uint16_t status_word = 0;
    result = SDO_ReadRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SERVO_STATUS_WORD_INDEX, 0x00, &status_word, uint16);
    if (result != SDO_OK) {
      printf("EYou1 SDO read SERVO_STATUS_WORD_INDEX failed\n");
    }

    if ((status_word & 0x004F) == 0x0040) {
      printf("EYou1 disabled\n");
      return DISABLE_OK;
    } else {
      printf("EYou1 disable failed\n");
      return DISABLE_FAIL;
    }
  } else {
    printf("Invalid EYou index\n");
    return DISABLE_FAIL;
  }
}

int Eyou_Disable_CSP_PDO(uint8_t index)
{
  if (index == 0) {
    if (eyou0_lock) {
      return ENABLE_BUSY;
    }

    eyou0_lock = true;
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status != INVALID) {
        break;
      }
    }

    if (eyou0_curr_status == INVALID) {
      printf("EYou0 disable failed, GET_STATUS failed.\n");
      eyou0_lock = false;
      return GET_STATUS_FAILED;
    }

    uint32_t size;
    ctrl_word_eyou0 = 0x06;
    size = 2;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS16 *)&size, RW);

    ctrl_mode_eyou0 = 0x08;
    size = 1;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2003, 0x00, &ctrl_mode_eyou0, (UNS8 *)&size, RW);
    sendOnePDOevent(&EYou0_Ctrl_Data, 0);
    for (int i = 0; i < 10; i++) {
      usleep(5000);
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status == READY_TO_SWITCH_ON) {
        break;
      }
    }

    if (eyou0_curr_status != READY_TO_SWITCH_ON) {
      printf("EYou0 disabled failed, READY_SWITCH_ON failed.\n");
      eyou0_lock = false;
      return READY_SWITCH_ON_FAILED;
    }

    ctrl_word_eyou0 = 0x00;
    size = 2;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);
    sendOnePDOevent(&EYou0_Ctrl_Data, 0);
    for (int i = 0; i < 10; i++) {
      usleep(5000);
      Get_Parse_StatusWord(2);
      if (eyou0_curr_status == SWITCH_ON_DISABLED) {
        break;
      }
    }

    if (eyou0_curr_status != SWITCH_ON_DISABLED) {
      printf("EYou0 disable failed,SWITCH_ON_DISABLED failed.\n");
      eyou0_lock = false;
      return SWITCH_ON_DISABLED_FAILED;
    } else {
      printf("EYou0 current status is SWITCHED_ON_DISABLED,disable completed.\n");
      eyou0_lock = false;
      return DISABLE_OK;
    }
  } else if (index == 1) {
    if (eyou1_lock) {
      return ENABLE_BUSY;
    }

    eyou1_lock = true;
    for (int i = 0; i < 10; i++) {
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status != INVALID) {
        break;
      }
    }

    if (eyou1_curr_status == INVALID) {
      printf("EYou1 disable failed, GET_STATUS failed.\n");
      eyou1_lock = false;
      return GET_STATUS_FAILED;
    }

    uint32_t size;
    ctrl_word_eyou1 = 0x06;
    size = 2;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS16 *)&size, RW);

    ctrl_mode_eyou1 = 0x08;
    size = 1;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2003, 0x00, &ctrl_mode_eyou1, (UNS8 *)&size, RW);
    sendOnePDOevent(&EYou1_Ctrl_Data, 0);
    for (int i = 0; i < 10; i++) {
      usleep(5000);
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status == READY_TO_SWITCH_ON) {
        break;
      }
    }

    if (eyou1_curr_status != READY_TO_SWITCH_ON) {
      printf("EYou1 disabled failed, READY_SWITCH_ON failed.\n");
      eyou1_lock = false;
      return READY_SWITCH_ON_FAILED;
    }

    ctrl_word_eyou1 = 0x00;
    size = 2;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);
    sendOnePDOevent(&EYou1_Ctrl_Data, 0);
    for (int i = 0; i < 10; i++) {
      usleep(5000);
      Get_Parse_StatusWord(3);
      if (eyou1_curr_status == SWITCH_ON_DISABLED) {
        break;
      }
    }

    if (eyou1_curr_status != SWITCH_ON_DISABLED) {
      printf("EYou1 disable failed,SWITCH_ON_DISABLED failed.\n");
      eyou1_lock = false;
      return SWITCH_ON_DISABLED_FAILED;
    } else {
      printf("EYou1 current status is SWITCHED_ON_DISABLED,disable completed.\n");
      eyou1_lock = false;
      return DISABLE_OK;
    }
  } else {
    printf("Invalid EYou index\n");
    return ENABLE_FAIL;
  }
}

void EYou_ClrFlt_PDO(uint8_t index)
{
  uint32_t size;
  if (index == 0) {
    ctrl_word_eyou0 = 0x80;
    size = 2;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS16 *)&size, RW);

    ctrl_mode_eyou0 = 0x08;
    size = 1;
    writeLocalDict(&EYou0_Ctrl_Data, 0x2003, 0x00, &ctrl_mode_eyou0, (UNS8 *)&size, RW);
    sendOnePDOevent(&EYou0_Ctrl_Data, 0);
  } else if (index == 1) {
    ctrl_word_eyou1 = 0x80;
    size = 2;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS16 *)&size, RW);

    ctrl_mode_eyou1 = 0x08;
    size = 1;
    writeLocalDict(&EYou1_Ctrl_Data, 0x2003, 0x00, &ctrl_mode_eyou1, (UNS8 *)&size, RW);
    sendOnePDOevent(&EYou1_Ctrl_Data, 0);
  } else {
    printf("Invalid index\n");
  }
}

void EYou0_MovPos_SDO(float degree)
{
  uint32_t set_val_u32 = (uint32_t)(degree * 10000);
  uint32_t profiled_val = set_val_u32;
  int result =
    SDO_WriteRequest(&EYou0_Ctrl_Data, EYOU0_NODE_ID, 0x607A, 0x00, &profiled_val, uint32);
  if (result != SDO_OK) {
    printf("EYou0 SDO Write TARGET_POS failed\n");
  }

  uint16_t ctrlWord = 0x2F;
  result = SDO_WriteRequest(&EYou0_Ctrl_Data, EYOU0_NODE_ID, 0x6040, 0x00, &ctrlWord, uint16);
  if (result != SDO_OK) {
    printf("EYou0 SDO Write CTRL_WORD failed\n");
  }

  ctrlWord = 0x3F;
  result = SDO_WriteRequest(&EYou0_Ctrl_Data, EYOU0_NODE_ID, 0x6040, 0x00, &ctrlWord, uint16);
  if (result != SDO_OK) {
    printf("EYou0 SDO Write CTRL_WORD failed\n");
  }

  usleep(5000);
}

void EYou0_MovPos_PDO(float degree)
{
  uint32_t size;

  ctrl_word_eyou0 = 0x2F;
  writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);
  sendPDOevent(&EYou0_Ctrl_Data);

  target_pos_eyou0 = (uint32_t)(degree * 10000);
  size = 4;
  writeLocalDict(&EYou0_Ctrl_Data, 0x2001, 0x00, &target_pos_eyou0, (UNS32 *)&size, RW);
  target_vel_eyou0 = 1000000;
  writeLocalDict(&EYou0_Ctrl_Data, 0x2002, 0x00, &target_vel_eyou0, (UNS32 *)&size, RW);
  sendPDOevent(&EYou0_Ctrl_Data);

  ctrl_word_eyou0 = 0x3F;
  size = 2;
  writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);

  sendPDOevent(&EYou0_Ctrl_Data);
  sendSYNC(&EYou0_Ctrl_Data);
}

void EYou1_MovPos_PDO(float degree)
{
  uint32_t size;

  ctrl_word_eyou1 = 0x2F;
  writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);
  sendPDOevent(&EYou1_Ctrl_Data);

  target_pos_eyou1 = (uint32_t)(degree * 10000);
  size = 4;
  writeLocalDict(&EYou1_Ctrl_Data, 0x2001, 0x00, &target_pos_eyou1, (UNS32 *)&size, RW);
  target_vel_eyou1 = 1000000;
  writeLocalDict(&EYou1_Ctrl_Data, 0x2002, 0x00, &target_vel_eyou1, (UNS32 *)&size, RW);
  sendPDOevent(&EYou1_Ctrl_Data);

  ctrl_word_eyou1 = 0x3F;
  size = 2;
  writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);

  sendPDOevent(&EYou1_Ctrl_Data);
  sendSYNC(&EYou1_Ctrl_Data);
}

bool EYou_ResetPos_SDO(uint8_t index)
{
  uint32_t actual_pos = 0;
  int result = 0;
  if (index == 0) {
    result = SDO_ReadRequest(&EYou0_Ctrl_Data, EYOU0_NODE_ID, 0x6064, 0x00, &actual_pos, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO read actual position(0x6064) failed\n");
      return false;
    }
    // else {
    //   printf("EYou0 actual position(0x6064):0x%x\n", actual_pos);
    // }
    usleep(5000);

    result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, TARGET_POS_INDEX, 0x00, &actual_pos, uint32);
    if (result != SDO_OK) {
      printf("EYou0 SDO reset target position(0x607A) failed\n");
      return false;
    }
    // else {
    //   printf("EYou0 reset taget position(0x607A):0x%x\n", actual_pos);
    // }

    target_pos_eyou0 = actual_pos;

    return true;
  } else if (index == 1) {
    actual_pos = 0;
    SDO_ReadRequest(&EYou1_Ctrl_Data, EYOU1_NODE_ID, 0x6064, 0x00, &actual_pos, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO read actual position(0x6064) failed\n");
      return false;
    }
    // else {
    //   printf("EYou1 actual position(0x6064):0x%x\n", actual_pos);
    // }
    usleep(5000);

    result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, TARGET_POS_INDEX, 0x00, &actual_pos, uint32);
    if (result != SDO_OK) {
      printf("EYou1 SDO reset target position(0x607A) failed\n");
      return false;
    }
    // else {
    //   printf("EYou1 reset taget position(0x607A):0x%x\n", actual_pos);
    // }

    target_pos_eyou1 = actual_pos;

    return true;
  } else {
    printf("Invalid index\n");
  }
}

void EYou0_SetTargetPosPlus_PDO(uint32_t pulse)
{
  uint32_t size = 2;
  ctrl_word_eyou0 = 0x1F;
  writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);

  target_pos_eyou0 += pulse;
  size = 4;
  writeLocalDict(&EYou0_Ctrl_Data, 0x2001, 0x00, &target_pos_eyou0, (UNS32 *)&size, RW);

  sendPDOevent(&EYou0_Ctrl_Data);
  // sendSYNC(&EYou0_Ctrl_Data);
}

void EYou0_SetTargetPosMinus_PDO(uint32_t pulse)
{
  uint32_t size = 2;
  ctrl_word_eyou0 = 0x1F;
  writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);

  target_pos_eyou0 -= pulse;
  size = 4;
  writeLocalDict(&EYou0_Ctrl_Data, 0x2001, 0x00, &target_pos_eyou0, (UNS32 *)&size, RW);
  sendPDOevent(&EYou0_Ctrl_Data);
  // sendSYNC(&EYou0_Ctrl_Data);
}

void EYou1_SetTargetPosPlus_PDO(uint32_t pulse)
{
  uint32_t size = 2;
  ctrl_word_eyou1 = 0x1F;
  writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);

  target_pos_eyou1 += pulse;
  size = 4;
  writeLocalDict(&EYou1_Ctrl_Data, 0x2001, 0x00, &target_pos_eyou1, (UNS32 *)&size, RW);

  sendPDOevent(&EYou1_Ctrl_Data);
  // sendSYNC(&EYou1_Ctrl_Data);
}

void EYou1_SetTargetPosMinus_PDO(uint32_t pulse)
{
  uint32_t size = 2;
  ctrl_word_eyou0 = 0x1F;
  writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);

  target_pos_eyou1 -= pulse;
  size = 4;
  writeLocalDict(&EYou1_Ctrl_Data, 0x2001, 0x00, &target_pos_eyou1, (UNS32 *)&size, RW);
  sendPDOevent(&EYou1_Ctrl_Data);
  // sendSYNC(&EYou1_Ctrl_Data);
}

void EYou_Clr_Fault_CWord_SDO(uint8_t index)
{
  uint16_t cur_ctrl_word = 0x80;
  if (index == 0) {
    int result = SDO_WriteRequest(
      &EYou0_Ctrl_Data, EYOU0_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &cur_ctrl_word, uint16);
    if (result != SDO_OK) {
      printf("EYou0 CLEAR ERROR failed.\n");
    }
  } else if (index == 1) {
    int result = SDO_WriteRequest(
      &EYou1_Ctrl_Data, EYOU1_NODE_ID, SERVO_CTRL_WORD_INDEX, 0x00, &cur_ctrl_word, uint16);
    if (result != SDO_OK) {
      printf("EYou1 CLEAR ERROR failed.\n");
    }
  }
}

void EYou0_CSP_Mov(int32_t pos, uint32_t pulse)
{
  if (abs(pos - (int32_t)(target_pos_eyou0)) < 5) {
    return;
  }
  if (pos > (int32_t)(target_pos_eyou0)) {
    if (pos - (int32_t)(target_pos_eyou0) > pulse) {
      EYou0_SetTargetPosPlus_PDO(pulse);
    } else {
      EYou0_SetTargetPosPlus_PDO(pos - (int32_t)(target_pos_eyou0));
    }
  } else if (pos < (int32_t)(target_pos_eyou0)) {
    if ((int32_t)(target_pos_eyou0)-pos > pulse) {
      EYou0_SetTargetPosMinus_PDO(pulse);
    } else {
      EYou0_SetTargetPosMinus_PDO(target_pos_eyou0 - pos);
    }
  }
}

void EYou0_CSP_Mov_PDO(int32_t pos)
{
  if (abs(pos - (int32_t)(target_pos_eyou0)) < 5) {
    return;
  }
  uint32_t size = 2;
  ctrl_word_eyou0 = 0x1F;
  writeLocalDict(&EYou0_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou0, (UNS32 *)&size, RW);

  target_pos_eyou0 = pos;
  size = 4;
  writeLocalDict(&EYou0_Ctrl_Data, 0x2001, 0x00, &target_pos_eyou0, (UNS32 *)&size, RW);

  sendPDOevent(&EYou0_Ctrl_Data);
}

void EYou1_CSP_Mov(int32_t pos, uint32_t pulse)
{
  if (abs(pos - (int32_t)(target_pos_eyou1)) < 5) {
    return;
  }
  if (pos > (int32_t)(target_pos_eyou1)) {
    if (pos - (int32_t)(target_pos_eyou1) > pulse) {
      EYou1_SetTargetPosPlus_PDO(pulse);
    } else {
      EYou1_SetTargetPosPlus_PDO(pos - (int32_t)(target_pos_eyou1));
    }
  } else if (pos < (int32_t)(target_pos_eyou1)) {
    if ((int32_t)(target_pos_eyou1)-pos > pulse) {
      EYou1_SetTargetPosMinus_PDO(pulse);
    } else {
      EYou1_SetTargetPosMinus_PDO(target_pos_eyou1 - pos);
    }
  }
}

void EYou1_CSP_Mov_PDO(int32_t pos)
{
  if (abs(pos - (int32_t)(target_pos_eyou1)) < 5) {
    return;
  }
  uint32_t size = 2;
  ctrl_word_eyou1 = 0x1F;
  writeLocalDict(&EYou1_Ctrl_Data, 0x2000, 0x00, &ctrl_word_eyou1, (UNS32 *)&size, RW);

  target_pos_eyou1 = pos;
  size = 4;
  writeLocalDict(&EYou1_Ctrl_Data, 0x2001, 0x00, &target_pos_eyou1, (UNS32 *)&size, RW);

  sendPDOevent(&EYou1_Ctrl_Data);
}

void Master_Send_Sync() { sendSYNC(&ZeroErr_Ctrl_Data); }

int32_t ZeroErr_RealPos_Get() { return pos_actual_val_zeroerr; }

int32_t ZeroErr_RealVel_Get() { return velocity_actual_value; }

int16_t ZeroErr_RealCurr_Get() { return current_actual_val_zeroerr; }

int16_t ZeroErr_RealTor_Get() { return torque_actual_val_zeroerr; }

int16_t ZeroErr_ErrCode_Get() { return errorcode_zeroerr; }

uint16_t ZeroErr_StatusWord_Get() { return status_word_zeroerr; }

int32_t Kinco_RealPos_Get() { return Position_actual_value; }

int32_t Kinco_RealVel_Get() { return Velocity_actual_value; }

int16_t Kinco_RealCurr_Get() { return Current_actual_value; }

int16_t Kinco_RealTor_Get() { return Torque_actual_value; }

int16_t Kinco_ErrCode_Get() { return Errorcode; }

uint16_t Kinco_StatusWord_Get() { return Statusword; }

int32_t EYou0_RealPos_Get() { return Position_actual_value_eyou0; }

int32_t EYou1_RealPos_Get() { return Position_actual_value_eyou1; }

int32_t EYou0_RealVel_Get() { return Velocity_actual_value_eyou0; }

int16_t EYou0_RealCurr_Get() { return Current_actual_value_eyou0; }

int16_t EYou0_RealTor_Get() { return Torque_actual_value_eyou0; }

int16_t EYou0_ErrCode_Get() { return Errorcode_eyou0; }

uint16_t EYou0_StatusWord_Get() { return Statusword_eyou0; }

int32_t EYou1_RealVel_Get() { return Velocity_actual_value_eyou1; }

int16_t EYou1_RealCurr_Get() { return Current_actual_value_eyou1; }

int16_t EYou1_RealTor_Get() { return Torque_actual_value_eyou1; }

int16_t EYou1_ErrCode_Get() { return Errorcode_eyou1; }

uint16_t EYou1_StatusWord_Get() { return Statusword_eyou1; }

void heart_beat_error(CO_Data * d, UNS8 nodeId) { printf("Node %d heartbeat lost!\n", nodeId); }

void register_heartbeat_error(void)
{
  printf("Register heartbeat error\n");
  RegisterSetODentryCallBack(&ZeroErr_Ctrl_Data, 0x1016, 0x00, heart_beat_error);
  RegisterSetODentryCallBack(&Kinco_Ctrl_Data, 0x1016, 0x00, heart_beat_error);
  RegisterSetODentryCallBack(&EYou0_Ctrl_Data, 0x1016, 0x00, heart_beat_error);
  RegisterSetODentryCallBack(&EYou1_Ctrl_Data, 0x1016, 0x00, heart_beat_error);

  UNS32 value = (1 << 16) | 1000;
  writeLocalDict(&ZeroErr_Ctrl_Data, 0x1016, 1, &value, sizeof(value), 0);

  value = (2 << 16) | 1000;
  writeLocalDict(&Kinco_Ctrl_Data, 0x1016, 1, &value, sizeof(value), 0);

  value = (3 << 16) | 1000;
  writeLocalDict(&EYou0_Ctrl_Data, 0x1016, 1, &value, sizeof(value), 0);

  value = (4 << 16) | 1000;
  writeLocalDict(&EYou1_Ctrl_Data, 0x1016, 1, &value, sizeof(value), 0);
}
