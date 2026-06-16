#include "leadshine_drv.h"

static uint8_t CAN0_PORT = 0;
static uint8_t CAN1_PORT = 1;

const static servo_ctrl_info_t servo_ctrl_info[4] = {
    {
        .name = "ls_head_pitch",
        .lock = false,
        .node_id = LS_HP_NODE_ID,
        .p_ctrl_mode = &ls_hp_ctrl_mode,
        .p_ctrl_word = &ls_hp_ctrl_word,
        .p_current_actual_val = &ls_hp_current_actual_value,
        .p_error_code = &ls_hp_error_code,
        .p_od = &LS_HP_Ctrl_Data,
        .p_pos_actual_val = &ls_hp_position_actual_value,
        .p_status_word = &ls_hp_status_word,
        .p_target_pos = &ls_hp_target_pos,
        .p_torque_actual_val = &ls_hp_torque_actual_value,
        .p_vel_actual_val = &ls_hp_velocity_actual_value,
    },
    {
        .name = "ls_head_rotate",
        .lock = false,
        .node_id = LS_HR_NODE_ID,
        .p_ctrl_mode = &ls_hr_ctrl_mode,
        .p_ctrl_word = &ls_hr_ctrl_word,
        .p_current_actual_val = &ls_hr_current_actual_value,
        .p_error_code = &ls_hr_error_code,
        .p_od = &LS_HR_Ctrl_Data,
        .p_pos_actual_val = &ls_hr_position_actual_value,
        .p_status_word = &ls_hr_status_word,
        .p_target_pos = &ls_hr_target_pos,
        .p_torque_actual_val = &ls_hr_torque_actual_value,
        .p_vel_actual_val = &ls_hr_velocity_actual_value,
    },
    {
        .name = "ls_waist_pitch",
        .lock = false,
        .node_id = LS_WP_NODE_ID,
        .p_ctrl_mode = &ls_wp_ctrl_mode,
        .p_ctrl_word = &ls_wp_ctrl_word,
        .p_current_actual_val = &ls_wp_current_actual_value,
        .p_error_code = &ls_wp_error_code,
        .p_od = &LS_WP_Ctrl_Data,
        .p_pos_actual_val = &ls_wp_position_actual_value,
        .p_status_word = &ls_wp_status_word,
        .p_target_pos = &ls_wp_target_pos,
        .p_torque_actual_val = &ls_wp_torque_actual_value,
        .p_vel_actual_val = &ls_wp_velocity_actual_value,
    },
    {
        .name = "ls_waist_lift",
        .lock = false,
        .node_id = LS_WL_NODE_ID,
        .p_ctrl_mode = &ls_wl_ctrl_mode,
        .p_ctrl_word = &ls_wl_ctrl_word,
        .p_current_actual_val = &ls_wl_current_actual_value,
        .p_error_code = &ls_wl_error_code,
        .p_od = &LS_WL_Ctrl_Data,
        .p_pos_actual_val = &ls_wl_position_actual_value,
        .p_status_word = &ls_wl_status_word,
        .p_target_pos = &ls_wl_target_pos,
        .p_torque_actual_val = &ls_wl_torque_actual_value,
        .p_vel_actual_val = &ls_wl_velocity_actual_value,
    },
};

static bool leadshine_lock[4] = {false, false, false, false};

bool set_work_node(CO_Data *d, uint8_t mode, uint8_t node_id)
{
  int result = 0;
  uint8_t work_mode = mode;
  result = SDO_WriteRequest(d, node_id, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
  printf("result:%d\n", result);
  if (result != SDO_OK) {
    printf("SDO write SERVO_WORK_MODE_INDEX failed\n");
    return false;
  }

  // printf("Get WORK_MODE (0x6060)\n");
  work_mode = 0;
  result = SDO_ReadRequest(d, node_id, SERVO_WORK_MODE_INDEX, 0x00, &work_mode, uint8);
  if (result != SDO_OK) {
    printf("SDO read SERVO_WORK_MODE_INDEX failed\n");
    return false;
  }

  if (work_mode != mode) {
    printf("Set work mode failed\n");
    return false;
  }
  
  return true;
}

bool set_heartbeat_period(CO_Data* d, uint8_t node_id) 
{
  uint16_t set_val_u16 = HEARTBEAT_CHK_PERIOD;
  int result = 0;
  result = SDO_WriteRequest(d, node_id, HEARTBEAT_PERIOD_INDEX, 0x00,
                            &set_val_u16, uint16);
  if (result != SDO_OK) {
    printf("SDO write HEARTBEAT_PERIOD_INDEX failed\n");
    return false;
  }

  return true;
}

bool set_sync_id(CO_Data* d, uint8_t node_id) 
{
  uint32_t set_val_u32 = 0x80;
  int result = 0;
  result = SDO_WriteRequest(d, node_id, SYNC_GENERATOR_INDEX, 0x00,
                            &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("SDO write SYNC_GENERATOR_INDEX failed\n");
    return false;
  }
  else
  {
    return true;
  }
}

bool set_sync_period(CO_Data* d, uint8_t node_id) 
{
  uint32_t set_val_u32 = CSP_SYNC_PERIOD;
  int result = 0;
  result = SDO_WriteRequest(d, node_id, SYNC_PERIOD_INDEX, 0x00, &set_val_u32,
                            uint32);
  if (result != SDO_OK) {
    printf("SDO write SYNC_PERIOD_INDEX failed\n");
    return false;
  }
  else
  {
    return true;
  }
}

bool set_rpdo1_cfg(CO_Data* d, uint8_t node_id)
{
  // 禁用RPDO1
  int result = 0;
  uint32_t set_val_u32 = 0x80000200 + node_id;
  result = SDO_WriteRequest(d, node_id, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("SDO Write RPDO1_PARAM_INDEX 1st param(DISABLE) failed\n");
    return false;
  }

  // 设置RPDO1 trans type
  uint8_t set_val_u8 = 0x1;
  result = SDO_WriteRequest(d, node_id, RPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("SDO Write RPDO1_PARAM_INDEX 2nd param(TRANS_TYPE) failed\n");
    return false;
  }

  // 设置RDO1 mapping，清空mapping
  set_val_u8 = 0;
  result = SDO_WriteRequest(d, node_id, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("SDO Write RPDO1_MAPPING_INDEX clear mapping failed\n");
    return false;
  }

  // 设置RPDO1 mapping 1st参数为控制字(0x60400010)
  set_val_u32 = 0x60400010;
  result = SDO_WriteRequest(d, node_id, RPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("SDO Write RPDO1_MAPPING_INDEX 1st mapping failed\n");
    return false;
  }

  // 设置RPDO1 mapping 2nd为工作模式(0x60600008)
  set_val_u32 = 0x60600008;
  result = SDO_WriteRequest(d, node_id, RPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("SDO Write RPDO1_MAPPING_INDEX 2nd mapping failed\n");
    return false;
  }

  // 设置RPDO1 mapping 3rd为目标位置(0x607A0020)
  set_val_u32 = 0x607A0020;
  result = SDO_WriteRequest(d, node_id, RPDO1_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("SDO Write RPDO1_MAPPING_INDEX 3rd mapping failed\n");
    return false;
  }

  // 设置RPDO1 mapping数量为3
  set_val_u8 = 0x03;
  result = SDO_WriteRequest(d, node_id, RPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
  if (result != SDO_OK) {
    printf("SDO Write RPDO1_MAPPING_INDEX mapping num failed\n");
    return false;
  }

  // 使能RPDO1
  set_val_u32 = 0x00000200 + node_id;
  result = SDO_WriteRequest(d, node_id, RPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("SDO Write RPDO1_PARAM_INDEX enable failed\n");
    return false;
  }

  return true;
}

bool set_tpdo1_cfg(CO_Data* d, uint8_t node_id)
{
    // 禁用TPDO1
    int result = 0;
    uint32_t set_val_u32 = 0x80000180 + node_id;
    result = SDO_WriteRequest(d, node_id, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("SDO Write TPDO1_PARAM_INDEX 1st param(DISABLE) failed\n");
      return false;
    }

    // 设置TPDO1 trans type
    uint8_t set_val_u8 = 0x01;
    result = SDO_WriteRequest(d, node_id, TPDO1_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
      printf("SDO Write TPDO1_PARAM_INDEX 2nd param(TRANS_TYPE) failed\n");
      return false;
    }

    // 设置TPDO1 mapping，清空mapping
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(d, node_id, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
        printf("SDO Write TPDO1_MAPPING_INDEX clear mapping failed\n");
        return false;
    }

    // 设置 TPDO1 mapping 1st参数为状态字(0x60410010)
    set_val_u32 = 0x60410010;
    result = SDO_WriteRequest(d, node_id, TPDO1_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
      printf("SDO Write TPDO1_MAPPING_INDEX 1st mapping failed\n");
      return false;
    }

    // 设置 TPDO1 mapping 2nd参数当前位置(0x60640020)
    set_val_u32 = 0x60640020;
    result = SDO_WriteRequest(d, node_id, TPDO1_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
        printf("EYou0 SDO Write TPDO1_MAPPING_INDEX 2nd mapping failed\n");
        return false;
    }

    // 设置 TPDO1 mapping 3rd为错误码(0x603F0010)
    set_val_u32 = 0x603F0010;
    result = SDO_WriteRequest(d, node_id, TPDO1_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
    if (result != SDO_OK) {
        printf("EYou0 SDO Write TPDO1_MAPPING_INDEX 3rd mapping failed\n");
        return false;
    }

    // 设置TPDO1 mapping数量为3
    set_val_u8 = 0x03;
    result = SDO_WriteRequest(d, node_id, TPDO1_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
        printf("SDO Write TPDO1_MAPPING_INDEX mapping num failed\n");
        return false;
    }

    // 使能TPDO1
    set_val_u32 = 0x00000180 + node_id;
    result = SDO_WriteRequest(d, node_id, TPDO1_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
        printf("SDO Write TPDO1_PARAM_INDEX enable failed\n");
        return false;
    }

    return true;
}

bool set_tpdo2_cfg(CO_Data* d, uint8_t node_id)
{
    // 禁用TPDO2
    int result = 0;
    uint32_t set_val_u32 = 0x80000280 + node_id;
    result = SDO_WriteRequest(d, node_id, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
        printf("SDO Write TPDO2_PARAM_INDEX 1st param(DISABLE) failed\n");
        return false;
    }

    // 设置TPDO2 trans type
    uint8_t set_val_u8 = 0x01;
    result = SDO_WriteRequest(d, node_id, TPDO2_PARAM_INDEX, 0x02, &set_val_u8, uint8);
    if (result != SDO_OK) {
        printf("EYou0 SDO Write TPDO2_PARAM_INDEX 2nd param(TRANS_TYPE) failed\n");
        return false;
    }

    // 设置TPDO2 mapping，清空mapping
    set_val_u8 = 0x00;
    result = SDO_WriteRequest(d, node_id, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
        printf("SDO Write TPDO2_MAPPING_INDEX clear mapping failed\n");
        return false;
    }

    // 设置 TPDO2 mapping 1st参数为实际速度(0x606C0020)
    set_val_u32 = 0x606C0020;
    result = SDO_WriteRequest(d, node_id, TPDO2_MAPPING_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
        printf("SDO Write TPDO2_MAPPING_INDEX 1st param(ACTUAL VELOCITY) failed\n");
        return false;
    }

    // 设置 TPDO2 mapping 2nd参数为实际扭矩(0x60770010)
    set_val_u32 = 0x60770010;
    result = SDO_WriteRequest(d, node_id, TPDO2_MAPPING_INDEX, 0x02, &set_val_u32, uint32);
    if (result != SDO_OK) {
        printf("SDO Write TPDO2_MAPPING_INDEX 2nd param(ACTUAL TORQUE) failed\n");
        return false;
    }

    // 设置 TPDO2 mapping 第三个为实际电流(0x60780010)
    set_val_u32 = 0x60780010;
    result = SDO_WriteRequest(d, node_id, TPDO2_MAPPING_INDEX, 0x03, &set_val_u32, uint32);
    if (result != SDO_OK) {
        printf("SDO Write TPDO2_MAPPING_INDEX 3rd param(ACTUAL CURRENT) failed\n");
        return false;
    }

    // 设置TPDO2 mapping数量为3
    set_val_u8 = 0x03;
    result = SDO_WriteRequest(d, node_id, TPDO2_MAPPING_INDEX, 0x00, &set_val_u8, uint8);
    if (result != SDO_OK) {
        printf("EYou0 SDO Write TPDO1_MAPPING_INDEX mapping num failed\n");
        return false;
    }

    // 使能TPDO2
    set_val_u32 = 0x00000280 + node_id;
    result = SDO_WriteRequest(d, node_id, TPDO2_PARAM_INDEX, 0x01, &set_val_u32, uint32);
    if (result != SDO_OK) {
        printf("SDO Write TPDO2_PARAM_INDEX enable failed\n");
        return false;
    }

    return true;
}

bool set_tpdo3_cfg(CO_Data* d, uint8_t node_id) 
{
  // 禁用TPDO3
  int result = 0;
  uint32_t set_val_u32 = 0x80000380 + node_id;
  result = SDO_WriteRequest(d, node_id, TPDO3_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("SDO Write TPDO3_PARAM_INDEX 1st param(DISABLE) failed\n");
    return false;
  }
  return true;
}

bool set_tpdo4_cfg(CO_Data* d, uint8_t node_id) {
  // 禁用TPDO4
  int result = 0;
  uint32_t set_val_u32 = 0x80000480 + node_id;
  result = SDO_WriteRequest(d, node_id, TPDO4_PARAM_INDEX, 0x01, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("SDO Write TPDO4_PARAM_INDEX 1st param(DISABLE) failed\n");
    return false;
  }
  return true;
}

void Leadshine_send_sync(void)
{
    sendSYNC(servo_ctrl_info[0].p_od);
    sendSYNC(servo_ctrl_info[3].p_od);
}

void Leadshine_bind_port(void) {
  servo_ctrl_info[0].p_od->canHandle = &CAN0_PORT;
  servo_ctrl_info[1].p_od->canHandle = &CAN0_PORT;
  servo_ctrl_info[2].p_od->canHandle = &CAN0_PORT;
  servo_ctrl_info[3].p_od->canHandle = &CAN1_PORT;
}

void Leadshine_master_init(uint8_t index) {
  setState(servo_ctrl_info[index].p_od, Initialisation);
  setState(servo_ctrl_info[index].p_od, Pre_operational);
  setState(servo_ctrl_info[index].p_od, Operational);

  masterSendNMTstateChange(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id, NMT_Stop_Node);
  masterSendNMTstateChange(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id,
                           NMT_Reset_Comunication);

  usleep(50000);

  masterSendNMTstateChange(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id, NMT_Enter_PreOperational);

  usleep(50000);
  stopSYNC(servo_ctrl_info[index].p_od);
  masterSendNMTstateChange(servo_ctrl_info[index].p_od, 0, NMT_Start_Node);
  // masterSendNMTstateChange(servo_ctrl_info[1].p_od, servo_ctrl_info[1].node_id, NMT_Start_Node);
}

bool Leadshine_set_work_mode(uint8_t index)
{
  if(servo_ctrl_info[index].node_id == LS_WL_NODE_ID)
  {
    return set_work_node(servo_ctrl_info[index].p_od, POSITION_MODE, servo_ctrl_info[index].node_id) == true;
  }
  else
  {
    return set_work_node(servo_ctrl_info[index].p_od, CSP_MODE, servo_ctrl_info[index].node_id) == true;
  }
}

bool Leadshine_Setup(uint8_t index) {
  // 设置心跳周期
  if (set_heartbeat_period(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id) == false) {
    printf("%s set heartbeat period failed\n", servo_ctrl_info[index].name);
    return false;
  } else {
    printf("%s set heartbeat period successfully\n", servo_ctrl_info[index].name);
  }

  // 设置SYNC报文COB—ID
  if (set_sync_id(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id) == false) {
    printf("%s set SYNC COB-ID failed\n", servo_ctrl_info[index].name);
    return false;
  } else {
    printf("%s set SYNC COB-ID successfully\n", servo_ctrl_info[index].name);
  }

  // 设置SYNC周期
  if (set_sync_period(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id) == false) {
    printf("%s set SYNC period failed\n", servo_ctrl_info[index].name);
    return false;
  } else {
    printf("%s set SYNC period successfully\n", servo_ctrl_info[index].name);
  }

  // 配置RPDO1
  if (set_rpdo1_cfg(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id) == false) {
    printf("%s set RPDO1 failed\n", servo_ctrl_info[index].name);
    return false;
  } else {
    printf("%s set RPDO1 successfully\n", servo_ctrl_info[index].name);
  }

  // 配置TPDO1
  if (set_tpdo1_cfg(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id) == false) {
    printf("%s set TPDO1 failed\n", servo_ctrl_info[index].name);
    return false;
  } else {
    printf("%s set TPDO1 successfully\n", servo_ctrl_info[index].name);
  }

  // 配置TPDO2
  if (set_tpdo2_cfg(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id) == false) {
    printf("%s set TPDO2 failed\n", servo_ctrl_info[index].name);
    return false;
  } else {
    printf("%s set TPDO2 successfully\n", servo_ctrl_info[index].name);
  }

  // 配置TPDO3
  if (set_tpdo3_cfg(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id) == false) {
    printf("%s set TPDO3 failed\n", servo_ctrl_info[index].name);
    return false;
  } else {
    printf("%s set TPDO3 successfully\n", servo_ctrl_info[index].name);
  }

  // 配置TPDO4
  if (set_tpdo4_cfg(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id) == false) {
    printf("%s set TPDO4 failed\n", servo_ctrl_info[index].name);
    return false;
  } else {
    printf("%s set TPDO4 successfully\n", servo_ctrl_info[index].name);
  }

  return true;
}

bool Leadshine_PP_Set_Vel(uint8_t index, uint32_t vel_dec)
{
  uint32_t set_val_u32 = vel_dec;
  int result = SDO_WriteRequest(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id,
                                PROFILED_VELOCITY_INDEX, 0x00, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("%s SDO Write PROFILED_VELOCITY_INDEX failed\n", servo_ctrl_info[index].name);
    return false;
  }
  return true;
}

bool Leadshine_PP_Set_Acc(uint8_t index, uint32_t acc_dec)
{
  uint32_t set_val_u32 = acc_dec;
  int result = SDO_WriteRequest(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id,
                                PROFILED_ACC_INDEX, 0x00, &set_val_u32, uint32);
  if (result != SDO_OK) {
    printf("%s SDO Write PROFILED_VELOCITY_INDEX failed\n", servo_ctrl_info[index].name);
    return false;
  }
  return true;
}

void send_sync_msg(CO_Data* d) 
{
  sendSYNC(d);
  usleep(1000);
}

int Leadshine_Enable_CSP_PDO(uint8_t index)
{
    if (leadshine_lock[index] == true) {
        return ENABLE_BUSY;
    }

    leadshine_lock[index] = true;
    Servo_Status_t servo_status;
    for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
        send_sync_msg(servo_ctrl_info[index].p_od);
        usleep(5000);
        servo_status = Analysis_StatusWord(* servo_ctrl_info[index].p_status_word);
        if(servo_status != INVALID)
        {
            break;
        }
    }

    if (servo_status == INVALID) {
      printf("%s enable failed, GET_STATUSFAILED.\n", servo_ctrl_info[index].name);
      leadshine_lock[index] = false;
      return GET_STATUS_FAILED;
    }

    // 发送0x06 SWITCH_ON_DISABLED->READY_TO_SWITCH_ON
    uint32_t size;
    *servo_ctrl_info[index].p_ctrl_word = 0x06;
    size = 2;
    writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word, (UNS16*)&size, RW);

    *servo_ctrl_info[index].p_ctrl_mode = 0x08;
    size = 1;
    writeLocalDict(servo_ctrl_info[index].p_od, 0x2003, 0x00, servo_ctrl_info[index].p_ctrl_mode, (UNS8*)&size, RW);
    sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
    for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
      send_sync_msg(servo_ctrl_info[index].p_od);
      usleep(5000);
      servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
      if (servo_status == READY_TO_SWITCH_ON) {
        break;
      }
    }

    if (servo_status != READY_TO_SWITCH_ON) {
      printf("%s enable failed, READY_TO_SWITCH_ON_FAILED.\n", servo_ctrl_info[index].name);
      leadshine_lock[index] = false;
      return READY_SWITCH_ON_FAILED;
    }
    
    // 发送0x07 READY_TO_SWITCH_ON->SWITCHED_ON
    *servo_ctrl_info[index].p_ctrl_word = 0x07;
    size = 2;
    writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word, (UNS32*)&size, RW);
    sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
    for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
      send_sync_msg(servo_ctrl_info[index].p_od);
      usleep(5000);
      servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
      if (servo_status == SWITCHED_ON) {
        break;
      }
    }

    if (servo_status != SWITCHED_ON) {
      printf("%s enable failed, SWITCHED_ON_FAILED.\n", servo_ctrl_info[index].name);
      leadshine_lock[index] = false;
      return SWITCHED_ON_FAILED;
    }

    // 发送0x07 SWITCHED_ON->OPERATION
    *servo_ctrl_info[index].p_ctrl_word = 0x0F;
    writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word, (UNS32*)&size, RW);
    sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
    for (int i = 0; i < 10; i++) {
      send_sync_msg(servo_ctrl_info[index].p_od);
      usleep(5000);
      servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
      if (servo_status == OPERATION_ENABLED) {
        break;
      }
    }

    if (servo_status != OPERATION_ENABLED) {
      printf("%s enable failed, OPERATION_ENABLED_FAILED.\n", servo_ctrl_info[index].name);
      leadshine_lock[index] = false;
      return OPERATION_ENABLED_FAILED;
    } else {
      printf("%s current status is OPERATION_ENABLED, enable completed.\n", servo_ctrl_info[index].name);
    }

    leadshine_lock[index] = false;
    return ENABLE_OK;
}

int Leadshine_Enable_PP_PDO(uint8_t index)
{
  if (leadshine_lock[index] == true) {
    return ENABLE_BUSY;
  }

  leadshine_lock[index] = true;
  Servo_Status_t servo_status;
  for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
    send_sync_msg(servo_ctrl_info[index].p_od);
    usleep(5000);
    servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
    if (servo_status != INVALID) {
      break;
    }
  }

  if (servo_status == INVALID) {
    printf("%s enable failed, GET_STATUSFAILED.\n", servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return GET_STATUS_FAILED;
  }

  // 发送0x06 SWITCH_ON_DISABLED->READY_TO_SWITCH_ON
  uint32_t size;
  *servo_ctrl_info[index].p_ctrl_word = 0x06;
  size = 2;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word,
                 (UNS16*)&size, RW);

  *servo_ctrl_info[index].p_ctrl_mode = 0x01;
  size = 1;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2003, 0x00, servo_ctrl_info[index].p_ctrl_mode,
                 (UNS8*)&size, RW);
  sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
  for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
    send_sync_msg(servo_ctrl_info[index].p_od);
    usleep(5000);
    servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
    if (servo_status == READY_TO_SWITCH_ON) {
      break;
    }
  }

  if (servo_status != READY_TO_SWITCH_ON) {
    printf("%s enable failed, READY_TO_SWITCH_ON_FAILED.\n", servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return READY_SWITCH_ON_FAILED;
  }

  // 发送0x07 READY_TO_SWITCH_ON->SWITCHED_ON
  *servo_ctrl_info[index].p_ctrl_word = 0x07;
  size = 2;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word,
                 (UNS32*)&size, RW);
  sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
  for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
    send_sync_msg(servo_ctrl_info[index].p_od);
    usleep(5000);
    servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
    if (servo_status == SWITCHED_ON) {
      break;
    }
  }

  if (servo_status != SWITCHED_ON) {
    printf("%s enable failed, SWITCHED_ON_FAILED.\n", servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return SWITCHED_ON_FAILED;
  }

  // 发送0x07 SWITCHED_ON->OPERATION
  *servo_ctrl_info[index].p_ctrl_word = 0x0F;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word,
                 (UNS32*)&size, RW);
  sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
  for (int i = 0; i < 10; i++) {
    send_sync_msg(servo_ctrl_info[index].p_od);
    usleep(10000);
    servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
    if (servo_status == OPERATION_ENABLED) {
      break;
    }
  }

  if (servo_status != OPERATION_ENABLED) {
    printf("%s enable failed, OPERATION_ENABLED_FAILED.\n", servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return OPERATION_ENABLED_FAILED;
  } else {
    printf("%s current status is OPERATION_ENABLED, enable completed.\n",
           servo_ctrl_info[index].name);
  }

  leadshine_lock[index] = false;
  return ENABLE_OK;
}

int Leadshine_Enable_PDO(uint8_t index)
{
  if(servo_ctrl_info[index].node_id == LS_WL_NODE_ID)
  {
    return Leadshine_Enable_PP_PDO(index);
  }
  else
  {
    return Leadshine_Enable_CSP_PDO(index);
  }
}

int Leadshine_Disable_SDO(uint8_t index) {
  uint16_t ctrl_word = 0x0007;
  int result =
      SDO_WriteRequest(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("%s SDO write SERVO_CTRL_WORD_INDEX 0x07 failed\n", servo_ctrl_info[index].name);
    return DISABLE_FAIL;
  }
  usleep(10000);

  ctrl_word = 0x0006;
  result = SDO_WriteRequest(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("%s SDO write SERVO_CTRL_WORD_INDEX 0x06 failed\n", servo_ctrl_info[index].name);
    return DISABLE_FAIL;
  }
  usleep(10000);

  ctrl_word = 0x0000;
  result = SDO_WriteRequest(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id, SERVO_CTRL_WORD_INDEX, 0x00, &ctrl_word, uint16);
  if (result != SDO_OK) {
    printf("%s SDO write SERVO_CTRL_WORD_INDEX 0x00 failed\n", servo_ctrl_info[index].name);
    return DISABLE_FAIL;
  }
  usleep(10000);

  uint16_t status_word = 0;
  result = SDO_ReadRequest(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id, SERVO_STATUS_WORD_INDEX, 0x00, &status_word, uint16);
  if (result != SDO_OK) {
    printf("%s SDO read SERVO_STATUS_WORD_INDEX failed\n", servo_ctrl_info[index].name);
    return DISABLE_FAIL;
  }

  if ((status_word & 0x004F) == 0x0040) {
    printf("%s disabled\n", servo_ctrl_info[index].name);
    return DISABLE_OK;
  } else {
    printf("%s disable failed\n", servo_ctrl_info[index].name);
    return DISABLE_FAIL;
  }
}

int Leadshine_Disable_CSP_PDO(uint8_t index)
{
  leadshine_lock[index] = true;
  Servo_Status_t servo_status;
  for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
    send_sync_msg(servo_ctrl_info[index].p_od);
    servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
    if (servo_status != INVALID) {
      break;
    }
  }

  if (servo_status == INVALID) {
    printf("%s disable failed, GET_STATUSFAILED.\n", servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return GET_STATUS_FAILED;
  }

  // 发送0x06 OPERATION->READY_TO_SWITCH_ON
  uint32_t size;
  *servo_ctrl_info[index].p_ctrl_word = 0x06;
  size = 2;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word, (UNS16*)&size, RW);

  *servo_ctrl_info[index].p_ctrl_mode = 0x08;
  size = 1;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2003, 0x00, servo_ctrl_info[index].p_ctrl_mode, (UNS8*)&size, RW);
  sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
  for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
    send_sync_msg(servo_ctrl_info[index].p_od);
    usleep(1000);
    servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
    if (servo_status == READY_TO_SWITCH_ON) {
      break;
    }
  }

  if (servo_status != READY_TO_SWITCH_ON) {
    printf("%s disabled failed, READY_SWITCH_ON_FAILED.\n", servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return READY_SWITCH_ON_FAILED;
  }
  usleep(5000);

  // 发送0x00 READY_TO_SWITCH_ON->SWITCHED_ON_DISABLED
  *servo_ctrl_info[index].p_ctrl_word = 0x00;
  size = 2;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word, (UNS32*)&size, RW);
  sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
  for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
    send_sync_msg(servo_ctrl_info[index].p_od);
    servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
    if (servo_status == SWITCH_ON_DISABLED) {
      break;
    }
  }

  if (servo_status != SWITCH_ON_DISABLED) {
    printf("%s disable failed, SWITCH_ON_DISABLED_FAILED.\n", servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return SWITCH_ON_DISABLED_FAILED;
  }
  else
  {
    printf("%s current status is SWITCH_ON_DISABLED, disable completed.\n",servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return DISABLE_OK;
  }
}

int Leadshine_Disable_PP_PDO(uint8_t index)
{
  leadshine_lock[index] = true;
  Servo_Status_t servo_status;
  for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
    send_sync_msg(servo_ctrl_info[index].p_od);
    servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
    if (servo_status != INVALID) {
      break;
    }
  }

  if (servo_status == INVALID) {
    printf("%s disable failed, GET_STATUSFAILED.\n", servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return GET_STATUS_FAILED;
  }

  // 发送0x06 OPERATION->READY_TO_SWITCH_ON
  uint32_t size;
  *servo_ctrl_info[index].p_ctrl_word = 0x06;
  size = 2;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word,
                 (UNS16*)&size, RW);

  *servo_ctrl_info[index].p_ctrl_mode = 0x01;
  size = 1;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2003, 0x00, servo_ctrl_info[index].p_ctrl_mode,
                 (UNS8*)&size, RW);
  sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
  for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
    send_sync_msg(servo_ctrl_info[index].p_od);
    usleep(50000);
    servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
    if (servo_status == READY_TO_SWITCH_ON) {
      break;
    }
  }

  if (servo_status != READY_TO_SWITCH_ON) {
    printf("%s disabled failed, READY_SWITCH_ON_FAILED.\n", servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return READY_SWITCH_ON_FAILED;
  }

  // 发送0x00 READY_TO_SWITCH_ON->SWITCHED_ON_DISABLED
  *servo_ctrl_info[index].p_ctrl_word = 0x00;
  size = 2;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word,
                 (UNS32*)&size, RW);
  sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
  for (int i = 0; i < ENABLE_ATTEMPT_NUM; i++) {
    send_sync_msg(servo_ctrl_info[index].p_od);
    servo_status = Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
    if (servo_status == SWITCH_ON_DISABLED) {
      break;
    }
  }

  if (servo_status != SWITCH_ON_DISABLED) {
    printf("%s disable failed, SWITCH_ON_DISABLED_FAILED.\n", servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return SWITCH_ON_DISABLED_FAILED;
  } else {
    printf("%s current status is SWITCH_ON_DISABLED, disable completed.\n",
           servo_ctrl_info[index].name);
    leadshine_lock[index] = false;
    return DISABLE_OK;
  }
}

int Leadshine_Disable_PDO(uint8_t index)
{
  if(servo_ctrl_info[index].node_id == LS_WL_NODE_ID)
  {
    return Leadshine_Disable_PP_PDO(index);
  }
  else
  { 
    return Leadshine_Disable_CSP_PDO(index);
  }
}

void Leadshine_ClrFlt_PDO(uint8_t index) {
  *servo_ctrl_info[index].p_ctrl_word = 0x80;
  uint32_t size = 2;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2000, 0x00, servo_ctrl_info[index].p_ctrl_word, (UNS16*)&size, RW);

  *servo_ctrl_info[index].p_ctrl_mode = 0x08;
  size = 1;
  writeLocalDict(servo_ctrl_info[index].p_od, 0x2003, 0x00, servo_ctrl_info[index].p_ctrl_mode, (UNS8*)&size, RW);
  sendOnePDOevent(servo_ctrl_info[index].p_od, 0);
}

bool Leadshine_ResetPos_SDO(uint8_t index)
{
  uint32_t actual_pos = 0;
  int result = 0;
    result = SDO_ReadRequest(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id, 0x6064, 0x00, &actual_pos, uint32);
    if (result != SDO_OK) {
      printf("%s SDO read actual position(0x6064) failed\n", servo_ctrl_info[index].name);
      return false;
    }
    usleep(5000);

    result = SDO_WriteRequest(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id, TARGET_POS_INDEX, 0x00, &actual_pos, uint32);
    if (result != SDO_OK) {
      printf("%s SDO reset target position(0x607A) failed\n", servo_ctrl_info[index].name);
      return false;
    }

    *servo_ctrl_info[index].p_target_pos = actual_pos;
    return true;
}

void Leadshine_HP_CSP_Mov_PDO(int32_t pos)
{
  if (abs(pos - (int32_t)(*servo_ctrl_info[0].p_target_pos)) < 5) {
    return;
  }
  uint32_t size = 2;
  *servo_ctrl_info[0].p_ctrl_word = 0x1F;
  writeLocalDict(servo_ctrl_info[0].p_od, 0x2000, 0x00, servo_ctrl_info[0].p_ctrl_word, (UNS32*)&size, RW);

  *servo_ctrl_info[0].p_target_pos = pos;
  size = 4;
  writeLocalDict(servo_ctrl_info[0].p_od, 0x2001, 0x00, servo_ctrl_info[0].p_target_pos, (UNS32*)&size, RW);

  sendPDOevent(servo_ctrl_info[0].p_od);
}

void Leadshine_HR_CSP_Mov_PDO(int32_t pos)
{
  if (abs(pos - (int32_t)(*servo_ctrl_info[1].p_target_pos)) < 5) {
    return;
  }
  uint32_t size = 2;
  *servo_ctrl_info[1].p_ctrl_word = 0x1F;
  writeLocalDict(servo_ctrl_info[1].p_od, 0x2000, 0x00, servo_ctrl_info[1].p_ctrl_word,
                 (UNS32*)&size, RW);

  *servo_ctrl_info[1].p_target_pos = pos;
  size = 4;
  writeLocalDict(servo_ctrl_info[1].p_od, 0x2001, 0x00, servo_ctrl_info[1].p_target_pos,
                 (UNS32*)&size, RW);

  sendPDOevent(servo_ctrl_info[1].p_od);
}

void Leadshine_WP_CSP_Mov_PDO(int32_t pos)
{
  if (abs(pos - (int32_t)(*servo_ctrl_info[2].p_target_pos)) < 5) {
    return;
  }
  uint32_t size = 2;
  *servo_ctrl_info[2].p_ctrl_word = 0x1F;
  writeLocalDict(servo_ctrl_info[2].p_od, 0x2000, 0x00, servo_ctrl_info[2].p_ctrl_word,
                 (UNS32*)&size, RW);

  *servo_ctrl_info[2].p_target_pos = pos;
  size = 4;
  writeLocalDict(servo_ctrl_info[2].p_od, 0x2001, 0x00, servo_ctrl_info[2].p_target_pos,
                 (UNS32*)&size, RW);

  sendPDOevent(servo_ctrl_info[2].p_od);
}

void Leadshine_WL_PP_Mov_PDO(int32_t pos)
{
  uint32_t size;
  *servo_ctrl_info[3].p_ctrl_word = 0x2F;
  size = 2;
  writeLocalDict(servo_ctrl_info[3].p_od, 0x2000, 0x00, servo_ctrl_info[3].p_ctrl_word,
                 (UNS32*)&size, RW);

  *servo_ctrl_info[3].p_target_pos = pos;
  size = 4;
  writeLocalDict(servo_ctrl_info[3].p_od, 0x2001, 0x00, servo_ctrl_info[3].p_target_pos,
                 (UNS32*)&size, RW);
  sendPDOevent(servo_ctrl_info[3].p_od);

  *servo_ctrl_info[3].p_ctrl_word = 0x3F;
  size = 2;
  writeLocalDict(servo_ctrl_info[3].p_od, 0x2000, 0x00, servo_ctrl_info[3].p_ctrl_word,
                 (UNS32*)&size, RW);
  sendPDOevent(servo_ctrl_info[3].p_od);

  // if (abs(pos - (int32_t)(*servo_ctrl_info[3].p_target_pos)) < 5) {
  //   return;
  // }
  // uint32_t size = 2;
  // *servo_ctrl_info[3].p_ctrl_word = 0x1F;
  // writeLocalDict(servo_ctrl_info[3].p_od, 0x2000, 0x00, servo_ctrl_info[3].p_ctrl_word,
  //                (UNS32*)&size, RW);

  // *servo_ctrl_info[3].p_target_pos = pos;
  // size = 4;
  // writeLocalDict(servo_ctrl_info[3].p_od, 0x2001, 0x00, servo_ctrl_info[3].p_target_pos,
  //                (UNS32*)&size, RW);

  // sendPDOevent(servo_ctrl_info[3].p_od);
}

void Leadshine_Clr_Fault_CWord_SDO(uint8_t index)
{
    uint16_t cur_ctrl_word = 0x80;
    int result = SDO_WriteRequest(servo_ctrl_info[index].p_od, servo_ctrl_info[index].node_id, SERVO_CTRL_WORD_INDEX, 0x00,
                                    &cur_ctrl_word, uint16);
    if (result != SDO_OK) {
        printf("%s CLEAR ERROR failed.\n", servo_ctrl_info[index].name);
    }
}

Servo_Status_t Leadshine_get_status(uint8_t index)
{
    return Analysis_StatusWord(*servo_ctrl_info[index].p_status_word);
}

int32_t Leadshine_get_realpos_dec(uint8_t index)
{
    return *servo_ctrl_info[index].p_pos_actual_val;
}

int32_t Leadshine_get_realvel_dec(uint8_t index)
{
    return *servo_ctrl_info[index].p_vel_actual_val;
}

int32_t Leadshine_get_realcurr_dec(uint8_t index)
{
    return *servo_ctrl_info[index].p_current_actual_val;
}

int32_t Leadshine_get_realtor_dec(uint8_t index)
{
    return *servo_ctrl_info[index].p_torque_actual_val;
}

int16_t Leadshine_get_errorcode(uint8_t index)
{
    return *servo_ctrl_info[index].p_error_code;
}

uint16_t Leadshine_get_statusword(uint8_t index)
{
    return *servo_ctrl_info[index].p_status_word;
}