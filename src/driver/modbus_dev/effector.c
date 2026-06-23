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

#include "modbus_dev/effector.h"
//ls /dev/tty*
// static const char * LEFT_EFFECTOR_PORT = "/dev/ttyTHS5";   // RS485_2 (Jetson onboard UART)
// 夹爪走 WCH USB Quad-Serial(1a86:55d5) 的 CDC-ACM 口 → 是 ttyACM 不是 ttyUSB。
// 实测 if00 = /dev/ttyACM0 上 modbus slave1@115200 有响应(0103020000b844)。
// 用 by-id 符号链接，避免插拔/重启后 ttyACM 编号漂移(等价于 /dev/ttyACM0)。
static const char * LEFT_EFFECTOR_PORT =
    "/dev/serial/by-id/usb-wch.cn_USB_Quad_Serial_0123456789-if00";
static modbus_t * p_left_ctx = NULL;
static EffectorTarget_t left_effector_target;
static uint16_t left_effector_mov_cmd[8] = {0, 0, 0, 0, 0, 0, 0, 0};
static uint16_t left_effector_status_info[4] = {0, 0, 0, 0};
static EffectorStatus_t left_effector_status;
static EffectorStatus_t right_effector_status;
static uint16_t left_effector_error;

static void print_timestamp(void)
{
  struct timeval tv;
  gettimeofday(&tv, NULL);

  printf("[%ld.%06ld]", tv.tv_sec, tv.tv_usec);
}

bool effector_init(void)
{
  p_left_ctx = modbus_new_rtu(LEFT_EFFECTOR_PORT, EFFECTOR_DEFAULT_BAUDRATE, 'N', 8, 1);
  if (!p_left_ctx) {
    printf("Left effector modbus context create failed\n");
    return false;
  } else {
    printf("Left effector modbus context created successfully\n");
  }

  // 设置从站节点
  modbus_set_slave(p_left_ctx, LEFT_EFFECTOR_ID);

  // Modbus debug模式开启
  // modbus_set_debug(p_left_ctx, 1);

  modbus_set_response_timeout(p_left_ctx, 0, 50000);   // 左夹爪协议响应时间50ms

  if (modbus_connect(p_left_ctx) == -1) {
    printf("Left effector port connection failed\n");
    modbus_free(p_left_ctx);
    return false;
  } else {
    printf("Left effector port connected successfully\n");
    // WHEEL_LOG_INFO("[Effector]:left effector port connected successfully");
  }

  left_effector_target.position = 0;
  left_effector_target.speed = EFFECTOR_MOV_DEFAULT_SPEED;
  left_effector_target.torque = EFFECTOR_MOV_DEFAULT_TORQUE;
  left_effector_target.acc = EFFECTOR_MOV_DEFAULT_ACC;
  left_effector_target.dec = EFFECTOR_MOV_DEFAULT_DEC;

  left_effector_status.real_position = 0;
  left_effector_status.real_speed = 0;
  left_effector_status.real_current = 0;
  left_effector_status.error_info = 0;
  left_effector_status.status_reached = 0;

  right_effector_status.real_position = 0;
  right_effector_status.real_speed = 0;
  right_effector_status.real_current = 0;
  right_effector_status.error_info = 0;
  right_effector_status.status_reached = 0;
  right_effector_status.is_online = true;

  if (effector_acquire_error_info(LEFT_SIDE) == true) {
    return true;
  }

  return false;
}

bool effector_mov(uint8_t side, double target_pos)
{
  if (side == LEFT_SIDE) {
    left_effector_target.position = (uint32_t)(target_pos * 100);
    left_effector_mov_cmd[0] = EFFECTOR_DEFAULT_CMD_TYPE;
    left_effector_mov_cmd[1] = (uint16_t)((left_effector_target.position & 0xFFFF) >> 16);
    left_effector_mov_cmd[2] = (uint16_t)(left_effector_target.position & 0xFFFF);
    left_effector_mov_cmd[3] = left_effector_target.speed;
    left_effector_mov_cmd[4] = left_effector_target.torque;
    left_effector_mov_cmd[5] = left_effector_target.acc;
    left_effector_mov_cmd[6] = left_effector_target.dec;
    left_effector_mov_cmd[7] = 1;

    // modbus_set_slave(p_left_ctx, LEFT_EFFECTOR_ID);
    // print_timestamp();
    // printf("Left write regs:");
    int result =
      modbus_write_registers(p_left_ctx, EFFECTOR_CMG_TYPE_REG, 8, left_effector_mov_cmd);
    if (result == -1) {
      perror("Left effector mov write failed\n");
      return false;
    }
    return true;
  } else if (side == RIGHT_SIDE) {
    return true;
  } else {
    printf("Invalid effector side info\n");
    return false;
  }
}

bool effector_acquire_status(uint8_t side)
{
  if (side == LEFT_SIDE) {
    // modbus_set_slave(p_left_ctx, LEFT_EFFECTOR_ID);
    // print_timestamp();
    // printf("Left read regs ");
    int result =
      modbus_read_registers(p_left_ctx, EFFECTOR_REAL_POS_H_REG, 4, left_effector_status_info);
    if (result == -1) {
      perror("Left effector read status failed\n");
      return false;
    }

    left_effector_status.real_position =
      (uint32_t)(left_effector_status_info[0] << 16 | left_effector_status_info[1]);
    left_effector_status.real_speed = left_effector_status_info[2];
    left_effector_status.real_current = left_effector_status_info[3];
    // printf("left_effector_status: real_position:%d real_speed:%d real_current:%d\n",
    //        left_effector_status.real_position, left_effector_status.real_speed,
    //        left_effector_status.real_current);
    return true;
  } else if (side == RIGHT_SIDE) {
    return true;
  } else {
    printf("Invalid effector side info\n");
    return false;
  }
}

bool effector_acquire_error_info(uint8_t side)
{
  if (side == LEFT_SIDE) {
    int result =
      modbus_read_registers(p_left_ctx, EFFECTOR_ERROR_INFO_REG, 1, &left_effector_error);
    if (result == -1) {
      printf("Left effector read ERROR register failed:%s\n", modbus_strerror(errno));
      left_effector_status.is_online = false;
      return false;
    } else {
      left_effector_status.is_online = true;
    }

    left_effector_status.error_info = left_effector_error;
    return true;
  } else if (side == RIGHT_SIDE) {
    return true;
  } else {
    printf("Invalid effector side info\n");
    return false;
  }

  return false;
}

EffectorStatus_t * acquire_effectorStatus_ptr(uint8_t side)
{
  if (side == LEFT_SIDE) {
    return &left_effector_status;
  } else if (side == RIGHT_SIDE) {
    return &right_effector_status;
  } else {
    printf("Invalid effector side info\n");
    return NULL;
  }
}
