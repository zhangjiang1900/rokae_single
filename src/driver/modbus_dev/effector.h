// Copyright 2026 YourCompany

#ifndef DRIVER__MODBUS_DEV__EFFECTOR_H_
#define DRIVER__MODBUS_DEV__EFFECTOR_H_

#ifdef __cplusplus
extern "C" {
#endif

#include <errno.h>
#include <modbus/modbus-rtu.h>
#include <stdbool.h>
#include <stdio.h>
#include <sys/time.h>
#include <unistd.h>

// -------------------------- Effector Registers -----------------------------
#define EFFECTOR_ENABLE_REG 0x0100         // 电机使能 (0：下使能 1：上使能)
#define EFFECTOR_CMG_TYPE_REG 0x0101       // 位置指令类型选择 (0：绝对位置模式)
#define EFFECTOR_TARGET_POS_H_REG 0x0102   // 电机运动目标位置 high
#define EFFECTOR_TARGET_POS_L_REG 0x0103   // 电机运动目标位置 low
#define EFFECTOR_TARGET_SPEED_REG 0x0104   // 电机运动目标速度
#define EFFECTOR_TARGET_TORQUE_REG 0x0105  // 电机运动目标力矩
#define EFFECTOR_TARGET_ACC_REG 0x0106     // 电机运动目标加速度
#define EFFECTOR_TARGET_DEC_REG 0x0107     // 电机运动目标减速度
#define EFFECTOR_MOV_TRIGGER_REG 0x0108    // 电机动作触发
#define EFFECTOR_WARNING_RESET_REG 0x0110  // 警报复位

#define EFFECTOR_STATUS_REG \
  0x0401  // 电机运行状态          \
          // bit1(0x0001)：位置达到 \
          // bit2(0x0002)：速度达到 \
          // bit3(0x0004)：零速到达 \
          // bit4(0x0008)：力矩到达 \
          // bit5(0x0010)：准备完成 \
          // bit15(0x8000)：电机使能状态

#define EFFECTOR_ERROR_INFO_REG \
  0x0402  // 故障信息                                \
          // bit0(0x01)：位置超限位最小值警报 \
          // bit1(0x02)：位置超限位最大值警报 \
          // bit2(0x04)：曲线超调报警             \
          // bit3(0x08)：超速报警                   \
          // bit4(0x10)：过流报警                   \
          // bit5(0x20)：过压报警                   \
          // bit6(0x40)：欠压报警                   \
          // bit7(0x80)：过温报警                   \
          // bit8(0x100)：欠温报警                  \
          // bit9(0x200)：硬件报警                  \
          // bit10(0x400)：电机未校准报警        \
          // bit11(0x800)：SPI通信故障报警

#define EFFECTOR_WARING_INFO_REG \
  0x0403  // 警报信息        \
          // bit12(0x1000)：掉落报警

#define EFFECTOR_REAL_POS_H_REG 0x0418         // 实时反馈位置 high
#define EFFECTOR_REAL_POS_L_REG 0x0419         // 实时反馈位置 low
#define EFFECTOR_REAL_SPEED_REG 0x041A         // 实时反馈速度
#define EFFECTOR_REAL_CURRENT_REG 0x041B       // 实时反馈电流
#define EFFECTOR_TARGET_POS_H_READ_REG 0x041C  // 目标位置 high 读取
#define EFFECTOR_TARGET_POS_L_READ_REG 0x041D  // 目标位置 low 读取

// -------------------------- Effector IDs -----------------------------
#define LEFT_EFFECTOR_ID 0x01
#define RIGHT_EFFECTOR_ID 0x01  // 左右夹爪ID都为1
#define LEFT_SIDE 0
#define RIGHT_SIDE 1

// -------------------------- Default Motion -----------------------------
#define EFFECTOR_MOV_DEFAULT_SPEED 100
#define EFFECTOR_MOV_DEFAULT_TORQUE 100
#define EFFECTOR_MOV_DEFAULT_ACC 1000
#define EFFECTOR_MOV_DEFAULT_DEC 1000
#define EFFECTOR_DEFAULT_BAUDRATE 115200
#define EFFECTOR_DEFAULT_CMD_TYPE 0  // 绝对位置模式

// -------------------------- Data Structures -----------------------------
typedef struct EffectorTarget
{
  uint32_t position;
  uint16_t speed;
  uint16_t torque;
  uint16_t acc;
  uint16_t dec;
} EffectorTarget_t;

typedef struct EffectorStatus
{
  uint32_t real_position;
  uint16_t real_speed;
  uint16_t real_current;
  uint16_t error_info;
  uint16_t status_reached;
  bool is_online;
} EffectorStatus_t;

// -------------------------- API Functions -----------------------------
bool effector_init(void);
bool effector_mov(uint8_t side, double target_pos);
bool effector_acquire_status(uint8_t side);
bool effector_acquire_error_info(uint8_t side);
EffectorStatus_t * acquire_effectorStatus_ptr(uint8_t side);

#ifdef __cplusplus
}
#endif

#endif  // DRIVER__MODBUS_DEV__EFFECTOR_H_
