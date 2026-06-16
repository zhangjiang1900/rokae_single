#ifndef __DRIVER__IMU_H
#define __DRIVER__IMU_H

#ifdef __cplusplus
extern "C" {
#endif

#include <fcntl.h>
#include <stdint.h>
#include <stdio.h>
#include <sys/select.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define IMU_PORT "/dev/ttyTHS2"
#define IMU_MAX_DATA_LEN 256

typedef enum {
  WAIT_HEADER1,
  WAIT_HEADER2,
  READ_ITD_LOW,
  READ_ITD_HIGH,
  READ_LEN,
  READ_DATA,
  READ_CK1,
  READ_CK2
} parse_state_t;

typedef struct
{
  parse_state_t state;
  uint8_t buf[IMU_MAX_DATA_LEN];
  int index;
  uint16_t tid;
  uint16_t len;
  uint8_t ck1;
  uint8_t ck2;
  uint8_t calc_ck1;
  uint8_t calc_ck2;
} yesense_parser_t;

typedef struct
{
  uint64_t timestamp;
  float ax, ay, az;
  float gx, gy, gz;
  float pitch, roll, yaw;
  float e0, e1, e2, e3;
  uint32_t sample_time;
  uint32_t ready_time;
} imu_data_t;

int imu_init(void);
int imu_open(const char * dev);
void imu_parser_reset(yesense_parser_t * p_parser);
void imu_parser_input(yesense_parser_t * p_parser, uint8_t byte);
void imu_parser_tlv(uint8_t * p_data, int len);
void imu_process(void);
imu_data_t * imu_get_data(void);

#ifdef __cplusplus
}
#endif
#endif  // __DRIVER__IMU_H
