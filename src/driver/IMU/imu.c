#include "imu.h"

#define PI_F 3.1415926f

static int imu_port_fd;
static yesense_parser_t imu_parser;
static fd_set rfds;

static uint8_t imu_recv_buf[IMU_MAX_DATA_LEN];
static imu_data_t IMU_Data = {0};
static uint32_t last_sample_time = 0;  // 记录IMU上次时间戳
static uint64_t overflow_cnt = 0;      // IMU时间戳溢出次数

static int32_t le32(const uint8_t * p_byte);
static uint64_t get_timestamp_ns(void);
static void print_imu_data(void);
static void imu_sync_init(uint32_t imu_sample_time);

// 时间同步基准
static uint64_t imu_t0_sys = 0;
static uint32_t imu_t0_imu = 0;
static int imu_sync_done = 0;

static inline float deg2rad_f(float deg) { return deg * PI_F / 180.0f; }

imu_data_t * imu_get_data(void) { return &IMU_Data; }

int imu_init(void)
{
  imu_parser_reset(&imu_parser);
  if (imu_open(IMU_PORT) == 0) {
    printf("IMU port open successfully\n");
  } else {
    printf("IMU port open failed\n");
    return -1;
  }

  FD_ZERO(&rfds);
  FD_SET(imu_port_fd, &rfds);
  return 0;
}

int imu_open(const char * dev)
{
  imu_port_fd = open(dev, O_RDWR | O_NOCTTY);
  if (imu_port_fd < 0) {
    perror("Open IMU port failed");
    return -1;
  }

  struct termios tty;
  if (tcgetattr(imu_port_fd, &tty) != 0) {
    perror("tcgetattr failed");
    return -1;
  }

  cfmakeraw(&tty);

  // ✅ 正确波特率
  cfsetispeed(&tty, B115200);
  cfsetospeed(&tty, B115200);

  // ✅ 8N1
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~CSIZE;
  tty.c_cflag |= CS8;
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  // ✅ 阻塞读取（配合 select 更稳）
  tty.c_cc[VMIN] = 1;
  tty.c_cc[VTIME] = 0;

  if (tcsetattr(imu_port_fd, TCSANOW, &tty) != 0) {
    perror("tcsetattr failed");
    return -1;
  }

  return 0;
}

void imu_parser_reset(yesense_parser_t * p_parser)
{
  p_parser->state = WAIT_HEADER1;
  p_parser->index = 0;
  p_parser->calc_ck1 = 0;
  p_parser->calc_ck2 = 0;
}

void imu_parser_input(yesense_parser_t * p_parser, uint8_t byte)
{
  switch (p_parser->state) {
    case WAIT_HEADER1: {
      if (byte == 0x59) {
        p_parser->state = WAIT_HEADER2;
      }
      break;
    }

    case WAIT_HEADER2: {
      if (byte == 0x53) {
        p_parser->state = READ_ITD_LOW;
      } else {
        p_parser->state = WAIT_HEADER1;
      }
      break;
    }

    case READ_ITD_LOW: {
      p_parser->tid = byte;
      p_parser->calc_ck1 = byte;
      p_parser->calc_ck2 = p_parser->calc_ck1;
      p_parser->state = READ_ITD_HIGH;
      break;
    }

    case READ_ITD_HIGH: {
      p_parser->tid |= (byte << 8);
      p_parser->calc_ck1 += byte;
      p_parser->calc_ck2 += p_parser->calc_ck1;
      p_parser->state = READ_LEN;
      break;
    }

    case READ_LEN: {
      p_parser->len = byte;
      p_parser->calc_ck1 += byte;
      p_parser->calc_ck2 += p_parser->calc_ck1;

      if (p_parser->len > IMU_MAX_DATA_LEN) {
        printf("Received data too long:%u\n", p_parser->len);
        imu_parser_reset(p_parser);
        break;
      }

      p_parser->index = 0;
      p_parser->state = READ_DATA;
      break;
    }

    case READ_DATA: {
      if (p_parser->index < IMU_MAX_DATA_LEN) {
        p_parser->buf[p_parser->index++] = byte;
        p_parser->calc_ck1 += byte;
        p_parser->calc_ck2 += p_parser->calc_ck1;

        if (p_parser->index >= p_parser->len) {
          p_parser->state = READ_CK1;
        }
      } else {
        printf("buffer overflow\n");
        imu_parser_reset(p_parser);
      }
      break;
    }

    case READ_CK1: {
      p_parser->ck1 = byte;
      p_parser->state = READ_CK2;
      break;
    }

    case READ_CK2: {
      p_parser->ck2 = byte;

      if (p_parser->ck1 == p_parser->calc_ck1 && p_parser->ck2 == p_parser->calc_ck2) {
        imu_parser_tlv(p_parser->buf, p_parser->len);
      } else {
        // printf("checksum error\n");
      }

      imu_parser_reset(p_parser);
      break;
    }
    default:
      break;
  }
}

static int32_t le32(const uint8_t * p_byte)
{
  return (int32_t)(p_byte[0] | (p_byte[1] << 8) | (p_byte[2] << 16) | (p_byte[3] << 24));
}

void imu_parser_tlv(uint8_t * p_data, int len)
{
  IMU_Data.timestamp = get_timestamp_ns();
  // printf("Data:");
  // for(int i = 0; i < len; i++)
  // {
  //     printf("%02X ", p_data[i]);
  // }
  // printf("\n");
  int offset = 0;
  uint8_t id = 0;
  uint8_t dlen = 0;
  uint8_t * p_byte = NULL;

  while (offset + 2 <= len) {
    id = p_data[offset];
    dlen = p_data[offset + 1];

    if (offset + 2 + dlen > len) {
      printf("TLV length error\n");
      break;
    }
    p_byte = &p_data[offset + 2];

    switch (id) {
      case 0x10:  // 加速度
      {
        IMU_Data.ax = le32(p_byte) * 1e-6;
        IMU_Data.ay = le32(p_byte + 4) * 1e-6;
        IMU_Data.az = le32(p_byte + 8) * 1e-6;
        break;
      }
      case 0x20:  // 角速度
      {
        IMU_Data.gx = deg2rad_f(le32(p_byte) * 1e-6);
        IMU_Data.gy = deg2rad_f(le32(p_byte + 4) * 1e-6);
        IMU_Data.gz = deg2rad_f(le32(p_byte + 8) * 1e-6);
        break;
      }
      case 0x40:  // 欧拉角
      {
        IMU_Data.pitch = deg2rad_f(le32(p_byte) * 1e-6);
        IMU_Data.roll = deg2rad_f(le32(p_byte + 4) * 1e-6);
        IMU_Data.yaw = deg2rad_f(le32(p_byte + 8) * 1e-6);
        break;
      }
      case 0x41:  // 四元数
      {
        IMU_Data.e0 = le32(p_byte) * 1e-6;
        IMU_Data.e1 = le32(p_byte + 4) * 1e-6;
        IMU_Data.e2 = le32(p_byte + 8) * 1e-6;
        IMU_Data.e3 = le32(p_byte + 12) * 1e-6;
        break;
      }
      case 0x51:  // 采样时间戳
      {
        IMU_Data.sample_time = le32(p_byte);
        break;
      }
      case 0x52:  // dataready时间戳
      {
        IMU_Data.ready_time = le32(p_byte);
        break;
      }
      default:
        break;
    }

    offset += 2 + dlen;
  }

  // 第一次收到数据时初始化时间同步
  if (!imu_sync_done && IMU_Data.sample_time != 0) {
    imu_sync_init(IMU_Data.sample_time);
  }

  // 根据同步后的系统时间计算时间戳
  if (imu_sync_done) {
    // 检查是否溢出
    if (
      IMU_Data.sample_time < last_sample_time &&
      (last_sample_time - IMU_Data.sample_time > 0x80000000)) {
      overflow_cnt++;
    }
    last_sample_time = IMU_Data.sample_time;

    IMU_Data.timestamp =
      imu_t0_sys + ((uint64_t)IMU_Data.sample_time + (overflow_cnt << 32) - imu_t0_imu) * 1000ULL;
  } else {
    // 未同步时直接使用系统时间
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    IMU_Data.timestamp = ts.tv_sec * 1000000000ULL + ts.tv_nsec;
  }
  // print_imu_data();
}

static uint64_t get_timestamp_ns(void)
{
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);

  return (uint64_t)ts.tv_sec * 1000000000ULL + ts.tv_nsec;
}

static void imu_sync_init(uint32_t imu_sample_time)
{
  struct timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  imu_t0_sys = ts.tv_sec * 1000000000ULL + ts.tv_nsec;
  imu_t0_imu = imu_sample_time;
  imu_sync_done = 1;
}

static void print_imu_data(void)
{
  printf(
    "[%lu]: AX:%.6f AY:%.6f AZ:%.6f,GX:%.6f GY:%.6f GZ:%.6f,"
    "Pitch:%.6f Roll:%.6f Yaw:%.6f,E0:%.6f E1:%.6f E2:%.6f E3:%.6f\n",
    IMU_Data.timestamp, IMU_Data.ax, IMU_Data.ay, IMU_Data.az, IMU_Data.gx, IMU_Data.gy,
    IMU_Data.gz, IMU_Data.pitch, IMU_Data.roll, IMU_Data.yaw, IMU_Data.e0, IMU_Data.e1, IMU_Data.e2,
    IMU_Data.e3);
}

void imu_process(void)
{
  int ret = select(imu_port_fd + 1, &rfds, NULL, NULL, NULL);
  if (ret > 0 && FD_ISSET(imu_port_fd, &rfds)) {
    int n = read(imu_port_fd, imu_recv_buf, sizeof(imu_recv_buf));
    for (int i = 0; i < n; i++) {
      imu_parser_input(&imu_parser, imu_recv_buf[i]);
    }
  }
}
