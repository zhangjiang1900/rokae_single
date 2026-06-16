#include <time.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdlib>
#include <ctime>
#include <iomanip>
#include <iostream>
#include <memory>
#include <sstream>

#include "share_memory/data_center.h"

using namespace Data;
static Data::dataCenterClass & dc = Data::dataCenterClass::instance();

std::string getTimeStamp()
{
  auto now = std::chrono::system_clock::now();
  auto sec = std::chrono::system_clock::to_time_t(now);

  std::tm tm = *std::localtime(&sec);

  auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;

  std::stringstream ss;
  ss << std::put_time(&tm, "%H:%M:%S") << "." << std::setw(3) << std::setfill('0') << ms.count();

  return ss.str();
}

static float zeroerr_val = 0.0f;
static float kinco_val = 0.0f;
static float eyou0_val = 0.0f;
static float eyou1_val = 0.0f;
static uint8_t eyou0_mov_dir = 0;    // 0：+90deg方向运动，1：-90deg方向运动
static uint8_t eyou1_mov_dir = 0;    // 0：+20deg方向运动，1：-30deg方向运动
static uint8_t kinco_mov_dir = 0;    // 0：腰部向上运动，1：腰部向下运动
static uint8_t zeroerr_mov_dir = 0;  // 0：腰部+60deg方向运动，1：腰部0deg方向运动

int main()
{
  std::srand(std::time(nullptr));

  float zeroerr_init = 0;
  float kinco_init = 0;
  float eyou0_init = 0;
  float eyou1_init = 0;

  // 初始化，读取电机真实位置值作为测试起始值
  for (int i = 0; i < 10; i++) {
    dc.jntSens.getFromShm();
    zeroerr_val = zeroerr_init = dc.jntSens.j[2];
    kinco_val = kinco_init = dc.jntSens.j[3];
    eyou0_val = eyou0_init = dc.jntSens.j[1];
    eyou1_val = eyou1_init = dc.jntSens.j[0];
    std::cout << "Init from shm SENS -> "
              << "j0:" << dc.jntSens.j[0] << "j1:" << dc.jntSens.j[1] << "j2:" << dc.jntSens.j[2]
              << "j3:" << dc.jntSens.j[3] << std::endl;
    usleep(100000);
  }

  uint32_t i = 0;
  const long PERIOD_NS = 4 * 1000 * 1000;  // 4ms

  struct timespec next;
  clock_gettime(CLOCK_MONOTONIC, &next);
  while (true) {
    i++;
    // 下一周期时间
    next.tv_nsec += PERIOD_NS;

    while (next.tv_nsec >= 1000000000) {
      next.tv_nsec -= 1000000000;
      next.tv_sec++;
    }

    /* 读取共享内存 */
    dc.jntSens.getFromShm();
    dc.driverCtrl.getFromShm();

    /* 打印传感器输入 */
    // std::cout << "[" << getTimeStamp() << "] "
    //           << "SENS <- "
    //           << "j0:" << std::setw(8) << dc.jntSens.j[0] << " en:" << std::setw(1)
    //           << dc.jntSens.enable[0] << " j1:" << std::setw(8) << dc.jntSens.j[1]
    //           << " en:" << std::setw(1) << dc.jntSens.enable[1] << " j2:" << std::setw(8)
    //           << dc.jntSens.j[2] << " en:" << std::setw(1) << dc.jntSens.enable[2]
    //           << " j3:" << std::setw(8) << dc.jntSens.j[3] << " en:" << std::setw(1)
    //           << dc.jntSens.enable[3] << std::endl;
    // std::cout << "                       "
    //           << "w0:" << std::setw(8) << dc.jntSens.w[0] << " w1:" << std::setw(8)
    //           << dc.jntSens.w[1] << " w2:" << std::setw(8) << dc.jntSens.w[2]
    //           << " w3:" << std::setw(8) << dc.jntSens.w[3] << std::endl;

    // std::cout << "                       "
    //           << "t0:" << std::setw(8) << dc.jntSens.t[0] << " t1:" << std::setw(8)
    //           << dc.jntSens.t[1] << " t2:" << std::setw(8) << dc.jntSens.t[2]
    //           << " t3:" << std::setw(8) << dc.jntSens.t[3] << std::endl;

    // std::cout << "                       "
    //           << "c0:" << std::setw(8) << dc.jntSens.c[0] << " c1:" << std::setw(8)
    //           << dc.jntSens.c[1] << " c2:" << std::setw(8) << dc.jntSens.c[2]
    //           << " c3:" << std::setw(8) << dc.jntSens.c[3] << std::endl;

    // std::cout << "                       "
    //           << "s0:" << std::setw(4) << dc.jntSens.state[0] << " s1:" << std::setw(4)
    //           << dc.jntSens.state[1] << " c2:" << std::setw(4) << dc.jntSens.state[2]
    //           << " c3:" << std::setw(4) << dc.jntSens.state[3] << std::endl;

    // std::cout << "                       "
    //           << "e0:" << std::setw(4) << dc.jntSens.errCode[0] << " e1:" << std::setw(4)
    //           << dc.jntSens.errCode[1] << " e2:" << std::setw(4) << dc.jntSens.errCode[2]
    //           << " e3:" << std::setw(4) << dc.jntSens.errCode[3] << std::endl;

    dc.jntCtrl.j[0] = dc.jntSens.j[0];
    dc.jntCtrl.j[1] = dc.jntSens.j[1];
    dc.jntCtrl.j[2] = dc.jntSens.j[2];
    dc.jntCtrl.j[3] = dc.jntSens.j[3];

    if (i < 2500) {
      dc.driverCtrl.jnt_enable[0] = 1;
      dc.driverCtrl.jnt_enable[1] = 1;
      dc.driverCtrl.jnt_enable[2] = 0;
      dc.driverCtrl.jnt_enable[3] = 1;
    } else if (i >= 2500 && i < 5000) {
      dc.driverCtrl.jnt_enable[0] = 1;
      dc.driverCtrl.jnt_enable[1] = 1;
      dc.driverCtrl.jnt_enable[2] = 0;
      dc.driverCtrl.jnt_enable[3] = 1;
    } else if (i >= 5000 && i < 7500) {
      dc.driverCtrl.jnt_enable[0] = 1;
      dc.driverCtrl.jnt_enable[1] = 1;
      dc.driverCtrl.jnt_enable[2] = 0;
      dc.driverCtrl.jnt_enable[3] = 1;
    } else if (i >= 7500 && i < 10000) {
      dc.driverCtrl.jnt_enable[0] = 1;
      dc.driverCtrl.jnt_enable[1] = 1;
      dc.driverCtrl.jnt_enable[2] = 0;
      dc.driverCtrl.jnt_enable[3] = 1;
    } else if (i == 10000) {
      i = 0;
    }

    if (dc.jntSens.enable[1] == 1) {
      if (fabs(eyou0_val - 1.57f) < 0.002f) {
        eyou0_mov_dir = 1;
      }

      if (fabs(eyou0_val - (-1.57f)) < 0.002f) {
        eyou0_mov_dir = 0;
      }

      if (eyou0_mov_dir == 0) {
        eyou0_val += 0.002;
      } else if (eyou0_mov_dir == 1) {
        eyou0_val -= 0.002;
      }
      // std::cout << "eyou0_val:" << eyou0_val << std::endl;
      dc.jntCtrl.j[1] = eyou0_val;
    } else {
      dc.jntCtrl.j[1] = dc.jntSens.j[1];
    }

    if (dc.jntSens.enable[0] == 1) {
      if (fabs(eyou1_val - 0.35f) < 0.002f) {
        eyou1_mov_dir = 1;  // -30deg方向运动
      }

      if (fabs(eyou0_val - (-0.52f)) < 0.002f) {
        eyou1_mov_dir = 0;  // +20deg方向运动
      }

      if (eyou1_mov_dir == 0) {
        eyou1_val += 0.002;
      } else if (eyou1_mov_dir == 1) {
        eyou1_val -= 0.002;
      }
      // std::cout << "eyou1_val:" << eyou1_val << std::endl;
      dc.jntCtrl.j[0] = eyou1_val;
    } else {
      dc.jntCtrl.j[0] = dc.jntSens.j[0];
    }

    if (dc.jntSens.enable[2] == 1) {
      if (fabs(zeroerr_val - 1.0472) < 0.01f) {
        zeroerr_mov_dir = 1;  // 向0deg运动
      }

      if (fabs(zeroerr_val - (0.0f)) < 0.01f) {
        zeroerr_mov_dir = 0;  // 向上运动
      }

      if (zeroerr_mov_dir == 0) {
        zeroerr_val += 0.0005;
      } else if (zeroerr_mov_dir == 1) {
        zeroerr_val -= 0.0005;
      }
      // std::cout << "zeroerr_val:" << zeroerr_val << std::endl;
      dc.jntCtrl.j[2] = zeroerr_val;
    } else {
      dc.jntCtrl.j[2] = dc.jntSens.j[2];
    }

    if (dc.jntSens.enable[3] == 1) {
      if (fabs(kinco_val - 535.0f) < 0.5f) {
        kinco_mov_dir = 1;  // 向下运动
      }

      if (fabs(kinco_val - (0.0f)) < 0.5f) {
        kinco_mov_dir = 0;  // 向上运动
      }

      if (kinco_mov_dir == 0) {
        kinco_val += 0.5;  // 1500rpm
      } else if (kinco_mov_dir == 1) {
        kinco_val -= 0.5;
      }
      // std::cout << "kinco_val:" << kinco_val << std::endl;
      dc.jntCtrl.j[3] = kinco_val;
    } else {
      dc.jntCtrl.j[3] = dc.jntSens.j[3];
    }

    dc.jntCtrl.setToShm();
    dc.driverCtrl.setToShm();

    /* 打印控制输出 */
    // std::cout << std::fixed << std::setprecision(3);
    // std::cout << "[" << getTimeStamp() << "] "
    //           << "CTRL -> "
    //           << "j0:" << std::setw(8) << eyou1_val << " en:" << std::setw(1)
    //           << dc.driverCtrl.jnt_enable[0] << " j1:" << std::setw(8) << eyou0_val
    //           << " en:" << std::setw(1) << dc.driverCtrl.jnt_enable[1] << " j2:" << std::setw(8)
    //           << zeroerr_val << " en:" << std::setw(1) << dc.driverCtrl.jnt_enable[2]
    //           << " j3:" << std::setw(8) << kinco_val << " en:" << std::setw(1)
    //           << dc.driverCtrl.jnt_enable[3] << std::endl;

    // 睡到“绝对时间点”
    clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &next, NULL);
  }

  return 0;
}
