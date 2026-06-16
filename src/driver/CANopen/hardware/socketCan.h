#ifndef __SOCKET_CAN_H
#define __SOCKET_CAN_H

#include <errno.h>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <pthread.h>
#include <signal.h>
#include <stdbool.h>
#include <stdint.h>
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
#include "Leadshine_HP_Ctrl.h"
#include "Leadshine_HR_Ctrl.h"
#include "Leadshine_WP_Ctrl.h"
#include "Leadshine_WL_Ctrl.h"
#include "canfestival.h"
#include "data.h"
#include "servo/servo_driver/check_timer.h"
#include "timer.h"
#include "timer0.h"
#include "timerscfg.h"

extern pthread_t can_recv_id;
void * socketCanRecvTask(void);  // CANopen接收线程
void socketCanInit(uint8_t can_inx);
bool socketCan0Init(void);
bool socketCan1Init(void);
int socketCanRecvTaskStart(void);
void* socketCanRecvBothTask(void);
void canRecvStop(void);

#endif