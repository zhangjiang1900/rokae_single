#ifndef __TIMER0_H
#define __TIMER0_H

// #include "main.h"
#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stdio.h>
#include <sys/select.h>
#include <sys/time.h>
#include <pthread.h>
#include <stdlib.h>
#include <unistd.h>

#include "applicfg.h"
#include "timerscfg.h"

extern pthread_t canopen_timer_id;   // CANopen定时器线程句柄
void CANopen_Timer_Task(void);       // CANopen定时器线程
void CANopen_Timer_Stop(void);
int canopen_timer_task_start(void);
#ifdef __cplusplus
}
#endif

#endif
