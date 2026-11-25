#ifndef __REMOTE_H
#define __REMOTE_H

#include "tim.h"
#include <stdint.h>

/* 飞行状态（方案 8.7）：没有解锁动作，电机不会转 */
typedef enum
{
    ST_DISARMED = 0,        /* 上锁：四路输出恒 0 */
    ST_ARMED,               /* 解锁：正常控制 */
    ST_FAILSAFE             /* 失效保护：遥控或姿态数据断供 */
} flight_state_t;

extern volatile flight_state_t g_state;

void    remoteInit(void);
uint8_t remoteParse(const uint8_t *buf);    /* 返回 0 表示这一包有效（方案 9.2） */
void    remoteNotifyImu(void);              /* 每收到一帧有效姿态调用一次 */
void    stateTask(void);                    /* 10Hz 慢任务：解锁状态机 */
void    remoteMath(float dt);
void    motorControl(void);

#endif /* __REMOTE_H */
