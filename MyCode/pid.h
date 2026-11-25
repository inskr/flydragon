#ifndef __PID_H
#define __PID_H

#include <stdint.h>
#include <stdlib.h>

#define pid_Data_Limit(Data, min, max)      (((Data) < (min)) ? (min) : (((Data) > (max) ? (max) : (Data))))
#define pid_ABS(x)                          ((x) < 0 ? (-(x)) : (x))

typedef enum
{
    PID_MODE_POSITION   = 0,
    PID_MODE_ADD,
} PID_MODE_TypeDef;


typedef struct
{
    PID_MODE_TypeDef    mode;
    float               kp;
    float               ki;
    float               kd;
    float               iOutMax;
    float               outMax;
    float               dAlpha;         /* D 项一阶低通系数，<=0 关闭（方案 8.17） */
    float               iSepThres;      /* 积分分离阈值，<=0 关闭（方案 8.17） */
} PID_InitTypeDef;


typedef struct
{
    PID_MODE_TypeDef    mode;

    float               set;
    float               desired;
    float               measured;
    float               err3[3];

    float               kp;
    float               ki;
    float               kd;

    float               pOut;
    float               iOut;
    float               dOut;

    float               out;

    float               iOutMax;
    float               outMax;

    /* 方案 8.5 / 8.17 新增 */
    float               last_meas;      /* 微分先行：上一次的测量值 */
    float               dFilt;          /* D 项低通状态 */
    float               dAlpha;         /* 0.1-0.3，<=0 关闭滤波 */
    float               iSepThres;      /* 误差小于它才积分，<=0 关闭分离 */
    uint8_t             primed;         /* 首拍对齐 last_meas，避免启动时的微分冲击 */
} PID_HandleTypeDef;

/* 外环测量值  单位：角度 */
extern PID_HandleTypeDef pidPitch;
extern PID_HandleTypeDef pidRoll;
extern PID_HandleTypeDef pidYaw;

/* 内环测量值  单位：角度/秒 */
extern PID_HandleTypeDef pidGyrox;
extern PID_HandleTypeDef pidGyroy;
extern PID_HandleTypeDef pidGyroz;

/* dt 单位：秒。带 dt 之后积分/微分增益与循环频率解耦（方案 8.5） */
float PID_calc(PID_HandleTypeDef *pid, float exp_data, float real_data, float dt);
float PID_calc_err(PID_HandleTypeDef *pid, float err, float dt);
void  PID_init(PID_HandleTypeDef *pid, PID_InitTypeDef *PID);
void  PID_cleardata(PID_HandleTypeDef *pid);
void  PID_loadparam(PID_HandleTypeDef *pid, float kp, float ki, float kd);
void  PID_loadtarget(PID_HandleTypeDef *pid, float target);

#endif /* __PID_H */
