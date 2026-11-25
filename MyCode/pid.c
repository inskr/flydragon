#include "pid.h"
#include <math.h>

/* 外环测量值  单位：角度 */
PID_HandleTypeDef pidPitch;
PID_HandleTypeDef pidRoll;
PID_HandleTypeDef pidYaw;

/* 内环测量值  单位：角度/秒 */
PID_HandleTypeDef pidGyrox;
PID_HandleTypeDef pidGyroy;
PID_HandleTypeDef pidGyroz;

/*
 * 位置式/增量式 PID，带 dt。
 *
 * 和旧版的区别（方案 8.5 / 8.17）：
 *   1. 积分 iOut += ki * e * dt，微分 dOut = -kd * d(测量值)/dt，改成和循环频率无关；
 *   2. 微分先行：对测量值微分，目标跳变时不打微分冲击；
 *   3. D 项一阶低通，陀螺噪声不再直接打进 D；
 *   4. 积分分离：误差大时不积分，防止地面/起飞瞬间积分顶死。
 *
 * 注意：ki、kd 的量纲变了。老参数是"每拍"增益，换成 dt 实现后
 * ki_new = ki_old * 循环频率，kd_new = kd_old / 循环频率（方案 8.5 的换算表）。
 */
float PID_calc(PID_HandleTypeDef *pid, float exp_data, float real_data, float dt)
{
    float err;
    float d_meas;

    if (pid == NULL)
    {
        return 0.0f;
    }

    /* dt 异常（DWT 没起来、循环被打断）时保留上一拍输出，不要用非法 dt 去积分 */
    if (dt <= 0.0f)
    {
        return pid->out;
    }

    pid->set      = exp_data;
    pid->desired  = exp_data;
    pid->measured = real_data;

    err = exp_data - real_data;

    pid->err3[2] = pid->err3[1];
    pid->err3[1] = pid->err3[0];
    pid->err3[0] = err;

    if (pid->mode == PID_MODE_POSITION)
    {
        if (!pid->primed)
        {
            pid->last_meas = real_data;
            pid->primed    = 1;
            d_meas         = 0.0f;
        }
        else
        {
            d_meas         = (real_data - pid->last_meas) / dt;
            pid->last_meas = real_data;
        }

        pid->pOut = pid->kp * err;

        if (pid->iSepThres <= 0.0f || fabsf(err) < pid->iSepThres)
        {
            pid->iOut += pid->ki * err * dt;
        }

        if (pid->iOutMax != 0.0f)
        {
            pid->iOut = pid_Data_Limit(pid->iOut, -(pid->iOutMax), pid->iOutMax);
        }

        if (pid->dAlpha > 0.0f && pid->dAlpha < 1.0f)
        {
            pid->dFilt += pid->dAlpha * (d_meas - pid->dFilt);
        }
        else
        {
            pid->dFilt = d_meas;
        }

        pid->dOut = -pid->kd * pid->dFilt;

        pid->out = pid->pOut + pid->iOut + pid->dOut;

        if (pid->outMax != 0.0f)
        {
            pid->out = pid_Data_Limit(pid->out, -(pid->outMax), pid->outMax);
        }
    }
    else if (pid->mode == PID_MODE_ADD)
    {
        /* 增量式：这一版没有用到，同样按 dt 实现，留作以后用 */
        pid->pOut = pid->kp * (pid->err3[0] - pid->err3[1]);
        pid->iOut = pid->ki * pid->err3[0] * dt;
        pid->dOut = pid->kd * ((pid->err3[0] - 2.0f * pid->err3[1] + pid->err3[2]) / dt);

        pid->out += pid->pOut + pid->iOut + pid->dOut;

        if (pid->outMax != 0.0f)
        {
            pid->out = pid_Data_Limit(pid->out, -(pid->outMax), pid->outMax);
        }
    }

    return pid->out;
}

/* 直接给误差的版本，当前工程没有调用，接口保留 */
float PID_calc_err(PID_HandleTypeDef *pid, float err, float dt)
{
    if (pid == NULL || dt <= 0.0f)
    {
        return 0.0f;
    }

    if (pid->mode == PID_MODE_POSITION)
    {
        pid->err3[2] = pid->err3[1];
        pid->err3[1] = pid->err3[0];
        pid->err3[0] = err;

        pid->pOut = pid->kp * err;

        if (pid->iSepThres <= 0.0f || fabsf(err) < pid->iSepThres)
        {
            pid->iOut += pid->ki * err * dt;
        }
        if (pid->iOutMax != 0.0f)
        {
            pid->iOut = pid_Data_Limit(pid->iOut, -(pid->iOutMax), pid->iOutMax);
        }

        pid->dOut = pid->kd * (err - pid->err3[1]) / dt;

        pid->out = pid->pOut + pid->iOut + pid->dOut;
        if (pid->outMax != 0.0f)
        {
            pid->out = pid_Data_Limit(pid->out, -(pid->outMax), pid->outMax);
        }
    }
    else if (pid->mode == PID_MODE_ADD)
    {
        pid->err3[2] = pid->err3[1];
        pid->err3[1] = pid->err3[0];
        pid->err3[0] = err;

        pid->pOut = pid->kp * (pid->err3[0] - pid->err3[1]);
        pid->iOut = pid->ki * pid->err3[0] * dt;
        pid->dOut = pid->kd * ((pid->err3[0] - 2.0f * pid->err3[1] + pid->err3[2]) / dt);

        pid->out += pid->pOut + pid->iOut + pid->dOut;

        if (pid->outMax != 0.0f)
        {
            pid->out = pid_Data_Limit(pid->out, -(pid->outMax), pid->outMax);
        }
    }

    return pid->out;
}

void PID_init(PID_HandleTypeDef *pid, PID_InitTypeDef *PID)
{
    if (pid == NULL || PID == NULL)
    {
        return;
    }

    pid->mode      = PID->mode;
    pid->kp        = PID->kp;
    pid->ki        = PID->ki;
    pid->kd        = PID->kd;
    pid->iOutMax   = PID->iOutMax;
    pid->outMax    = PID->outMax;
    pid->dAlpha    = PID->dAlpha;
    pid->iSepThres = PID->iSepThres;

    /* 方案 3.4：初始化完必须清历史数据，否则第一拍用的是脏积分和脏微分 */
    PID_cleardata(pid);
}

void PID_cleardata(PID_HandleTypeDef *pid)
{
    if (pid == NULL)
    {
        return;
    }

    pid->set         = 0.0f;
    pid->desired     = 0.0f;
    pid->measured    = 0.0f;
    pid->err3[0]     = 0.0f;
    pid->err3[1]     = 0.0f;
    pid->err3[2]     = 0.0f;
    pid->pOut        = 0.0f;
    pid->iOut        = 0.0f;
    pid->dOut        = 0.0f;
    pid->out         = 0.0f;
    pid->last_meas   = 0.0f;
    pid->dFilt       = 0.0f;
    pid->primed      = 0;
}

void PID_loadparam(PID_HandleTypeDef *pid, float kp, float ki, float kd)
{
    if (pid == NULL)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

void PID_loadtarget(PID_HandleTypeDef *pid, float target)
{
    if (pid == NULL)
    {
        return;
    }

    pid->set     = target;
    pid->desired = target;
}
