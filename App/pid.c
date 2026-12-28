#include "pid.h"

#include "flight_config.h"

#include <math.h>
#include <stddef.h>

/*
 * Position/incremental PID with dt. The position form uses
 * derivative-on-measurement, a first-order D-term filter, and integral
 * separation. Arithmetic is preserved from the pre-refactor implementation.
 */
float PID_calc(PID_HandleTypeDef *pid, float exp_data, float real_data, float dt)
{
    float err;
    float d_meas;

    if (pid == NULL) {
        return 0.0f;
    }
    if (dt <= 0.0f) {
        return pid->out;
    }

    pid->set = exp_data;
    pid->desired = exp_data;
    pid->measured = real_data;

    err = exp_data - real_data;
    pid->err3[2] = pid->err3[1];
    pid->err3[1] = pid->err3[0];
    pid->err3[0] = err;

    if (pid->mode == PID_MODE_POSITION) {
        if (!pid->primed) {
            pid->last_meas = real_data;
            pid->primed = 1;
            d_meas = 0.0f;
        } else {
            d_meas = (real_data - pid->last_meas) / dt;
            pid->last_meas = real_data;
        }

        pid->pOut = pid->kp * err;

        if (pid->iSepThres <= 0.0f || fabsf(err) < pid->iSepThres) {
            pid->iOut += pid->ki * err * dt;
        }
        if (pid->iOutMax != 0.0f) {
            pid->iOut = flight_clamp_f(pid->iOut,
                                       -pid->iOutMax, pid->iOutMax);
        }

        if (pid->dAlpha > 0.0f && pid->dAlpha < 1.0f) {
            pid->dFilt += pid->dAlpha * (d_meas - pid->dFilt);
        } else {
            pid->dFilt = d_meas;
        }
        pid->dOut = -pid->kd * pid->dFilt;

        pid->out = pid->pOut + pid->iOut + pid->dOut;
        if (pid->outMax != 0.0f) {
            pid->out = flight_clamp_f(pid->out, -pid->outMax, pid->outMax);
        }
    } else if (pid->mode == PID_MODE_ADD) {
        pid->pOut = pid->kp * (pid->err3[0] - pid->err3[1]);
        pid->iOut = pid->ki * pid->err3[0] * dt;
        pid->dOut = pid->kd *
                    ((pid->err3[0] - 2.0f * pid->err3[1] + pid->err3[2]) / dt);

        pid->out += pid->pOut + pid->iOut + pid->dOut;
        if (pid->outMax != 0.0f) {
            pid->out = flight_clamp_f(pid->out, -pid->outMax, pid->outMax);
        }
    }

    return pid->out;
}

void PID_init(PID_HandleTypeDef *pid, const PID_InitTypeDef *init)
{
    if (pid == NULL || init == NULL) {
        return;
    }

    pid->mode = init->mode;
    pid->kp = init->kp;
    pid->ki = init->ki;
    pid->kd = init->kd;
    pid->iOutMax = init->iOutMax;
    pid->outMax = init->outMax;
    pid->dAlpha = init->dAlpha;
    pid->iSepThres = init->iSepThres;

    PID_cleardata(pid);
}

void PID_cleardata(PID_HandleTypeDef *pid)
{
    if (pid == NULL) {
        return;
    }

    pid->set = 0.0f;
    pid->desired = 0.0f;
    pid->measured = 0.0f;
    pid->err3[0] = 0.0f;
    pid->err3[1] = 0.0f;
    pid->err3[2] = 0.0f;
    pid->pOut = 0.0f;
    pid->iOut = 0.0f;
    pid->dOut = 0.0f;
    pid->out = 0.0f;
    pid->last_meas = 0.0f;
    pid->dFilt = 0.0f;
    pid->primed = 0;
}

void PID_loadparam(PID_HandleTypeDef *pid, float kp, float ki, float kd)
{
    if (pid == NULL) {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}
