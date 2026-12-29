#include "gyro_cal.h"

#include <math.h>
#include <stddef.h>

void gyro_cal_init(gyro_cal_ctx_t *ctx)
{
    int i;

    if (ctx == NULL) {
        return;
    }
    for (i = 0; i < 3; i++) {
        ctx->sum[i] = 0.0;
        ctx->sum_sq[i] = 0.0;
    }
    ctx->count = 0;
}

void gyro_cal_add(gyro_cal_ctx_t *ctx, const int16_t gyro_raw[3])
{
    int i;

    if (ctx == NULL || gyro_raw == NULL) {
        return;
    }
    for (i = 0; i < 3; i++) {
        double v = (double)gyro_raw[i];
        ctx->sum[i] += v;
        ctx->sum_sq[i] += v * v;
    }
    ctx->count++;
}

bool gyro_cal_finish(const gyro_cal_ctx_t *ctx,
                     float bias_lsb[3],
                     float max_stddev_lsb,
                     float max_bias_lsb)
{
    int i;

    if (ctx == NULL || bias_lsb == NULL || ctx->count < 50U) {
        return false;
    }
    for (i = 0; i < 3; i++) {
        double mean = ctx->sum[i] / (double)ctx->count;
        double var = ctx->sum_sq[i] / (double)ctx->count - mean * mean;
        double stddev = (var > 0.0) ? sqrt(var) : 0.0;

        if (stddev > (double)max_stddev_lsb ||
            fabs(mean) > (double)max_bias_lsb) {
            return false;
        }
        bias_lsb[i] = (float)mean;
    }
    return true;
}
