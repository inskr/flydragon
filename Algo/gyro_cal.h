#ifndef GYRO_CAL_H
#define GYRO_CAL_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Stationary gyro bias estimation. Feed raw samples while the craft is
 * still; gyro_cal_finish() rejects the calibration when the spread or the
 * bias itself is implausibly large (movement, wrong scale, dead sensor).
 */
typedef struct {
    double sum[3];
    double sum_sq[3];
    uint32_t count;
} gyro_cal_ctx_t;

void gyro_cal_init(gyro_cal_ctx_t *ctx);
void gyro_cal_add(gyro_cal_ctx_t *ctx, const int16_t gyro_raw[3]);

/*
 * On success writes the per-axis bias in raw LSB. max_stddev_lsb bounds the
 * per-axis standard deviation, max_bias_lsb bounds |bias| per axis.
 */
bool gyro_cal_finish(const gyro_cal_ctx_t *ctx,
                     float bias_lsb[3],
                     float max_stddev_lsb,
                     float max_bias_lsb);

#endif /* GYRO_CAL_H */
