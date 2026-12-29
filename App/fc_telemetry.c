#include "fc_telemetry.h"

#include <stdio.h>

size_t fc_telemetry_format(char *buf,
                           size_t buf_size,
                           const fc_ctrl_ctx_t *ctx,
                           const imu_data_t *imu,
                           const ctrl_out_t *out)
{
    int written;

    if (buf == NULL || buf_size == 0U || ctx == NULL || imu == NULL ||
        out == NULL) {
        return 0U;
    }
    written = snprintf(buf, buf_size,
                       "st=%d ch=%u,%u,%u,%u att=%.1f,%.1f,%.1f "
                       "mot=%d,%d,%d,%d\r\n",
                       (int)ctx->flight.state,
                       (unsigned)ctx->channel[0], (unsigned)ctx->channel[1],
                       (unsigned)ctx->channel[2], (unsigned)ctx->channel[3],
                       (double)imu->roll_deg, (double)imu->pitch_deg,
                       (double)imu->yaw_deg,
                       out->motor[0], out->motor[1], out->motor[2],
                       out->motor[3]);
    if (written < 0 || (size_t)written >= buf_size) {
        return 0U;
    }
    return (size_t)written;
}
