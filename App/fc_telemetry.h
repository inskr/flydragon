#ifndef FC_TELEMETRY_H
#define FC_TELEMETRY_H

#include "fc_ctrl.h"

#include <stddef.h>

/*
 * Format one status line (state, channels, attitude, motors) into buf.
 * Pure formatting with no UART dependency so it is host-testable; the
 * caller decides when and where to send it. Returns the line length
 * excluding the NUL, or 0 when buf is NULL or too small.
 */
size_t fc_telemetry_format(char *buf,
                           size_t buf_size,
                           const fc_ctrl_ctx_t *ctx,
                           const imu_data_t *imu,
                           const ctrl_out_t *out);

#endif /* FC_TELEMETRY_H */
