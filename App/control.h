#ifndef CONTROL_H
#define CONTROL_H

#include "flight_state.h"
#include "pid.h"
#include "protocol.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float pitch_deg;
    float roll_deg;
    float yaw_deg;
    int16_t gyro_raw[3]; /* x, y, z at +/-2000 dps */
} sensor_snapshot_t;

typedef struct {
    flight_state_ctx_t flight;
    uint16_t channel[PROTOCOL_CHANNEL_COUNT];
    float last_pid_param[PROTOCOL_PID_PARAM_COUNT];

    PID_HandleTypeDef angle_roll;
    PID_HandleTypeDef angle_pitch;
    PID_HandleTypeDef rate_roll;
    PID_HandleTypeDef rate_pitch;
    PID_HandleTypeDef rate_yaw;

    int throttle_last;
    uint32_t tilt_warn_since_ms;
    uint32_t tilt_cut_since_ms;
} control_ctx_t;

void control_init(control_ctx_t *ctx);

/* Returns false when the frame is rejected; rejected frames do not refresh RC validity. */
bool control_on_rc_frame(control_ctx_t *ctx, const uint8_t *buf, uint32_t now_ms);
void control_on_imu(control_ctx_t *ctx, uint32_t now_ms);

/* Call at 10 Hz. */
void control_state_task(control_ctx_t *ctx,
                        uint32_t now_ms,
                        float roll_deg,
                        float pitch_deg);

/*
 * Run one cascaded-PID/output step. motor[] always receives four commands in
 * [0, 999] when ctx, sensor, and motor are non-NULL.
 */
void control_step(control_ctx_t *ctx,
                  const sensor_snapshot_t *sensor,
                  float dt_s,
                  uint32_t now_ms,
                  int motor[4]);

#endif /* CONTROL_H */
