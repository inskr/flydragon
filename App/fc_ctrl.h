#ifndef FC_CTRL_H
#define FC_CTRL_H

#include "fc_state.h"
#include "pid.h"
#include "rc_parser.h"

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float pitch_deg;
    float roll_deg;
    float yaw_deg;
    int16_t gyro_raw[3]; /* x, y, z at +/-2000 dps */
} imu_data_t;

/* Motor commands on the PWM scale, each within [0, FLIGHT_PWM_MAX]. */
typedef struct {
    int motor[4];
} ctrl_out_t;

typedef struct {
    fc_state_ctx_t flight;
    uint16_t channel[RC_CHANNEL_COUNT];
    float last_tune[RC_TUNE_AXIS_COUNT][3];
    uint8_t switches;
    uint8_t last_seq;
    bool seq_seen;
    uint32_t rc_drop_count; /* Frames inferred lost from sequence gaps. */
    uint32_t rc_dup_count;  /* Repeated sequence numbers. */

    PID_HandleTypeDef angle_roll;
    PID_HandleTypeDef angle_pitch;
    PID_HandleTypeDef rate_roll;
    PID_HandleTypeDef rate_pitch;
    PID_HandleTypeDef rate_yaw;

    int throttle_last;
    uint32_t tilt_warn_since_ms;
    uint32_t tilt_cut_since_ms;

    /* Stage 3: outer-loop setpoints consumed by the inner loop. */
    float desired_roll_rate_dps;
    float desired_pitch_rate_dps;
    float desired_yaw_rate_dps;

    /* Idle Gate: armed at low throttle outputs fixed idle, integrals frozen. */
    bool idle_gate_enabled;
    bool idle_gate_active;
} fc_ctrl_ctx_t;

void fc_ctrl_init(fc_ctrl_ctx_t *ctx);

/* Returns false when the frame is rejected; rejected frames do not refresh RC validity. */
bool fc_ctrl_on_rc_frame(fc_ctrl_ctx_t *ctx, const uint8_t *buf, uint32_t now_ms);
void fc_ctrl_on_imu(fc_ctrl_ctx_t *ctx, uint32_t now_ms);

/* Safety arbitration; call at 100 Hz with period_ms = task period. */
void fc_ctrl_state_task(fc_ctrl_ctx_t *ctx,
                        uint32_t now_ms,
                        uint32_t period_ms,
                        float roll_deg,
                        float pitch_deg);

/* 100 Hz angle outer loop: updates the desired rates for the inner loop. */
void fc_ctrl_outer(fc_ctrl_ctx_t *ctx, const imu_data_t *sensor, float dt_s);

/*
 * 200 Hz rate inner loop + Idle Gate + tilt protection + mixer.
 * motor[] always receives four commands in [0, 999] when non-NULL.
 */
void fc_ctrl_inner(fc_ctrl_ctx_t *ctx,
                   const imu_data_t *sensor,
                   float dt_s,
                   uint32_t now_ms,
                   int motor[4]);

/* Outer + inner in one call; kept for host tests and the baseline replay. */
void fc_ctrl_step(fc_ctrl_ctx_t *ctx,
                  const imu_data_t *sensor,
                  float dt_s,
                  uint32_t now_ms,
                  int motor[4]);

#endif /* FC_CTRL_H */
