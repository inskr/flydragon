#include "control.h"

#include "flight_config.h"
#include "mixer.h"
#include "rc_map.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static void control_clear_pid(control_ctx_t *ctx)
{
    PID_cleardata(&ctx->angle_roll);
    PID_cleardata(&ctx->angle_pitch);
    PID_cleardata(&ctx->rate_roll);
    PID_cleardata(&ctx->rate_pitch);
    PID_cleardata(&ctx->rate_yaw);
}

void control_init(control_ctx_t *ctx)
{
    PID_InitTypeDef init;
    unsigned int i;

    if (ctx == NULL) {
        return;
    }

    memset(ctx, 0, sizeof(*ctx));
    flight_state_init(&ctx->flight);
    for (i = 0; i < PROTOCOL_PID_PARAM_COUNT; i++) {
        ctx->last_pid_param[i] = -1.0f;
    }

    init.mode = PID_MODE_POSITION;
    init.kp = FLIGHT_DEF_RATE_KP;
    init.ki = FLIGHT_DEF_RATE_KI;
    init.kd = FLIGHT_DEF_RATE_KD;
    init.iOutMax = FLIGHT_RATE_I_MAX;
    init.outMax = FLIGHT_RATE_OUT_MAX;
    init.dAlpha = FLIGHT_DEF_D_ALPHA;
    init.iSepThres = FLIGHT_RATE_ISEP_DPS;
    PID_init(&ctx->rate_roll, &init);
    PID_init(&ctx->rate_pitch, &init);
    PID_init(&ctx->rate_yaw, &init);

    init.kp = FLIGHT_DEF_ANGLE_KP;
    init.ki = FLIGHT_DEF_ANGLE_KI;
    init.kd = FLIGHT_DEF_ANGLE_KD;
    init.iOutMax = FLIGHT_ANGLE_I_MAX;
    init.outMax = FLIGHT_ANGLE_OUT_MAX;
    init.dAlpha = FLIGHT_DEF_D_ALPHA;
    init.iSepThres = FLIGHT_ANGLE_ISEP_DEG;
    PID_init(&ctx->angle_roll, &init);
    PID_init(&ctx->angle_pitch, &init);

    control_clear_pid(ctx);
    ctx->throttle_last = FLIGHT_MOTOR_IDLE;
}

static void control_apply_pid_params(control_ctx_t *ctx,
                                     const float param[PROTOCOL_PID_PARAM_COUNT])
{
    bool changed = false;
    unsigned int i;

    for (i = 0; i < PROTOCOL_PID_PARAM_COUNT; i++) {
        if (param[i] > 20.0f) {
            return;
        }
        if (param[i] != ctx->last_pid_param[i]) {
            changed = true;
        }
    }

    /* An all-zero/unconfigured transmitter must not erase the defaults. */
    if (param[0] < 0.01f || param[3] < 0.01f || !changed) {
        return;
    }

    /* Never change gains while armed or in failsafe. */
    if (ctx->flight.state != FLIGHT_DISARMED) {
        return;
    }

    PID_loadparam(&ctx->rate_roll, param[0], param[1], param[2]);
    PID_loadparam(&ctx->rate_pitch, param[0], param[1], param[2]);
    PID_loadparam(&ctx->rate_yaw, param[0], param[1], param[2]);
    PID_loadparam(&ctx->angle_roll, param[3], param[4], param[5]);
    PID_loadparam(&ctx->angle_pitch, param[3], param[4], param[5]);
    control_clear_pid(ctx);

    for (i = 0; i < PROTOCOL_PID_PARAM_COUNT; i++) {
        ctx->last_pid_param[i] = param[i];
    }
}

bool control_on_rc_frame(control_ctx_t *ctx, const uint8_t *buf, uint32_t now_ms)
{
    protocol_frame_t frame;

    if (ctx == NULL || !protocol_parse_frame(buf, &frame)) {
        return false;
    }

    memcpy(ctx->channel, frame.channel, sizeof(ctx->channel));
    control_apply_pid_params(ctx, frame.pid_param);
    flight_state_notify_rc(&ctx->flight, now_ms);
    return true;
}

void control_on_imu(control_ctx_t *ctx, uint32_t now_ms)
{
    if (ctx != NULL) {
        flight_state_notify_imu(&ctx->flight, now_ms);
    }
}

void control_state_task(control_ctx_t *ctx,
                        uint32_t now_ms,
                        float roll_deg,
                        float pitch_deg)
{
    if (ctx == NULL) {
        return;
    }

    if (flight_state_task(&ctx->flight, now_ms, ctx->channel,
                          roll_deg, pitch_deg)) {
        control_clear_pid(ctx);
    }
}

static void zero_motors(int motor[4])
{
    motor[0] = 0;
    motor[1] = 0;
    motor[2] = 0;
    motor[3] = 0;
}

void control_step(control_ctx_t *ctx,
                  const sensor_snapshot_t *sensor,
                  float dt_s,
                  uint32_t now_ms,
                  int motor[4])
{
    float desired_roll_deg;
    float desired_pitch_deg;
    float desired_yaw_rate_dps;
    float desired_roll_rate_dps;
    float desired_pitch_rate_dps;
    float tilt_deg;
    int throttle;

    if (motor == NULL) {
        return;
    }
    if (ctx == NULL || sensor == NULL) {
        zero_motors(motor);
        return;
    }

    desired_roll_deg = rc_map_to_angle_deg(ctx->channel[1]);
    desired_pitch_deg = rc_map_to_angle_deg(ctx->channel[2]);
    desired_yaw_rate_dps = rc_map_to_rate_dps(ctx->channel[3]);

    PID_calc(&ctx->angle_roll, desired_roll_deg, sensor->roll_deg, dt_s);
    PID_calc(&ctx->angle_pitch, desired_pitch_deg, sensor->pitch_deg, dt_s);

    desired_roll_rate_dps = flight_clamp_f(ctx->angle_roll.out,
                                           -FLIGHT_RATE_MAX_DPS,
                                           FLIGHT_RATE_MAX_DPS);
    desired_pitch_rate_dps = flight_clamp_f(ctx->angle_pitch.out,
                                            -FLIGHT_RATE_MAX_DPS,
                                            FLIGHT_RATE_MAX_DPS);
    desired_yaw_rate_dps = flight_clamp_f(desired_yaw_rate_dps,
                                          -FLIGHT_RATE_MAX_DPS,
                                          FLIGHT_RATE_MAX_DPS);

    PID_calc(&ctx->rate_roll, desired_roll_rate_dps,
             (float)sensor->gyro_raw[0] * FLIGHT_GYRO_SCALE_DPS, dt_s);
    PID_calc(&ctx->rate_pitch, desired_pitch_rate_dps,
             (float)sensor->gyro_raw[1] * FLIGHT_GYRO_SCALE_DPS, dt_s);
    PID_calc(&ctx->rate_yaw, desired_yaw_rate_dps,
             (float)sensor->gyro_raw[2] * FLIGHT_GYRO_SCALE_DPS, dt_s);

    flight_state_refresh(&ctx->flight, now_ms);

    if (ctx->flight.state != FLIGHT_ARMED ||
        !ctx->flight.rc_valid || !ctx->flight.imu_valid) {
        zero_motors(motor);
        ctx->throttle_last = FLIGHT_MOTOR_IDLE;
        ctx->tilt_warn_since_ms = 0;
        ctx->tilt_cut_since_ms = 0;
        return;
    }

    tilt_deg = (fabsf(sensor->roll_deg) > fabsf(sensor->pitch_deg))
                   ? fabsf(sensor->roll_deg)
                   : fabsf(sensor->pitch_deg);

    if (tilt_deg > FLIGHT_TILT_CUT_DEG) {
        if (ctx->tilt_cut_since_ms == 0U) {
            ctx->tilt_cut_since_ms = now_ms;
        }
        if ((uint32_t)(now_ms - ctx->tilt_cut_since_ms) >=
            FLIGHT_TILT_HOLD_MS) {
            zero_motors(motor);
            ctx->throttle_last = FLIGHT_MOTOR_IDLE;
            flight_state_force_failsafe(&ctx->flight);
            return;
        }
    } else {
        ctx->tilt_cut_since_ms = 0;
    }

    if (tilt_deg > FLIGHT_TILT_WARN_DEG) {
        if (ctx->tilt_warn_since_ms == 0U) {
            ctx->tilt_warn_since_ms = now_ms;
        }
    } else {
        ctx->tilt_warn_since_ms = 0;
    }

    throttle = rc_map_to_throttle(ctx->channel[0]);
    if (throttle > ctx->throttle_last + FLIGHT_THROTTLE_SLEW) {
        throttle = ctx->throttle_last + FLIGHT_THROTTLE_SLEW;
    }
    if (throttle < ctx->throttle_last - FLIGHT_THROTTLE_SLEW) {
        throttle = ctx->throttle_last - FLIGHT_THROTTLE_SLEW;
    }
    ctx->throttle_last = throttle;

    if (ctx->tilt_warn_since_ms != 0U &&
        (uint32_t)(now_ms - ctx->tilt_warn_since_ms) >=
            FLIGHT_TILT_HOLD_MS) {
        throttle = throttle * 30 / 100;
        if (throttle < FLIGHT_MOTOR_IDLE) {
            throttle = FLIGHT_MOTOR_IDLE;
        }
    }

    mixer_compute(throttle,
                  ctx->rate_roll.out,
                  ctx->rate_pitch.out,
                  ctx->rate_yaw.out,
                  motor);
}
