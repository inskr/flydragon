#include "fc_ctrl.h"

#include "fc_config.h"
#include "mixer.h"
#include "rc_map.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static void control_clear_pid(fc_ctrl_ctx_t *ctx)
{
    PID_cleardata(&ctx->angle_roll);
    PID_cleardata(&ctx->angle_pitch);
    PID_cleardata(&ctx->rate_roll);
    PID_cleardata(&ctx->rate_pitch);
    PID_cleardata(&ctx->rate_yaw);
}

void fc_ctrl_init(fc_ctrl_ctx_t *ctx)
{
    PID_InitTypeDef init;
    unsigned int i;

    if (ctx == NULL) {
        return;
    }

    memset(ctx, 0, sizeof(*ctx));
    fc_state_init(&ctx->flight);
    for (i = 0; i < (unsigned int)RC_TUNE_AXIS_COUNT; i++) {
        ctx->last_tune[i][0] = -1.0f;
        ctx->last_tune[i][1] = -1.0f;
        ctx->last_tune[i][2] = -1.0f;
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
    ctx->idle_gate_enabled = true;
    ctx->idle_gate_active = false;
}

static PID_HandleTypeDef *tune_target(fc_ctrl_ctx_t *ctx, rc_tune_axis_t axis)
{
    switch (axis) {
    case RC_TUNE_RATE_ROLL:   return &ctx->rate_roll;
    case RC_TUNE_RATE_PITCH:  return &ctx->rate_pitch;
    case RC_TUNE_RATE_YAW:    return &ctx->rate_yaw;
    case RC_TUNE_ANGLE_ROLL:  return &ctx->angle_roll;
    case RC_TUNE_ANGLE_PITCH: return &ctx->angle_pitch;
    default:                  return NULL;
    }
}

/*
 * Per-axis online tuning. Only while disarmed, only with a configured
 * (non-zero) Kp, and idempotent: repeating the same values does not clear
 * PID history again.
 */
static void control_apply_tuning(fc_ctrl_ctx_t *ctx, const rc_input_t *frame)
{
    PID_HandleTypeDef *pid;
    float *last;

    if (frame->tune_axis == RC_TUNE_NONE ||
        ctx->flight.state != FC_DISARMED || frame->tune_kp < 0.01f) {
        return;
    }
    pid = tune_target(ctx, frame->tune_axis);
    last = ctx->last_tune[frame->tune_axis];
    if (pid == NULL || (frame->tune_kp == last[0] &&
                        frame->tune_ki == last[1] &&
                        frame->tune_kd == last[2])) {
        return;
    }
    PID_loadparam(pid, frame->tune_kp, frame->tune_ki, frame->tune_kd);
    PID_cleardata(pid);
    last[0] = frame->tune_kp;
    last[1] = frame->tune_ki;
    last[2] = frame->tune_kd;
}

bool fc_ctrl_on_rc_frame(fc_ctrl_ctx_t *ctx, const uint8_t *buf, uint32_t now_ms)
{
    rc_input_t frame;

    if (ctx == NULL || !rc_parser_parse(buf, &frame)) {
        return false;
    }

    if (ctx->seq_seen) {
        uint8_t gap = (uint8_t)(frame.seq - ctx->last_seq);
        if (gap == 0U) {
            ctx->rc_dup_count++;
        } else if (gap > 1U) {
            ctx->rc_drop_count += (uint32_t)gap - 1U;
        }
    }
    ctx->seq_seen = true;
    ctx->last_seq = frame.seq;
    ctx->switches = frame.switches;
    memcpy(ctx->channel, frame.channel, sizeof(ctx->channel));
    control_apply_tuning(ctx, &frame);
    fc_state_notify_rc(&ctx->flight, now_ms);
    return true;
}

void fc_ctrl_on_imu(fc_ctrl_ctx_t *ctx, uint32_t now_ms)
{
    if (ctx != NULL) {
        fc_state_notify_imu(&ctx->flight, now_ms);
    }
}

void fc_ctrl_state_task(fc_ctrl_ctx_t *ctx,
                        uint32_t now_ms,
                        uint32_t period_ms,
                        float roll_deg,
                        float pitch_deg)
{
    if (ctx == NULL) {
        return;
    }

    if (fc_state_task(&ctx->flight, now_ms, period_ms, ctx->channel,
                      roll_deg, pitch_deg)) {
        control_clear_pid(ctx);
    }
}

/* Hysteresis on the raw throttle channel; only meaningful while armed. */
static void idle_gate_update(fc_ctrl_ctx_t *ctx)
{
    if (!ctx->idle_gate_enabled || ctx->flight.state != FC_ARMED) {
        ctx->idle_gate_active = false;
        return;
    }
    if (ctx->idle_gate_active) {
        if (ctx->channel[0] >= FC_IDLE_GATE_EXIT_RAW) {
            ctx->idle_gate_active = false;
        }
    } else if (ctx->channel[0] <= FC_IDLE_GATE_ENTER_RAW) {
        ctx->idle_gate_active = true;
    }
}

typedef struct {
    float angle_roll;
    float angle_pitch;
    float rate_roll;
    float rate_pitch;
    float rate_yaw;
} integral_snapshot_t;

static integral_snapshot_t integral_snapshot(const fc_ctrl_ctx_t *ctx)
{
    integral_snapshot_t snap;

    snap.angle_roll = ctx->angle_roll.iOut;
    snap.angle_pitch = ctx->angle_pitch.iOut;
    snap.rate_roll = ctx->rate_roll.iOut;
    snap.rate_pitch = ctx->rate_pitch.iOut;
    snap.rate_yaw = ctx->rate_yaw.iOut;
    return snap;
}

static void integral_restore(fc_ctrl_ctx_t *ctx, integral_snapshot_t snap)
{
    ctx->angle_roll.iOut = snap.angle_roll;
    ctx->angle_pitch.iOut = snap.angle_pitch;
    ctx->rate_roll.iOut = snap.rate_roll;
    ctx->rate_pitch.iOut = snap.rate_pitch;
    ctx->rate_yaw.iOut = snap.rate_yaw;
}

void fc_ctrl_outer(fc_ctrl_ctx_t *ctx, const imu_data_t *sensor, float dt_s)
{
    integral_snapshot_t snap;

    if (ctx == NULL || sensor == NULL) {
        return;
    }
    idle_gate_update(ctx);
    snap = integral_snapshot(ctx);

    PID_calc(&ctx->angle_roll, rc_map_to_angle_deg(ctx->channel[1]),
             sensor->roll_deg, dt_s);
    PID_calc(&ctx->angle_pitch, rc_map_to_angle_deg(ctx->channel[2]),
             sensor->pitch_deg, dt_s);

    ctx->desired_roll_rate_dps = flight_clamp_f(ctx->angle_roll.out,
                                                -FLIGHT_RATE_MAX_DPS,
                                                FLIGHT_RATE_MAX_DPS);
    ctx->desired_pitch_rate_dps = flight_clamp_f(ctx->angle_pitch.out,
                                                 -FLIGHT_RATE_MAX_DPS,
                                                 FLIGHT_RATE_MAX_DPS);
    ctx->desired_yaw_rate_dps =
        flight_clamp_f(rc_map_to_rate_dps(ctx->channel[3]),
                       -FLIGHT_RATE_MAX_DPS, FLIGHT_RATE_MAX_DPS);

    if (ctx->idle_gate_active) {
        integral_restore(ctx, snap);
    }
}

static void zero_motors(int motor[4])
{
    motor[0] = 0;
    motor[1] = 0;
    motor[2] = 0;
    motor[3] = 0;
}

void fc_ctrl_inner(fc_ctrl_ctx_t *ctx,
                   const imu_data_t *sensor,
                   float dt_s,
                   uint32_t now_ms,
                   int motor[4])
{
    float tilt_deg;
    int throttle;
    integral_snapshot_t snap;

    if (motor == NULL) {
        return;
    }
    if (ctx == NULL || sensor == NULL) {
        zero_motors(motor);
        return;
    }

    idle_gate_update(ctx);
    snap = integral_snapshot(ctx);

    PID_calc(&ctx->rate_roll, ctx->desired_roll_rate_dps,
             (float)sensor->gyro_raw[0] * FLIGHT_GYRO_SCALE_DPS, dt_s);
    PID_calc(&ctx->rate_pitch, ctx->desired_pitch_rate_dps,
             (float)sensor->gyro_raw[1] * FLIGHT_GYRO_SCALE_DPS, dt_s);
    PID_calc(&ctx->rate_yaw, ctx->desired_yaw_rate_dps,
             (float)sensor->gyro_raw[2] * FLIGHT_GYRO_SCALE_DPS, dt_s);

    if (ctx->idle_gate_active) {
        integral_restore(ctx, snap);
    }

    fc_state_refresh(&ctx->flight, now_ms);

    if (ctx->flight.state != FC_ARMED ||
        !ctx->flight.rc_valid || !ctx->flight.imu_valid) {
        zero_motors(motor);
        ctx->throttle_last = FLIGHT_MOTOR_IDLE;
        ctx->tilt_warn_since_ms = 0;
        ctx->tilt_cut_since_ms = 0;
        return;
    }

    if (ctx->idle_gate_active) {
        /* Fixed idle on all motors; mixer desaturation must not lift
         * throttle while the craft is still on the ground. */
        motor[0] = FLIGHT_MOTOR_IDLE;
        motor[1] = FLIGHT_MOTOR_IDLE;
        motor[2] = FLIGHT_MOTOR_IDLE;
        motor[3] = FLIGHT_MOTOR_IDLE;
        ctx->throttle_last = FLIGHT_MOTOR_IDLE;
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
            fc_state_force_failsafe(&ctx->flight);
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

void fc_ctrl_step(fc_ctrl_ctx_t *ctx,
                  const imu_data_t *sensor,
                  float dt_s,
                  uint32_t now_ms,
                  int motor[4])
{
    if (motor == NULL) {
        return;
    }
    if (ctx == NULL || sensor == NULL) {
        zero_motors(motor);
        return;
    }
    fc_ctrl_outer(ctx, sensor, dt_s);
    fc_ctrl_inner(ctx, sensor, dt_s, now_ms, motor);
}
