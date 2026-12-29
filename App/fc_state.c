#include "fc_state.h"

#include "fc_config.h"
#include "rc_map.h"

#include <math.h>
#include <stddef.h>

void fc_state_init(fc_state_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    ctx->state = FC_DISARMED;
    ctx->rc_valid = false;
    ctx->imu_valid = false;
    ctx->rc_last_ms = 0;
    ctx->imu_last_ms = 0;
    ctx->arm_hold_ms = 0;
    ctx->fault_inhibit = false;
}

void fc_state_notify_rc(fc_state_ctx_t *ctx, uint32_t now_ms)
{
    if (ctx == NULL) {
        return;
    }
    ctx->rc_valid = true;
    ctx->rc_last_ms = now_ms;
}

void fc_state_notify_imu(fc_state_ctx_t *ctx, uint32_t now_ms)
{
    if (ctx == NULL) {
        return;
    }
    ctx->imu_valid = true;
    ctx->imu_last_ms = now_ms;
}

void fc_state_refresh(fc_state_ctx_t *ctx, uint32_t now_ms)
{
    if (ctx == NULL) {
        return;
    }

    if (ctx->rc_valid &&
        (uint32_t)(now_ms - ctx->rc_last_ms) > FLIGHT_RC_TIMEOUT_MS) {
        ctx->rc_valid = false;
    }
    if (ctx->imu_valid &&
        (uint32_t)(now_ms - ctx->imu_last_ms) > FLIGHT_IMU_TIMEOUT_MS) {
        ctx->imu_valid = false;
    }
}

void fc_state_force_failsafe(fc_state_ctx_t *ctx)
{
    if (ctx != NULL) {
        ctx->state = FC_FAILSAFE;
    }
}

void fc_state_set_fault(fc_state_ctx_t *ctx, bool fault)
{
    if (ctx != NULL) {
        ctx->fault_inhibit = fault;
    }
}

bool fc_state_task(fc_state_ctx_t *ctx,
                       uint32_t now_ms,
                       uint32_t period_ms,
                       const uint16_t channel[4],
                       float roll_deg,
                       float pitch_deg)
{
    if (ctx == NULL || channel == NULL) {
        return false;
    }

    fc_state_refresh(ctx, now_ms);

    switch (ctx->state) {
    case FC_DISARMED:
        if (!ctx->fault_inhibit && ctx->rc_valid && ctx->imu_valid &&
            rc_map_stick_low(channel[0]) && rc_map_stick_low(channel[3]) &&
            fabsf(roll_deg) < 10.0f && fabsf(pitch_deg) < 10.0f) {
            ctx->arm_hold_ms += period_ms;
            if (ctx->arm_hold_ms >= FC_ARM_HOLD_MS) {
                ctx->state = FC_ARMED;
                ctx->arm_hold_ms = 0;
                return true;
            }
        } else {
            ctx->arm_hold_ms = 0;
        }
        break;

    case FC_ARMED:
        if (rc_map_stick_low(channel[0]) && rc_map_stick_high(channel[3])) {
            ctx->state = FC_DISARMED;
        } else if (ctx->fault_inhibit || !ctx->rc_valid || !ctx->imu_valid) {
            ctx->state = FC_FAILSAFE;
        }
        break;

    case FC_FAILSAFE:
        if (ctx->rc_valid && ctx->imu_valid) {
            ctx->state = FC_DISARMED;
        }
        break;

    default:
        ctx->state = FC_DISARMED;
        break;
    }

    return false;
}
