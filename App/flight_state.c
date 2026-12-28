#include "flight_state.h"

#include "flight_config.h"
#include "rc_map.h"

#include <math.h>
#include <stddef.h>

void flight_state_init(flight_state_ctx_t *ctx)
{
    if (ctx == NULL) {
        return;
    }

    ctx->state = FLIGHT_DISARMED;
    ctx->rc_valid = false;
    ctx->imu_valid = false;
    ctx->rc_last_ms = 0;
    ctx->imu_last_ms = 0;
    ctx->arm_hold_ticks = 0;
}

void flight_state_notify_rc(flight_state_ctx_t *ctx, uint32_t now_ms)
{
    if (ctx == NULL) {
        return;
    }
    ctx->rc_valid = true;
    ctx->rc_last_ms = now_ms;
}

void flight_state_notify_imu(flight_state_ctx_t *ctx, uint32_t now_ms)
{
    if (ctx == NULL) {
        return;
    }
    ctx->imu_valid = true;
    ctx->imu_last_ms = now_ms;
}

void flight_state_refresh(flight_state_ctx_t *ctx, uint32_t now_ms)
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

void flight_state_force_failsafe(flight_state_ctx_t *ctx)
{
    if (ctx != NULL) {
        ctx->state = FLIGHT_FAILSAFE;
    }
}

bool flight_state_task(flight_state_ctx_t *ctx,
                       uint32_t now_ms,
                       const uint16_t channel[4],
                       float roll_deg,
                       float pitch_deg)
{
    if (ctx == NULL || channel == NULL) {
        return false;
    }

    flight_state_refresh(ctx, now_ms);

    switch (ctx->state) {
    case FLIGHT_DISARMED:
        if (ctx->rc_valid && ctx->imu_valid &&
            rc_map_stick_low(channel[0]) && rc_map_stick_low(channel[3]) &&
            fabsf(roll_deg) < 10.0f && fabsf(pitch_deg) < 10.0f) {
            if (ctx->arm_hold_ticks < 0xFFFFU) {
                ctx->arm_hold_ticks++;
            }
            if (ctx->arm_hold_ticks >= FLIGHT_ARM_HOLD_TICKS) {
                ctx->state = FLIGHT_ARMED;
                ctx->arm_hold_ticks = 0;
                return true;
            }
        } else {
            ctx->arm_hold_ticks = 0;
        }
        break;

    case FLIGHT_ARMED:
        if (rc_map_stick_low(channel[0]) && rc_map_stick_high(channel[3])) {
            ctx->state = FLIGHT_DISARMED;
        } else if (!ctx->rc_valid || !ctx->imu_valid) {
            ctx->state = FLIGHT_FAILSAFE;
        }
        break;

    case FLIGHT_FAILSAFE:
        if (ctx->rc_valid && ctx->imu_valid) {
            ctx->state = FLIGHT_DISARMED;
        }
        break;

    default:
        ctx->state = FLIGHT_DISARMED;
        break;
    }

    return false;
}
