#ifndef FLIGHT_STATE_H
#define FLIGHT_STATE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    FLIGHT_DISARMED = 0,
    FLIGHT_ARMED,
    FLIGHT_FAILSAFE
} flight_state_t;

typedef struct {
    flight_state_t state;
    bool rc_valid;
    bool imu_valid;
    uint32_t rc_last_ms;
    uint32_t imu_last_ms;
    uint16_t arm_hold_ticks;
} flight_state_ctx_t;

void flight_state_init(flight_state_ctx_t *ctx);
void flight_state_notify_rc(flight_state_ctx_t *ctx, uint32_t now_ms);
void flight_state_notify_imu(flight_state_ctx_t *ctx, uint32_t now_ms);
void flight_state_refresh(flight_state_ctx_t *ctx, uint32_t now_ms);
void flight_state_force_failsafe(flight_state_ctx_t *ctx);

/*
 * Run the 10 Hz arm/disarm/failsafe task. Returns true only on the tick that
 * transitions into FLIGHT_ARMED, so the caller can clear controller history
 * at exactly the same point as the pre-refactor code.
 */
bool flight_state_task(flight_state_ctx_t *ctx,
                       uint32_t now_ms,
                       const uint16_t channel[4],
                       float roll_deg,
                       float pitch_deg);

#endif /* FLIGHT_STATE_H */
