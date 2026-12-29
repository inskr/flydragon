#ifndef FC_STATE_H
#define FC_STATE_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    FC_DISARMED = 0,
    FC_ARMED,
    FC_FAILSAFE
} fc_state_t;

typedef struct {
    fc_state_t state;
    bool rc_valid;
    bool imu_valid;
    uint32_t rc_last_ms;
    uint32_t imu_last_ms;
    uint32_t arm_hold_ms;
    bool fault_inhibit; /* Init/calibration fault: arming is prohibited. */
} fc_state_ctx_t;

void fc_state_init(fc_state_ctx_t *ctx);
void fc_state_notify_rc(fc_state_ctx_t *ctx, uint32_t now_ms);
void fc_state_notify_imu(fc_state_ctx_t *ctx, uint32_t now_ms);
void fc_state_refresh(fc_state_ctx_t *ctx, uint32_t now_ms);
void fc_state_force_failsafe(fc_state_ctx_t *ctx);
void fc_state_set_fault(fc_state_ctx_t *ctx, bool fault);

/*
 * Run the arm/disarm/failsafe task (100 Hz safety arbitration in stage 3).
 * period_ms is the caller's task period; the arm gesture must be held for
 * FC_ARM_HOLD_MS of accumulated task time, independent of the call rate.
 * Disarm is immediate. Returns true only on the tick that transitions into
 * FC_ARMED, so the caller can clear controller history at that point.
 */
bool fc_state_task(fc_state_ctx_t *ctx,
                       uint32_t now_ms,
                       uint32_t period_ms,
                       const uint16_t channel[4],
                       float roll_deg,
                       float pitch_deg);

#endif /* FC_STATE_H */
