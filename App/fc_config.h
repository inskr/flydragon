#ifndef FC_CONFIG_H
#define FC_CONFIG_H

/*
 * Single source of truth for flight-control tuning and timing constants.
 * Values inherited from the pre-refactor remote.c (master a7dd2b6) stay
 * unchanged until the stage that intentionally changes that behaviour.
 * Hardware pin assignments remain in flydragon.ioc / CubeMX output.
 */

/* RC input range and mapping. */
#define FLIGHT_RC_RAW_MIN          900U
#define FLIGHT_RC_RAW_MAX          3100U
#define FLIGHT_RC_THROTTLE_MIN     1000U
#define FLIGHT_RC_THROTTLE_MAX     2000U
#define FLIGHT_RC_MID              1500.0f
#define FLIGHT_RC_HALF             500.0f
#define FLIGHT_RC_DEAD             20.0f

/* TIM2 ARR is 999, so motor commands use the same 0..999 scale. */
#define FLIGHT_PWM_MAX             999
#define FLIGHT_MOTOR_IDLE          60
#define FLIGHT_THROTTLE_SLEW       20

#define FLIGHT_ANGLE_MAX_DEG       30.0f
#define FLIGHT_RATE_MAX_DPS        150.0f

#define FLIGHT_TILT_WARN_DEG       45.0f
#define FLIGHT_TILT_CUT_DEG        75.0f
#define FLIGHT_TILT_HOLD_MS        200U
#define FLIGHT_RC_TIMEOUT_MS       300U
#define FLIGHT_IMU_TIMEOUT_MS      50U
#define FLIGHT_ARM_HOLD_TICKS      15U  /* Legacy 10 Hz state task: 1.5 s. */
#define FC_ARM_HOLD_MS             1500U

/* Stage 3 scheduler targets. Periods are configuration, not measured WCET. */
#define FC_TASK_CONTROL_PERIOD_MS  5U    /* 200 Hz IMU + rate loop + mixer. */
#define FC_TASK_OUTER_PERIOD_MS    10U   /* 100 Hz angle loop. */
#define FC_TASK_SAFETY_PERIOD_MS   10U   /* 100 Hz timeout/tilt arbitration. */
#define FC_TASK_RC_PERIOD_MS       20U   /* 50 Hz RC receive and gestures. */
#define FC_TASK_SLOW_PERIOD_MS     100U  /* 10 Hz LED and telemetry. */

/* Stage 3 Idle Gate thresholds on the raw throttle channel, with hysteresis. */
#define FC_IDLE_GATE_ENTER_RAW     1050U
#define FC_IDLE_GATE_EXIT_RAW      1100U

/* Stage 3 watchdog target; validate against the actual LSI on hardware. */
#define FC_IWDG_TIMEOUT_MS         500U

/* Default PID values, unchanged from remote.c. */
#define FLIGHT_DEF_RATE_KP         1.5f
#define FLIGHT_DEF_RATE_KI         0.05f
#define FLIGHT_DEF_RATE_KD         0.0f
#define FLIGHT_RATE_I_MAX          100.0f
#define FLIGHT_RATE_OUT_MAX        400.0f

#define FLIGHT_DEF_ANGLE_KP        4.0f
#define FLIGHT_DEF_ANGLE_KI        0.0f
#define FLIGHT_DEF_ANGLE_KD        0.0f
#define FLIGHT_ANGLE_I_MAX         30.0f
#define FLIGHT_ANGLE_OUT_MAX       FLIGHT_RATE_MAX_DPS

#define FLIGHT_DEF_D_ALPHA         0.2f
#define FLIGHT_RATE_ISEP_DPS       30.0f
#define FLIGHT_ANGLE_ISEP_DEG      15.0f

/* MPU6050 gyro scale at +/-2000 dps: 0.06103515625 deg/s per LSB. */
#define FLIGHT_GYRO_SCALE_DPS      0.06103512f

static inline float flight_clamp_f(float value, float min_value, float max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

static inline int flight_clamp_i(int value, int min_value, int max_value)
{
    if (value < min_value) {
        return min_value;
    }
    if (value > max_value) {
        return max_value;
    }
    return value;
}

#endif /* FC_CONFIG_H */
