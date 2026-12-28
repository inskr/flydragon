#include "rc_map.h"

#include "flight_config.h"

#include <math.h>

static float map_centered(uint16_t raw, float output_max)
{
    float delta = (float)raw - FLIGHT_RC_MID;

    if (fabsf(delta) < FLIGHT_RC_DEAD) {
        return 0.0f;
    }

    delta = (delta > 0.0f) ? (delta - FLIGHT_RC_DEAD)
                           : (delta + FLIGHT_RC_DEAD);
    return flight_clamp_f(delta / (FLIGHT_RC_HALF - FLIGHT_RC_DEAD) * output_max,
                          -output_max, output_max);
}

float rc_map_to_angle_deg(uint16_t raw)
{
    return map_centered(raw, FLIGHT_ANGLE_MAX_DEG);
}

float rc_map_to_rate_dps(uint16_t raw)
{
    return map_centered(raw, FLIGHT_RATE_MAX_DPS);
}

int rc_map_to_throttle(uint16_t raw)
{
    const int span = (int)FLIGHT_RC_THROTTLE_MAX - (int)FLIGHT_RC_THROTTLE_MIN;
    int x = (int)raw - (int)FLIGHT_RC_THROTTLE_MIN;
    int out;

    x = flight_clamp_i(x, 0, span);
    out = FLIGHT_MOTOR_IDLE +
          (x * (FLIGHT_PWM_MAX - FLIGHT_MOTOR_IDLE)) / span;
    return flight_clamp_i(out, FLIGHT_MOTOR_IDLE, FLIGHT_PWM_MAX);
}

bool rc_map_stick_low(uint16_t raw)
{
    return raw < (uint16_t)(FLIGHT_RC_MID - FLIGHT_RC_HALF * 0.85f);
}

bool rc_map_stick_high(uint16_t raw)
{
    return raw > (uint16_t)(FLIGHT_RC_MID + FLIGHT_RC_HALF * 0.85f);
}
