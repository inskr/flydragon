#include "mixer.h"

#include "flight_config.h"

#include <stddef.h>

void mixer_compute(int throttle,
                   float roll_out,
                   float pitch_out,
                   float yaw_out,
                   int motor[4])
{
    float attitude[4];
    float attitude_max;
    float attitude_min;
    float throttle_low;
    float throttle_high;
    int i;

    if (motor == NULL) {
        return;
    }

    attitude[0] = -roll_out + pitch_out + yaw_out;
    attitude[1] = -roll_out - pitch_out - yaw_out;
    attitude[2] =  roll_out - pitch_out + yaw_out;
    attitude[3] =  roll_out + pitch_out - yaw_out;

    attitude_max = attitude[0];
    attitude_min = attitude[0];
    for (i = 1; i < 4; i++) {
        if (attitude[i] > attitude_max) {
            attitude_max = attitude[i];
        }
        if (attitude[i] < attitude_min) {
            attitude_min = attitude[i];
        }
    }

    throttle_low = -attitude_min;
    throttle_high = (float)FLIGHT_PWM_MAX - attitude_max;

    if (throttle_low > throttle_high) {
        float scale = (float)FLIGHT_PWM_MAX / (attitude_max - attitude_min);
        if (scale > 1.0f) {
            scale = 1.0f;
        }
        for (i = 0; i < 4; i++) {
            attitude[i] *= scale;
        }
        attitude_min *= scale;
        attitude_max *= scale;
        throttle_low = -attitude_min;
        throttle_high = (float)FLIGHT_PWM_MAX - attitude_max;
    }

    if ((float)throttle < throttle_low) {
        throttle = (int)throttle_low;
    }
    if ((float)throttle > throttle_high) {
        throttle = (int)throttle_high;
    }

    for (i = 0; i < 4; i++) {
        motor[i] = flight_clamp_i(throttle + (int)attitude[i],
                                  0, FLIGHT_PWM_MAX);
    }
}
