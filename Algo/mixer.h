#ifndef MIXER_H
#define MIXER_H

/*
 * Quad-X mixing and desaturation, preserving the motor order and signs from
 * the pre-refactor remote.c. Inputs are inner-loop outputs on the PWM scale.
 * Every returned motor command is within [0, FLIGHT_PWM_MAX].
 */
void mixer_compute(int throttle,
                   float roll_out,
                   float pitch_out,
                   float yaw_out,
                   int motor[4]);

#endif /* MIXER_H */
