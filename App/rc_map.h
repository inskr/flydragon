#ifndef RC_MAP_H
#define RC_MAP_H

#include <stdbool.h>
#include <stdint.h>

float rc_map_to_angle_deg(uint16_t raw);
float rc_map_to_rate_dps(uint16_t raw);
int rc_map_to_throttle(uint16_t raw);
bool rc_map_stick_low(uint16_t raw);
bool rc_map_stick_high(uint16_t raw);

#endif /* RC_MAP_H */
