#include "protocol.h"

#include "flight_config.h"

#include <stddef.h>

bool protocol_parse_frame(const uint8_t *buf, protocol_frame_t *frame)
{
    protocol_frame_t parsed;
    unsigned int i;

    if (buf == NULL || frame == NULL) {
        return false;
    }

    for (i = 0; i < PROTOCOL_CHANNEL_COUNT; i++) {
        parsed.channel[i] = (uint16_t)(((uint16_t)buf[2U * i] << 8) |
                                       buf[2U * i + 1U]);
        if (parsed.channel[i] < FLIGHT_RC_RAW_MIN ||
            parsed.channel[i] > FLIGHT_RC_RAW_MAX) {
            return false;
        }
    }

    for (i = 0; i < PROTOCOL_PID_PARAM_COUNT; i++) {
        parsed.pid_param[i] = (float)buf[8U + i] / 10.0f;
    }

    *frame = parsed;
    return true;
}
