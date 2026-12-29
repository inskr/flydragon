#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define PROTOCOL_FRAME_SIZE 33U
#define PROTOCOL_CHANNEL_COUNT 4U
#define PROTOCOL_PID_PARAM_COUNT 6U

typedef struct {
    uint16_t channel[PROTOCOL_CHANNEL_COUNT]; /* throttle, roll, pitch, yaw */
    float pid_param[PROTOCOL_PID_PARAM_COUNT];
} protocol_frame_t;

/*
 * Parse the legacy 33-byte frame. The first eight bytes are four big-endian
 * channels; bytes 8..13 are PID parameters encoded as value / 10. A channel
 * outside the accepted raw range rejects the whole frame and leaves *frame
 * unchanged. PID parameter policy is applied by control.c.
 */
bool protocol_parse_frame(const uint8_t *buf, protocol_frame_t *frame);

#endif /* PROTOCOL_H */
