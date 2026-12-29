#ifndef RC_PARSER_H
#define RC_PARSER_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Protocol v2: one 32-byte NRF24L01 payload, little-endian.
 *
 *   byte  0     magic 0xA5 (protocol v2)
 *   byte  1     sequence number, increments per frame, wraps at 256
 *   bytes 2..9  channels throttle/roll/pitch/yaw, uint16 each
 *   byte  10    switch bits (reserved, parsed but not yet acted on)
 *   byte  11    tuning axis: RC_TUNE_* below, 0 = no tuning in this frame
 *   bytes 12..17 tuning Kp/Ki/Kd, uint16 fixed point, value = raw / 1000
 *   bytes 18..29 reserved, must be zero
 *   bytes 30..31 CRC16-CCITT (poly 0x1021, init 0xFFFF) over bytes 0..29, LE
 *
 * The transmitter upgrades in sync; the legacy 33-byte frame is not
 * accepted. Full specification: docs/protocol-v2.md.
 */
#define RC_FRAME_SIZE 32U
#define RC_CHANNEL_COUNT 4U
#define RC_FRAME_MAGIC 0xA5U

typedef enum {
    RC_TUNE_NONE = 0,
    RC_TUNE_RATE_ROLL,
    RC_TUNE_RATE_PITCH,
    RC_TUNE_RATE_YAW,
    RC_TUNE_ANGLE_ROLL,
    RC_TUNE_ANGLE_PITCH,
    RC_TUNE_AXIS_COUNT
} rc_tune_axis_t;

typedef struct {
    uint16_t channel[RC_CHANNEL_COUNT]; /* throttle, roll, pitch, yaw */
    uint8_t seq;
    uint8_t switches;
    rc_tune_axis_t tune_axis;
    float tune_kp;
    float tune_ki;
    float tune_kd;
} rc_input_t;

/*
 * Parse and validate one v2 frame. Rejects bad magic, CRC mismatch,
 * out-of-range channels, unknown tuning axis, tuning values above the
 * accepted gain limit, and non-zero reserved bytes. On rejection *frame
 * is unchanged.
 */
bool rc_parser_parse(const uint8_t *buf, rc_input_t *frame);

/* Encode a v2 frame (transmitter side / tests). Values are clamped. */
void rc_frame_encode(uint8_t buf[RC_FRAME_SIZE], const rc_input_t *frame);

uint16_t rc_crc16(const uint8_t *data, uint32_t length);

#endif /* RC_PARSER_H */
