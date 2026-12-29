#include "rc_parser.h"

#include "fc_config.h"

#include <stddef.h>
#include <string.h>

#define RC_TUNE_GAIN_MAX 20.0f

uint16_t rc_crc16(const uint8_t *data, uint32_t length)
{
    uint16_t crc = 0xFFFFU;
    uint32_t i;
    int bit;

    if (data == NULL) {
        return 0;
    }
    for (i = 0; i < length; i++) {
        crc = (uint16_t)(crc ^ ((uint16_t)data[i] << 8));
        for (bit = 0; bit < 8; bit++) {
            crc = (crc & 0x8000U) ? (uint16_t)((crc << 1) ^ 0x1021U)
                                  : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

static uint16_t read_le16(const uint8_t *p)
{
    return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8));
}

static void write_le16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}

bool rc_parser_parse(const uint8_t *buf, rc_input_t *frame)
{
    rc_input_t parsed;
    unsigned int i;

    if (buf == NULL || frame == NULL) {
        return false;
    }
    if (buf[0] != RC_FRAME_MAGIC) {
        return false;
    }
    if (read_le16(&buf[30]) != rc_crc16(buf, 30U)) {
        return false;
    }
    for (i = 18U; i < 30U; i++) {
        if (buf[i] != 0U) {
            return false;
        }
    }

    parsed.seq = buf[1];
    for (i = 0; i < RC_CHANNEL_COUNT; i++) {
        parsed.channel[i] = read_le16(&buf[2U + 2U * i]);
        if (parsed.channel[i] < FLIGHT_RC_RAW_MIN ||
            parsed.channel[i] > FLIGHT_RC_RAW_MAX) {
            return false;
        }
    }
    parsed.switches = buf[10];
    if (buf[11] >= (uint8_t)RC_TUNE_AXIS_COUNT) {
        return false;
    }
    parsed.tune_axis = (rc_tune_axis_t)buf[11];
    parsed.tune_kp = (float)read_le16(&buf[12]) / 1000.0f;
    parsed.tune_ki = (float)read_le16(&buf[14]) / 1000.0f;
    parsed.tune_kd = (float)read_le16(&buf[16]) / 1000.0f;
    if (parsed.tune_axis != RC_TUNE_NONE &&
        (parsed.tune_kp > RC_TUNE_GAIN_MAX ||
         parsed.tune_ki > RC_TUNE_GAIN_MAX ||
         parsed.tune_kd > RC_TUNE_GAIN_MAX)) {
        return false;
    }

    *frame = parsed;
    return true;
}

static uint16_t gain_to_raw(float gain)
{
    if (gain <= 0.0f) {
        return 0;
    }
    if (gain > RC_TUNE_GAIN_MAX) {
        gain = RC_TUNE_GAIN_MAX;
    }
    return (uint16_t)(gain * 1000.0f + 0.5f);
}

void rc_frame_encode(uint8_t buf[RC_FRAME_SIZE], const rc_input_t *frame)
{
    unsigned int i;

    if (buf == NULL || frame == NULL) {
        return;
    }
    memset(buf, 0, RC_FRAME_SIZE);
    buf[0] = RC_FRAME_MAGIC;
    buf[1] = frame->seq;
    for (i = 0; i < RC_CHANNEL_COUNT; i++) {
        write_le16(&buf[2U + 2U * i], frame->channel[i]);
    }
    buf[10] = frame->switches;
    buf[11] = (uint8_t)frame->tune_axis;
    write_le16(&buf[12], gain_to_raw(frame->tune_kp));
    write_le16(&buf[14], gain_to_raw(frame->tune_ki));
    write_le16(&buf[16], gain_to_raw(frame->tune_kd));
    write_le16(&buf[30], rc_crc16(buf, 30U));
}
