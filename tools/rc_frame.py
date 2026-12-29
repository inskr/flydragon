#!/usr/bin/env python3
"""Reference encoder for flydragon protocol v2 (docs/protocol-v2.md).

Usage as a library from transmitter-side tooling, or run directly to print
one example frame as hex.
"""

import struct

MAGIC = 0xA5
TUNE_NONE, TUNE_RATE_ROLL, TUNE_RATE_PITCH, TUNE_RATE_YAW, \
    TUNE_ANGLE_ROLL, TUNE_ANGLE_PITCH = range(6)


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 \
                else (crc << 1) & 0xFFFF
    return crc


def encode(seq, channels, switches=0, tune_axis=TUNE_NONE,
           kp=0.0, ki=0.0, kd=0.0) -> bytes:
    def gain(v):
        return max(0, min(20000, round(v * 1000)))

    body = struct.pack(
        "<BBHHHHBBHHH12x",
        MAGIC, seq & 0xFF,
        *channels,
        switches, tune_axis,
        gain(kp), gain(ki), gain(kd),
    )
    assert len(body) == 30
    return body + struct.pack("<H", crc16_ccitt(body))


if __name__ == "__main__":
    frame = encode(seq=1, channels=(1000, 1500, 1500, 1500),
                   tune_axis=TUNE_RATE_ROLL, kp=1.5, ki=0.05, kd=0.0)
    print(frame.hex(" "))
