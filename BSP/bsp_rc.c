#include "bsp_rc.h"

#include "nrf24L01.h"

#include <string.h>

static uint32_t dropped_count;

bool bsp_rc_init(void)
{
    NRF24L01_Init();
    if (NRF24L01_Check() != 0U) {
        return false;
    }
    NRF24L01_RX_Mode();
    return true;
}

bool bsp_rc_read(uint8_t buf[BSP_RC_FRAME_SIZE])
{
    uint8_t latest[RX_PLOAD_WIDTH];
    bool got = false;

    if (buf == 0) {
        return false;
    }
    /* Keep draining so control always sees the newest frame, not a stale
     * one queued behind it. The FIFO holds at most 3 payloads. */
    while (NRF24L01_RxPacket(latest) == 0U) {
        if (got) {
            dropped_count++;
        }
        memcpy(buf, latest, RX_PLOAD_WIDTH);
        got = true;
    }
    return got;
}

uint32_t bsp_rc_dropped_count(void)
{
    return dropped_count;
}
