#ifndef BSP_RC_H
#define BSP_RC_H

#include <stdbool.h>
#include <stdint.h>

/* Protocol v2 frame: exactly one 32-byte NRF payload. */
#define BSP_RC_FRAME_SIZE 32U

/* Returns false when the NRF24L01 does not answer the hardware check. */
bool bsp_rc_init(void);

/*
 * Drain the RX FIFO and return the latest frame. Returns false when no new
 * frame arrived.
 */
bool bsp_rc_read(uint8_t buf[BSP_RC_FRAME_SIZE]);

/* Frames dropped because a newer frame was already queued behind them. */
uint32_t bsp_rc_dropped_count(void);

#endif /* BSP_RC_H */
