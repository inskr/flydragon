#ifndef BSP_WATCHDOG_H
#define BSP_WATCHDOG_H

#include <stdbool.h>
#include <stdint.h>

/*
 * Independent watchdog, register-level (HAL IWDG module is not enabled in
 * this CubeMX project). Nominal timeout is FC_IWDG_TIMEOUT_MS at the LSI
 * nominal 40 kHz; the real LSI spread must be measured on hardware before
 * tightening it. Once started it cannot be stopped.
 */
void bsp_watchdog_init(void);
void bsp_watchdog_feed(void);

/* True when the previous reset was caused by the watchdog; clears flags. */
bool bsp_watchdog_reset_was_iwdg(void);

#endif /* BSP_WATCHDOG_H */
