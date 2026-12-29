#ifndef BSP_TIME_H
#define BSP_TIME_H

#include <stdint.h>

/* Enable DWT (dt timebase) and start the TIM1 1 kHz scheduler tick. */
void bsp_time_init(void);

/* Milliseconds since bsp_time_init(), advanced by the TIM1 ISR. */
uint32_t bsp_time_tick_ms(void);
uint32_t bsp_time_now_ms(void);

/*
 * Seconds since the previous call, measured with DWT CYCCNT. Falls back to
 * the nominal 10 ms when the counter is not running or the loop was stalled.
 */
float bsp_time_dt_s(void);

#endif /* BSP_TIME_H */
