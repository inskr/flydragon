#include "bsp_time.h"

#include "main.h"
#include "tim.h"

static volatile uint32_t tick_ms;

void bsp_time_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    HAL_TIM_Base_Start_IT(&htim1);
}

uint32_t bsp_time_tick_ms(void)
{
    return tick_ms;
}

/* TIM1 update ISR: advance time only, no other work in interrupt context. */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1) {
        tick_ms++;
    }
}

uint32_t bsp_time_now_ms(void)
{
    return HAL_GetTick();
}

float bsp_time_dt_s(void)
{
    static uint32_t last_cyc = 0;
    uint32_t now_cyc = DWT->CYCCNT;
    /* Unsigned subtraction handles the 32-bit wrap (~59.6 s at 72 MHz). */
    float dt = (float)(now_cyc - last_cyc) / (float)SystemCoreClock;

    last_cyc = now_cyc;

    if (dt < 0.002f || dt > 0.05f) {
        dt = 0.01f;
    }
    return dt;
}
