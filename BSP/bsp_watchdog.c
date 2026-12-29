#include "bsp_watchdog.h"

#include "fc_config.h"
#include "main.h"

void bsp_watchdog_init(void)
{
    /* LSI ~40 kHz nominal, prescaler /64 -> 625 Hz; reload for ~500 ms. */
    IWDG->KR = 0x5555U; /* Unlock PR/RLR. */
    IWDG->PR = 4U;      /* /64. */
    IWDG->RLR = (FC_IWDG_TIMEOUT_MS * 40U) / 64U;
    IWDG->KR = 0xAAAAU; /* Reload. */
    IWDG->KR = 0xCCCCU; /* Start. */
}

void bsp_watchdog_feed(void)
{
    IWDG->KR = 0xAAAAU;
}

bool bsp_watchdog_reset_was_iwdg(void)
{
    bool was_iwdg = (RCC->CSR & RCC_CSR_IWDGRSTF) != 0U;

    RCC->CSR |= RCC_CSR_RMVF;
    return was_iwdg;
}
