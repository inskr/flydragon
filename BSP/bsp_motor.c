#include "bsp_motor.h"

#include "fc_config.h"
#include "tim.h"

void bsp_motor_write(const ctrl_out_t *out)
{
    static const uint32_t channel[4] = {
        TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
    };
    int i;

    if (out == 0) {
        bsp_motor_stop_all();
        return;
    }
    for (i = 0; i < 4; i++) {
        int value = flight_clamp_i(out->motor[i], 0, FLIGHT_PWM_MAX);
        __HAL_TIM_SetCompare(&htim2, channel[i], (uint32_t)value);
    }
}

void bsp_motor_stop_all(void)
{
    static const uint32_t channel[4] = {
        TIM_CHANNEL_1, TIM_CHANNEL_2, TIM_CHANNEL_3, TIM_CHANNEL_4
    };
    int i;

    for (i = 0; i < 4; i++) {
        __HAL_TIM_SetCompare(&htim2, channel[i], 0U);
    }
}
