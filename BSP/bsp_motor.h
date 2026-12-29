#ifndef BSP_MOTOR_H
#define BSP_MOTOR_H

#include "fc_ctrl.h"

/* TIM2 PWM channels are started by MX_TIM2_Init(); this only writes outputs. */
void bsp_motor_write(const ctrl_out_t *out);
void bsp_motor_stop_all(void);

#endif /* BSP_MOTOR_H */
