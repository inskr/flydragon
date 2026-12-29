#ifndef BSP_IMU_H
#define BSP_IMU_H

#include "fc_ctrl.h"

#include <stdbool.h>

/* Returns false when MPU6050 or DMP initialization reports an error. */
bool bsp_imu_init(void);

/*
 * Stationary gyro bias calibration. Call after bsp_imu_init() with the
 * craft still; returns false on excessive spread/bias (movement or a bad
 * sensor), in which case arming must stay inhibited. The bias is applied
 * to gyro_raw in bsp_imu_read(); DMP attitude is not double-corrected.
 */
bool bsp_imu_calibrate(void);

/*
 * Refresh gyro_raw (bias-corrected) on every call; attitude fields update
 * only when a new DMP packet arrived, in which case this returns true.
 */
bool bsp_imu_read(imu_data_t *out);

#endif /* BSP_IMU_H */
