#include "bsp_imu.h"

#include "gyro_cal.h"
#include "inv_mpu.h"
#include "main.h"
#include "mpu6050.h"

bool bsp_imu_init(void)
{
    if (MPU_Init() != 0U) {
        return false;
    }
    return mpu_dmp_init() == 0U;
}

static float gyro_bias_lsb[3];

bool bsp_imu_calibrate(void)
{
    gyro_cal_ctx_t cal;
    int i;

    gyro_cal_init(&cal);
    for (i = 0; i < 200; i++) {
        short gx;
        short gy;
        short gz;
        int16_t raw[3];

        MPU_Get_Gyroscope(&gx, &gy, &gz);
        raw[0] = gx;
        raw[1] = gy;
        raw[2] = gz;
        gyro_cal_add(&cal, raw);
        HAL_Delay(2);
    }
    /* ~3 dps stddev and ~30 dps bias bounds at +/-2000 dps scale. */
    return gyro_cal_finish(&cal, gyro_bias_lsb, 50.0f, 500.0f);
}

bool bsp_imu_read(imu_data_t *out)
{
    float pitch;
    float roll;
    float yaw;
    short gyrox;
    short gyroy;
    short gyroz;
    bool fresh = false;

    if (out == 0) {
        return false;
    }
    if (mpu_dmp_get_data(&pitch, &roll, &yaw) == 0U) {
        out->pitch_deg = pitch;
        out->roll_deg = roll;
        out->yaw_deg = yaw;
        fresh = true;
    }
    MPU_Get_Gyroscope(&gyrox, &gyroy, &gyroz);
    out->gyro_raw[0] = (int16_t)((float)gyrox - gyro_bias_lsb[0]);
    out->gyro_raw[1] = (int16_t)((float)gyroy - gyro_bias_lsb[1]);
    out->gyro_raw[2] = (int16_t)((float)gyroz - gyro_bias_lsb[2]);
    return fresh;
}
