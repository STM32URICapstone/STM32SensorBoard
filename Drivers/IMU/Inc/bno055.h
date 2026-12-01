#ifndef BNO055_H
#define BNO055_H

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float accel_ms2[3]; // m/s^2, x y z
    float gyro_dps[3];  // deg/s,  x y z
    float mag_uT[3];    // uT,     x y z
    float yaw_deg;      // heading, 0 to 360
    float roll_deg;     // -180 to 180
    float pitch_deg;    // -180 to 180 (Windows orientation, the chip default)
    float quat_w;       // unit quaternion
    float quat_x;
    float quat_y;
    float quat_z;
} bno055data;

HAL_StatusTypeDef bno055_probe(void);
HAL_StatusTypeDef bno055_init(void);
HAL_StatusTypeDef bno055_read(bno055data *out);

#ifdef __cplusplus
}
#endif

#endif