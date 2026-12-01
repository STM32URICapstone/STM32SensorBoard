#ifndef MPU6050_H
#define MPU6050_H

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    float accel_g[3];  // g,     x y z
    float gyro_dps[3]; // deg/s, x y z
    float temp_c;      // celsius
} mpu6050data;

HAL_StatusTypeDef mpu6050_probe(void);
HAL_StatusTypeDef mpu6050_init(void);
HAL_StatusTypeDef mpu6050_read(mpu6050data *out);

#ifdef __cplusplus
}
#endif

#endif