#ifndef IMU_BUS_H
#define IMU_BUS_H

#include "stm32f4xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

HAL_StatusTypeDef imu_bus_init(void);
void imu_bus_recover(void);
HAL_StatusTypeDef imu_bus_write(uint16_t addr, uint8_t reg, uint8_t value);
HAL_StatusTypeDef imu_bus_read(uint16_t addr, uint8_t reg, uint8_t *buf, uint16_t len);

#ifdef __cplusplus
}
#endif

#endif