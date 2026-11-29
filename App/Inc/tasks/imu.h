#ifndef TASKS_IMU_H
#define TASKS_IMU_H

#include "FreeRTOS.h"
#include "task.h"

#ifdef __cplusplus
extern "C" {
#endif

// IMU tasks
// rx task: finds an MPU6050 or BNO055 on the shared I2C bus, polls it, and goes back to searching if it is unplugged
// tx task: serialises the latest IMUData and sends it to the Jetson on UART5
void setupImuRxTask(void);
void startImuRxTask(void *argument);

void setupImuTxTask(void);
void startImuTxTask(void *argument);

#ifdef __cplusplus
}
#endif

#endif // TASKS_IMU_H