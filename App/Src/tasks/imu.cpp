#include "tasks/imu.h"

#include "bno055.h"
#include "imu_bus.h"
#include "mpu6050.h"

#include "data_defs.h"
#include "main.h"
#include "message_serializer.h"
#include "stm32f4xx_hal_def.h"
#include "tasks/imu.h"
#include "uart_wrapper.h"
#include <stdio.h>

extern UART_HandleTypeDef huart4; // debug
extern UART_HandleTypeDef huart5; // jetson
extern UART_HandleTypeDef huart7; // gps
extern UART_HandleTypeDef huart3; // st-link virtual com

constexpr uint16_t IMU_REPORT_INTERVAL_US = 2500; // rotation vector every 2.5 ms (400 Hz)
constexpr uint32_t IMU_PRINT_PERIOD_MS = 100;     // print attitude at 10 Hz
constexpr int IMU_MAX_PACKETS_PER_POLL = 8;       // bound the drain loop so we always yield
constexpr uint32_t IMU_POLL_PERIOD_MS = 10;       // BNO055 fusion output is 100 Hz
constexpr uint32_t IMU_SEARCH_PERIOD_MS = 500;    // how often to look for a sensor
constexpr int IMU_MAX_READ_FAILS = 5;             // failed reads in a row before we call it unplugged
constexpr float GRAVITY = 9.80665f;               // m/s^2 per g
// constexpr uint32_t IMU_TASK_STACK_WORDS = 1024;   // 4 KB: printf with floats is stack-hungry, program will stall

constexpr int serialized_buffer_size = JetsonSerializer<IMUData>::buffer_size;
static uint8_t serialized[serialized_buffer_size];
static IMUData data;

static void publish(const IMUData &value) {
    taskENTER_CRITICAL();
    data = value;
    taskEXIT_CRITICAL();
}

// recover the bus, then probe and initialize whichever IMU is present
// returns IMU_BNO055, IMU_MPU6050, or IMU_NONE if nothing responded
static uint32_t reset_get_type() {
    imu_bus_recover();

    if (bno055_probe() == HAL_OK && bno055_init() == HAL_OK) {
        return IMU_BNO055;
    }
    if (mpu6050_probe() == HAL_OK && mpu6050_init() == HAL_OK) {
        return IMU_MPU6050;
    }
    return IMU_NONE;
}

void setupImuRxTask() {}

void setupImuTxTask() {}

void startImuRxTask(void *argument) {
    // if (HAL_GPIO_ReadPin(USER_Btn_GPIO_Port, USER_Btn_Pin) == GPIO_PIN_SET) {
    //     BNO080_Calibration();
    // }

    while (imu_bus_init() != HAL_OK) {
        printf("imu bus init failed, retrying in 500 ms\r\n");
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    IMUData data_copy{};
    bno055data bno;
    mpu6050data mpu;

    uint32_t imu_type = IMU_NONE;
    int fails = 0;

    while (true) {
        // initialize/reinitilize when we have no sensor yet or the current one stopped responding
        if (imu_type == IMU_NONE || fails >= IMU_MAX_READ_FAILS) {
            if (imu_type != IMU_NONE) {
                printf("imu disconnected\r\n");
                data_copy = IMUData{};
                publish(data_copy);
            }

            fails = 0;
            imu_type = reset_get_type();

            if (imu_type == IMU_NONE) {
                vTaskDelay(pdMS_TO_TICKS(IMU_SEARCH_PERIOD_MS));
                continue;
            }

            printf("%s connected\r\n", imu_type == IMU_BNO055 ? "BNO055" : "MPU6050");

            data_copy = IMUData{};
            data_copy.imu_type = imu_type;
        }

        // Read sensors
        bool ok = false;

        if (imu_type == IMU_BNO055) {
            ok = bno055_read(&bno) == HAL_OK;
            if (ok) {
                data_copy.acc_x = bno.accel_ms2[0];
                data_copy.acc_y = bno.accel_ms2[1];
                data_copy.acc_z = bno.accel_ms2[2];
                data_copy.yaw_vel = bno.gyro_dps[0];
                data_copy.pitch_vel = bno.gyro_dps[1];
                data_copy.roll_vel = bno.gyro_dps[2];
                data_copy.mag_x = bno.mag_uT[0];
                data_copy.mag_y = bno.mag_uT[1];
                data_copy.mag_z = bno.mag_uT[2];
                data_copy.yaw = bno.yaw_deg;
                data_copy.pitch = bno.pitch_deg;
                data_copy.roll = bno.roll_deg;
                data_copy.quat_real = bno.quat_w;
                data_copy.quat_i = bno.quat_x;
                data_copy.quat_j = bno.quat_y;
                data_copy.quat_k = bno.quat_z;
            }
        } else {
            ok = mpu6050_read(&mpu) == HAL_OK;
            if (ok) {
                data_copy.acc_x = mpu.accel_g[0] * GRAVITY;
                data_copy.acc_y = mpu.accel_g[1] * GRAVITY;
                data_copy.acc_z = mpu.accel_g[2] * GRAVITY;
                data_copy.yaw_vel = mpu.gyro_dps[0];
                data_copy.pitch_vel = mpu.gyro_dps[1];
                data_copy.roll_vel = mpu.gyro_dps[2];
                data_copy.temp_c = mpu.temp_c;
            }
        }

        if (ok) {
            fails = 0;
            publish(data_copy);
        } else {
            fails++;
        }

        vTaskDelay(pdMS_TO_TICKS(IMU_POLL_PERIOD_MS));
    }
}

void startImuTxTask(void *argument) {
    JetsonSerializer<IMUData> serializer;

    auto last_print_ms = xTaskGetTickCount() * (1000 / configTICK_RATE_HZ);
    auto data_copy = data;
    while (true) {
        taskENTER_CRITICAL();
        data_copy = data;
        taskEXIT_CRITICAL();

        serializer.serialize(data_copy, {serialized, serialized_buffer_size});
        uart_wrapper_enqueue_tx(&huart5, serialized, serialized_buffer_size);

        auto now = xTaskGetTickCount() * (1000 / configTICK_RATE_HZ);
        if (now - last_print_ms >= 100) {
            last_print_ms = now;
            if (data_copy.imu_type == IMU_BNO055) {
                printf(
                    "BNO055\r\n"
                    "acc:   x=%8.3f  y=%8.3f  z=%8.3f\r\n"
                    "euler: yaw=%8.2f  pitch=%8.2f  roll=%8.2f\r\n"
                    "mag:   x=%8.3f  y=%8.3f  z=%8.3f\r\n"
                    "\r\n",
                    data_copy.acc_x,
                    data_copy.acc_y,
                    data_copy.acc_z,
                    data_copy.yaw,
                    data_copy.pitch,
                    data_copy.roll,
                    data_copy.mag_x,
                    data_copy.mag_y,
                    data_copy.mag_z
                );
            } else if (data_copy.imu_type == IMU_MPU6050) {
                printf(
                    "MPU6050\r\n"
                    "acc:   x=%8.3f  y=%8.3f  z=%8.3f\r\n"
                    "gyro:  x=%8.2f  y=%8.2f  z=%8.2f\r\n"
                    "temp:  %6.2f\r\n"
                    "\r\n",
                    data_copy.acc_x,
                    data_copy.acc_y,
                    data_copy.acc_z,
                    data_copy.yaw_vel,
                    data_copy.pitch_vel,
                    data_copy.roll_vel,
                    data_copy.temp_c
                );
            }
        }

        vTaskDelay(pdMS_TO_TICKS(10));
    }
}