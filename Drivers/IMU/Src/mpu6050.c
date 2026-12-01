#include "mpu6050.h"
#include "imu_bus.h"
#include <stdio.h>

#define DEVICE_ADDRESS  (0x68 << 1)

#define FS_GYRO_250     0
#define FS_GYRO_500     8
#define FS_GYRO_1000    16
#define FS_GYRO_2000    24

#define FS_ACC_2G       0
#define FS_ACC_4G       8
#define FS_ACC_8G       16
#define FS_ACC_16G      24

// Editable Values - Choose scale
#define CHOSEN_GYRO     FS_GYRO_500
#define CHOSEN_ACC      FS_ACC_4G
///////////////////

#if CHOSEN_GYRO == FS_GYRO_250
    #define GYRO_LSB_PER_DPS    131.0f // +-250 dps

#elif CHOSEN_GYRO == FS_GYRO_500
    #define GYRO_LSB_PER_DPS    65.5f // +-500 dps

#elif CHOSEN_GYRO == FS_GYRO_1000
    #define GYRO_LSB_PER_DPS    32.8f // +-1000 dps

#elif CHOSEN_GYRO == FS_GYRO_2000
    #define GYRO_LSB_PER_DPS    16.4f // +-2000 dps

#endif

#if CHOSEN_ACC == FS_ACC_2G
    #define ACCEL_LSB_PER_G     16384.0f // +-2g

#elif CHOSEN_ACC == FS_ACC_4G
    #define ACCEL_LSB_PER_G     8192.0f // +-4g

#elif CHOSEN_ACC == FS_ACC_8G
    #define ACCEL_LSB_PER_G     4096.0f // +-8g

#elif CHOSEN_ACC == FS_ACC_16G
    #define ACCEL_LSB_PER_G     2048.0f // +-16g

#endif

#define REG_CONFIG_GYRO 27
#define REG_CONFIG_ACC  28
#define REG_USR_CTRL    107
#define REG_WHO_AM_I    117
#define REG_DATA        59
// all of the above addresses come from the mpu6050 datasheet

// any answer from WHO_AM_I counts, some clones report a different id than 0x68
HAL_StatusTypeDef mpu6050_probe(void){
    uint8_t id = 0;
    return imu_bus_read(DEVICE_ADDRESS, REG_WHO_AM_I, &id, 1);
}

HAL_StatusTypeDef mpu6050_init(void){

    // sleep mode
    if(imu_bus_write(DEVICE_ADDRESS, REG_USR_CTRL, 0) == HAL_OK){
        printf("Exiting sleep mode\r\n");
    } else{
        printf("Failed to exit sleep mode\r\n");
        return HAL_ERROR;
    }

    // accelerometer init
    if(imu_bus_write(DEVICE_ADDRESS, REG_CONFIG_ACC, CHOSEN_ACC) == HAL_OK){
        printf("Configuring accelerometer\r\n");
    } else{
        printf("Accelerometer is not ready, check cables\r\n");
        return HAL_ERROR;
    }

    // gyroscope init
    if(imu_bus_write(DEVICE_ADDRESS, REG_CONFIG_GYRO, CHOSEN_GYRO) == HAL_OK){
        printf("Configuring gyro\r\n");
    } else{
        printf("Gyro is not ready, check cables\r\n");
        return HAL_ERROR;
    }

    return HAL_OK;
}

HAL_StatusTypeDef mpu6050_read(mpu6050data *out){
    // buffer to store sensor data
    // accel: 3 axes, each axis has 2 parts (6 total)
    // temp: 2 parts
    // gyro: 3 axes, each axis has 2 parts (6 total)
    uint8_t data[14];

    HAL_StatusTypeDef ret = imu_bus_read(DEVICE_ADDRESS, REG_DATA, data, 14);

    if(ret != HAL_OK){
        return ret;
    }

    for(int i = 0; i < 3; i++){

        int16_t raw_accel = (int16_t)((data[i * 2] << 8) | data[i * 2 + 1]);

        int16_t raw_gyro = (int16_t)((data[8 + i * 2] << 8) | data[8 + i * 2 + 1]);

        out->accel_g[i] = raw_accel / ACCEL_LSB_PER_G;
        out->gyro_dps[i] = raw_gyro / GYRO_LSB_PER_DPS;
    }

    int16_t raw_temp = (int16_t)((data[6] << 8) | data[7]);
    out->temp_c = raw_temp / 340.0f + 36.53f;

    return HAL_OK;
}