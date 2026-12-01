#include "bno055.h"
#include "imu_bus.h"
#include "projdefs.h"
#include <stdio.h>

// COM3 low = 0x28, COM3 high = 0x29
#define DEVICE_ADDRESS  (0x28 << 1)

// registers (page 0), from the bno055 datasheet
#define REG_CHIP_ID     0x00
#define REG_DATA        0x08 // ACC (0x08), MAG (0x0E), GYR (0x14), EUL (0x1A), QUA (0x20)
#define REG_PAGE_ID     0x07
#define REG_UNIT_SEL    0x3B
#define REG_OPR_MODE    0x3D
#define REG_PWR_MODE    0x3E
#define REG_SYS_TRIGGER 0x3F

#define CHIP_ID_VALUE   0xA0
#define MODE_CONFIG     0x00
#define MODE_NDOF       0x0C // accel + gyro + mag fusion (absolute orientation)
#define PWR_NORMAL      0x00
#define SYS_RESET       0x20 // SYS_TRIGGER bit 5
#define UNITS_DEFAULT   0x00 // m/s^2, dps, deg, celsius

// scale factors with default units
#define ACCEL_LSB_PER_MS2   100.0f   // 1 m/s^2 = 100 LSB
#define GYRO_LSB_PER_DPS    16.0f    // 1 dps   = 16 LSB
#define MAG_LSB_PER_UT      16.0f    // 1 uT    = 16 LSB
#define EULER_LSB_PER_DEG   16.0f    // 1 deg   = 16 LSB
#define QUAT_LSB_PER_UNIT   16384.0f // 2^14 LSB = 1.0

static HAL_StatusTypeDef bno055_write_reg(uint8_t reg, uint8_t value){
    return imu_bus_write(DEVICE_ADDRESS, reg, value);
}

static HAL_StatusTypeDef bno055_read_reg(uint8_t reg, uint8_t *value){
    return imu_bus_read(DEVICE_ADDRESS, reg, value, 1);
}

HAL_StatusTypeDef bno055_probe(void){
    uint8_t id = 0;

    if(bno055_read_reg(REG_CHIP_ID, &id) != HAL_OK){
        return HAL_ERROR;
    }
    return (id == CHIP_ID_VALUE) ? HAL_OK : HAL_ERROR;
}

// polls CHIP_ID until the bno055 answers (it NACKs while booting, ~650 ms after power/reset)
static HAL_StatusTypeDef bno055_wait_ready(void){
    for(int i = 0; i < 30; i++){
        if(bno055_probe() == HAL_OK){
            return HAL_OK;
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
    return HAL_ERROR;
}

HAL_StatusTypeDef bno055_init(void){

    if(bno055_wait_ready() == HAL_OK){
        printf("Device is ready\r\n");
    } else{
        printf("The device is not ready, check cables\r\n");
        return HAL_ERROR;
    }

    // config mode, required before changing settings
    if(bno055_write_reg(REG_OPR_MODE, MODE_CONFIG) != HAL_OK){
        printf("Failed to enter config mode\r\n");
        return HAL_ERROR;
    }
    vTaskDelay(pdMS_TO_TICKS(25));

    // reset so we start from a known state, then wait for it to boot again
    // (CHIP_ID can answer before the ~650 ms boot + self-test has finished, so wait it out)
    bno055_write_reg(REG_SYS_TRIGGER, SYS_RESET); // may NACK as it resets, ignore
    vTaskDelay(pdMS_TO_TICKS(700));
    if(bno055_wait_ready() != HAL_OK){
        printf("Device did not come back after reset\r\n");
        return HAL_ERROR;
    }

    if(bno055_write_reg(REG_PWR_MODE, PWR_NORMAL) != HAL_OK){
        printf("Failed to set power mode\r\n");
        return HAL_ERROR;
    }
    
    vTaskDelay(pdMS_TO_TICKS(10));

    bno055_write_reg(REG_PAGE_ID, 0);
    bno055_write_reg(REG_SYS_TRIGGER, 0x00); // internal oscillator

    if(bno055_write_reg(REG_UNIT_SEL, UNITS_DEFAULT) != HAL_OK){
        printf("Failed to set units\r\n");
        return HAL_ERROR;
    }

    // NDOF fusion: raw accel/gyro/mag plus euler angles and quaternion
    if(bno055_write_reg(REG_OPR_MODE, MODE_NDOF) != HAL_OK){
        printf("Failed to enter NDOF mode\r\n");
        return HAL_ERROR;
    }

    vTaskDelay(pdMS_TO_TICKS(20));

    // confirm the mode switch actually took
    uint8_t mode = 0xFF;
    bno055_read_reg(REG_OPR_MODE, &mode);
    if((mode & 0x0F) != MODE_NDOF){
        printf("BNO055 is not in NDOF mode\r\n");
        return HAL_ERROR;
    }

    printf("BNO055 configured\r\n");
    return HAL_OK;
}

HAL_StatusTypeDef bno055_read(bno055data *out){
    // 32 bytes starting at ACC_DATA_X_LSB:
    // accel: 3 axes * 2 bytes (0-5)
    // mag:   3 axes * 2 bytes (6-11)
    // gyro:  3 axes * 2 bytes (12-17)
    // euler: heading, roll, pitch * 2 bytes (18-23)
    // quat:  w, x, y, z * 2 bytes (24-31)
    // each value is LSB first (opposite of the mpu6050)
    uint8_t data[32];

    HAL_StatusTypeDef ret = imu_bus_read(DEVICE_ADDRESS, REG_DATA, data, 32);

    if(ret != HAL_OK){
        return ret;
    }

    for(int i = 0; i < 3; i++){

        int16_t raw_accel = (int16_t)((data[1 + i * 2] << 8) | data[i * 2]);
        int16_t raw_mag   = (int16_t)((data[7 + i * 2] << 8) | data[6 + i * 2]);
        int16_t raw_gyro  = (int16_t)((data[13 + i * 2] << 8) | data[12 + i * 2]);

        out->accel_ms2[i] = raw_accel / ACCEL_LSB_PER_MS2;
        out->mag_uT[i]    = raw_mag / MAG_LSB_PER_UT;
        out->gyro_dps[i]  = raw_gyro / GYRO_LSB_PER_DPS;
    }

    int16_t raw_heading = (int16_t)((data[19] << 8) | data[18]);
    int16_t raw_roll    = (int16_t)((data[21] << 8) | data[20]);
    int16_t raw_pitch   = (int16_t)((data[23] << 8) | data[22]);

    out->yaw_deg   = raw_heading / EULER_LSB_PER_DEG;
    out->roll_deg  = raw_roll / EULER_LSB_PER_DEG;
    out->pitch_deg = raw_pitch / EULER_LSB_PER_DEG;

    int16_t raw_qw = (int16_t)((data[25] << 8) | data[24]);
    int16_t raw_qx = (int16_t)((data[27] << 8) | data[26]);
    int16_t raw_qy = (int16_t)((data[29] << 8) | data[28]);
    int16_t raw_qz = (int16_t)((data[31] << 8) | data[30]);

    out->quat_w = raw_qw / QUAT_LSB_PER_UNIT;
    out->quat_x = raw_qx / QUAT_LSB_PER_UNIT;
    out->quat_y = raw_qy / QUAT_LSB_PER_UNIT;
    out->quat_z = raw_qz / QUAT_LSB_PER_UNIT;

    return HAL_OK;
}