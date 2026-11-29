#include "bno055.h"
#include "main.h"
#include "stm32f439xx.h"
#include "stm32f4xx_hal_def.h"
#include "stm32f4xx_hal_i2c.h"
#include <stdio.h>

// COM3 low = 0x28, COM3 high = 0x29
#define DEVICE_ADDRESS  (0x28 << 1)

#define I2C_TIMEOUT     100 // milliseconds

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

#if !defined(BNO_SCL_Pin) || !defined(BNO_SDA_Pin)
    #error "Unlabelled I2C pins, please label BNO_SCL and BNO_SDA in the .ioc and regenerate"
#endif

#define BNO_SCL_PORT    BNO_SCL_GPIO_Port
#define BNO_SDA_PORT    BNO_SDA_GPIO_Port

// weak references to I2C handles in the .ioc file
extern I2C_HandleTypeDef hi2c1 __attribute__((weak));
extern I2C_HandleTypeDef hi2c2 __attribute__((weak));
extern I2C_HandleTypeDef hi2c3 __attribute__((weak));

static I2C_HandleTypeDef *bno_i2c = NULL;
#define BNO_I2C         (*bno_i2c)

// struct to keep track of values we need to find
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    I2C_TypeDef  *instance;
} bno_i2c_pin_t;

// these 2 arrays list every pin that can carry I2C1, I2C2, or I2C3
static const bno_i2c_pin_t bno_scl_pins[] = {
    { GPIOB, GPIO_PIN_6,  I2C1 },
    { GPIOB, GPIO_PIN_8,  I2C1 },
    { GPIOB, GPIO_PIN_10, I2C2 },
    { GPIOF, GPIO_PIN_1,  I2C2 },
    { GPIOH, GPIO_PIN_4,  I2C2 },
    { GPIOA, GPIO_PIN_8,  I2C3 },
    { GPIOH, GPIO_PIN_7,  I2C3 },
};

static const bno_i2c_pin_t bno_sda_pins[] = {
    { GPIOB, GPIO_PIN_7,  I2C1 },
    { GPIOB, GPIO_PIN_9,  I2C1 },
    { GPIOB, GPIO_PIN_11, I2C2 },
    { GPIOF, GPIO_PIN_0,  I2C2 },
    { GPIOH, GPIO_PIN_5,  I2C2 },
    { GPIOC, GPIO_PIN_9,  I2C3 },
    { GPIOH, GPIO_PIN_8,  I2C3 },
};

// returns I2C peripheral that a pin belongs to
static I2C_TypeDef *bno055_pin_to_i2c(const bno_i2c_pin_t *table, size_t count, GPIO_TypeDef *port, uint16_t pin){
    for(size_t i = 0; i < count; i++){
        if(table[i].port == port && table[i].pin == pin){
            return table[i].instance;
        }
    }
    return NULL;
}

// looks for the i2c handle (defined in the ioc, reflected in main) on the labelled pins
static I2C_HandleTypeDef *bno055_find_i2c(void){
    I2C_TypeDef *scl_i2c = bno055_pin_to_i2c(bno_scl_pins, sizeof(bno_scl_pins) / sizeof(bno_scl_pins[0]), BNO_SCL_GPIO_Port, BNO_SCL_Pin);
    I2C_TypeDef *sda_i2c = bno055_pin_to_i2c(bno_sda_pins, sizeof(bno_sda_pins) / sizeof(bno_sda_pins[0]), BNO_SDA_GPIO_Port, BNO_SDA_Pin);

    if(scl_i2c == NULL || sda_i2c == NULL){
        printf("BNO_SCL / BNO_SDA labels are not on I2C SCL / SDA pins, check the .ioc\n");
        return NULL;
    }
    if(scl_i2c != sda_i2c){
        printf("BNO_SCL and BNO_SDA are on different I2C peripherals, check the .ioc\n");
        return NULL;
    }

    I2C_HandleTypeDef *handles[] = { &hi2c1, &hi2c2, &hi2c3 };

    for(size_t i = 0; i < sizeof(handles) / sizeof(handles[0]); i++){
        if(handles[i] != NULL && handles[i]->Instance == scl_i2c){
            return handles[i];
        }
    }

    printf("The I2C on the BNO_SCL / BNO_SDA pins is not enabled in the .ioc\n");
    return NULL;
}

static void bno055_bus_recover(void){

    // software reset for the BNO's I2C peripheral
    BNO_I2C.Instance->CR1 |= I2C_CR1_SWRST;
    BNO_I2C.Instance->CR1 &= ~I2C_CR1_SWRST;

    HAL_I2C_DeInit(&BNO_I2C);

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;

    HAL_GPIO_WritePin(BNO_SCL_PORT, BNO_SCL_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(BNO_SDA_PORT, BNO_SDA_Pin, GPIO_PIN_SET);
    gpio.Pin = BNO_SCL_Pin;
    HAL_GPIO_Init(BNO_SCL_PORT, &gpio);
    gpio.Pin = BNO_SDA_Pin;
    HAL_GPIO_Init(BNO_SDA_PORT, &gpio);
    HAL_Delay(1);

    // clock out up to 9 pulses until the slave releases SDA
    for(int i = 0; i < 9; i++){
        if(HAL_GPIO_ReadPin(BNO_SDA_PORT, BNO_SDA_Pin) == GPIO_PIN_SET){
            break;
        }
        HAL_GPIO_WritePin(BNO_SCL_PORT, BNO_SCL_Pin, GPIO_PIN_RESET);
        HAL_Delay(1);
        HAL_GPIO_WritePin(BNO_SCL_PORT, BNO_SCL_Pin, GPIO_PIN_SET);
        HAL_Delay(1);
    }

    // generate a STOP condition
    HAL_GPIO_WritePin(BNO_SCL_PORT, BNO_SCL_Pin, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(BNO_SDA_PORT, BNO_SDA_Pin, GPIO_PIN_RESET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(BNO_SCL_PORT, BNO_SCL_Pin, GPIO_PIN_SET);
    HAL_Delay(1);
    HAL_GPIO_WritePin(BNO_SDA_PORT, BNO_SDA_Pin, GPIO_PIN_SET);
    HAL_Delay(1);

    HAL_I2C_Init(&BNO_I2C);
}

static HAL_StatusTypeDef bno055_write_reg(uint8_t reg, uint8_t value){
    return HAL_I2C_Mem_Write(&BNO_I2C, DEVICE_ADDRESS, reg, 1, &value, 1, I2C_TIMEOUT);
}

static HAL_StatusTypeDef bno055_read_reg(uint8_t reg, uint8_t *value){
    return HAL_I2C_Mem_Read(&BNO_I2C, DEVICE_ADDRESS, reg, 1, value, 1, I2C_TIMEOUT);
}

// polls CHIP_ID until the bno055 answers (it NACKs while booting, ~650 ms after power/reset)
static HAL_StatusTypeDef bno055_wait_ready(void){
    uint8_t id = 0;

    for(int i = 0; i < 30; i++){
        if(HAL_I2C_Mem_Read(&BNO_I2C, DEVICE_ADDRESS, REG_CHIP_ID, 1, &id, 1, I2C_TIMEOUT) == HAL_OK
           && id == CHIP_ID_VALUE){
            return HAL_OK;
        }
        HAL_Delay(50);
    }
    return HAL_ERROR;
}

HAL_StatusTypeDef bno055_init(void){

    bno_i2c = bno055_find_i2c();
    if(bno_i2c == NULL){
        return HAL_ERROR;
    }

    bno055_bus_recover();

    if(bno055_wait_ready() == HAL_OK){
        printf("Device is ready\n");
    } else{
        printf("The device is not ready, check cables\n");
        return HAL_ERROR;
    }

    // config mode, required before changing settings
    if(bno055_write_reg(REG_OPR_MODE, MODE_CONFIG) != HAL_OK){
        printf("Failed to enter config mode\n");
        return HAL_ERROR;
    }
    HAL_Delay(25);

    // reset so we start from a known state, then wait for it to boot again
    // (CHIP_ID can answer before the ~650 ms boot + self-test has finished, so wait it out)
    bno055_write_reg(REG_SYS_TRIGGER, SYS_RESET); // may NACK as it resets, ignore
    HAL_Delay(700);
    if(bno055_wait_ready() != HAL_OK){
        printf("Device did not come back after reset\n");
        return HAL_ERROR;
    }

    if(bno055_write_reg(REG_PWR_MODE, PWR_NORMAL) != HAL_OK){
        printf("Failed to set power mode\n");
        return HAL_ERROR;
    }
    HAL_Delay(10);

    bno055_write_reg(REG_PAGE_ID, 0);
    bno055_write_reg(REG_SYS_TRIGGER, 0x00); // internal oscillator

    if(bno055_write_reg(REG_UNIT_SEL, UNITS_DEFAULT) != HAL_OK){
        printf("Failed to set units\n");
        return HAL_ERROR;
    }

    // NDOF fusion: raw accel/gyro/mag plus euler angles and quaternion
    if(bno055_write_reg(REG_OPR_MODE, MODE_NDOF) != HAL_OK){
        printf("Failed to enter NDOF mode\n");
        return HAL_ERROR;
    }
    HAL_Delay(20);

    // confirm the mode switch actually took
    uint8_t mode = 0xFF;
    bno055_read_reg(REG_OPR_MODE, &mode);
    if((mode & 0x0F) != MODE_NDOF){
        printf("BNO055 is not in NDOF mode\n");
        return HAL_ERROR;
    }

    printf("BNO055 configured\n");
    return HAL_OK;
}

HAL_StatusTypeDef bno055_read(bno055data *out){
    // 32 bytes starting at ACC_DATA_X_LSB:
    // accel: 3 axes x 2 bytes (0-5)
    // mag:   3 axes x 2 bytes (6-11)
    // gyro:  3 axes x 2 bytes (12-17)
    // euler: heading, roll, pitch x 2 bytes (18-23)
    // quat:  w, x, y, z x 2 bytes (24-31)
    // each value is LSB first (opposite of the mpu6050)
    uint8_t data[32];

    if(bno_i2c == NULL){
        return HAL_ERROR; // bno055_init() hasn't succeeded yet
    }

    HAL_StatusTypeDef ret = HAL_I2C_Mem_Read(&BNO_I2C, DEVICE_ADDRESS, REG_DATA, 1, data, 32, I2C_TIMEOUT);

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