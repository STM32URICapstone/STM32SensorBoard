#include "imu_bus.h"
#include "main.h"
#include "stm32f439xx.h"
#include "stm32f4xx_hal_def.h"
#include "stm32f4xx_hal_i2c.h"
#include <stdio.h>

#define I2C_TIMEOUT     100 // milliseconds

#if !defined(IMU_SCL_Pin) || !defined(IMU_SDA_Pin)
    #error "Unlabelled I2C pins, please label IMU_SCL and IMU_SDA in the .ioc and regenerate"
#endif

#define IMU_SCL_PORT    IMU_SCL_GPIO_Port
#define IMU_SDA_PORT    IMU_SDA_GPIO_Port

// weak references to I2C handles in the .ioc file
extern I2C_HandleTypeDef hi2c1 __attribute__((weak));
extern I2C_HandleTypeDef hi2c2 __attribute__((weak));
extern I2C_HandleTypeDef hi2c3 __attribute__((weak));

static I2C_HandleTypeDef *imu_i2c = NULL;
#define IMU_I2C         (*imu_i2c)

// struct to keep track of values we need to find
typedef struct {
    GPIO_TypeDef *port;
    uint16_t      pin;
    I2C_TypeDef  *instance;
} imu_i2c_pin_t;

// these 2 arrays list every pin that can carry I2C1, I2C2, or I2C3
static const imu_i2c_pin_t imu_scl_pins[] = {
    { GPIOB, GPIO_PIN_6,  I2C1 },
    { GPIOB, GPIO_PIN_8,  I2C1 },
    { GPIOB, GPIO_PIN_10, I2C2 },
    { GPIOF, GPIO_PIN_1,  I2C2 },
    { GPIOH, GPIO_PIN_4,  I2C2 },
    { GPIOA, GPIO_PIN_8,  I2C3 },
    { GPIOH, GPIO_PIN_7,  I2C3 },
};

static const imu_i2c_pin_t imu_sda_pins[] = {
    { GPIOB, GPIO_PIN_7,  I2C1 },
    { GPIOB, GPIO_PIN_9,  I2C1 },
    { GPIOB, GPIO_PIN_11, I2C2 },
    { GPIOF, GPIO_PIN_0,  I2C2 },
    { GPIOH, GPIO_PIN_5,  I2C2 },
    { GPIOC, GPIO_PIN_9,  I2C3 },
    { GPIOH, GPIO_PIN_8,  I2C3 },
};

// returns I2C peripheral that a pin belongs to
static I2C_TypeDef *imu_pin_to_i2c(const imu_i2c_pin_t *table, size_t count, GPIO_TypeDef *port, uint16_t pin){
    for(size_t i = 0; i < count; i++){
        if(table[i].port == port && table[i].pin == pin){
            return table[i].instance;
        }
    }
    return NULL;
}

// looks for the i2c handle (defined in the ioc, reflected in main) on the labelled pins
static I2C_HandleTypeDef *imu_find_i2c(void){
    I2C_TypeDef *scl_i2c = imu_pin_to_i2c(imu_scl_pins, sizeof(imu_scl_pins) / sizeof(imu_scl_pins[0]), IMU_SCL_GPIO_Port, IMU_SCL_Pin);
    I2C_TypeDef *sda_i2c = imu_pin_to_i2c(imu_sda_pins, sizeof(imu_sda_pins) / sizeof(imu_sda_pins[0]), IMU_SDA_GPIO_Port, IMU_SDA_Pin);

    if(scl_i2c == NULL || sda_i2c == NULL){
        printf("IMU_SCL / IMU_SDA labels are not on I2C SCL / SDA pins, check the .ioc\r\n");
        return NULL;
    }
    if(scl_i2c != sda_i2c){
        printf("IMU_SCL and IMU_SDA are on different I2C peripherals, check the .ioc\r\n");
        return NULL;
    }

    I2C_HandleTypeDef *handles[] = { &hi2c1, &hi2c2, &hi2c3 };

    for(size_t i = 0; i < sizeof(handles) / sizeof(handles[0]); i++){
        if(handles[i] != NULL && handles[i]->Instance == scl_i2c){
            return handles[i];
        }
    }

    printf("The I2C on the IMU_SCL / IMU_SDA pins is not enabled in the .ioc\r\n");
    return NULL;
}

void imu_bus_recover(void){
    if(imu_i2c == NULL){
        return;
    }

    // software reset for the I2C peripheral
    IMU_I2C.Instance->CR1 |= I2C_CR1_SWRST;
    IMU_I2C.Instance->CR1 &= ~I2C_CR1_SWRST;

    HAL_I2C_DeInit(&IMU_I2C);

    GPIO_InitTypeDef gpio = {0};
    gpio.Mode = GPIO_MODE_OUTPUT_OD;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;

    HAL_GPIO_WritePin(IMU_SCL_PORT, IMU_SCL_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(IMU_SDA_PORT, IMU_SDA_Pin, GPIO_PIN_SET);
    gpio.Pin = IMU_SCL_Pin;
    HAL_GPIO_Init(IMU_SCL_PORT, &gpio);
    gpio.Pin = IMU_SDA_Pin;
    HAL_GPIO_Init(IMU_SDA_PORT, &gpio);
    vTaskDelay(pdMS_TO_TICKS(1));

    // clock out up to 9 pulses until the slave releases SDA
    for(int i = 0; i < 9; i++){
        if(HAL_GPIO_ReadPin(IMU_SDA_PORT, IMU_SDA_Pin) == GPIO_PIN_SET){
            break;
        }
        HAL_GPIO_WritePin(IMU_SCL_PORT, IMU_SCL_Pin, GPIO_PIN_RESET);
        vTaskDelay(pdMS_TO_TICKS(1));
        HAL_GPIO_WritePin(IMU_SCL_PORT, IMU_SCL_Pin, GPIO_PIN_SET);
        vTaskDelay(pdMS_TO_TICKS(1));
    }

    // generate a STOP condition
    HAL_GPIO_WritePin(IMU_SCL_PORT, IMU_SCL_Pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS(1));
    HAL_GPIO_WritePin(IMU_SDA_PORT, IMU_SDA_Pin, GPIO_PIN_RESET);
    vTaskDelay(pdMS_TO_TICKS(1));
    HAL_GPIO_WritePin(IMU_SCL_PORT, IMU_SCL_Pin, GPIO_PIN_SET);
    vTaskDelay(pdMS_TO_TICKS(1));
    HAL_GPIO_WritePin(IMU_SDA_PORT, IMU_SDA_Pin, GPIO_PIN_SET);
    vTaskDelay(pdMS_TO_TICKS(1));

    HAL_I2C_Init(&IMU_I2C);
}

HAL_StatusTypeDef imu_bus_init(void){
    imu_i2c = imu_find_i2c();
    if(imu_i2c == NULL){
        return HAL_ERROR;
    }

    imu_bus_recover();
    return HAL_OK;
}

HAL_StatusTypeDef imu_bus_write(uint16_t addr, uint8_t reg, uint8_t value){
    if(imu_i2c == NULL){
        return HAL_ERROR;
    }
    return HAL_I2C_Mem_Write(&IMU_I2C, addr, reg, 1, &value, 1, I2C_TIMEOUT);
}

HAL_StatusTypeDef imu_bus_read(uint16_t addr, uint8_t reg, uint8_t *buf, uint16_t len){
    if(imu_i2c == NULL){
        return HAL_ERROR;
    }
    return HAL_I2C_Mem_Read(&IMU_I2C, addr, reg, 1, buf, len, I2C_TIMEOUT);
}