#include "appmain.h"
#include "main.h"
#include <cstdio>
#include <cstring>

#include "crc_wrapper.h"
#include "message_serializer.h"
#include "tasks/debug_print.h"
#include "tasks/gps_rx.h"
#include "tasks/imu.h"
#include "tasks/jetson_tx.h"
#include "uart_wrapper.h"

extern UART_HandleTypeDef huart4; // debug
extern UART_HandleTypeDef huart5; // jetson
extern UART_HandleTypeDef huart7; // gps

void AppSetup() {
    setupGpsRxTask();
    xTaskCreate(startGpsRxTask, "gps uart passthrough", 512, NULL, tskIDLE_PRIORITY + 1, NULL);

    setupDebugPrintTask();
    xTaskCreate(startDebugPrintTask, "debug print", 256, NULL, tskIDLE_PRIORITY + 1, NULL);

    setupJetsonTxTask();
    xTaskCreate(
        startJetsonTxTask, "jetson uart transmitting", 128, NULL, tskIDLE_PRIORITY + 2, NULL
    );

    setupImuRxTask();
    xTaskCreate(startImuRxTask, "imu sensor rx task", 1024, NULL, tskIDLE_PRIORITY + 2, NULL);

    crc::init();
}

void StartAppMainTask(void *argument) {
    char greeting[] = "\r\nHello! Program beginning...\r\n";
    auto &huart_debug = huart4;

    uart_wrapper_enqueue_tx(&huart_debug, reinterpret_cast<uint8_t *>(greeting), strlen(greeting));
    while (true) {
        HAL_GPIO_TogglePin(LD2_GPIO_Port, LD2_Pin);
        vTaskDelay(pdMS_TO_TICKS(500));
    }
}
