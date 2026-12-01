#include "crc_wrapper.h"
#include <array>
#include <cstring>
#include "FreeRTOS.h"
#include "semphr.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_crc.h"

static SemaphoreHandle_t crc_mut = nullptr;
// static Semaphorehandle_t crc_notif = nullptr;

extern CRC_HandleTypeDef hcrc;
    /**
        @file crc_wrapper.cpp

        STM32 CRC peripheral produces nonstandard CRC-32/MPEG-2 using fixed 32bit words as data.
        This "wrapper" provides a software implementation of a standard byte-by-byte CRC-32 for
       broad library compatibility. The sensor data being sent should be small enough that the
       performance is acceptable.

    */

    consteval auto
    make_crc32_nibble_table() {
    std::array<uint32_t, 16> table{};
    for (uint32_t i = 0; i < 16; ++i) {
        uint32_t c = i;
        for (int bit = 0; bit < 4; ++bit) {
            c = (c & 1u) ? ((c >> 1) ^ 0xEDB88320u) : (c >> 1);
        }
        table[i] = c;
    }
    return table;
}

// generate lookup table at compile time
constexpr auto crc32_table = make_crc32_nibble_table();

namespace crc {
    void init() {
        crc_mut = xSemaphoreCreateMutex();
        // crc_notif = xSemaphoreCreateBinary();
    }

    /**
     * @brief Software implementation of a standard byte-by-byte CRC-32
     *
     * @param data pointer to data for CRC
     * @param len_bytes length of data in bytes
     * @param crc_initial optional initializer value
     * @return uint32_t CRC
     */
    uint32_t calculate(const void *data, size_t len_bytes, uint32_t ncrc_initial) {
        if(data == nullptr || len_bytes == 0) return ncrc_initial;
        
        const auto *bytes = static_cast<const uint8_t *>(data);
        uint32_t crc = ~ncrc_initial;

        for (size_t i = 0; i < len_bytes; ++i) {
            crc ^= bytes[i];
            crc = (crc >> 4) ^ crc32_table[crc & 0x0Fu];
            crc = (crc >> 4) ^ crc32_table[crc & 0x0Fu];
        }

        return ~crc;
    }

    /**
     * @brief byte-friendly thread-safe clone of HAL_CRC_Calculate
     * @note when len_bytes % 4 != 0, leftover bytes are zero-padded to 32bits before applying CRC
     * @param data pointer to data for CRC
     * @param len_bytes length of data in bytes
     * @return uint32_t MPEG-2 CRC
     */
    uint32_t calculate_mpeg2(const void *data, size_t len_bytes) {
        configASSERT(data != nullptr);

        if(data == nullptr || len_bytes == 0) return 0;

        xSemaphoreTake(crc_mut, portMAX_DELAY);

        const uint8_t *bytes = static_cast<const uint8_t *>(data);
        __HAL_CRC_DR_RESET(&hcrc);

        size_t full_words = len_bytes / 4;
        for (size_t i = 0; i < full_words; ++i) {
            uint32_t word;
            memcpy(&word, bytes + (i * 4), 4);
            hcrc.Instance->DR = word;
        }

        size_t rem = len_bytes % 4;
        if (rem > 0) {
            uint32_t last_word = 0; // Deterministic zero-padding
            memcpy(&last_word, bytes + (full_words * 4), rem);
            hcrc.Instance->DR = last_word;
        }

        auto crc_mpeg2 = hcrc.Instance->DR;

        xSemaphoreGive(crc_mut);

        return crc_mpeg2;
    }
}
