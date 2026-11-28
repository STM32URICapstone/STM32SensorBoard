#pragma once
#include "data_defs.h"
#include "stm32f4xx_hal.h"
#include <concepts>
#include <cstdint>
#include <cstring>
#include <span>

namespace serializer {
    constexpr uint32_t SENSOR_SYNC_WORD = 0x55AA55AA;
    
    struct [[gnu::packed]] JetsonMessageHeader {
        uint32_t sync_word = SENSOR_SYNC_WORD;
        uint8_t sensor_id = 0;
        uint8_t sequence_num = 0;
        uint16_t data_length = 0;
        uint32_t timestamp = 0;
        uint8_t cal_month = 0; // 1 - 12
        uint8_t cal_day = 0;   // 1 - 31
        uint16_t cal_year = 0;
    };
    
    constexpr size_t HEADER_SIZE = sizeof(JetsonMessageHeader);
    constexpr size_t FRAME_SIZE = HEADER_SIZE + 4; // 4 byte CRC after data

    enum class Error {
        Ok = 0,
        Null_Data,
        Buffer_Undersized,
    };

    struct JetsonMessageSerializer {
        SensorID sensor_id;
        uint8_t sequence_num = 0;
        uint16_t data_size;

        Error serialize(void* data, std::span<uint8_t> out_buffer);
    };
}
