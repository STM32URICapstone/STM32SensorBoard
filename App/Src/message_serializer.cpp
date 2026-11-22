#include "message_serializer.h"
#include "data_defs.h"
#include <cstdint>

namespace serializer {
    Error JetsonMessageSerializer::serialize(void *data, std::span<uint8_t> buffer) {
        const size_t MIN_BUFFER_SIZE = HEADER_SIZE + data_size;
        if(buffer.size() < MIN_BUFFER_SIZE) return Error::Buffer_Undersized;
        if(data == nullptr) return Error::Null_Data;

        JetsonMessageHeader header {
            .sensor_id = static_cast<uint8_t>(sensor_id),
            .sequence_num = sequence_num++,
            .data_length = data_size,
            
            // TODO: implement
            .timestamp = 0,
            .cal_month = 0,
            .cal_day = 0,
            .cal_year = 0,
        };

        uint32_t crc = 0; // TODO: calculate

        void *dest = buffer.data();
        dest = std::memcpy(dest, &header, HEADER_SIZE);
        dest = std::memcpy(dest, data, data_size);
        dest = std::memcpy(dest, &crc, sizeof(crc));

        return Error::Ok;
    }
}