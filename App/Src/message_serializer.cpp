#include "message_serializer.h"
#include "data_defs.h"
#include <cstdint>

#include "rtc_wrapper.h"
#include "crc_wrapper.h"

namespace serializer {
    Error JetsonMessageSerializer::serialize(void *data, std::span<uint8_t> buffer) {
        const size_t MIN_BUFFER_SIZE = HEADER_SIZE + data_size;
        if (buffer.size() < MIN_BUFFER_SIZE) return Error::Buffer_Undersized;
        if (data == nullptr) return Error::Null_Data;

        rtc::DateTime dt;
        rtc::get_datetime(&dt);

        JetsonMessageHeader header{
            .sensor_id = static_cast<uint8_t>(sensor_id),
            .sequence_num = sequence_num++,
            .data_length = data_size,

            // TODO: implement
            .timestamp = dt.timestamp,
            .cal_month = 0,
            .cal_day = 0,
            .cal_year = 0,
        };

        // defaults to 2000 if not set
        if (dt.cal_year >= 2026) {
            header.cal_month = dt.cal_month;
            header.cal_day = dt.cal_day;
            header.cal_year = dt.cal_year;
        }

        void *dest = buffer.data();
        dest = std::memcpy(dest, &header, HEADER_SIZE);
        dest = std::memcpy(dest, data, data_size);

        uint32_t crc = crc::calculate(buffer.data(), HEADER_SIZE + data_size);
        dest = std::memcpy(dest, &crc, sizeof(crc));

        return Error::Ok;
    }
}
