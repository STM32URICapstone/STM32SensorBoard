#pragma once
#include <cstdint>
#include <sys/_intsup.h>

namespace rtc {

    struct DateTime {
        uint32_t timestamp = 0;
        uint8_t cal_month = 0; // 1 - 12
        uint8_t cal_day = 0;   // 1 - 31
        uint16_t cal_year = 0;
    };

    // enum class Error {
    //     Ok = 0,

    // };
    
    uint32_t calc_timestamp(uint32_t hour, uint32_t min, uint32_t sec, uint32_t m_sec);

    void set_datetime(DateTime *dt);
    void get_datetime(DateTime *dt);
}
