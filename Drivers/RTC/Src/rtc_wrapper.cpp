#include "rtc_wrapper.h"
#include "FreeRTOS.h"
#include "portmacro.h"
#include "projdefs.h"
#include "semphr.h"
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_rtc.h"
#include <cstddef>

extern RTC_HandleTypeDef hrtc;

namespace rtc {

    uint32_t calc_timestamp(uint32_t hour, uint32_t min, uint32_t sec, uint32_t m_sec) {
        return (hour * 3600 + min * 60 + sec) * 1000 + m_sec;
    }

    void set_datetime(DateTime *dt) {
        if (dt == nullptr) return;

        if (dt->timestamp != 0) {
            uint32_t secs = dt->timestamp / 1000;
            uint8_t hours = secs / 3600;
            secs -= hours * 3600;

            uint8_t mins = secs / 60;
            secs -= mins * 60;

            uint32_t m_sec = dt->timestamp % 1000;

            RTC_TimeTypeDef time;
            RTC_DateTypeDef date;

            taskENTER_CRITICAL();
            
            HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
            HAL_RTC_GetDate(
                &hrtc, &date, RTC_FORMAT_BIN
            ); // must call GetDate right after GetTime to clear register locks

            time.Hours = hours;
            time.Minutes = mins;
            time.Seconds = static_cast<uint8_t>(secs);
            time.SubSeconds = time.SecondFraction - static_cast<uint32_t>(
                                                        (static_cast<float>(m_sec) / 1000.0f) *
                                                        static_cast<float>(time.SecondFraction + 1)
                                                    );

            HAL_RTC_SetTime(&hrtc, &time, RTC_FORMAT_BIN);

            taskEXIT_CRITICAL();
        }

        if (dt->cal_day != 0 && dt->cal_month != 0 && dt->cal_year != 0) {
            RTC_DateTypeDef date;
            date.Month = dt->cal_month;
            date.Date = dt->cal_day;
            date.Year = dt->cal_year - 2000;
            date.WeekDay = RTC_WEEKDAY_MONDAY; // don't care

            taskENTER_CRITICAL();
            
            // TODO: error checking
            HAL_RTC_SetDate(&hrtc, &date, RTC_FORMAT_BIN);

            taskEXIT_CRITICAL();
        }
    }

    void get_datetime(DateTime *dt) {
        if (dt == nullptr) return;
        
        RTC_TimeTypeDef time;
        RTC_DateTypeDef date;

        taskENTER_CRITICAL();
        
        HAL_RTC_GetTime(&hrtc, &time, RTC_FORMAT_BIN);
        HAL_RTC_GetDate(&hrtc, &date, RTC_FORMAT_BIN);

        taskEXIT_CRITICAL();
        
        float m_sec = static_cast<float>(time.SecondFraction - time.SubSeconds) /
                      static_cast<float>(time.SecondFraction + 1) * 1000.0f;

        /*
            sub_sec = secondFraction - m_sec / 1000 * (secondFraction + 1)
        */

        uint32_t timestamp =
            calc_timestamp(time.Hours, time.Minutes, time.Seconds, static_cast<uint32_t>(m_sec));
        dt->timestamp = timestamp;

        dt->cal_month = date.Month;
        dt->cal_day = date.Date;
        dt->cal_year = 2000 + date.Year;
    }
}
