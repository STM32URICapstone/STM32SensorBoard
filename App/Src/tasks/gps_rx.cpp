#include "tasks/gps_rx.h"
#include "data_defs.h"
#include "message_serializer.h"
#include "nmea_parser.h"
#include "rtc_wrapper.h"
#include "uart_wrapper.h"
#include <cstdio>
#include <string_view>
#include <utility>

extern UART_HandleTypeDef huart4; // debug
extern UART_HandleTypeDef huart5; // jetson
extern UART_HandleTypeDef huart7; // gps
extern UART_HandleTypeDef huart3; // st-link virtual com

constexpr auto huart_debug = &huart4;
constexpr auto huart_gps = &huart7;

// UART
constexpr size_t buffer_size = 1024;
static uint8_t rx1[buffer_size];
static uint8_t rx2[buffer_size];

static std::span<uint8_t> rx_data;
static auto rx_queue = xQueueCreate(2, sizeof(rx_data));
static UARTWrappedRxConfig config;

// NMEA Parser
static nmea::Sentence_Raw raw;

// Serializer
constexpr size_t serialized_buffer_size = serializer::FRAME_SIZE + sizeof(GPSData);
static uint8_t serialized[serialized_buffer_size];

void setupGpsRxTask() {
    config = {
        .huart = huart_gps,
        .rx_queue = &rx_queue,
        .data_buffers = {rx1, rx2},
        .buffer_size = buffer_size,
        .buffer_idx = 0,
        .requeue_after_rx = true,
    };

    uart_wrapper_register_rx(&config);
}

void startGpsRxTask(void *argument) {
    uart_wrapper_start_rx(&config);

    serializer::JetsonMessageSerializer serializer{
        .sensor_id = GPS,
        .data_size = sizeof(GPSData),
    };

    rtc::DateTime dt;

    while (true) {
        if (xQueueReceive(rx_queue, &rx_data, portMAX_DELAY) == pdPASS) {
            // uart_wrapper_enqueue_tx(huart_debug, rx_data.data(), rx_data.size());
            std::string_view sentences{
                reinterpret_cast<const char *>(rx_data.data()), rx_data.size()
            };
            std::string_view line;
            nmea::Packet parsed;

            GPSData data;

            while (nmea::next_sentence(&sentences, &line)) {
                auto err = nmea::parse(line, &parsed, &raw);
                if (err != nmea::Error::Ok) {
                    printf(
                        "Error %d parsing line \"%.*s\"\r\n",
                        std::to_underlying(err),
                        line.size() - 2, // ignore trailing "\r\n"
                        line.data()
                    );
                    continue;
                }

                if (parsed.sentence_id == nmea::Sentence_ID::GLL) {
                    auto &gll = parsed.data.gll;

                    data.latitude = gll.latitude;
                    data.longitude = gll.longitude;
                    data.timestamp_s =
                        gll.time.hours * 3600 + gll.time.minutes * 60 + gll.time.seconds;

                    serializer.serialize(&data, {serialized, serialized_buffer_size});
                    printf("lat: %.5f, lon: %.5f\n", gll.latitude, gll.longitude);
                } else if (parsed.sentence_id == nmea::Sentence_ID::ZDA) {
                    auto &zda = parsed.data.zda;
                    rtc::DateTime dt;

                    auto hours = zda.utc_time.hours;
                    auto minutes = zda.utc_time.minutes;
                    uint32_t sec = static_cast<uint32_t>(zda.utc_time.seconds);
                    uint32_t m_sec = static_cast<uint32_t>(zda.utc_time.seconds * 1000) % 1000;

                    dt.timestamp = rtc::calc_timestamp(hours, minutes, sec, m_sec);
                    dt.cal_day = zda.day;
                    dt.cal_month = zda.month;
                    dt.cal_year = zda.year;
                    rtc::set_datetime(&dt);
                }
            }

            // if(!remaining.empty()) buffer partial data somewhere?
            // may not be necessary as full 1-second u-blox burst fits entirely in 1 buffer
            // could be useful if other GPS sensors update faster and task can't keep up
        }

        rtc::get_datetime(&dt);
        printf("time: %lu %u/%u/%u\r\n", dt.timestamp, dt.cal_month, dt.cal_day, dt.cal_year);
    }
}
