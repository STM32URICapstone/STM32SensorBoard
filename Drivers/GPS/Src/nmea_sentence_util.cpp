#include "nmea_sentence_util.h"
#include "nmea_data_structs.h"
#include <charconv>
#include <cstdint>
#include <string_view>

namespace nmea {
    constexpr float one_over_60 = 1 / 60.0f;

    // parse HHMMSS.ss format
    Error parse_time(std::string_view field, Time *out) {
        if (field.size() < 6) return Error::Malformed_Field;

        uint8_t hours;
        uint8_t minutes;
        float seconds;

        auto res = std::from_chars(field.data(), field.data() + 2, hours);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        res = std::from_chars(field.data() + 2, field.data() + 4, minutes);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        res = std::from_chars(field.data() + 4, field.end(), seconds);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        out->hours = hours;
        out->minutes = minutes;
        out->seconds = seconds;

        return Error::Ok;
    }

    Error parse_gll(const Sentence_Raw *sentence_raw, GLL *out) {

        if (sentence_raw->num_fields < 6) return Error::Malformed_Sentence;

        auto &raw_lat = sentence_raw->fields[0];
        auto &raw_lat_dir = sentence_raw->fields[1];
        auto &raw_lon = sentence_raw->fields[2];
        auto &raw_lon_dir = sentence_raw->fields[3];
        auto &raw_time = sentence_raw->fields[4]; // TODO: implement time parsing
        auto &raw_valid = sentence_raw->fields[5];

        if (raw_valid != "A") return Error::No_Fix_Other;

        if (raw_lat.size() < 2) return Error::Malformed_Field;
        if (raw_lat_dir.empty()) return Error::Malformed_Field;
        if (raw_lon.size() < 3) return Error::Malformed_Field;
        if (raw_lon_dir.empty()) return Error::Malformed_Field;

        int degrees;
        float minutes;

        // parse latitude from dd mm.mmmmm format
        auto res = std::from_chars(raw_lat.data(), raw_lat.data() + 2, degrees);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        res = std::from_chars(raw_lat.data() + 2, raw_lat.data() + raw_lat.size(), minutes);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        if (raw_lat_dir[0] == 'N') out->latitude = degrees + minutes * one_over_60;
        else if (raw_lat_dir[0] == 'S') out->latitude = -(degrees + minutes * one_over_60);
        else return Error::Bad_Field_Value;

        // parse longitude from ddd mm.mmmmm format
        res = std::from_chars(raw_lon.data(), raw_lon.data() + 3, degrees);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        res = std::from_chars(raw_lon.data() + 3, raw_lon.data() + raw_lon.size(), minutes);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        if (raw_lon_dir[0] == 'E') out->longitude = degrees + minutes * one_over_60;
        else if (raw_lon_dir[0] == 'W') out->longitude = -(degrees + minutes * one_over_60);
        else return Error::Bad_Field_Value;

        return parse_time(raw_time, &out->time);
    }

    Error parse_zda(const Sentence_Raw *sentence_raw, ZDA *out) {
        if (sentence_raw->num_fields < 6) return Error::Malformed_Sentence;

        auto &raw_time = sentence_raw->fields[0];
        auto &raw_day = sentence_raw->fields[1];
        auto &raw_month = sentence_raw->fields[2];
        auto &raw_year = sentence_raw->fields[3];
        auto &raw_offset_hours = sentence_raw->fields[4];
        auto &raw_offset_mins = sentence_raw->fields[5];

        if(raw_day.size() < 2) return Error::Malformed_Field;
        if(raw_month.size() < 2) return Error::Malformed_Field;
        if(raw_year.size() < 4) return Error::Malformed_Field;
        if(raw_offset_hours.size() < 2) return Error::Malformed_Field;
        if(raw_offset_mins.size() < 2) return Error::Malformed_Field;

        Time time;
        uint8_t day;
        uint8_t month;
        uint16_t year;
        int offset_hours;
        int offset_minutes;

        Error time_err = parse_time(raw_time, &time);
        if(time_err != Error::Ok) return time_err;
        
        auto res = std::from_chars(raw_day.data(), raw_day.end(), day);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        res = std::from_chars(raw_month.data(), raw_month.end(), month);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        res = std::from_chars(raw_year.data(), raw_year.end(), year);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        res = std::from_chars(raw_offset_hours.data(), raw_offset_hours.end(), offset_hours);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        res = std::from_chars(raw_offset_mins.data(), raw_offset_mins.end(), offset_minutes);
        if (res.ec != std::errc{}) return Error::Bad_Field_Value;

        out->utc_time = time;
        out->day = day;
        out->month = month;
        out->year = year;
        out->utc_offset_hours = offset_hours;
        out->utc_offset_minutes = offset_minutes;

        return Error::Ok;
    }
}
