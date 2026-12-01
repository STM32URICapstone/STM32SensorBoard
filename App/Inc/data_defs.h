#pragma once

#include <cstdint>

enum SensorID : uint8_t {
    GPS = 0,
    IMU,
    ULTRA_SONIC,
    NUM_SENSORS,
};

enum ImuType : uint32_t {
    IMU_NONE = 0,
    IMU_MPU6050,
    IMU_BNO055,
};

struct [[gnu::packed]] GPSData {
    constexpr static auto sensor_id = static_cast<uint8_t>(SensorID::GPS);

    float latitude;
    float longitude;
    float timestamp_s;
};

struct [[gnu::packed]] IMUData {
    constexpr static auto sensor_id = static_cast<uint8_t>(SensorID::IMU);

    float acc_x, acc_y, acc_z;
    float yaw_vel, pitch_vel, roll_vel;
    float temp_c;
    float quat_i, quat_j, quat_k, quat_real;
    float mag_x, mag_y, mag_z;
    float yaw, pitch, roll; // orientation angles in degrees (BNO055 fusion)
    uint32_t imu_type;      // ImuType
};