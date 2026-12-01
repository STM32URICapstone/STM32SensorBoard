import serial
import matplotlib.pyplot as plt
import cstruct
from dotenv import load_dotenv
import os
import math
import time
from collections import deque

load_dotenv(".env", override=True)

PORT = os.environ.get("JETSON_UART_PORT", "COM3")
BAUD = int(os.environ.get("JETSON_UART_BAUD", 115200))
MAX_POINTS = 200  # firmware sends at ~100 Hz, so this is a ~2 s window
RENDER_FPS = 30
RENDER_INTERVAL = 1.0 / RENDER_FPS
IMU_SENSOR_ID = 1

IMU_NONE = 0
IMU_MPU6050 = 1
IMU_BNO055 = 2


class Header(cstruct.MemCStruct):
    __byte_order__ = cstruct.LITTLE_ENDIAN
    __def__ = """
        struct {
            uint32_t sync_word;
            uint8_t sensor_id;
            uint8_t sequence_num;
            uint16_t data_length;
            uint32_t timestamp;
            uint8_t cal_month;  /* 1 - 12 */
            uint8_t cal_day;    /* 1 - 31 */
            uint16_t cal_year;
        };
    """


class IMUData(cstruct.MemCStruct):
    __byte_order__ = cstruct.LITTLE_ENDIAN
    __def__ = """
        struct {
            float acc_x;      /* m/s^2, includes gravity */
            float acc_y;
            float acc_z;
            float yaw_vel;
            float pitch_vel;
            float roll_vel;
            float temp_c;
            float quat_i;
            float quat_j;
            float quat_k;
            float quat_real;
            float mag_x;      /* uT */
            float mag_y;
            float mag_z;
            float yaw;        /* deg */
            float pitch;
            float roll;
            uint32_t imu_type;
        };
    """


PACKET_SIZE = Header.__size__ + IMUData.__size__
SYNC_BYTES = (0x55AA55AA).to_bytes(4, byteorder="little")


# def quat_to_euler(qr, qi, qj, qk):
#     """Converts a quaternion to Euler angles (Roll, Pitch, Yaw) in degrees."""
#     sinr_cosp = 2 * (qr * qi + qj * qk)
#     cosr_cosp = 1 - 2 * (qi * qi + qj * qj)
#     roll = math.atan2(sinr_cosp, cosr_cosp)

#     sinp = 2 * (qr * qj - qk * qi)
#     if abs(sinp) >= 1:
#         pitch = math.copysign(math.pi / 2, sinp)
#     else:
#         pitch = math.asin(sinp)

#     siny_cosp = 2 * (qr * qk + qi * qj)
#     cosy_cosp = 1 - 2 * (qj * qj + qk * qk)
#     yaw = math.atan2(siny_cosp, cosy_cosp)

#     return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


ser = serial.Serial(PORT, BAUD, timeout=0)
ser.reset_input_buffer()

# deque automatically drops old items when maxlen is exceeded (O(1) sliding window)
acc_x = deque(maxlen=MAX_POINTS)
acc_y = deque(maxlen=MAX_POINTS)
acc_z = deque(maxlen=MAX_POINTS)

roll_vel = deque(maxlen=MAX_POINTS)
pitch_vel = deque(maxlen=MAX_POINTS)
yaw_vel = deque(maxlen=MAX_POINTS)

roll = deque(maxlen=MAX_POINTS)
pitch = deque(maxlen=MAX_POINTS)
yaw = deque(maxlen=MAX_POINTS)

temp_c = deque(maxlen=MAX_POINTS)
mag_x = deque(maxlen=MAX_POINTS)
mag_y = deque(maxlen=MAX_POINTS)
mag_z = deque(maxlen=MAX_POINTS)

all_deques = [acc_x, acc_y, acc_z, roll_vel, pitch_vel, yaw_vel, roll, pitch, yaw, temp_c, mag_x, mag_y, mag_z]

plt.ion()
fig, (ax0, ax1, ax2, ax3) = plt.subplots(4, 1, figsize=(10, 12), sharex=True)

(roll_line,) = ax0.plot([], [], "r-", label="roll")
(pitch_line,) = ax0.plot([], [], "g-", label="pitch")
(yaw_line,) = ax0.plot([], [], "b-", label="yaw")

(roll_vel_line,) = ax1.plot([], [], "r-", label="roll_vel")
(pitch_vel_line,) = ax1.plot([], [], "g-", label="pitch_vel")
(yaw_vel_line,) = ax1.plot([], [], "b-", label="yaw_vel")

(acc_x_line,) = ax2.plot([], [], "r-", label="acc_x")
(acc_y_line,) = ax2.plot([], [], "g-", label="acc_y")
(acc_z_line,) = ax2.plot([], [], "b-", label="acc_z")

(temp_c_line,) = ax3.plot([], [], "r-", label="temp_c")

(mag_x_line,) = ax3.plot([], [], "r-", label="mag_x")
(mag_y_line,) = ax3.plot([], [], "g-", label="mag_y")
(mag_z_line,) = ax3.plot([], [], "b-", label="mag_z")
mag_lines = [mag_x_line, mag_y_line, mag_z_line]

# horizontal y-labels, split over two lines so they stay narrow
YLABEL_KW = dict(rotation=0, ha="right", va="center", labelpad=10)

ax0.set_ylim(-190, 370)  # roll/pitch are -180..180, yaw (heading) is 0..360
ax0.set_ylabel("orientation\n(deg)", **YLABEL_KW)
ax0.legend(loc="upper left")
ax0.grid(True)

ax1.set_ylim(-500, 500)
ax1.set_ylabel("angular vel.\n(deg/s)", **YLABEL_KW)
ax1.legend(loc="upper left")
ax1.grid(True)

ax2.set_ylim(-20, 20)
ax2.set_ylabel("acceleration\n(m/s^2)", **YLABEL_KW)
ax2.legend(loc="upper left")
ax2.grid(True)

ax3.set_xlabel("sample")
ax3.grid(True)

# make room on the left for the horizontal labels
fig.subplots_adjust(left=0.16)


def apply_type(imu_type):
    """Switches the plots between the BNO055 layout and the MPU6050 layout."""
    for d in all_deques:
        d.clear()

    is_bno = imu_type != IMU_MPU6050
    ax0.set_visible(is_bno)
    for line in mag_lines:
        line.set_visible(is_bno)
    temp_c_line.set_visible(not is_bno)

    if is_bno:
        ax3.set_ylim(-100, 100)  # Earth's field is ~25-65 uT
        ax3.set_ylabel("magnetic field\n(uT)", **YLABEL_KW)
        ax3.legend(handles=mag_lines, loc="upper left")
    else:
        ax3.set_ylim(0, 50)
        ax3.set_ylabel("temperature\n(C)", **YLABEL_KW)
        ax3.legend(handles=[temp_c_line], loc="upper left")


current_type = None
apply_type(IMU_BNO055)

plt.show(block=False)

raw_buffer = bytearray()
last_render_time = time.time()

try:
    while plt.fignum_exists(fig.number):
        num_bytes = ser.in_waiting
        if num_bytes > 0:
            raw_buffer.extend(ser.read(num_bytes))

        # Process all available packets in the buffer instantly
        while len(raw_buffer) >= PACKET_SIZE:
            sync_idx = raw_buffer.find(SYNC_BYTES)

            if sync_idx == -1:
                raw_buffer = raw_buffer[-3:]
                break

            if sync_idx > 0:
                raw_buffer = raw_buffer[sync_idx:]

            if len(raw_buffer) < PACKET_SIZE:
                break

            header = Header()
            header.unpack(bytes(raw_buffer[: Header.__size__]))

            # A false sync match inside payload data won't have a sane header: skip one byte
            # and search again instead of throwing away a whole packet's worth of data.
            if header.sensor_id != IMU_SENSOR_ID or header.data_length != IMUData.__size__:
                raw_buffer = raw_buffer[1:]
                continue

            packet_data = raw_buffer[:PACKET_SIZE]
            raw_buffer = raw_buffer[PACKET_SIZE:]

            imu = IMUData()
            imu.unpack(bytes(packet_data[Header.__size__ : PACKET_SIZE]))

            if imu.imu_type != current_type:
                current_type = imu.imu_type
                apply_type(current_type)

            if current_type == IMU_NONE:
                continue

            # r, p, y = quat_to_euler(imu.quat_real, imu.quat_i, imu.quat_j, imu.quat_k)

            roll.append(imu.roll)
            pitch.append(imu.pitch)
            yaw.append(imu.yaw)
            roll_vel.append(imu.roll_vel)
            pitch_vel.append(imu.pitch_vel)
            yaw_vel.append(imu.yaw_vel)
            acc_x.append(imu.acc_x)
            acc_y.append(imu.acc_y)
            acc_z.append(imu.acc_z)
            temp_c.append(imu.temp_c)
            mag_x.append(imu.mag_x)
            mag_y.append(imu.mag_y)
            mag_z.append(imu.mag_z)

        # Rendering throttle: Only update the GUI if enough time has passed
        current_time = time.time()

        if current_type is not None and (current_time - last_render_time) >= RENDER_INTERVAL:
            last_render_time = current_time

            # Convert deques to lists for Matplotlib
            x = range(len(acc_x))
            roll_line.set_data(x, list(roll))
            pitch_line.set_data(x, list(pitch))
            yaw_line.set_data(x, list(yaw))
            roll_vel_line.set_data(x, list(roll_vel))
            pitch_vel_line.set_data(x, list(pitch_vel))
            yaw_vel_line.set_data(x, list(yaw_vel))
            acc_x_line.set_data(x, list(acc_x))
            acc_y_line.set_data(x, list(acc_y))
            acc_z_line.set_data(x, list(acc_z))
            temp_c_line.set_data(x, list(temp_c))
            mag_x_line.set_data(x, list(mag_x))
            mag_y_line.set_data(x, list(mag_y))
            mag_z_line.set_data(x, list(mag_z))

            ax3.set_xlim(0, MAX_POINTS)

            if current_type == IMU_BNO055 and acc_x:
                mag_norm = math.sqrt(mag_x[-1] ** 2 + mag_y[-1] ** 2 + mag_z[-1] ** 2)
                fig.suptitle(
                    f"Roll: {roll[-1]:.2f}°   Pitch: {pitch[-1]:.2f}°   Yaw: {yaw[-1]:.2f}°\n"
                    f"|B|: {mag_norm:.1f} uT"
                )
            elif current_type == IMU_MPU6050 and acc_x:
                fig.suptitle(f"MPU6050   Temp: {temp_c[-1]:.1f} C")
            elif current_type == IMU_NONE:
                fig.suptitle("No IMU connected")

            # Flush GUI events without blocking the parsing thread
            fig.canvas.draw_idle()
        fig.canvas.flush_events()

        # Yield a tiny amount to prevent 100% CPU pegging if buffer is completely empty
        if ser.in_waiting == 0:
            time.sleep(0.001)

except KeyboardInterrupt:
    pass
finally:
    ser.close()