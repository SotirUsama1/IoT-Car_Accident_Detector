#include "mpu9265.hpp"
#include <unistd.h>
#include <cstdint>
#include <cmath>
#include <algorithm>
#include <iostream>

namespace hal {

namespace {
    constexpr uint8_t REG_SMPLRT_DIV      = 0x19;
    constexpr uint8_t REG_CONFIG          = 0x1A;
    constexpr uint8_t REG_GYRO_CONFIG     = 0x1B;
    constexpr uint8_t REG_ACCEL_CONFIG    = 0x1C;
    constexpr uint8_t REG_ACCEL_CONFIG_2  = 0x1D;
    constexpr uint8_t REG_ACCEL_XOUT_H    = 0x3B;
    constexpr uint8_t REG_PWR_MGMT_1      = 0x6B;

    constexpr uint8_t DLPF_CFG_41HZ       = 0x03; // 41 Hz gyro BW, 1 kHz internal rate
    constexpr uint8_t ACCEL_DLPF_45HZ     = 0x03; // 44.8 Hz accel BW, 1 kHz internal rate
    constexpr uint8_t SMPLRT_100HZ        = 0x09; // 1000 Hz / (1 + 9) = 100 Hz
    constexpr uint8_t FS_SEL_2000_DPS     = 0x18;
    constexpr uint8_t AFS_SEL_16_G        = 0x18;

    constexpr float ACCEL_SCALE_16G       = 2048.0f;
    constexpr float GYRO_SCALE_2000DPS    = 16.4f;

    // Smoothing & stationary deadband parameters
    constexpr float GYRO_EMA_ALPHA        = 0.25f; // ~5.3 Hz cutoff at 100 Hz
    constexpr float GYRO_DEADBAND_DPS     = 0.25f; // Suppresses ±3 LSB idle quantization noise
}

MPU9265::MPU9265(mcal::I2C& i2c_bus) : i2c_(i2c_bus) {}

bool MPU9265::init() {
    if (!i2c_.init()) return false;

    // Wake up sensor using PLL with X-axis gyro reference (more stable clock than internal RC)
    if (!i2c_.writeByte(REG_PWR_MGMT_1, 0x01)) return false;
    usleep(100000);

    // Enable hardware Digital Low-Pass Filters and 100 Hz internal sample rate
    if (!i2c_.writeByte(REG_CONFIG, DLPF_CFG_41HZ)) return false;
    if (!i2c_.writeByte(REG_ACCEL_CONFIG_2, ACCEL_DLPF_45HZ)) return false;
    if (!i2c_.writeByte(REG_SMPLRT_DIV, SMPLRT_100HZ)) return false;

    // Configure +/-16g accelerometer and +/-2000 deg/s gyroscope for crash detection
    if (!i2c_.writeByte(REG_ACCEL_CONFIG, AFS_SEL_16_G)) return false;
    if (!i2c_.writeByte(REG_GYRO_CONFIG, FS_SEL_2000_DPS)) return false;

    filter_initialized_ = false;
    return true;
}

bool MPU9265::calibrate(int samples) {
    std::cout << "[IMU] Calibrating MPU-9265 from initial stationary samples...\n";

    constexpr int   MAX_ATTEMPTS        = 5;
    constexpr float MAX_GYRO_SPREAD_DPS = 3.0f;

    for (int attempt = 1; attempt <= MAX_ATTEMPTS; ++attempt) {
        gyro_bias_x_        = 0.0f;
        gyro_bias_y_        = 0.0f;
        gyro_bias_z_        = 0.0f;
        accel_scale_corr_   = 1.0f;
        filter_initialized_ = false;

        double sum_gx = 0.0, sum_gy = 0.0, sum_gz = 0.0;
        double sum_acc_norm = 0.0;
        float min_gx =  1e6f, max_gx = -1e6f;
        float min_gy =  1e6f, max_gy = -1e6f;
        float min_gz =  1e6f, max_gz = -1e6f;
        int valid_samples = 0;

        ImuData s{};
        for (int i = 0; i < samples; ++i) {
            if (readData(s)) {
                sum_gx += s.gyro_x_dps;
                sum_gy += s.gyro_y_dps;
                sum_gz += s.gyro_z_dps;

                min_gx = std::min(min_gx, s.gyro_x_dps);
                max_gx = std::max(max_gx, s.gyro_x_dps);
                min_gy = std::min(min_gy, s.gyro_y_dps);
                max_gy = std::max(max_gy, s.gyro_y_dps);
                min_gz = std::min(min_gz, s.gyro_z_dps);
                max_gz = std::max(max_gz, s.gyro_z_dps);

                sum_acc_norm += std::sqrt(
                    s.accel_x_g * s.accel_x_g +
                    s.accel_y_g * s.accel_y_g +
                    s.accel_z_g * s.accel_z_g
                );
                ++valid_samples;
            }
            usleep(5000);
        }

        bool is_still = (max_gx - min_gx < MAX_GYRO_SPREAD_DPS) &&
                        (max_gy - min_gy < MAX_GYRO_SPREAD_DPS) &&
                        (max_gz - min_gz < MAX_GYRO_SPREAD_DPS);

        if (valid_samples >= samples / 2 && (is_still || attempt == MAX_ATTEMPTS)) {
            gyro_bias_x_ = static_cast<float>(sum_gx / valid_samples);
            gyro_bias_y_ = static_cast<float>(sum_gy / valid_samples);
            gyro_bias_z_ = static_cast<float>(sum_gz / valid_samples);

            float avg_norm = static_cast<float>(sum_acc_norm / valid_samples);
            if (avg_norm > 0.5f && avg_norm < 1.5f) {
                accel_scale_corr_ = 1.0f / avg_norm;
            }

            filter_initialized_ = false;
            std::cout << "[IMU] Calibration locked on attempt " << attempt << ".\n";
            return true;
        }

        std::cout << "[IMU] Motion detected during startup; retrying calibration...\n";
    }

    std::cerr << "[IMU] Calibration warning: insufficient valid I2C samples.\n";
    return false;
}

bool MPU9265::readData(ImuData& out_data) {
    uint8_t buf[14];
    if (!i2c_.readBlock(REG_ACCEL_XOUT_H, buf, sizeof(buf))) {
        return false;
    }

    int16_t raw_ax   = static_cast<int16_t>((buf[0] << 8) | buf[1]);
    int16_t raw_ay   = static_cast<int16_t>((buf[2] << 8) | buf[3]);
    int16_t raw_az   = static_cast<int16_t>((buf[4] << 8) | buf[5]);
    int16_t raw_temp = static_cast<int16_t>((buf[6] << 8) | buf[7]);
    int16_t raw_gx   = static_cast<int16_t>((buf[8] << 8) | buf[9]);
    int16_t raw_gy   = static_cast<int16_t>((buf[10] << 8) | buf[11]);
    int16_t raw_gz   = static_cast<int16_t>((buf[12] << 8) | buf[13]);

    float gx = (raw_gx / GYRO_SCALE_2000DPS) - gyro_bias_x_;
    float gy = (raw_gy / GYRO_SCALE_2000DPS) - gyro_bias_y_;
    float gz = (raw_gz / GYRO_SCALE_2000DPS) - gyro_bias_z_;

    if (!filter_initialized_) {
        filt_gx_ = gx;
        filt_gy_ = gy;
        filt_gz_ = gz;
        filter_initialized_ = true;
    } else {
        filt_gx_ += GYRO_EMA_ALPHA * (gx - filt_gx_);
        filt_gy_ += GYRO_EMA_ALPHA * (gy - filt_gy_);
        filt_gz_ += GYRO_EMA_ALPHA * (gz - filt_gz_);
    }

    auto applyDeadband = [](float val) -> float {
        return (std::abs(val) < GYRO_DEADBAND_DPS) ? 0.0f : val;
    };

    out_data.accel_x_g  = (raw_ax / ACCEL_SCALE_16G) * accel_scale_corr_;
    out_data.accel_y_g  = (raw_ay / ACCEL_SCALE_16G) * accel_scale_corr_;
    out_data.accel_z_g  = (raw_az / ACCEL_SCALE_16G) * accel_scale_corr_;
    out_data.temp_c     = (raw_temp / 333.87f) + 21.0f;
    out_data.gyro_x_dps = applyDeadband(filt_gx_);
    out_data.gyro_y_dps = applyDeadband(filt_gy_);
    out_data.gyro_z_dps = applyDeadband(filt_gz_);

    return true;
}

} // namespace hal