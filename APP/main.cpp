#include "../MCAL/i2c.hpp"
#include "../MCAL/uart.hpp"
#include "../HAL/mpu9265.hpp"
#include "../HAL/gps_neo6m.hpp"
#include "../Services/thingsboard.hpp"
#include "accident_detector.hpp"

#include <iostream>
#include <iomanip>
#include <unistd.h>
#include <format>
#include <thread>
#include <mutex>
#include <atomic>
#include <cmath>

namespace {
    // GoldenHour ThingsBoard Cloud (Europe) configuration
    constexpr const char* TB_SERVER_URL = "http://192.168.42.1:8080"; // "http://eu.thingsboard.cloud";
    constexpr const char* TB_ACCESS_TOKEN = "ipm7bekkr4o2dz018vh8" ;  // "PUYApqcLq7BfmeBI6NCF";

    // Stream live telemetry to ThingsBoard every 1.0 second (10 * 100ms)
    constexpr int TELEMETRY_INTERVAL_TICKS = 10;

    // Console stream rate: 10 = 10 Hz (every 100ms), 1 = full 100 Hz stream
    constexpr int CONSOLE_PRINT_DIVIDER = 10;

    // Zero-Velocity Update (ZUPT) thresholds for stationary GPS speed clamping
    constexpr float  ZUPT_DYN_G_THRESH    = 0.03f;
    constexpr float  ZUPT_GYRO_SUM_THRESH = 2.0f;
    constexpr int    ZUPT_HOLD_TICKS      = 100;  // 1.0 second at 100 Hz
    constexpr double ZUPT_MAX_DRIFT_KMH   = 8.0;
}

int main() {
    // 1. Initialize MCAL peripherals
    mcal::I2C i2c_bus("/dev/i2c-1", 0x68);
    mcal::UART gps_uart("/dev/serial0", B9600);

    // 2. Initialize HAL sensor drivers
    hal::MPU9265 mpu(i2c_bus);
    hal::GpsNeo6m gps(gps_uart);

    if (!mpu.init()) {
        std::cerr << "Fatal: Failed to initialize MPU-92.65\n";
        return 1;
    }

    // Dynamic per-run calibration using initial stationary samples
    mpu.calibrate(200);

    if (!gps.init()) {
        std::cerr << "Warning: Failed to initialize GPS UART (continuing with IMU only)\n";
    }

    // 3. Initialize Services layer
    services::ThingsBoardClient tb(TB_SERVER_URL, TB_ACCESS_TOKEN);
    if (!tb.init()) {
        std::cerr << "Warning: Failed to initialize ThingsBoard HTTP client\n";
    }

    // Shared thread-safe state between 100Hz IMU loop and ThingsBoard worker
    std::mutex data_mutex;
    hal::ImuData shared_imu{};
    hal::GpsData shared_gps{};
    std::atomic<bool> crash_alert_pending{false};
    std::atomic<bool> running{true};

    // Background thread for continuous ThingsBoard HTTP streaming (1 Hz)
    std::thread cloud_worker([&]() {
        int ticks = 0;
        while (running) {
            if (crash_alert_pending.exchange(false)) {
                hal::ImuData imu_copy;
                hal::GpsData gps_copy;
                {
                    std::lock_guard<std::mutex> lock(data_mutex);
                    imu_copy = shared_imu;
                    gps_copy = shared_gps;
                }
                if (tb.sendAccidentAlert(imu_copy, gps_copy)) {
                    std::cout << "[CLOUD] Crash telemetry sent to GoldenHour dashboard.\n";
                }
            } else if (++ticks >= TELEMETRY_INTERVAL_TICKS) {
                ticks = 0;
                hal::ImuData imu_copy;
                hal::GpsData gps_copy;
                {
                    std::lock_guard<std::mutex> lock(data_mutex);
                    imu_copy = shared_imu;
                    gps_copy = shared_gps;
                }
                tb.sendTelemetry(imu_copy, gps_copy);
            }
            usleep(100000); // 100 ms
        }
    });

    // 4. Initialize APP logic
    app::AccidentDetector detector(4.5f, 50.0f);
    hal::ImuData imu{};
    hal::GpsData latest_gps{};

    std::cout << "GoldenHour Live Telemetry & Accident Detection Streaming...\n";

    int print_divider = 0;
    int stationary_ticks = 0;

    while (true) {
        // Non-blocking GPS update
        gps.update(latest_gps);

        // Read IMU at 100 Hz
        if (mpu.readData(imu)) {
            app::VehicleState status = detector.processSample(imu);
            const auto& m = detector.getMetrics();

            // Zero-Velocity Update (ZUPT): suppress GPS multipath speed drift when IMU is stationary
            float gyro_sum = std::abs(imu.gyro_x_dps) + std::abs(imu.gyro_y_dps) + std::abs(imu.gyro_z_dps);
            if (m.dynamic_g < ZUPT_DYN_G_THRESH && gyro_sum < ZUPT_GYRO_SUM_THRESH) {
                if (stationary_ticks < 200) ++stationary_ticks;
            } else {
                stationary_ticks = 0;
            }

            hal::GpsData filtered_gps = latest_gps;
            if (stationary_ticks >= ZUPT_HOLD_TICKS && filtered_gps.speed_kmh < ZUPT_MAX_DRIFT_KMH) {
                filtered_gps.speed_kmh = 0.0;
            }

            {
                std::lock_guard<std::mutex> lock(data_mutex);
                shared_imu = imu;
                shared_gps = filtered_gps;
            }

            if (status == app::VehicleState::ACCIDENT_CONFIRMED) {
                std::cout << "\n[ALERT] CRASH CONFIRMED! ";
                if (filtered_gps.has_fix) {
                    std::cout << std::format("Location: https://google.com/maps?q={:.6f},{:.6f}\n",
                         filtered_gps.latitude, filtered_gps.longitude);
                } else {
                    std::cout << "GPS Fix unavailable.\n";
                }

                // Trigger immediate ThingsBoard crash upload
                crash_alert_pending = true;

                // Future hook: sim800l.sendSms(...)
                detector.reset();
            }

            // Continuous console stream (default 10 Hz; set CONSOLE_PRINT_DIVIDER = 1 for full 100 Hz)
            if (++print_divider >= CONSOLE_PRINT_DIVIDER) {
                print_divider = 0;
                std::cout << std::format(
                    "Accel: [{:.2f}, {:.2f}, {:.2f}] | Gyro: [{:.1f}, {:.1f}, {:.1f}] | DynG: {:.2f}g | Tilt: {:.1f} deg | GPS: {}\n",
                    imu.accel_x_g, imu.accel_y_g, imu.accel_z_g,
                    imu.gyro_x_dps, imu.gyro_y_dps, imu.gyro_z_dps,
                    m.dynamic_g, m.tilt_deg,
                    filtered_gps.has_fix
                        ? std::format("FIX [{:.6f}, {:.6f}, {:.1f} km/h]", filtered_gps.latitude, filtered_gps.longitude, filtered_gps.speed_kmh)
                        : "NO FIX");
            }
        }

        usleep(10000); // 10 ms -> 100 Hz
    }

    running = false;
    cloud_worker.join();
    return 0;
}