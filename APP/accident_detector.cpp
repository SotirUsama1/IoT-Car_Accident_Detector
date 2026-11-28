#include "accident_detector.hpp"
#include <cmath>

namespace app {

AccidentDetector::AccidentDetector(float impact_g_threshold, float rollover_deg_threshold)
    : impact_g_threshold_(impact_g_threshold),
      rollover_deg_threshold_(rollover_deg_threshold),
      state_(VehicleState::NORMAL),
      high_g_counter_(0),
      verify_ticks_(0) {}

void AccidentDetector::reset() {
    state_ = VehicleState::NORMAL;
    high_g_counter_ = 0;
    verify_ticks_ = 0;
}

VehicleState AccidentDetector::processSample(const hal::ImuData& imu) {
    metrics_.total_g = std::sqrt(
        imu.accel_x_g * imu.accel_x_g +
        imu.accel_y_g * imu.accel_y_g +
        imu.accel_z_g * imu.accel_z_g
    );
    metrics_.dynamic_g = std::fabs(metrics_.total_g - 1.0f);

    metrics_.gyro_mag = std::sqrt(
        imu.gyro_x_dps * imu.gyro_x_dps +
        imu.gyro_y_dps * imu.gyro_y_dps +
        imu.gyro_z_dps * imu.gyro_z_dps
    );

    if (metrics_.total_g > 0.01f) {
        metrics_.tilt_deg = std::acos(std::fmin(1.0f, std::fabs(imu.accel_z_g) / metrics_.total_g)) * (180.0f / M_PI);
    } else {
        metrics_.tilt_deg = 0.0f;
    }

    if (state_ == VehicleState::NORMAL) {
        if (metrics_.dynamic_g > impact_g_threshold_) {
            high_g_counter_++;
        } else {
            high_g_counter_ = 0;
        }

        // Trigger Stage 1 if high-g lasts >= 30ms (3 samples at 100Hz) OR severe rollover + spin
        if (high_g_counter_ >= 3 || (metrics_.tilt_deg > rollover_deg_threshold_ && metrics_.gyro_mag > 120.0f)) {
            state_ = VehicleState::IMPACT_VERIFYING;
            verify_ticks_ = 0;
        }
    } else if (state_ == VehicleState::IMPACT_VERIFYING) {
        verify_ticks_++;
        // Monitor for 2 seconds (200 ticks at 100Hz) post-impact
        if (verify_ticks_ >= 200) {
            if (metrics_.dynamic_g < 0.20f || metrics_.tilt_deg > rollover_deg_threshold_) {
                state_ = VehicleState::ACCIDENT_CONFIRMED;
            } else {
                // Vehicle kept driving normally (e.g., severe pothole)
                reset();
            }
        }
    }

    return state_;
}

} // namespace app
