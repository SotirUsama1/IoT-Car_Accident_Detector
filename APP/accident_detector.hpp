#pragma once
#include "../HAL/mpu9265.hpp"

namespace app {

enum class VehicleState {
    NORMAL,
    IMPACT_VERIFYING,
    ACCIDENT_CONFIRMED
};

struct ImpactMetrics {
    float total_g = 0.0f;
    float dynamic_g = 0.0f;
    float gyro_mag = 0.0f;
    float tilt_deg = 0.0f;
};

class AccidentDetector {
public:
    AccidentDetector(float impact_g_threshold = 4.5f, float rollover_deg_threshold = 50.0f);

    VehicleState processSample(const hal::ImuData& imu);
    void reset();

    const ImpactMetrics& getMetrics() const { return metrics_; }

private:
    float impact_g_threshold_;
    float rollover_deg_threshold_;
    VehicleState state_;
    int high_g_counter_;
    int verify_ticks_;
    ImpactMetrics metrics_;
};

} // namespace app
