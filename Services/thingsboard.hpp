#pragma once
#include "../HAL/mpu9265.hpp"
#include "../HAL/gps_neo6m.hpp"
#include <string>

namespace services {

class ThingsBoardClient {
public:
    ThingsBoardClient(std::string server_url, std::string device_token);
    ~ThingsBoardClient();

    bool init();

    // Send periodic driving telemetry (GPS + IMU)
    bool sendTelemetry(const hal::ImuData& imu, const hal::GpsData& gps);

    // Send immediate high-priority accident alert
    bool sendAccidentAlert(const hal::ImuData& imu, const hal::GpsData& gps);

private:
    std::string endpoint_url_;
    bool postJson(const std::string& json_payload);
};

} // namespace services
