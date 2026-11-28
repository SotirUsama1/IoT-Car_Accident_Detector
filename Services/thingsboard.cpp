#include "thingsboard.hpp"
#include <curl/curl.h>
#include <cstdio>
#include <iostream>

namespace services {

namespace {
    // Format raw NMEA UTC time "123045.00" -> "12:30:45"
    std::string formatUtcTime(const std::string& raw_utc) {
        if (raw_utc.size() >= 6) {
            return raw_utc.substr(0, 2) + ":" + raw_utc.substr(2, 2) + ":" + raw_utc.substr(4, 2);
        }
        return "00:00:00";
    }
}

ThingsBoardClient::ThingsBoardClient(std::string server_url, std::string device_token) {
    if (!server_url.empty() && server_url.back() == '/') {
        server_url.pop_back();
    }
    endpoint_url_ = server_url + "/api/v1/" + device_token + "/telemetry";
}

ThingsBoardClient::~ThingsBoardClient() {
    curl_global_cleanup();
}

bool ThingsBoardClient::init() {
    return curl_global_init(CURL_GLOBAL_DEFAULT) == CURLE_OK;
}

bool ThingsBoardClient::postJson(const std::string& json_payload) {
    CURL* curl = curl_easy_init();
    if (!curl) return false;

    struct curl_slist* headers = curl_slist_append(nullptr, "Content-Type: application/json");

    curl_easy_setopt(curl, CURLOPT_URL, endpoint_url_.c_str());
    curl_easy_setopt(curl, CURLOPT_HTTPHEADER, headers);
    curl_easy_setopt(curl, CURLOPT_POSTFIELDS, json_payload.c_str());
    curl_easy_setopt(curl, CURLOPT_TIMEOUT, 5L); // 5s max timeout per GoldenHour guide

    CURLcode res = curl_easy_perform(curl);
    long status = 0;
    curl_easy_getinfo(curl, CURLINFO_RESPONSE_CODE, &status);

    curl_slist_free_all(headers);
    curl_easy_cleanup(curl);

    if (res != CURLE_OK || status != 200) {
        std::cerr << "ThingsBoard POST failed (CURL: " << curl_easy_strerror(res)
                  << ", HTTP: " << status << ")\n";
        return false;
    }
    return true;
}

bool ThingsBoardClient::sendTelemetry(const hal::ImuData& imu, const hal::GpsData& gps) {
    char json[512];
    if (gps.has_fix) {
        std::string gps_time = formatUtcTime(gps.utc_time);
        std::snprintf(json, sizeof(json),
            "{\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
            "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
            "\"temp\":%.1f,\"gps_time\":\"%s\","
            "\"latitude\":%.6f,\"longitude\":%.6f,\"speed\":%.1f}",
            imu.accel_x_g, imu.accel_y_g, imu.accel_z_g,
            imu.gyro_x_dps, imu.gyro_y_dps, imu.gyro_z_dps,
            imu.temp_c, gps_time.c_str(),
            gps.latitude, gps.longitude, gps.speed_kmh);
    } else {
        // Send only the 7 MPU keys when GPS has no fix (avoids plotting 0,0 in the ocean)
        std::snprintf(json, sizeof(json),
            "{\"ax\":%.3f,\"ay\":%.3f,\"az\":%.3f,"
            "\"gx\":%.2f,\"gy\":%.2f,\"gz\":%.2f,"
            "\"temp\":%.1f}",
            imu.accel_x_g, imu.accel_y_g, imu.accel_z_g,
            imu.gyro_x_dps, imu.gyro_y_dps, imu.gyro_z_dps,
            imu.temp_c);
    }

    return postJson(json);
}

bool ThingsBoardClient::sendAccidentAlert(const hal::ImuData& imu, const hal::GpsData& gps) {
    // Immediately pushes peak impact telemetry to update all dashboard widgets
    return sendTelemetry(imu, gps);
}

} // namespace services
