#include "gps_neo6m.hpp"
#include <vector>
#include <sstream>
#include <cstdlib>
#include <cstdint>
#include <unistd.h>

namespace hal {

namespace {
    // Dispatches raw UBX bytes using whichever write method mcal::UART provides
    template <typename UartT>
    void writeRawUbx(UartT& uart, const uint8_t* data, size_t len) {
        if constexpr (requires { uart.writeBytes(data, len); }) {
            uart.writeBytes(data, len);
        } else if constexpr (requires { uart.write(data, len); }) {
            uart.write(data, len);
        }
    }
}

GpsNeo6m::GpsNeo6m(mcal::UART& uart_port) : uart_(uart_port) {}

bool GpsNeo6m::init() {
    if (!uart_.init()) return false;
    configureStaticHold();
    return true;
}

void GpsNeo6m::configureStaticHold() {
    // UBX-CFG-NAV5: Automotive model (4), Static Hold Threshold = 100 cm/s (3.6 km/h), Max Dist = 5 m
    uint8_t msg[44] = {
        0xB5, 0x62,             // UBX sync header
        0x06, 0x24,             // Class: CFG, ID: NAV5
        0x24, 0x00,             // Payload length: 36 bytes
        0x05, 0x00,             // Mask: bit 0 (dynModel) + bit 2 (staticHold)
        0x04,                   // dynModel: 4 = Automotive
        0x03,                   // fixMode: 3 = Auto 2D/3D
        0x00, 0x00, 0x00, 0x00, // fixedAlt
        0x10, 0x27, 0x00, 0x00, // fixedAltVar
        0x05,                   // minElev (5 deg)
        0x00,                   // drLimit
        0xFA, 0x00,             // pDop (25.0)
        0xFA, 0x00,             // tDop (25.0)
        0x64, 0x00,             // pAcc (100 m)
        0x2C, 0x01,             // tAcc (300 m)
        0x64,                   // staticHoldThresh: 100 cm/s (3.6 km/h)
        0x3C,                   // dgpsTimeOut (60 s)
        0x00,                   // cnoThreshNumSVs
        0x00,                   // cnoThresh
        0x00, 0x00,             // reserved1
        0x05, 0x00,             // staticHoldMaxDist: 5 meters
        0x00,                   // utcStandard
        0x00, 0x00, 0x00, 0x00, 0x00, // reserved2
        0x00, 0x00              // CK_A, CK_B placeholders
    };

    // Compute Fletcher-8 checksum over bytes [2..41]
    uint8_t ck_a = 0, ck_b = 0;
    for (size_t i = 2; i < 42; ++i) {
        ck_a += msg[i];
        ck_b += ck_a;
    }
    msg[42] = ck_a;
    msg[43] = ck_b;

    writeRawUbx(uart_, msg, sizeof(msg));
    usleep(50000);
}

double GpsNeo6m::nmeaToDecimal(const std::string& val, const std::string& dir) {
    if (val.empty() || dir.empty()) return 0.0;
    double raw = std::atof(val.c_str());
    int degrees = static_cast<int>(raw / 100.0);
    double minutes = raw - (degrees * 100.0);
    double decimal = degrees + (minutes / 60.0);
    if (dir == "S" || dir == "W") {
        decimal = -decimal;
    }
    return decimal;
}

bool GpsNeo6m::parseRmc(const std::string& sentence, GpsData& out_data) {
    std::string clean = sentence;
    size_t star = clean.find('*');
    if (star != std::string::npos) {
        clean = clean.substr(0, star);
    }

    std::vector<std::string> fields;
    std::stringstream ss(clean);
    std::string item;
    while (std::getline(ss, item, ',')) {
        fields.push_back(item);
    }

    if (fields.size() < 8) return false;

    out_data.utc_time = fields[1];
    if (fields[2] == "A") {
        out_data.has_fix   = true;
        out_data.latitude  = nmeaToDecimal(fields[3], fields[4]);
        out_data.longitude = nmeaToDecimal(fields[5], fields[6]);
        double speed       = std::atof(fields[7].c_str()) * 1.852;
        out_data.speed_kmh = (speed < 1.5) ? 0.0 : speed;
    } else {
        out_data.has_fix   = false;
        out_data.speed_kmh = 0.0;
    }
    return true;
}

bool GpsNeo6m::update(GpsData& current_data) {
    std::string line;
    bool updated = false;
    while (uart_.readLine(line)) {
        if (line.find("$GPRMC") == 0 || line.find("$GNRMC") == 0) {
            if (parseRmc(line, current_data)) {
                updated = true;
            }
        }
    }
    return updated;
}

} // namespace hal