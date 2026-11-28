#pragma once
#include "../MCAL/uart.hpp"
#include <string>

namespace hal {

struct GpsData {
    bool has_fix = false;
    std::string utc_time;
    double latitude = 0.0;
    double longitude = 0.0;
    double speed_kmh = 0.0;
};

class GpsNeo6m {
public:
    explicit GpsNeo6m(mcal::UART& uart_port);

    bool init();
    bool update(GpsData& current_data);

private:
    mcal::UART& uart_;
    void configureStaticHold();
    double nmeaToDecimal(const std::string& val, const std::string& dir);
    bool parseRmc(const std::string& sentence, GpsData& out_data);
};

} // namespace hal