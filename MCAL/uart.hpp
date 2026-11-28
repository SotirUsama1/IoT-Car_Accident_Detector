#pragma once
#include <string>
#include <termios.h>

namespace mcal {

class UART {
public:
    UART(const char* device_path, speed_t baud_rate = B9600);
    ~UART();

    bool init();
    bool readLine(std::string& out_line);
    bool writeString(const std::string& data);

private:
    const char* device_path_;
    speed_t baud_rate_;
    int fd_;
    std::string rx_buffer_;
};

} // namespace mcal
