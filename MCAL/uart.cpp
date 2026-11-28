#include "uart.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <cstdio>

namespace mcal {

UART::UART(const char* device_path, speed_t baud_rate)
    : device_path_(device_path), baud_rate_(baud_rate), fd_(-1) {}

UART::~UART() {
    if (fd_ >= 0) {
        close(fd_);
    }
}

bool UART::init() {
    fd_ = open(device_path_, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd_ < 0) {
        perror("MCAL UART: Failed to open serial port");
        return false;
    }

    termios tty{};
    if (tcgetattr(fd_, &tty) != 0) {
        perror("MCAL UART: tcgetattr failed");
        close(fd_);
        fd_ = -1;
        return false;
    }

    cfsetispeed(&tty, baud_rate_);
    cfsetospeed(&tty, baud_rate_);

    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag |= (CLOCAL | CREAD);

    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR);
    tty.c_oflag &= ~OPOST;

    if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
        perror("MCAL UART: tcsetattr failed");
        close(fd_);
        fd_ = -1;
        return false;
    }

    return true;
}

bool UART::readLine(std::string& out_line) {
    if (fd_ < 0) return false;

    char buf[128];
    ssize_t n = read(fd_, buf, sizeof(buf));
    if (n > 0) {
        rx_buffer_.append(buf, n);
    }

    size_t pos = rx_buffer_.find('\n');
    if (pos != std::string::npos) {
        out_line = rx_buffer_.substr(0, pos);
        if (!out_line.empty() && out_line.back() == '\r') {
            out_line.pop_back();
        }
        rx_buffer_.erase(0, pos + 1);
        return !out_line.empty();
    }

    return false;
}

bool UART::writeString(const std::string& data) {
    if (fd_ < 0) return false;
    ssize_t written = write(fd_, data.c_str(), data.size());
    return written == static_cast<ssize_t>(data.size());
}

} // namespace mcal
