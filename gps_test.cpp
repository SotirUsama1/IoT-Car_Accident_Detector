#include <fcntl.h>
#include <unistd.h>
#include <termios.h>
#include <cstring>
#include <cstdlib>
#include <iostream>
#include <string>
#include <sstream>
#include <vector>

static int configure_serial(const char* device, speed_t baud) {
    int fd = open(device, O_RDWR | O_NOCTTY);
    if (fd < 0) {
        perror("Failed to open serial device");
        return -1;
    }

    termios tty{};
    if (tcgetattr(fd, &tty) != 0) {
        perror("tcgetattr failed");
        close(fd);
        return -1;
    }

    cfsetispeed(&tty, baud);
    cfsetospeed(&tty, baud);

    // 8N1, no hardware flow control, raw mode
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cflag |= (CLOCAL | CREAD);

    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    tty.c_iflag &= ~(IXON | IXOFF | IXANY | ICRNL | INLCR);
    tty.c_oflag &= ~OPOST;

    tty.c_cc[VMIN] = 1;
    tty.c_cc[VTIME] = 10; // 1.0s read timeout

    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        perror("tcsetattr failed");
        close(fd);
        return -1;
    }

    return fd;
}

// Convert NMEA ddmm.mmmm coordinate format to decimal degrees
static double nmea_to_decimal(const std::string& val, const std::string& dir) {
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

static void parse_rmc(const std::string& sentence) {
    // Strip trailing checksum (*XX) if present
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

    // Standard RMC fields:
    // [1]=UTC time, [2]=Status (A=active fix, V=void), [3]=Lat, [4]=N/S, [5]=Lon, [6]=E/W, [7]=Speed (knots)
    if (fields.size() >= 8) {
        if (fields[2] == "A") {
            double lat = nmea_to_decimal(fields[3], fields[4]);
            double lon = nmea_to_decimal(fields[5], fields[6]);
            double speed_knots = std::atof(fields[7].c_str());
            double speed_kmh = speed_knots * 1.852;

            std::cout << "[FIX] UTC: " << fields[1]
                      << " | Lat: " << lat
                      << " | Lon: " << lon
                      << " | Speed: " << speed_kmh << " km/h\n";
        } else {
            std::cout << "[NO FIX] Waiting for satellite lock (move near window or outdoors)...\n";
        }
    }
}

int main() {
    const char* port = "/dev/serial0"; // Change to "/dev/ttyAMA0" on Raspberry Pi 5 if needed
    int fd = configure_serial(port, B9600);
    if (fd < 0) {
        return 1;
    }

    std::cout << "Reading NEO-6M on " << port << " at 9600 baud (Ctrl+C to exit)...\n";

    std::string line;
    char ch;
    while (true) {
        ssize_t n = read(fd, &ch, 1);
        if (n < 0) {
            if (errno == EINTR) continue;
            perror("Serial read error");
            break;
        }
        if (n == 0) {
            continue;
        }

        if (ch == '\n') {
            if (!line.empty() && line.back() == '\r') {
                line.pop_back();
            }
            if (!line.empty()) {
                // Print parsed RMC summary and raw NMEA line
                if (line.find("$GPRMC") == 0 || line.find("$GNRMC") == 0) {
                    parse_rmc(line);
                }
            }
            line.clear();
        } else {
            line.push_back(ch);
        }
    }

    close(fd);
    return 0;
}
