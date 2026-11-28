#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
extern "C" {
    #include <i2c/smbus.h>
}
#include <iostream>
#include <iomanip>
#include <cstdint>

int main() {
    int file = open("/dev/i2c-1", O_RDWR);
    if (file < 0) {
        perror("Failed to open I2C bus");
        return 1;
    }

    int addr = 0x68;
    if (ioctl(file, I2C_SLAVE, addr) < 0) {
        perror("Failed to connect to MPU-92.65");
        close(file);
        return 1;
    }

    // 1. Wake up the MPU-92.65 (write 0x00 to PWR_MGMT_1 register 0x6B)
    if (i2c_smbus_write_byte_data(file, 0x6B, 0x00) < 0) {
        perror("Failed to wake sensor");
        close(file);
        return 1;
    }
    usleep(100000); // Wait 100ms for sensors to stabilize

    // Optional: Check WHO_AM_I register (0x75) -> typically 0x71 (MPU-9250) or 0x73 (MPU-9255)
    __s32 who_am_i = i2c_smbus_read_byte_data(file, 0x75);
    std::cout << "WHO_AM_I: 0x" << std::hex << who_am_i << std::dec << "\n\n";

    std::cout << std::fixed << std::setprecision(2);

    // 2. Continuously read 14 bytes starting at ACCEL_XOUT_H (0x3B)
    uint8_t buf[14];
    while (true) {
        if (i2c_smbus_read_i2c_block_data(file, 0x3B, 14, buf) != 14) {
            perror("Failed to read sensor data");
            break;
        }

        // Combine high and low bytes into signed 16-bit integers
        int16_t raw_ax = (buf[0] << 8) | buf[1];
        int16_t raw_ay = (buf[2] << 8) | buf[3];
        int16_t raw_az = (buf[4] << 8) | buf[5];
        int16_t raw_temp = (buf[6] << 8) | buf[7];
        int16_t raw_gx = (buf[8] << 8) | buf[9];
        int16_t raw_gy = (buf[10] << 8) | buf[11];
        int16_t raw_gz = (buf[12] << 8) | buf[13];

        // Convert to physical units (default +/-2g -> 16384 LSB/g, +/-250 deg/s -> 131 LSB/(deg/s))
        float ax = raw_ax / 16384.0f;
        float ay = raw_ay / 16384.0f;
        float az = raw_az / 16384.0f;

        float temp_c = (raw_temp / 333.87f) + 21.0f;

        float gx = raw_gx / 131.0f;
        float gy = raw_gy / 131.0f;
        float gz = raw_gz / 131.0f;

        std::cout << "Accel (g): X=" << ax << " Y=" << ay << " Z=" << az
                  << " | Gyro (dps): X=" << gx << " Y=" << gy << " Z=" << gz
                  << " | Temp: " << temp_c << " C\n";

        usleep(1000000); // Read at ~10 Hz (every 100ms)
    }

    close(file);
    return 0;
}

