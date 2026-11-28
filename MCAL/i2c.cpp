#include "i2c.hpp"
#include <fcntl.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/i2c-dev.h>
extern "C" {
    #include <i2c/smbus.h>
}
#include <cstdio>

namespace mcal {

I2C::I2C(const char* device_path, uint8_t slave_addr)
    : device_path_(device_path), slave_addr_(slave_addr), fd_(-1) {}

I2C::~I2C() {
    if (fd_ >= 0) {
        close(fd_);
    }
}

bool I2C::init() {
    fd_ = open(device_path_, O_RDWR);
    if (fd_ < 0) {
        perror("MCAL I2C: Failed to open bus");
        return false;
    }
    if (ioctl(fd_, I2C_SLAVE, slave_addr_) < 0) {
        perror("MCAL I2C: Failed to set slave address");
        close(fd_);
        fd_ = -1;
        return false;
    }
    return true;
}

bool I2C::writeByte(uint8_t reg, uint8_t value) {
    if (fd_ < 0) return false;
    return i2c_smbus_write_byte_data(fd_, reg, value) >= 0;
}

int I2C::readByte(uint8_t reg) {
    if (fd_ < 0) return -1;
    return i2c_smbus_read_byte_data(fd_, reg);
}

bool I2C::readBlock(uint8_t start_reg, uint8_t* buffer, size_t length) {
    if (fd_ < 0) return false;
    int bytes_read = i2c_smbus_read_i2c_block_data(fd_, start_reg, length, buffer);
    return bytes_read == static_cast<int>(length);
}

} // namespace mcal
