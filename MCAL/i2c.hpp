#pragma once
#include <cstdint>
#include <cstddef>

namespace mcal {

class I2C {
public:
    I2C(const char* device_path, uint8_t slave_addr);
    ~I2C();

    bool init();
    bool writeByte(uint8_t reg, uint8_t value);
    int readByte(uint8_t reg);
    bool readBlock(uint8_t start_reg, uint8_t* buffer, size_t length);

private:
    const char* device_path_;
    uint8_t slave_addr_;
    int fd_;
};

} // namespace mcal
