#pragma once
#include "../MCAL/i2c.hpp"

namespace hal {

struct ImuData {
    float accel_x_g;
    float accel_y_g;
    float accel_z_g;
    float gyro_x_dps;
    float gyro_y_dps;
    float gyro_z_dps;
    float temp_c;
};

class MPU9265 {
public:
    explicit MPU9265(mcal::I2C& i2c_bus);

    bool init();
    bool calibrate(int samples = 200);
    bool readData(ImuData& out_data);

private:
    mcal::I2C& i2c_;
    float gyro_bias_x_      = 0.0f;
    float gyro_bias_y_      = 0.0f;
    float gyro_bias_z_      = 0.0f;
    float accel_scale_corr_ = 1.0f;

    // Low-pass filter state
    bool  filter_initialized_ = false;
    float filt_gx_            = 0.0f;
    float filt_gy_            = 0.0f;
    float filt_gz_            = 0.0f;
};

} // namespace hal