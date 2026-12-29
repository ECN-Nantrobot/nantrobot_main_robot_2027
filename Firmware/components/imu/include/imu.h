#pragma once

#include <stdint.h>

#include "esp_err.h"

// One measurement of the IMU, along the x, y and z axes of the sensor.
typedef struct {
    int64_t sample_time_us;             // time of the measurement, since boot
    float angular_velocity_x_radps;
    float angular_velocity_y_radps;
    float angular_velocity_z_radps;
    float linear_acceleration_x_mps2;   // gravity included: about 9.81 upwards at rest
    float linear_acceleration_y_mps2;
    float linear_acceleration_z_mps2;
} imu_data_t;

// Set up the I2C bus and the sensor. Call it once, before imu_read().
esp_err_t imu_init(void);

// Take a new measurement and write it to *ret_data.
esp_err_t imu_read(imu_data_t *ret_data);
