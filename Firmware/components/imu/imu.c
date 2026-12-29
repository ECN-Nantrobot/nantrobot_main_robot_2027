#include "imu.h"

#include "bno055.h"
#include "board.h"
#include "driver/i2c_master.h"
#include "esp_check.h"

static const char *TAG = "imu";

// The two wires (SDA, SCL) the sensor is connected to. There is only one IMU,
// so its state lives here instead of behind a handle.
static i2c_master_bus_handle_t s_bus;

esp_err_t imu_init(void)
{
    i2c_master_bus_config_t bus_config = {
        .i2c_port = I2C_NUM_0,
        .sda_io_num = BOARD_I2C_SDA_GPIO,
        .scl_io_num = BOARD_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,                 // usual value, filters short noise spikes
        .flags.enable_internal_pullup = true,   // weak: the sensor board should have its own
    };
    ESP_RETURN_ON_ERROR(i2c_new_master_bus(&bus_config, &s_bus),
                        TAG, "failed to create the I2C bus");

    // TODO: add the BNO055 to the bus and configure it

    return ESP_OK;
}
