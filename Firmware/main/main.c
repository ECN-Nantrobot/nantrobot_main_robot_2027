#include "esp_log.h"
#include "esp_err.h"

#include "board.h"
#include "motor.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_LOGI(TAG, "nantrobot firmware starting (status LED on GPIO %d)", BOARD_STATUS_LED_GPIO);

    motor_config_t right_cfg = {
        .step_gpio = BOARD_MOTOR_RIGHT_GPIO,
        .dir_gpio = BOARD_MOTOR_RIGHT_DIR,
        .microstep = MOTOR_MICROSTEP_SIXTEENTH,
        .steps_per_rev = MOTOR_DEFAULT_STEPS_PER_REV,
        .invert_direction = false,
    };

    // The left motor is mounted mirrored,
    motor_config_t left_cfg = {
        .step_gpio = BOARD_MOTOR_LEFT_GPIO,
        .dir_gpio = BOARD_MOTOR_LEFT_DIR,
        .microstep = MOTOR_MICROSTEP_SIXTEENTH,
        .steps_per_rev = MOTOR_DEFAULT_STEPS_PER_REV,
        .invert_direction = true,
    };

    motor_handle_t right_motor = NULL;
    motor_handle_t left_motor = NULL;

    ESP_ERROR_CHECK(motor_new(&right_cfg, &right_motor));
    ESP_ERROR_CHECK(motor_new(&left_cfg, &left_motor));
    ESP_LOGI(TAG, "both motors created");

    // 1. nvs_flash / params
    // 3. drive_control
    // 4. imu, battery
    // 5. comms
    // Then start the FreeRTOS tasks (see the task table in README.md).
}
