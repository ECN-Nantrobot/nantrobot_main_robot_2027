#include "esp_log.h"
#include "esp_err.h"

#include "board.h"
#include "motor.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "main";

void app_main(void)
{
    ESP_LOGI(TAG, "nantrobot firmware starting (status LED on GPIO %d)", BOARD_STATUS_LED_GPIO);
    
    motor_config_t right_cfg = {
    .step_gpio = BOARD_MOTOR_RIGHT_GPIO,
    .dir_gpio = BOARD_MOTOR_RIGHT_DIR,
    .microstep = MOTOR_MICROSTEP_SIXTEENTH,
    .steps_per_rev = MOTOR_DEFAULT_STEPS_PER_REV,
    .invert_direction = false
    };

    motor_handle_t right_motor = NULL;
    int32_t position;

    ESP_ERROR_CHECK (motor_new (&right_cfg , &right_motor));
    ESP_LOGI(TAG, "right motor created, handle %p", (void *)right_motor);

    while (1)
    {
        ESP_ERROR_CHECK(motor_get_position(right_motor, &position));
        ESP_LOGI(TAG, "motor is at position: %d", (int)position);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
    
    

    // Init order (add each module here as it is written):
    // 1. nvs_flash / params
    // 2. motor, encoder
    // 3. drive_control
    // 4. imu, battery
    // 5. comms
    // Then start the FreeRTOS tasks (see the task table in README.md).
}

