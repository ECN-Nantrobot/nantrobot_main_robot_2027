#include "esp_log.h"
#include "esp_err.h"

#include "board.h"
#include "drive_control.h"
#include "motor.h"

// TODO: measure on the robot. These two values are placeholders: every speed
// and distance is wrong until they are replaced.
#define WHEEL_RADIUS_M 0.035f
#define TRACK_WIDTH_M 0.200f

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

    // The Pi already smooths its commands. The acceleration limits are set a
    // little above its own (2.0 m/s2 and 7.0 rad/s2), so that the ramp here
    // only acts on sudden changes such as a lost link.
    drive_control_config_t drive_cfg = {
        .left_motor = left_motor,
        .right_motor = right_motor,
        .steps_per_wheel_rev = MOTOR_DEFAULT_STEPS_PER_REV * MOTOR_MICROSTEP_SIXTEENTH,
        .wheel_radius_m = WHEEL_RADIUS_M,
        .track_width_m = TRACK_WIDTH_M,
        .max_speed_mps = 1.0f,
        .max_yaw_rate_radps = 3.0f,
        .max_accel_mps2 = 2.5f,
        .max_yaw_accel_radps2 = 8.0f,
        .command_timeout_ms = 100,      // 5 missed commands at 50 Hz
    };
    ESP_ERROR_CHECK(drive_control_init(&drive_cfg));
    ESP_ERROR_CHECK(drive_control_start());

    // 1. nvs_flash / params
    // 4. imu, battery
    // 5. comms: calls drive_control_set_command() and drive_control_get_feedback()
    // The FreeRTOS tasks are listed in the task table in README.md.
}
