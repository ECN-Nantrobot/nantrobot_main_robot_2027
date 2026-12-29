#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"
#include "motor.h"

// Drives the two wheels from one robot command (forward speed + yaw rate).
// A 100 Hz task ramps the speeds, converts them to step rates, measures the
// wheels, and brings the robot to a stop when commands stop arriving.
//
// There is one drive base, so there is no handle: the state lives in
// drive_control.c. Once started, only the task may talk to the two motors.

// Filled in by the caller, read once by drive_control_init().
typedef struct {
    motor_handle_t left_motor;
    motor_handle_t right_motor;
    uint32_t steps_per_wheel_rev;   // full steps per rev x microstepping
    float wheel_radius_m;
    float track_width_m;            // distance between the two wheel contact points
    float max_speed_mps;            // commands above the limits are clamped
    float max_yaw_rate_radps;
    float max_accel_mps2;           // used to speed up and to slow down
    float max_yaw_accel_radps2;
    uint32_t command_timeout_ms;    // no command for this long: ramp down to 0
} drive_control_config_t;

typedef struct {
    uint32_t sequence;              // echoed in the feedback
    float forward_speed_mps;        // positive forward
    float yaw_rate_radps;           // positive counterclockwise, seen from above
    bool enable;                    // false: ramp down to 0 and stay there
} drive_command_t;

typedef struct {
    int64_t sample_time_us;         // time of the measurement, since boot
    float left_wheel_position_rad;  // since the motor was created
    float right_wheel_position_rad;
    float left_wheel_speed_radps;
    float right_wheel_speed_radps;
    uint32_t last_applied_sequence; // 0 until the first command
    bool enabled;                   // the robot is following the commands
    bool command_timeout;           // stopped because commands stopped arriving
} drive_feedback_t;

// Check the configuration and get ready. The motors are stopped.
esp_err_t drive_control_init(const drive_control_config_t *config);

// Start the control task.
esp_err_t drive_control_start(void);

// Stop the task and the motors (at once, without a ramp) and free everything
// except the motors, which still belong to the caller. Used by the tests. Must
// not be called while another task is using this module.
esp_err_t drive_control_deinit(void);

// Give a new command. It replaces the previous one and never blocks.
esp_err_t drive_control_set_command(const drive_command_t *command);

// Read the latest measurement. Returns ESP_ERR_NOT_FOUND before the first one.
esp_err_t drive_control_get_feedback(drive_feedback_t *ret_feedback);
