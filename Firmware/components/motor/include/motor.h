#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/gpio.h"
#include "esp_err.h"

// Typical full steps per revolution of a 1.8 degree stepper.
#define MOTOR_DEFAULT_STEPS_PER_REV 200


typedef enum {
    MOTOR_MICROSTEP_FULL      = 1,
    MOTOR_MICROSTEP_HALF      = 2,
    MOTOR_MICROSTEP_QUARTER   = 4,
    MOTOR_MICROSTEP_EIGHTH    = 8,
    MOTOR_MICROSTEP_SIXTEENTH = 16,
} motor_microstep_t;

// Filled in by the caller, read once by motor_new().

typedef struct {
    gpio_num_t step_gpio;
    gpio_num_t dir_gpio;
    uint16_t steps_per_rev;          
    motor_microstep_t microstep;
    bool invert_direction;           // true for the mirrored motor
} motor_config_t;


typedef struct motor_t *motor_handle_t;

// Create one motor. Returns ESP_OK and writes the new handle to *ret_motor.
// The motor stands still until motor_set_speed() is called.

esp_err_t motor_new(const motor_config_t *config, motor_handle_t *ret_motor);

// Stop the motor and free everything it uses. The handle is invalid afterwards.

esp_err_t motor_del(motor_handle_t motor);

// Set the speed in microsteps per second. The sign gives the direction:
// positive is forward, on the mirrored motor too. 0 stops the motor.
// The change is immediate... any acceleration ramp is up to the caller.

esp_err_t motor_set_speed(motor_handle_t motor, int32_t steps_per_s);

// Read the position in microsteps, counted since the motor was created.
esp_err_t motor_get_position(motor_handle_t motor, int32_t *ret_position);
