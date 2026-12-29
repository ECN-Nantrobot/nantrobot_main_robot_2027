#pragma once

#include "motor.h"

// The two drive motors, shared by all the test files: each is created the first
// time a test asks for it. Defined in test_motor.c.
motor_handle_t get_right_motor(void);
motor_handle_t get_left_motor(void);
