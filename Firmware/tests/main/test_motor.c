// Motor component tests.
//
// No wiring needed: the PCNT inside the motor counts the pulses on the STEP pin,
//
// The right and left motors are created once and reused. They take 2 of the
// 3 MCPWM timers of the group: tests that need a fresh motor use the third one
// and must delete that motor before they end.

#include "unity.h"
#include "motor.h"
#include "test_motors.h"
#include "board.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Allowed error on a measured step count: 2 % of the expected value,
// plus a few steps for the FreeRTOS tick granularity.
#define STEP_TOLERANCE(expected) ((expected) / 50 + 20)

static motor_config_t right_config(void)
{
    motor_config_t cfg = {
        .step_gpio = BOARD_MOTOR_RIGHT_GPIO,
        .dir_gpio = BOARD_MOTOR_RIGHT_DIR,
        .steps_per_rev = MOTOR_DEFAULT_STEPS_PER_REV,
        .microstep = MOTOR_MICROSTEP_SIXTEENTH,
        .invert_direction = false,
    };
    return cfg;
}

static motor_config_t left_config(void)
{
    motor_config_t cfg = {
        .step_gpio = BOARD_MOTOR_LEFT_GPIO,
        .dir_gpio = BOARD_MOTOR_LEFT_DIR,
        .steps_per_rev = MOTOR_DEFAULT_STEPS_PER_REV,
        .microstep = MOTOR_MICROSTEP_SIXTEENTH,
        .invert_direction = true,
    };
    return cfg;
}

// Each motor is created the first time a test needs it.
motor_handle_t get_right_motor(void)
{
    static motor_handle_t motor = NULL;
    if (motor == NULL) {
        motor_config_t cfg = right_config();
        TEST_ASSERT_EQUAL(ESP_OK, motor_new(&cfg, &motor));
        TEST_ASSERT_NOT_NULL(motor);
    }
    return motor;
}

motor_handle_t get_left_motor(void)
{
    static motor_handle_t motor = NULL;
    if (motor == NULL) {
        motor_config_t cfg = left_config();
        TEST_ASSERT_EQUAL(ESP_OK, motor_new(&cfg, &motor));
        TEST_ASSERT_NOT_NULL(motor);
    }
    return motor;
}

static int32_t read_position(motor_handle_t motor)
{
    int32_t position = 0;
    TEST_ASSERT_EQUAL(ESP_OK, motor_get_position(motor, &position));
    return position;
}

// Stop the motor and wait for the last pulse to finish.
static void stop_and_settle(motor_handle_t motor)
{
    TEST_ASSERT_EQUAL(ESP_OK, motor_set_speed(motor, 0));
    vTaskDelay(pdMS_TO_TICKS(100));
}

// Run at a speed for some time and check how far the position moved.
static void run_and_check(motor_handle_t motor, int32_t steps_per_s, int duration_ms)
{
    int32_t start = read_position(motor);
    TEST_ASSERT_EQUAL(ESP_OK, motor_set_speed(motor, steps_per_s));
    vTaskDelay(pdMS_TO_TICKS(duration_ms));
    int32_t moved = read_position(motor) - start;

    int32_t expected = steps_per_s * duration_ms / 1000;
    int32_t tolerance = STEP_TOLERANCE(expected < 0 ? -expected : expected);
    printf("speed %ld steps/s for %d ms: expected %ld steps, moved %ld\n",
           (long)steps_per_s, duration_ms, (long)expected, (long)moved);
    TEST_ASSERT_INT32_WITHIN(tolerance, expected, moved);
}


// motor_new argument checks


TEST_CASE("motor_new rejects NULL arguments", "[motor]")
{
    motor_config_t cfg = right_config();
    motor_handle_t motor = NULL;

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, motor_new(NULL, &motor));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, motor_new(&cfg, NULL));
    TEST_ASSERT_NULL(motor);
}

TEST_CASE("motor_new rejects zero steps_per_rev", "[motor]")
{
    motor_config_t cfg = right_config();
    cfg.steps_per_rev = 0;
    motor_handle_t motor = NULL;

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, motor_new(&cfg, &motor));
    TEST_ASSERT_NULL(motor);
}

TEST_CASE("motor_new rejects an invalid microstep", "[motor]")
{
    motor_config_t cfg = right_config();
    cfg.microstep = 3;
    motor_handle_t motor = NULL;

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, motor_new(&cfg, &motor));
    TEST_ASSERT_NULL(motor);
}

TEST_CASE("motor_new rejects input-only pins", "[motor]")
{
    motor_config_t cfg = right_config();
    cfg.step_gpio = GPIO_NUM_34;    // GPIO 34-39 are input-only on the ESP32
    motor_handle_t motor = NULL;

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, motor_new(&cfg, &motor));
    TEST_ASSERT_NULL(motor);
}

// ---------------------------------------------------------------------------
// NULL handle checks on the other functions
// ---------------------------------------------------------------------------

TEST_CASE("motor functions reject a NULL handle", "[motor]")
{
    int32_t position = 0;

    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, motor_del(NULL));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, motor_set_speed(NULL, 1000));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, motor_get_position(NULL, &position));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, motor_get_position(get_right_motor(), NULL));
}

// ---------------------------------------------------------------------------
// Speed and position, normal motor
// ---------------------------------------------------------------------------

TEST_CASE("position follows speed: forward, backward, stop", "[motor]")
{
    motor_handle_t motor = get_right_motor();
    stop_and_settle(motor);

    run_and_check(motor, 1000, 5000);   // +5000 steps
    run_and_check(motor, -500, 5000);   // -2500 steps
    run_and_check(motor, 0, 3000);      // no movement

    stop_and_settle(motor);
}

TEST_CASE("position does not wrap past the 16-bit counter limit", "[motor]")
{
    motor_handle_t motor = get_right_motor();
    stop_and_settle(motor);

    // 10 s at 10000 steps/s = 100000 steps, three times the hardware limit.
    run_and_check(motor, 10000, 10000);

    stop_and_settle(motor);
}

TEST_CASE("speeds below the minimum stop the motor", "[motor]")
{
    motor_handle_t motor = get_right_motor();
    stop_and_settle(motor);

    run_and_check(motor, 1000, 1000);
    run_and_check(motor, 10, 2000);     // below MOTOR_MIN_STEPS_PER_S: stopped
    run_and_check(motor, -10, 2000);

    stop_and_settle(motor);
}

TEST_CASE("speed is clamped to the maximum", "[motor]")
{
    motor_handle_t motor = get_right_motor();
    stop_and_settle(motor);

    // Ask for far more than the maximum: it should run at 40000 steps/s.
    int32_t start = read_position(motor);
    TEST_ASSERT_EQUAL(ESP_OK, motor_set_speed(motor, 100000));
    vTaskDelay(pdMS_TO_TICKS(1000));
    int32_t moved = read_position(motor) - start;
    printf("asked 100000 steps/s for 1 s, moved %ld\n", (long)moved);
    TEST_ASSERT_INT32_WITHIN(STEP_TOLERANCE(40000), 40000, moved);

    stop_and_settle(motor);
}

// ---------------------------------------------------------------------------
// Inverted motor
// ---------------------------------------------------------------------------

TEST_CASE("inverted motor drives DIR the opposite way", "[motor][inverted]")
{
    motor_handle_t right = get_right_motor();
    motor_handle_t left = get_left_motor();

    TEST_ASSERT_EQUAL(ESP_OK, motor_set_speed(right, 1000));
    TEST_ASSERT_EQUAL(ESP_OK, motor_set_speed(left, 1000));
    TEST_ASSERT_EQUAL(0, gpio_get_level(BOARD_MOTOR_RIGHT_DIR));
    TEST_ASSERT_EQUAL(1, gpio_get_level(BOARD_MOTOR_LEFT_DIR));

    TEST_ASSERT_EQUAL(ESP_OK, motor_set_speed(right, -1000));
    TEST_ASSERT_EQUAL(ESP_OK, motor_set_speed(left, -1000));
    TEST_ASSERT_EQUAL(1, gpio_get_level(BOARD_MOTOR_RIGHT_DIR));
    TEST_ASSERT_EQUAL(0, gpio_get_level(BOARD_MOTOR_LEFT_DIR));

    stop_and_settle(right);
    stop_and_settle(left);
}

// A positive speed should give a growing position on both motors, so the
// rest of the firmware never has to care which motor is mirrored.
TEST_CASE("inverted motor position has the same sign as its speed", "[motor][inverted]")
{
    motor_handle_t motor = get_left_motor();
    stop_and_settle(motor);

    run_and_check(motor, 1000, 3000);   // +3000 steps
    run_and_check(motor, -1000, 3000);  // -3000 steps

    stop_and_settle(motor);
}

// ---------------------------------------------------------------------------
// Creation and deletion, on two pins the robot does not use
// ---------------------------------------------------------------------------

static motor_config_t spare_config(void)
{
    motor_config_t cfg = right_config();
    cfg.step_gpio = GPIO_NUM_25;
    cfg.dir_gpio = GPIO_NUM_26;
    return cfg;
}

// The robot must not move at power-up.
TEST_CASE("a new motor does not move until a speed is set", "[motor]")
{
    motor_config_t cfg = spare_config();
    motor_handle_t motor = NULL;
    TEST_ASSERT_EQUAL(ESP_OK, motor_new(&cfg, &motor));

    int32_t start = read_position(motor);
    vTaskDelay(pdMS_TO_TICKS(1000));
    TEST_ASSERT_EQUAL_INT32(start, read_position(motor));

    run_and_check(motor, 1000, 1000);

    stop_and_settle(motor);
    TEST_ASSERT_EQUAL(ESP_OK, motor_del(motor));
}

// Only one MCPWM timer may be left here, so the second motor_new() fails
// if motor_del() forgets to give its timer back.
TEST_CASE("motor_del frees the hardware, even while running", "[motor]")
{
    get_right_motor();
    get_left_motor();

    for (int i = 0; i < 5; i++) {
        motor_config_t cfg = spare_config();
        motor_handle_t motor = NULL;
        TEST_ASSERT_EQUAL(ESP_OK, motor_new(&cfg, &motor));
        run_and_check(motor, 1000, 200);
        TEST_ASSERT_EQUAL(ESP_OK, motor_del(motor));
    }
}
