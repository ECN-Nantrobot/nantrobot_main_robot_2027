// Drive control tests.
//
// No wiring needed: like the motor tests, they read back the pulses the ESP32
// sends. Do not run them with the wheels on the ground.
//
// Each test starts with start_drive() and ends with drive_control_deinit(), so
// the control task never runs during the motor tests.

#include <math.h>

#include "unity.h"
#include "drive_control.h"
#include "test_motors.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

// Round numbers, not the real robot: 0.1 m/s is 1 rad/s at the wheel.
#define WHEEL_RADIUS 0.1f
#define TRACK_WIDTH 0.2f
#define TIMEOUT_MS 100

static drive_control_config_t test_config(void)
{
    drive_control_config_t cfg = {
        .left_motor = get_left_motor(),
        .right_motor = get_right_motor(),
        .steps_per_wheel_rev = 3200,
        .wheel_radius_m = WHEEL_RADIUS,
        .track_width_m = TRACK_WIDTH,
        .max_speed_mps = 0.5f,
        .max_yaw_rate_radps = 3.0f,
        .max_accel_mps2 = 1.0f,
        .max_yaw_accel_radps2 = 10.0f,
        .command_timeout_ms = TIMEOUT_MS,
    };
    return cfg;
}

static void start_drive(void)
{
    drive_control_deinit();     // left over if the previous test failed
    drive_control_config_t cfg = test_config();
    TEST_ASSERT_EQUAL(ESP_OK, drive_control_init(&cfg));
    TEST_ASSERT_EQUAL(ESP_OK, drive_control_start());
    vTaskDelay(pdMS_TO_TICKS(50));
}

static drive_feedback_t read_feedback(void)
{
    drive_feedback_t feedback = {0};
    TEST_ASSERT_EQUAL(ESP_OK, drive_control_get_feedback(&feedback));
    return feedback;
}

// Send the same command every 20 ms, like the Pi does.
static void drive_for(float speed, float yaw_rate, bool enable, int duration_ms)
{
    static uint32_t sequence = 0;
    for (int elapsed = 0; elapsed < duration_ms; elapsed += 20) {
        drive_command_t command = {
            .sequence = ++sequence,
            .forward_speed_mps = speed,
            .yaw_rate_radps = yaw_rate,
            .enable = enable,
        };
        TEST_ASSERT_EQUAL(ESP_OK, drive_control_set_command(&command));
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    TEST_ASSERT_EQUAL_UINT32(sequence, read_feedback().last_applied_sequence);
}

static void check_wheel_speeds(float left, float right)
{
    drive_feedback_t feedback = read_feedback();
    printf("left %.2f rad/s, right %.2f rad/s\n",
           feedback.left_wheel_speed_radps, feedback.right_wheel_speed_radps);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, left, feedback.left_wheel_speed_radps);
    TEST_ASSERT_FLOAT_WITHIN(0.15f, right, feedback.right_wheel_speed_radps);
}

TEST_CASE("drive_control_init rejects a bad configuration", "[drive]")
{
    drive_control_deinit();
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, drive_control_init(NULL));

    drive_control_config_t cfg = test_config();
    cfg.left_motor = NULL;
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, drive_control_init(&cfg));

    cfg = test_config();
    cfg.left_motor = cfg.right_motor;
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, drive_control_init(&cfg));

    cfg = test_config();
    cfg.wheel_radius_m = 0;
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, drive_control_init(&cfg));

    cfg = test_config();
    cfg.max_accel_mps2 = NAN;
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, drive_control_init(&cfg));
}

TEST_CASE("drive_control functions fail before init", "[drive]")
{
    drive_control_deinit();
    drive_command_t command = {0};
    drive_feedback_t feedback;
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, drive_control_start());
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, drive_control_set_command(&command));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, drive_control_get_feedback(&feedback));
}

TEST_CASE("drive_control rejects commands that are not numbers", "[drive]")
{
    start_drive();
    drive_command_t command = { .forward_speed_mps = NAN, .enable = true };
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, drive_control_set_command(&command));
    command = (drive_command_t){ .yaw_rate_radps = INFINITY, .enable = true };
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, drive_control_set_command(&command));
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_ARG, drive_control_set_command(NULL));
    drive_control_deinit();
}

TEST_CASE("robot stands still until the first command", "[drive]")
{
    start_drive();
    vTaskDelay(pdMS_TO_TICKS(500));
    check_wheel_speeds(0, 0);
    TEST_ASSERT_FALSE(read_feedback().enabled);
    TEST_ASSERT_FALSE(read_feedback().command_timeout);
    drive_control_deinit();
}

TEST_CASE("forward turns both wheels forward, backward both backward", "[drive]")
{
    start_drive();
    drive_for(0.3f, 0, true, 600);
    check_wheel_speeds(3, 3);
    TEST_ASSERT_TRUE(read_feedback().enabled);
    drive_for(-0.3f, 0, true, 1000);
    check_wheel_speeds(-3, -3);
    drive_control_deinit();
}

TEST_CASE("positive yaw turns left: right wheel forward, left wheel backward", "[drive]")
{
    start_drive();
    drive_for(0, 2, true, 600);
    check_wheel_speeds(-2, 2);
    drive_for(0.3f, 1, true, 600);
    check_wheel_speeds(2, 4);
    drive_control_deinit();
}

TEST_CASE("speed ramps up instead of jumping", "[drive]")
{
    start_drive();
    drive_for(0.5f, 0, true, 200);      // 1 m/s2 for 0.2 s: about 0.2 m/s, 2 rad/s
    float speed = read_feedback().left_wheel_speed_radps;
    TEST_ASSERT_FLOAT_WITHIN(0.7f, 1.8f, speed);
    drive_control_deinit();
}

TEST_CASE("commands above the limits are clamped", "[drive]")
{
    start_drive();
    drive_for(10, 0, true, 1000);
    check_wheel_speeds(5, 5);           // max_speed_mps is 0.5
    drive_control_deinit();
}

TEST_CASE("robot ramps down when commands stop, and recovers", "[drive]")
{
    start_drive();
    drive_for(0.5f, 0, true, 800);

    // 0.5 s to stop from 0.5 m/s: still rolling 200 ms after the timeout.
    vTaskDelay(pdMS_TO_TICKS(TIMEOUT_MS + 200));
    drive_feedback_t feedback = read_feedback();
    TEST_ASSERT_TRUE(feedback.command_timeout);
    TEST_ASSERT_FALSE(feedback.enabled);
    TEST_ASSERT_TRUE(feedback.left_wheel_speed_radps > 0.5f);

    vTaskDelay(pdMS_TO_TICKS(600));
    check_wheel_speeds(0, 0);

    drive_for(0.3f, 0, true, 600);
    TEST_ASSERT_FALSE(read_feedback().command_timeout);
    check_wheel_speeds(3, 3);
    drive_control_deinit();
}

TEST_CASE("robot stops when the enable flag is cleared", "[drive]")
{
    start_drive();
    drive_for(0.3f, 0, true, 600);
    drive_for(0.3f, 0, false, 600);
    check_wheel_speeds(0, 0);
    TEST_ASSERT_FALSE(read_feedback().enabled);
    TEST_ASSERT_FALSE(read_feedback().command_timeout);
    drive_control_deinit();
}

TEST_CASE("wheel positions match the motor steps, in radians", "[drive]")
{
    start_drive();
    drive_feedback_t before = read_feedback();
    int32_t steps_before, steps_after;
    TEST_ASSERT_EQUAL(ESP_OK, motor_get_position(get_left_motor(), &steps_before));

    drive_for(0.3f, 0, true, 1000);
    drive_for(0, 0, true, 600);             // stop, so that both readings agree
    TEST_ASSERT_EQUAL(ESP_OK, motor_get_position(get_left_motor(), &steps_after));

    // One wheel turn is 3200 steps, or 2 pi radians.
    float expected = (steps_after - steps_before) * 6.2832f / 3200;
    float moved = read_feedback().left_wheel_position_rad - before.left_wheel_position_rad;
    TEST_ASSERT_TRUE(moved > 2);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, expected, moved);
    drive_control_deinit();
}
