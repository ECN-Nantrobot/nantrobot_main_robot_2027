#include "drive_control.h"

#include <math.h>

#include "esp_check.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#define DRIVE_PERIOD_MS 10              // 100 Hz
#define DRIVE_TASK_STACK 4096
#define DRIVE_TASK_PRIORITY 10
#define DRIVE_TASK_CORE 1

// The speed is measured over the last few periods: over a single one, only a
// handful of steps go by at low speed and one step more or less is a big error.
#define DRIVE_SPEED_WINDOW 5

#define TWO_PI 6.28318531f

static const char *TAG = "drive_control";

typedef struct {
    drive_command_t command;
    int64_t received_us;
} stamped_command_t;

typedef struct {
    int64_t time_us;
    int32_t left_steps;
    int32_t right_steps;
} wheel_sample_t;

// Set up by init, then only read.
static drive_control_config_t s_config;
static bool s_initialized;

// One-slot queues: writing replaces the old value, so the reader always gets
// the latest one. They are the only link between the task and the other tasks.
static QueueHandle_t s_command_queue;
static QueueHandle_t s_feedback_queue;

static TaskHandle_t s_task;
static SemaphoreHandle_t s_task_done;
static volatile bool s_stop_requested;

// Everything below is only touched by the task (and by init, before it starts).
static stamped_command_t s_last;
static bool s_has_command;
static bool s_timed_out;
static float s_speed_mps;               // current ramped speeds
static float s_yaw_rate_radps;
static wheel_sample_t s_samples[DRIVE_SPEED_WINDOW];
static int s_sample_index;              // the oldest sample, replaced next

static float clamp(float value, float limit)
{
    return fmaxf(-limit, fminf(value, limit));
}

// Move current towards target by at most max_change.
static float ramp(float current, float target, float max_change)
{
    return current + clamp(target - current, max_change);
}

static int32_t wheel_speed_to_steps(float speed_mps)
{
    float revs_per_s = speed_mps / (TWO_PI * s_config.wheel_radius_m);
    return (int32_t)lroundf(revs_per_s * s_config.steps_per_wheel_rev);
}

static float steps_to_rad(int32_t steps)
{
    return steps * (TWO_PI / s_config.steps_per_wheel_rev);
}

static esp_err_t read_wheels(wheel_sample_t *sample)
{
    ESP_RETURN_ON_ERROR(motor_get_position(s_config.left_motor, &sample->left_steps),
                        TAG, "failed to read the left position");
    ESP_RETURN_ON_ERROR(motor_get_position(s_config.right_motor, &sample->right_steps),
                        TAG, "failed to read the right position");
    sample->time_us = esp_timer_get_time();
    return ESP_OK;
}

static esp_err_t stop_motors(void)
{
    esp_err_t left = motor_set_speed(s_config.left_motor, 0);
    esp_err_t right = motor_set_speed(s_config.right_motor, 0);
    return left != ESP_OK ? left : right;
}

// Take the newest command, if any, and check that commands keep coming.
static void update_command(void)
{
    if (xQueueReceive(s_command_queue, &s_last, 0) == pdTRUE) {
        s_has_command = true;
    }

    int64_t age_us = esp_timer_get_time() - s_last.received_us;
    bool timed_out = s_has_command && age_us > (int64_t)s_config.command_timeout_ms * 1000;

    if (timed_out && !s_timed_out) {
        ESP_LOGW(TAG, "no command for %d ms, stopping", (int)s_config.command_timeout_ms);
    }
    s_timed_out = timed_out;
}

static bool is_enabled(void)
{
    return s_has_command && !s_timed_out && s_last.command.enable;
}

static void update_motors(void)
{
    float target_speed = 0;
    float target_yaw_rate = 0;
    if (is_enabled()) {
        target_speed = clamp(s_last.command.forward_speed_mps, s_config.max_speed_mps);
        target_yaw_rate = clamp(s_last.command.yaw_rate_radps, s_config.max_yaw_rate_radps);
    }

    const float dt = DRIVE_PERIOD_MS / 1000.0f;
    s_speed_mps = ramp(s_speed_mps, target_speed, s_config.max_accel_mps2 * dt);
    s_yaw_rate_radps = ramp(s_yaw_rate_radps, target_yaw_rate, s_config.max_yaw_accel_radps2 * dt);

    // Differential drive: turning left (positive yaw) means a faster right wheel.
    float turn = s_yaw_rate_radps * s_config.track_width_m / 2;
    esp_err_t left = motor_set_speed(s_config.left_motor, wheel_speed_to_steps(s_speed_mps - turn));
    esp_err_t right = motor_set_speed(s_config.right_motor, wheel_speed_to_steps(s_speed_mps + turn));
    if (left != ESP_OK || right != ESP_OK) {
        ESP_LOGE(TAG, "failed to set the motor speeds");
    }
}

static void update_feedback(void)
{
    wheel_sample_t now;
    if (read_wheels(&now) != ESP_OK) {
        return;
    }

    wheel_sample_t oldest = s_samples[s_sample_index];
    s_samples[s_sample_index] = now;
    s_sample_index = (s_sample_index + 1) % DRIVE_SPEED_WINDOW;

    float elapsed_s = (now.time_us - oldest.time_us) / 1e6f;
    drive_feedback_t feedback = {
        .sample_time_us = now.time_us,
        .left_wheel_position_rad = steps_to_rad(now.left_steps),
        .right_wheel_position_rad = steps_to_rad(now.right_steps),
        .left_wheel_speed_radps = steps_to_rad(now.left_steps - oldest.left_steps) / elapsed_s,
        .right_wheel_speed_radps = steps_to_rad(now.right_steps - oldest.right_steps) / elapsed_s,
        .last_applied_sequence = s_last.command.sequence,
        .enabled = is_enabled(),
        .command_timeout = s_timed_out,
    };
    xQueueOverwrite(s_feedback_queue, &feedback);
}

static void drive_control_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();

    while (!s_stop_requested) {
        // Wakes up on a fixed schedule, however long the work below takes.
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DRIVE_PERIOD_MS));
        update_command();
        update_motors();
        update_feedback();
    }

    stop_motors();
    xSemaphoreGive(s_task_done);
    vTaskDelete(NULL);
}

static void free_queues(void)
{
    if (s_command_queue) {
        vQueueDelete(s_command_queue);
        s_command_queue = NULL;
    }
    if (s_feedback_queue) {
        vQueueDelete(s_feedback_queue);
        s_feedback_queue = NULL;
    }
    if (s_task_done) {
        vSemaphoreDelete(s_task_done);
        s_task_done = NULL;
    }
}

// Also false for NaN, since any comparison with NaN is false.
static bool is_positive(float value)
{
    return value > 0 && isfinite(value);
}

esp_err_t drive_control_init(const drive_control_config_t *config)
{
    ESP_RETURN_ON_FALSE(!s_initialized, ESP_ERR_INVALID_STATE, TAG, "already initialized");
    ESP_RETURN_ON_FALSE(config && config->left_motor && config->right_motor,
                        ESP_ERR_INVALID_ARG, TAG, "missing config or motor");
    ESP_RETURN_ON_FALSE(config->left_motor != config->right_motor,
                        ESP_ERR_INVALID_ARG, TAG, "left and right are the same motor");
    ESP_RETURN_ON_FALSE(config->steps_per_wheel_rev > 0 && is_positive(config->wheel_radius_m) &&
                        is_positive(config->track_width_m),
                        ESP_ERR_INVALID_ARG, TAG, "the wheel geometry must be positive");
    ESP_RETURN_ON_FALSE(is_positive(config->max_speed_mps) && is_positive(config->max_yaw_rate_radps) &&
                        is_positive(config->max_accel_mps2) && is_positive(config->max_yaw_accel_radps2),
                        ESP_ERR_INVALID_ARG, TAG, "the limits must be positive");
    ESP_RETURN_ON_FALSE(config->command_timeout_ms > 0,
                        ESP_ERR_INVALID_ARG, TAG, "the command timeout must be positive");

    esp_err_t ret = ESP_OK;

    s_config = *config;
    s_last = (stamped_command_t){0};
    s_has_command = false;
    s_timed_out = false;
    s_speed_mps = 0;
    s_yaw_rate_radps = 0;
    s_sample_index = 0;
    s_stop_requested = false;

    ESP_RETURN_ON_ERROR(stop_motors(), TAG, "failed to stop the motors");

    // Start the speed measurement from where the wheels are now.
    wheel_sample_t start;
    ESP_RETURN_ON_ERROR(read_wheels(&start), TAG, "failed to read the wheels");
    for (int i = 0; i < DRIVE_SPEED_WINDOW; i++) {
        s_samples[i] = start;
    }

    s_command_queue = xQueueCreate(1, sizeof(stamped_command_t));
    s_feedback_queue = xQueueCreate(1, sizeof(drive_feedback_t));
    s_task_done = xSemaphoreCreateBinary();
    ESP_GOTO_ON_FALSE(s_command_queue && s_feedback_queue && s_task_done,
                      ESP_ERR_NO_MEM, err, TAG, "not enough memory for the queues");

    s_initialized = true;
    return ESP_OK;

err:
    free_queues();
    return ret;
}

esp_err_t drive_control_start(void)
{
    ESP_RETURN_ON_FALSE(s_initialized && s_task == NULL, ESP_ERR_INVALID_STATE,
                        TAG, "not initialized, or already started");

    BaseType_t created = xTaskCreatePinnedToCore(drive_control_task, "drive_control", DRIVE_TASK_STACK,
                                                 NULL, DRIVE_TASK_PRIORITY, &s_task, DRIVE_TASK_CORE);
    ESP_RETURN_ON_FALSE(created == pdPASS, ESP_ERR_NO_MEM, TAG, "failed to create the task");

    ESP_LOGI(TAG, "started at %d Hz", 1000 / DRIVE_PERIOD_MS);
    return ESP_OK;
}

esp_err_t drive_control_deinit(void)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }

    if (s_task) {
        // Let the task finish its loop, so it never dies halfway through one.
        s_stop_requested = true;
        xSemaphoreTake(s_task_done, portMAX_DELAY);
        s_task = NULL;
    }
    free_queues();
    s_initialized = false;
    return ESP_OK;
}

esp_err_t drive_control_set_command(const drive_command_t *command)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    // Commands come from the serial link: never let a NaN reach the motors.
    if (command == NULL || !isfinite(command->forward_speed_mps) || !isfinite(command->yaw_rate_radps)) {
        return ESP_ERR_INVALID_ARG;
    }

    stamped_command_t stamped = {
        .command = *command,
        .received_us = esp_timer_get_time(),
    };
    xQueueOverwrite(s_command_queue, &stamped);
    return ESP_OK;
}

esp_err_t drive_control_get_feedback(drive_feedback_t *ret_feedback)
{
    if (!s_initialized) {
        return ESP_ERR_INVALID_STATE;
    }
    if (ret_feedback == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    // Peek leaves the value in the queue, so several tasks can read it.
    return xQueuePeek(s_feedback_queue, ret_feedback, 0) == pdTRUE ? ESP_OK : ESP_ERR_NOT_FOUND;
}
