#include "robot_state.h"
#include "esp_timer.h"
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"


// =============================================================
//  robot_state.cpp — Thread-safe shared state implementation
// =============================================================

static robot_state_t  s_state;
static SemaphoreHandle_t s_mutex = NULL;

// ── Internal helpers ─────────────────────────────────────────
static inline void lock()   { xSemaphoreTake(s_mutex, portMAX_DELAY); }
static inline void unlock() { xSemaphoreGive(s_mutex); }

// ── Init ─────────────────────────────────────────────────────
void robot_state_init(void) {
    memset(&s_state, 0, sizeof(s_state));
    s_mutex = xSemaphoreCreateMutex();
    configASSERT(s_mutex != NULL);
}

// ── Setters ──────────────────────────────────────────────────

void robot_state_set_imu(const imu_state_t* imu) {
    lock();
    s_state.imu = *imu;
    s_state.timestamp_us = esp_timer_get_time();
    unlock();
}

void robot_state_set_battery(const battery_state_t* battery) {
    lock();
    s_state.battery = *battery;
    unlock();
}

void robot_state_set_motor(const motor_state_t* motor) {
    lock();
    s_state.motor = *motor;
    s_state.timestamp_us = esp_timer_get_time();
    unlock();
}

void robot_state_set_cmd_vel(float left_velocity, float right_velocity, uint32_t sequence, uint8_t drive_flags) { // perhaps add a statement that ensures the obtained velocity doesn't exceed motor limits
    lock();
    s_state.cmd_vel_left = left_velocity;  
    s_state.cmd_vel_right = right_velocity;

    s_state.motor.last_applied_cmd_sequence = sequence;

    // To extract the first flag bit
    bool enable = (drive_flags >> 0) & 1;
    s_state.enable_drive = enable;

    s_state.cmd_fresh  = true;
    unlock();
}


// ── Getters ──────────────────────────────────────────────────
void robot_state_get(robot_state_t* out) {
    lock();
    *out = s_state;
    unlock();
}

void robot_state_get_imu(imu_state_t* out) {
    lock();
    *out = s_state.imu;
    unlock();
}

void robot_state_get_battery(battery_state_t* out) {
    lock();
    *out = s_state.battery;
    unlock();
}

void robot_state_get_motor(motor_state_t* out) {
    lock();
    *out = s_state.motor;
    unlock();
}

void robot_state_get_cmd_vel(float* left_velocity, float* right_velocity) {
    lock();
    *left_velocity = s_state.cmd_vel_left;
    *right_velocity = s_state.cmd_vel_right;
    unlock();
}

bool robot_state_get_cmd_fresh(void) {
    lock();
    bool val = s_state.cmd_fresh;
    s_state.cmd_fresh = false;   // clear on read
    unlock();
    return val;
}