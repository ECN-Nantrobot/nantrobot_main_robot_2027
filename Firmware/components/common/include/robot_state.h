#pragma once

#include <stdint.h>
#include <stdbool.h>

// =============================================================
//  robot_state.h — Shared state between all FreeRTOS tasks
//  Access only via robot_state_get() / robot_state_set_*()
//  Never read/write the struct directly from tasks.
// =============================================================


// ── IMU data ─────────────────────────────────────────────────
typedef struct {
    float accel_x;    // m/s²
    float accel_y;
    float accel_z;
    float gyro_x;     // rad/s
    float gyro_y;
    float gyro_z;
    bool  valid;
} imu_state_t;

// ── Battery ──────────────────────────────────────────────────
typedef struct {
    float voltage;    // Volts
    bool  valid;
} battery_state_t;

// ── Motor ─────────────────────────────────────────
typedef struct {
    float measured_left_position;     // rad
    float measured_right_position;    // rad
    float measured_left_velocity;       // rad/s
    float measured_right_velocity;      // rad/s
    uint32_t last_applied_cmd_sequence;

    bool is_enabled;
    bool command_timeout;       // TODO: Implement the logic that sets this variable when there are no fresh commands

} motor_state_t;

// ── Gripper ─────────────────────────────────────────
typedef struct {
    // desired
    float rotation_des;
    uint8_t suction_des;

    // measured
    float rotation;          // measured rotation (rad)
    uint8_t suction_state;   // state of suction cups. Each bit corresponds to a cup: 1 if vacuum sensor detects an object and 0 otherwise
    uint32_t last_applied_cmd_sequence;     // Sequence of the last applied gripper command.
    uint8_t status;         // flags
    bool is_enabled;
} gripper_state_t;

// ── Full robot state ─────────────────────────────────────────
typedef struct {
    imu_state_t     imu;
    battery_state_t battery;
    motor_state_t   motor;
    int64_t         timestamp_us;

    // Commands received from comms, will be read by motor and gripper tasks
    float   cmd_vel_left;
    float   cmd_vel_right;
    bool    cmd_fresh;
    bool    enable_drive;
    bool    enable_gripper;
} robot_state_t;

// ── Public API ───────────────────────────────────────────────
#ifdef __cplusplus
extern "C" {
#endif

void robot_state_init(void);

// Setters — each locks the mutex internally
void robot_state_set_imu(const imu_state_t* imu);
void robot_state_set_battery(const battery_state_t* battery);
void robot_state_set_motor(const motor_state_t* motor);
void robot_state_set_cmd_vel(float left_velocity, float right_velocity, uint32_t sequence, uint8_t drive_flags);

// Getters — each locks the mutex internally
void robot_state_get(robot_state_t* out);
void robot_state_get_imu(imu_state_t* out);
void robot_state_get_battery(battery_state_t* out);
void robot_state_get_motor(motor_state_t* out);
void robot_state_get_cmd_vel(float* left_velocity, float* right_velocity);
bool robot_state_get_cmd_fresh(void);

#ifdef __cplusplus
}
#endif