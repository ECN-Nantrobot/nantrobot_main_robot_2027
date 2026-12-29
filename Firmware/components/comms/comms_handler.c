#include "comms_handler.h"
#include "comms_serial.h"
#include "robot_state.h"

#include "esp_log.h"
#include "esp_timer.h"

#include <string.h>
#include <stddef.h>

static const char* TAG = "COMMS_HANDLER";

static uint8_t s_buf[COMM_MAX_PAYLOAD];
static uint8_t s_buf_len = 0;
static uint32_t boot_id = 0;     // TODO: Replace with the actual firmware boot_id

static bool builder_append(const void* data, uint8_t data_len) {
    uint8_t needed = 8 + data_len;
    if (s_buf_len + needed > COMM_MAX_PAYLOAD) {
        ESP_LOGW(TAG, "Builder overflow");
        return false;
    }

    // add boot id
    memcpy(&s_buf[s_buf_len], &boot_id, sizeof(boot_id));
    s_buf_len += sizeof(boot_id);

    // add timestamp
    SubTimestamp time = { (uint64_t)esp_timer_get_time() };
    memcpy(&s_buf[s_buf_len], &time, sizeof(time));
    s_buf_len += sizeof(time);

    // add data
    memcpy(&s_buf[s_buf_len], data, data_len);
    s_buf_len += data_len;
    return true;
}

void comm_builder_reset(void) { s_buf_len = 0; }

void comm_builder_add_imu(void) {    // Currently, all builder functions ignore whether the buffer is full or not, may pose a problem, but most likely will not
    imu_state_t imu;
    robot_state_get_imu(&imu);
    SubImu d = { imu.accel_x, imu.accel_y, imu.accel_z,
                 imu.gyro_x,  imu.gyro_y,  imu.gyro_z };
    builder_append(&d, sizeof(d));
}


void comm_builder_add_odom(void) {
    motor_state_t motor;
    robot_state_get_motor(&motor);

    // Composing the flags byte
    uint8_t flags_byte = 0;
    flags_byte |= (motor.is_enabled ? 1U : 0U) << 0;  // least significant bit
    flags_byte |= (motor.command_timeout ? 1U : 0U) << 1;

    SubOdom d = {motor.measured_left_position, motor.measured_right_position,
                motor.measured_left_velocity, motor.measured_right_velocity,
                motor.last_applied_cmd_sequence, flags_byte};
    builder_append(&d, sizeof(d));
}

void comm_builder_add_gripper(void) {
    SubGripper d = {0, 0, 0, 0};   // TODO: Replace dummy values with actual gripper values (low-priority)
    builder_append(&d, sizeof(d));
}


// void comm_builder_add_battery(void) {
//     battery_state_t bat;
//     robot_state_get_battery(&bat);
//     SubBattery d = { bat.voltage };
//     builder_append(&d, sizeof(d));
// }

bool comm_builder_send(MsgType type) {
    return comm_serial_send(type, s_buf, s_buf_len);
}

void comm_handler_process(const CommPacket* pkt) {
    switch ((MsgType)pkt->msg_type) {

        case CMD_DRIVE: {
            if (pkt->payload_len != sizeof(PayloadCmdVelocity)) {
                ESP_LOGW(TAG, "CMD_VELOCITY bad len %d", pkt->payload_len);
                break;
            }
            PayloadCmdVelocity cmd;
            memcpy(&cmd, pkt->payload, sizeof(cmd));
            ESP_LOGI("COMM", "CMD_VELOCITY received: left vel=%.3f m/s, right vel=%.3f m/s",
                     cmd.left_velocity, cmd.right_velocity);
            robot_state_set_cmd_vel(cmd.left_velocity, cmd.right_velocity, cmd.sequence, cmd.drive_flags);
            break;
        }

        case TIME_SYNC_REQ: {
            comm_builder_reset();
            builder_append(pkt->payload, pkt->payload_len);
            comm_builder_send(TIME_SYNC_REP); // Sends in order: boot_id, time_us, request_id
            break;
        }

        case CMD_GRIPPER: {
            // TODO: Implement what this does (low-priority) 
            break;
        }

        case PING:
            comm_serial_send(PONG, NULL, 0);
            break;

        default:
            ESP_LOGW(TAG, "Unknown MsgType 0x%02X", pkt->msg_type);
            break;
    }
}