#pragma once
#include <stdint.h>

// ── Frame constants ───────────────────────────────────────────────────────────
#define COMM_HEADER         0xAA
#define COMM_VERSION        0x01
#define COMM_END_BYTE       0x00
#define COMM_MAX_PAYLOAD    128                 // TODO: Change the size to match the max expected payload

// ── Message types ─────────────────────────────────────────────────────────────
typedef enum {
    CMD_DRIVE           = 0x01,
    FBK_DRIVE           = 0x02,
    TIME_SYNC_REQ       = 0x03,
    TIME_SYNC_REP       = 0x04,
    FBK_IMU             = 0x05,
    CMD_GRIPPER         = 0x06,
    FBK_GRIPPER         = 0x07,
    PING                = 0x08,
    PONG                = 0x09,
} MsgType;

// ── Sub-block payload structs (packed) ────────────────────────────────────────
typedef struct __attribute__((packed)){
    float accel_x, accel_y, accel_z;   // linear acceleration m/s²
    float gyro_x,  gyro_y,  gyro_z;    // angular velocity rad/s
}SubImu;

typedef struct __attribute__((packed)){
    float left_position, right_position;        // rad, rad
    float left_velocity, right_velocity;        // rad/s, rad/s
    uint32_t last_applied_sequence;
    uint8_t flags;
}SubOdom;

typedef struct __attribute__((packed)){
    float rotation;        // rad
    uint8_t suction;          // m/s, m/s, rad/s
    uint32_t last_applied_sequence;
    uint8_t status;
}SubGripper;

// typedef struct __attribute__((packed)){
//     float voltage;                       // V
// }SubBattery;

typedef struct __attribute__((packed)){
    uint32_t ms;
}SubTimestamp;

// ── CMD payload structs ───────────────────────────────────────────────────────
typedef struct __attribute__((packed)){
    uint32_t sequence;
    float left_velocity;
    float right_velocity;
    uint8_t drive_flags;
}PayloadCmdVelocity;

// ── Parsed packet ─────────────────────────────────────────────────────────────
typedef struct {
    uint8_t  version;
    uint8_t  msg_type;
    uint8_t  payload_len;
    uint8_t  payload[COMM_MAX_PAYLOAD];
    uint16_t crc;
}CommPacket;

// ── CRC16-CCITT (poly=0x1021, init=0x0000) ───────────────────────────────────
static inline uint16_t comm_crc16(const uint8_t* data, uint8_t len) {
    uint16_t crc = 0x0000;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= (uint16_t)data[i] << 8;
        for (uint8_t b = 0; b < 8; b++)
            crc = (crc & 0x8000) ? (crc << 1) ^ 0x1021 : (crc << 1);
    }
    return crc;
}