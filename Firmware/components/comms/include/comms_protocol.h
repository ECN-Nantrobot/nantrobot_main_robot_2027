#pragma once
#include <stdint.h>

// ── Frame constants ───────────────────────────────────────────────────────────
#define COMM_HEADER_0       0xAA
#define COMM_HEADER_1       0x55
#define COMM_VERSION        0x01
#define COMM_END_BYTE       0xFF
#define COMM_MAX_PAYLOAD    128

// ── Message types ─────────────────────────────────────────────────────────────
typedef enum {
    CMD_VELOCITY = 0x10,
    CMD_ESTOP    = 0x11,
    CMD_PING     = 0x12,
    TELEMETRY    = 0x20,
    PONG         = 0x21,
} MsgType;

// ── Sub-block IDs (only used inside TELEMETRY payload) ────────────────────────
typedef enum {
    IMU       = 0x01,
    TOF       = 0x02,
    ODOM      = 0x03,
    BATTERY   = 0x04,
    TIMESTAMP = 0x05,
} SubID;

// ── Sub-block payload structs (packed) ────────────────────────────────────────
typedef struct __attribute__((packed)){
    float accel_x, accel_y, accel_z;   // m/s²
    float gyro_x,  gyro_y,  gyro_z;    // rad/s
}SubImu;

typedef struct __attribute__((packed)){
    uint16_t left_mm, right_mm, back_mm;
}SubTof;

typedef struct __attribute__((packed)){
    float pos_x, pos_y, heading;        // m, m, rad
    float vel_x, vel_y, vel_w;          // m/s, m/s, rad/s
}SubOdom;

typedef struct __attribute__((packed)){
    float voltage;                       // V
}SubBattery;

typedef struct __attribute__((packed)){
    uint32_t ms;
}SubTimestamp;

// ── CMD payload structs ───────────────────────────────────────────────────────
typedef struct __attribute__((packed)){
    float linear_x;
    float linear_y;
    float angular_z;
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