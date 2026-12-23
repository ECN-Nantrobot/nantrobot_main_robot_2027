#pragma once

// =============================================================
//  config.h — Single source of truth for all robot constants
//  Edit this file only. Never hardcode values elsewhere.
// =============================================================

// ── Firmware Version ─────────────────────────────────────────


// ── I2C Bus 0 — ToF Sensors (VL53L0X) ────────────────────────


// ── I2C Bus 1 — IMU (MPU6500) ────────────────────────────────


// ── Battery ADC ───────────────────────────────────────────────


// ── Motors ────────────────────────────────────────────────────


// ── UART to Raspberry Pi ──────────────────────────────────────
#define COMM_UART_PORT            UART_NUM_1
#define COMM_UART_RX_PIN          19
#define COMM_UART_TX_PIN          20
#define COMM_UART_BAUD            460800       // match RPi side
#define COMM_UART_BUF_SIZE        1024
#define COMM_TELEMETRY_PERIOD_MS  20           // 50 Hz

// ── Robot Geometry ────────────────────────────────────────────


// ── Motor Encoder ───────────────────────────────────────────


// ── Motor direction inversion ─────────────────────────────────


// ── PID Defaults (tune these) ─────────────────────────────────

// ── Task Periods ─────────────────────────────────────────────
#define TASK_COMMS_MS         20               // 50 Hz

// ── Task Stack Sizes ─────────────────────────────────────────


// ── Task Priorities (higher = more urgent) ───────────────────


// ── Task Core Affinity ────────────────────────────────────────
