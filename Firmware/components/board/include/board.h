#pragma once

// Pin map of the main robot ESP32 board.
// Every GPIO number used by the firmware must be defined here, nowhere else.
//
// Pins to avoid on the ESP32:
//   0, 2, 5, 12, 15  strapping pins (12 sets the flash voltage: never high at boot)
//   6-11             SPI flash
//   34-39            input only (no output, no pull-ups)
//   1, 3             UART0 console (flashing and monitor)
//   16, 17           PSRAM on WROVER modules

#include "driver/gpio.h"

// Status LED
#define BOARD_STATUS_LED_GPIO   GPIO_NUM_2

// Motors: STEP and DIR inputs of the two MKS SERVO42C drivers
#define BOARD_MOTOR_RIGHT_GPIO GPIO_NUM_16
#define BOARD_MOTOR_RIGHT_DIR GPIO_NUM_17

#define BOARD_MOTOR_LEFT_GPIO GPIO_NUM_18
#define BOARD_MOTOR_LEFT_DIR GPIO_NUM_19




// IMU (TODO)

// Battery voltage divider, must be an ADC1 pin: GPIO 32-39 (TODO)
