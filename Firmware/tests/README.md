# Firmware communication tests

This is a separate ESP-IDF Unity test application. It links only the
communication test translation unit; the motor test translation unit is
intentionally excluded.

## Hardware setup

Only the USB cable (UART0 console) is needed. UART1 TX is looped back to RX
inside the chip with `uart_set_loop_back()`. This tests the UART driver, framing,
parser and handler, but not the physical pins.

To test the pins too, set `TEST_UART_INTERNAL_LOOPBACK` to 0 and wire
`COMM_UART_TX_PIN` to `COMM_UART_RX_PIN`. GPIO20 is only available on
ESP32-PICO-V3; on other ESP32 modules pick another TX pin in `config.h`.
GPIO19 is also the left motor direction pin, which must be resolved before the
robot runs motors and communication together.

## Build and flash

From the firmware project root:

```bash
idf.py -C tests build
idf.py -C tests -p PORT flash monitor
```

The Unity suite starts automatically. Monitor UART0 at 115200 baud. The
communication task itself owns UART1 reception; tests transmit test frames
through UART1 TX and verify that they return through the loopback and
are processed by the production UART driver, receive parser, handler, and
robot-state path.

## Test coverage and limitations

- Task initialisation and liveness.
- Valid command reception through UART1 loopback.
- Invalid payload length, CRC, and protocol version rejection.
- PING/PONG handler path.
- Fragmented frames and consecutive valid packets.
- Sustained invalid-frame traffic and synthetic UART error-event handling.
- Telemetry frames actually transmitted by UART1 and returned over loopback;
  per-message receive counters verify minimum frame counts for the configured
  IMU, odometry, and gripper periods.

The telemetry tests check task continuity over the configured scheduling
windows; they do not measure wire-level telemetry periods with an independent
receiver. Loopback validates the ESP32 UART TX/RX peripheral path, but it does
not replace a later integration test with the Raspberry Pi. The synthetic
FIFO-overflow and buffer-full tests exercise the task's event-handling branches
without forcing a physical peripheral overflow.

The receiver now resets its accumulation index after every delimited frame
and rejects oversized frames without overflowing its static buffer. These
behaviours are necessary for reliable back-to-back and loopback testing.