# Firmware

ESP-IDF firmware for the main robot's ESP32: motors, encoders, IMU, battery and the serial link to the Raspberry Pi.

- Target: ESP32 (target `esp32`)
- Framework: ESP-IDF v6.1.1
- Language: C

## Layout

```text
Firmware/
├── CMakeLists.txt        project file
├── sdkconfig.defaults    team-shared configuration
├── main/                 app_main: init modules, start tasks
├── components/
│   ├── board/            pin map (all GPIO numbers live here)
│   ├── motor/            stepper driver: STEP pulses (MCPWM), DIR, position (PCNT)
│   ├── encoder/          quadrature encoders (PCNT)
│   ├── drive_control/    speed ramps, kinematics, command watchdog
│   ├── imu/
│   ├── battery/
│   ├── comms/            serial link, framing, message packing
│   └── params/           tunable parameters stored in NVS
└── tests/                test app (Unity), separate from the firmware
```

## Build and flash

With the ESP-IDF environment active, from `Firmware/`:

```bash
idf.py set-target esp32     # first time only
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

## Tests

`tests/` is a separate ESP-IDF project that reuses the components in `components/`, so the tests are never part of the robot firmware. It runs every test on the ESP32 and prints a pass/fail summary. From `Firmware/tests/`:

```bash
idf.py set-target esp32     # first time only
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

Test files live in `tests/main/`, one per component (`test_motor.c`, ...), and must be added to `tests/main/CMakeLists.txt`. The motor tests need no wiring: the motor's pulse counter reads back its own STEP pin.

## Conventions

- One component per module, with its public API in `include/<module>.h`.
- Public names are prefixed with the module name (`motor_init`, `encoder_get_ticks`); everything else is `static`.
- Each module exposes `<module>_init(...)` returning `esp_err_t`, called from `app_main`.
- No GPIO numbers outside `components/board/`.
- No global variables shared between modules: use functions, queues or mutex-protected data.
- Use `PRIV_REQUIRES` by default; `REQUIRES` only when a public header needs the dependency.
- One `static const char *TAG = "<module>";` per module for logging.

## Tasks

| Task | Period | Priority | Core | Stack |
|---|---|---|---|---|
| `drive_control` | 10 ms | 10 | 1 | 4096 |
