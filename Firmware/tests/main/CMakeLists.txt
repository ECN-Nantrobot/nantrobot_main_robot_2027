# Test app: reuse production components without modifying them.
idf_component_register(
    # Keep the existing motor test translation unit before the comms suite.
    SRCS "test_main.c" "test_motor.c" "test_comms_task.c"
    INCLUDE_DIRS "."
    PRIV_REQUIRES
        unity
        board
        motor
        tasks
        comms
        common
        config
        esp_driver_gpio
        esp_driver_uart
    WHOLE_ARCHIVE
)

# Lets the tests count received packets without touching the firmware.
target_link_libraries(${COMPONENT_LIB} INTERFACE "-Wl,--wrap=comm_serial_receive")