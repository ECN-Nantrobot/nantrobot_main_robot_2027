# WHOLE_ARCHIVE keeps every test file in the binary: nothing calls the test
# functions directly, Unity finds them at startup.
idf_component_register(SRCS "test_main.c" "test_motor.c" "test_drive_control.c"
                       INCLUDE_DIRS "."
                       PRIV_REQUIRES unity board motor drive_control esp_driver_gpio
                       WHOLE_ARCHIVE)
