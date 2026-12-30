idf_component_register(SRCS "comms_handler.c" "comms_serial.c"
                        INCLUDE_DIRS "include"

                        REQUIRES
                            esp_driver_uart 
                            esp_hw_support
                            esp_adc
                            esp_timer
                            config
                            common
                        )