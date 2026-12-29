idf_component_register(SRCS "imu.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES board esp_driver_i2c
                       )
