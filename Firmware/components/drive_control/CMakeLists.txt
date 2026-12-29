idf_component_register(SRCS "drive_control.c"
                       INCLUDE_DIRS "include"
                       REQUIRES motor
                       PRIV_REQUIRES esp_timer)
