idf_component_register(
    SRCS "robot_state.c"
    INCLUDE_DIRS "include"
    PRIV_REQUIRES freertos esp_timer
)