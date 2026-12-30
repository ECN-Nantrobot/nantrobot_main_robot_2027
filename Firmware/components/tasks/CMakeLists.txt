idf_component_register(SRCS "task_comms.c"
                       INCLUDE_DIRS "include"
                       PRIV_REQUIRES config comms esp_driver_uart
                       )