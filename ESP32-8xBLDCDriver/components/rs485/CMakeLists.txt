idf_component_register(SRCS "rs485.c"
                    INCLUDE_DIRS "include"
                    REQUIRES board esp_driver_uart freertos)
