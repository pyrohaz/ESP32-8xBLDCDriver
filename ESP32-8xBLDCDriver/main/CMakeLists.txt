idf_component_register(SRCS "main.c"
                    INCLUDE_DIRS "."
                    REQUIRES auxio rs485 webserver
                    PRIV_REQUIRES esp_timer)
