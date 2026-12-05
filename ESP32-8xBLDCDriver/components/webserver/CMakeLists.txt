idf_component_register(SRCS "webserver.c"
                    INCLUDE_DIRS "include"
                    EMBED_TXTFILES "index.html"
                    REQUIRES esp_common
                    PRIV_REQUIRES esp_event esp_http_server esp_netif esp_wifi freertos nvs_flash rs485)
