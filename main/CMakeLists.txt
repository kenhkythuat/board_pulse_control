idf_component_register(SRCS "wifi_manager.c" "thingsboard_client.c" "main.c"
                    INCLUDE_DIRS ""
                    REQUIRES espnow_link esp_wifi esp_event esp_netif esp_http_server nvs_flash driver esp_timer esp_rom mqtt json)
