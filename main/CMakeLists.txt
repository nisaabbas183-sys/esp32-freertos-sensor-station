idf_component_register(SRCS "hello_world_main.c"
                    PRIV_REQUIRES esp_driver_gpio esp_driver_i2c esp_timer esp_adc
                                  esp_wifi esp_netif esp_event nvs_flash
                    INCLUDE_DIRS "")
