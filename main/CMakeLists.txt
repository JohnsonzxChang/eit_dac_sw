idf_component_register(SRCS "station_example_main.c"
                            "ad9959.c"
                            "mux.c"
                    INCLUDE_DIRS "."
                    REQUIRES driver esp_wifi esp_event nvs_flash esp_netif lwip)
