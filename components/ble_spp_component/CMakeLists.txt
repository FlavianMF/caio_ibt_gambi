idf_component_register(SRCS "src/ble_spp_component.c"
                    INCLUDE_DIRS "include"
                    REQUIRES freertos nvs_flash bt esp_system nvs_flash)
