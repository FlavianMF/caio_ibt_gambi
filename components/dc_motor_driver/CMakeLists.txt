idf_component_register(SRCS "src/dc_motor_driver.c"
                    INCLUDE_DIRS "include"
                    REQUIRES "driver" "log" "freertos" "nvs_flash" 
)
