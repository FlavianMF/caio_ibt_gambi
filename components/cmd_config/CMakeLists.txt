idf_component_register(SRCS 
                      "console_config.c"
                      "console_settings.c"
                    INCLUDE_DIRS .
                    REQUIRES dc_motor_driver console spi_flash esp_driver_uart fatfs esp_driver_usb_serial_jtag nvs_flash cmd_system)


