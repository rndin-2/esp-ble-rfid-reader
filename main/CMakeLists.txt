idf_component_register(SRCS "main.c"
                       INCLUDE_DIRS "."
                       REQUIRES ble_uart ble_hid nvs_flash esp_driver_uart esp_driver_gpio esp_tinyusb)
