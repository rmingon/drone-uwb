idf_component_register(
    SRCS
        "main.cpp"
        "motors.cpp"
        "baro.cpp"
        "battery.cpp"
        "led.cpp"
        "uwb_tag.cpp"
        "i2c_bus.cpp"
        "imu.cpp"
        "bench.cpp"
        "link.cpp"
        "net/wifi.c"
        "net/ota.c"
    INCLUDE_DIRS "." "net" "../include"
    REQUIRES DW1000Ng esp_driver_ledc esp_driver_rmt esp_driver_gpio esp_driver_i2c esp_adc esp_hw_support esp_timer
             esp_wifi esp_netif esp_event nvs_flash lwip app_update esp_app_format esp_https_ota esp_http_client
)
