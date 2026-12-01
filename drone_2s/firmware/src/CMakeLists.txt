idf_component_register(
    SRCS
        "main.cpp"
        "motors.cpp"
        "battery.cpp"
        "led.cpp"
        "uwb_tag.cpp"
    INCLUDE_DIRS "." "../include"
    REQUIRES DW1000Ng esp_driver_ledc esp_driver_rmt esp_driver_gpio esp_adc esp_hw_support esp_timer
)
