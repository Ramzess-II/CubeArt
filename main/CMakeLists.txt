idf_component_register(
    SRCS
        "main.cpp"
        "leds.cpp"
        "button.cpp"
        "power.cpp"
        "settings.cpp"
        "imu.cpp"
        "calibration.cpp"
        "effects.cpp"
        "mode_gravity.cpp"
        "mode_games.cpp"
    INCLUDE_DIRS "."
    PRIV_REQUIRES led_strip I2Cdev MPU6050 driver nvs_flash esp_driver_gpio
)
