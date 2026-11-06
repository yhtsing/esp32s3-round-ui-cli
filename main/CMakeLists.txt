idf_component_register(
    SRCS
        "app/main.c"
        "framework/commands.c"
        "framework/cli.c"
        "drivers/i2c_bus.c"
        "drivers/tca9554.c"
        "drivers/pcf85063.c"
        "drivers/qmi8658.c"
        "drivers/pcm5101.c"
        "drivers/spd2010.c"
        "drivers/spd2010_panel/esp_lcd_spd2010.c"
        "drivers/battery.c"
        "drivers/dmic.c"
        "drivers/sd_card.c"
        "services/ble.c"
        "services/wifi.c"
        "services/lvgl_port.c"
    INCLUDE_DIRS
        "app"
        "framework"
        "drivers"
        "drivers/spd2010_panel"
        "services"
    REQUIRES
        console driver esp_adc fatfs sdmmc esp_lcd
        chmorgan__esp-audio-player lvgl bt nvs_flash esp_wifi esp_netif)
