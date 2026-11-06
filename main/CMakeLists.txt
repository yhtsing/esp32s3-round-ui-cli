idf_component_register(SRCS "main.c" "commands.c" "battery.c" "cli.c" "i2c_bus.c" "pcf85063.c" "tca9554.c" "qmi8658.c" "dmic.c" "sd_card.c" "pcm5101.c" "spd2010.c" "spd2010_panel/esp_lcd_spd2010.c" "lvgl_port.c" "ble.c" "wifi.c"
                       INCLUDE_DIRS "." "spd2010_panel"
                       REQUIRES console driver esp_adc fatfs sdmmc esp_lcd chmorgan__esp-audio-player lvgl bt nvs_flash esp_wifi esp_netif)
