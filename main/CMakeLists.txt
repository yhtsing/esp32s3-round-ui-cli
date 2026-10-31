idf_component_register(SRCS "main.c" "commands.c" "battery.c" "cli.c" "i2c_bus.c" "pcf85063.c" "tca9554.c" "qmi8658.c" "dmic.c" "sd_card.c" "pcm5101.c"
                       INCLUDE_DIRS "."
                       REQUIRES console driver esp_adc fatfs sdmmc chmorgan__esp-audio-player)
