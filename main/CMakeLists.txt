idf_component_register(SRCS "main.c" "commands.c" "battery.c" "cli.c"
                       INCLUDE_DIRS "."
                       REQUIRES console driver esp_adc)
