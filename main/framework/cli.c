#include "esp_console.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "commands.h"
#include "cli.h"
#include "i2c_bus.h"
#include "pcf85063.h"
#include "battery.h"
#include "tca9554.h"
#include "qmi8658.h"
#include "dmic.h"
#include "sd_card.h"
#include "pcm5101.h"
#include "spd2010.h"
#include "lvgl_port.h"
#include "ble.h"
#include "wifi.h"

#if (CONFIG_ESP_CONSOLE_UART_DEFAULT || CONFIG_ESP_CONSOLE_UART_CUSTOM || \
     CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_USB_CDC)
#define CLI_HAS_CONSOLE 1
#else
#define CLI_HAS_CONSOLE 0
static const char *TAG = "cli";
#endif

void cli_task(void *arg)
{
#if !CLI_HAS_CONSOLE
    ESP_LOGE(TAG, "No interactive console enabled in sdkconfig");
    vTaskDelete(NULL);
    return;
#else
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "cli> ";
    /* Command handlers run inside this REPL task; give it more stack so
     * commands that call deep driver stacks (I2S, FATFS, ...) don't overflow
     * the 4 KB default. */
    repl_config.task_stack_size = 8192;

#if CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG
    esp_console_dev_usb_serial_jtag_config_t dev_config =
        ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_serial_jtag(&dev_config, &repl_config, &repl));
#elif CONFIG_ESP_CONSOLE_USB_CDC
    esp_console_dev_usb_cdc_config_t dev_config = ESP_CONSOLE_DEV_CDC_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_usb_cdc(&dev_config, &repl_config, &repl));
#else
    esp_console_dev_uart_config_t dev_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&dev_config, &repl_config, &repl));
#endif

    /* Register all commands: built-in system commands + one table per module. */
    cli_register_system_commands();
    i2c_register_commands();
    pcf85063_register_commands();
    battery_register_commands();
    tca9554_register_commands();
    qmi8658_register_commands();
    dmic_register_commands();
    sd_register_commands();
    pcm5101_register_commands();
    spd2010_register_commands();
    lvgl_port_register_commands();
    ble_register_commands();
    wifi_register_commands();

    /* Start the REPL: its internal task begins reading commands. */
    ESP_ERROR_CHECK(esp_console_start_repl(repl));

    /* Setup done; the REPL runs in its own internal task. */
    vTaskDelete(NULL);
#endif
}
