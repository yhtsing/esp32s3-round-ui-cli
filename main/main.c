#include "esp_console.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "commands.h"

#if (CONFIG_ESP_CONSOLE_UART_DEFAULT || CONFIG_ESP_CONSOLE_UART_CUSTOM || \
     CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_USB_CDC)
#define HAS_CONSOLE 1
#else
#define HAS_CONSOLE 0
static const char *TAG = "cli";
#endif

void app_main(void)
{
#if !HAS_CONSOLE
    ESP_LOGE(TAG, "No interactive console enabled in sdkconfig");
    vTaskDelay(pdMS_TO_TICKS(1000));
    esp_restart();
#else
    /* NOTE: esp_console_new_repl_xxx() performs esp_console_init() and
     * registers the 'help' command internally, so we must NOT call
     * esp_console_init() ourselves beforehand. It also spawns the REPL task
     * (which waits until esp_console_start_repl() is called). */
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "cli> ";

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

    /* Register custom commands after the console is initialized.
     * The whole CLI is described by the g_cli_commands table. */
    register_commands(g_cli_commands, g_cli_commands_count);

    /* Start the REPL: the background task begins reading commands */
    ESP_ERROR_CHECK(esp_console_start_repl(repl));
#endif
}
