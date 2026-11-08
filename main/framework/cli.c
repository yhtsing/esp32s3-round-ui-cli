/*
 * cli.c - 串口命令行（REPL）任务
 * ============================================================================
 * 作用：
 *   1. 根据 sdkconfig 里选择的控制台设备（USB-Serial-JTAG / UART / USB-CDC）
 *      创建一个 REPL（Read-Eval-Print Loop，读一行、执行、再等下一条）。
 *   2. 把所有命令（系统命令 + 各模块命令）注册到控制台。
 *   3. 启动 REPL，之后命令的读取/执行由控制台内部任务负责，本任务退出。
 *
 * 参数解析：每条命令怎么解析参数由 framework/commands.c 的表驱动框架完成，
 * 本文件只负责“建环境 + 注册 + 启动”。
 * ============================================================================
 */

#include "esp_console.h"   /* esp_console_* REPL 相关 API */
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"     /* 用 CONFIG_ESP_CONSOLE_xxx 判断控制台类型 */

#include "commands.h"      /* 命令表注册框架 */
#include "cli.h"           /* cli_task 声明和栈/优先级宏 */
#include "app_commands.h"  /* 各模块的命令注册函数汇总 */

/*
 * 判断当前 sdkconfig 是否启用了某种交互式控制台。
 * 如果都没开，就没有串口命令行可用。
 */
#if (CONFIG_ESP_CONSOLE_UART_DEFAULT || CONFIG_ESP_CONSOLE_UART_CUSTOM || \
     CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG || CONFIG_ESP_CONSOLE_USB_CDC)
#define CLI_HAS_CONSOLE 1
#else
#define CLI_HAS_CONSOLE 0
static const char *TAG = "cli";
#endif

/*
 * cli_task - CLI 初始化任务入口。
 *
 * 建好 REPL 环境、注册全部命令、启动 REPL，然后删除自己
 * （命令循环跑在控制台组件自己的任务里）。
 */
void cli_task(void *arg)
{
#if !CLI_HAS_CONSOLE
    /* 没启用控制台：报错并退出 */
    ESP_LOGE(TAG, "No interactive console enabled in sdkconfig");
    vTaskDelete(NULL);
    return;
#else
    esp_console_repl_t *repl = NULL;                                   /* REPL 句柄 */
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "cli> ";   /* 命令行提示符 */

    /* 命令处理函数在这个 REPL 任务里执行；有些命令会调用比较深的驱动栈
     * （I2S、FATFS 等），所以把栈从默认 4KB 提高到 8KB，避免栈溢出。 */
    repl_config.task_stack_size = 8192;

    /* 根据配置的控制台设备类型创建 REPL 环境 */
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

    /* 注册所有命令：系统命令 + 每个模块的命令表。
     * 具体注册函数由 app 层实现，声明都在 app_commands.h。 */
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
    weather_register_commands();

    /* 启动 REPL：控制台内部任务开始读取并执行命令 */
    ESP_ERROR_CHECK(esp_console_start_repl(repl));

    /* 初始化完成，本任务退出（REPL 在自己的任务里继续跑） */
    vTaskDelete(NULL);
#endif
}
