/*
 * cmd_system.c - 系统内置命令
 * ============================================================================
 * 提供与具体外设无关的通用命令：
 *   version   打印 IDF 版本和芯片信息
 *   free      查看内部剩余内存
 *   heap      查看整体内存概况（含 PSRAM）
 *   tasklist  列出所有任务及栈使用
 *   restart   软件重启
 *   gpio      读/写某个 GPIO
 *
 * 这些命令原来放在 framework/commands.c 里，现在按分层原则移到 app 层，
 * framework 只保留通用 CLI 引擎。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "esp_heap_caps.h"     /* heap_caps_* 内存查询 */
#include "esp_system.h"        /* esp_restart / esp_get_free_heap_size */
#include "esp_chip_info.h"     /* esp_chip_info 芯片信息 */
#include "driver/gpio.h"       /* GPIO 读写 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"     /* vTaskList */
#include "sdkconfig.h"

#include "commands.h"

#define TASK_LIST_BUF_SIZE  4096   /* tasklist 文本缓冲区大小 */

#if CONFIG_IDF_TARGET_ESP32S3
#define CONSOLE_TARGET_STR "esp32s3"
#else
#define CONSOLE_TARGET_STR "unknown"
#endif

static int cmd_version(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    esp_chip_info_t info;
    esp_chip_info(&info);
    printf("IDF Version : %s\r\n", esp_get_idf_version());
    printf("Chip        : %s, Revision %d\r\n", CONSOLE_TARGET_STR, info.revision);
    printf("Cores       : %d\r\n", info.cores);
    return 0;
}

static int cmd_free(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    multi_heap_info_t info;
    heap_caps_get_info(&info, MALLOC_CAP_8BIT);
    printf("Free heap (internal 8-bit) : %" PRIu32 " bytes\r\n", (uint32_t)info.total_free_bytes);
    printf("Largest free block         : %" PRIu32 " bytes\r\n", (uint32_t)info.largest_free_block);
    return 0;
}

static int cmd_heap(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    printf("Free heap(ram+psram) : %" PRIu32 " bytes\r\n", (uint32_t)esp_get_free_heap_size());
    printf("Free internal heap(ram) : %" PRIu32 " bytes\r\n",
           (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    printf("Largest free block : %" PRIu32 " bytes\r\n",
           (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    return 0;
}

static int cmd_tasklist(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    char *task_list = calloc(1, TASK_LIST_BUF_SIZE);
    if (task_list == NULL) {
        printf("Failed to allocate buffer\r\n");
        return 1;
    }

    printf("%-20s %5s %10s %8s\r\n", "Name", "State", "StackFree", "Prio");
    vTaskList(task_list);
    printf("%s", task_list);

    free(task_list);
    return 0;
}

static int cmd_restart(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    printf("Restarting...\r\n");
    fflush(stdout);
    esp_restart();
    return 0;
}

static int cmd_gpio(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    const char *action = cli_arg_str(0); /* <on|off|read> */
    int pin = cli_arg_int(1);            /* <pin> */

    if (pin < 0 || pin >= GPIO_NUM_MAX) {
        printf("Invalid pin: %d\r\n", pin);
        return 1;
    }

    if (action != NULL && strcmp(action, "read") == 0) {
        /* Do NOT reconfigure the pin: another module may already own it.
         * Just sample the current input level. */
        printf("GPIO%d = %d\r\n", pin, gpio_get_level(pin));
    } else if (action != NULL && strcmp(action, "on") == 0) {
        gpio_config_t cfg = {
            .pin_bit_mask = (1ULL << pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&cfg);
        gpio_set_level(pin, 1);
        printf("GPIO%d set to HIGH\r\n", pin);
    } else if (action != NULL && strcmp(action, "off") == 0) {
        gpio_config_t cfg = {
            .pin_bit_mask = (1ULL << pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&cfg);
        gpio_set_level(pin, 0);
        printf("GPIO%d set to LOW\r\n", pin);
    } else {
        printf("Unknown action '%s' (use on|off|read)\r\n", action ? action : "");
        return 1;
    }
    return 0;
}

static const cli_arg_desc_t gpio_args[] = {
    { CLI_ARG_STR, "<on|off|read>", "Action: set HIGH, set LOW, or read level" },
    { CLI_ARG_INT, "<pin>",         "GPIO number to control" },
};

static const cli_cmd_desc_t s_sys_commands[] = {
    { "version",  "Print chip and IDF version info",         cmd_version,  NULL,      0 },
    { "free",     "Get the current internal free heap size", cmd_free,     NULL,      0 },
    { "heap",     "Get the current overall heap summary",    cmd_heap,     NULL,      0 },
    { "tasklist", "List all running tasks and stack usage",  cmd_tasklist, NULL,      0 },
    { "restart",  "Software reset of the chip",              cmd_restart,  NULL,      0 },
    { "gpio",     "Read or write a GPIO pin",                cmd_gpio,     gpio_args, 2 },
};

void cli_register_system_commands(void)
{
    cli_register_commands(s_sys_commands,
                          sizeof(s_sys_commands) / sizeof(s_sys_commands[0]));
}
