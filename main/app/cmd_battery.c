/*
 * cmd_battery.c - 电池相关：电源锁存任务 + "bat" 命令
 * ============================================================================
 * 分为两部分：
 *   1. battery_task：开机任务。负责电池供电时的“电源锁存”，并检测长按
 *      电源键（KEY_BAT 持续为低 6 秒）后断电。
 *   2. cmd_bat："bat vget" 命令，读一次电池电压。
 *
 * 具体的 GPIO/ADC 硬件操作在 drivers/battery.c 里，本文件只做流程控制。
 *
 * 硬件概念：
 *   - KEY_BAT：电源键输入（低有效）。
 *   - BAT_CONTROL：电源锁存输出。电池供电启动时拉高，MCU 才能一直有电；
 *     断电时拉低，释放电源。
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "battery.h"

static const char *TAG = "battery";   /* 日志标签 */

#define BAT_OFF_LOW_MS      6000   /* KEY_BAT 持续低电平 6 秒 => 断电 */
#define BAT_POLL_MS         50     /* 轮询周期（毫秒） */

/* ------------------------------------------------------------------ */
/* 电源控制任务                                                        */
/* ------------------------------------------------------------------ */
void battery_task(void *arg)
{
    /* 1) 配置电源键为输入。 */
    gpio_config_t key_cfg = {
        .pin_bit_mask = (1ULL << KEY_BAT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&key_cfg);

    /* 2) 配置电源锁存控制脚为输出。 */
    gpio_config_t ctrl_cfg = {
        .pin_bit_mask = (1ULL << BAT_CONTROL_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&ctrl_cfg);

    /* 3) 如果是电池供电启动（按键为低），把电源锁存住。 */
    if (gpio_get_level(KEY_BAT_GPIO) == 0) {
        gpio_set_level(BAT_CONTROL_GPIO, 1);
        ESP_LOGI(TAG, "battery boot detected, BAT_CONTROL high (power latched)");
    }

    /* 4) 初始化 ADC，开机先报一次电压。 */
    if (battery_adc_init()) {
        int mv = battery_read_voltage_mv();
        if (mv >= 0) {
            ESP_LOGI(TAG, "battery voltage: %d mV", mv);
        }
    }

    /* 5) 主循环：统计按键持续低电平的时长，够 6 秒就断电。 */
    uint32_t low_ms = 0;
    while (1) {
        if (gpio_get_level(KEY_BAT_GPIO) == 0) {
            low_ms += BAT_POLL_MS;
            if (low_ms >= BAT_OFF_LOW_MS) {
                gpio_set_level(BAT_CONTROL_GPIO, 0);   /* 释放电源 -> 关机 */
                ESP_LOGI(TAG, "KEY_BAT low for %d ms, BAT_CONTROL low (power off)",
                         BAT_OFF_LOW_MS);
                break;
            }
        } else {
            low_ms = 0;   /* 松开按键则重新计时 */
        }
        vTaskDelay(pdMS_TO_TICKS(BAT_POLL_MS));
    }

    vTaskDelete(NULL);
}

/* ------------------------------------------------------------------ */
/* bat <vget> 命令                                                     */
/* ------------------------------------------------------------------ */
static int cmd_bat(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: bat <vget>\r\n");
        printf("  bat vget   Read the battery voltage\r\n");
        return 1;
    }

    const char *sub = argv[1];
    if (strcmp(sub, "vget") == 0) {
        int mv = battery_read_voltage_mv();
        if (mv < 0) {
            printf("Failed to read battery voltage\r\n");
            return 1;
        }
        /* 同时打印 mV 和伏特两种单位，便于直观查看 */
        printf("Battery voltage: %d mV (%d.%03d V)\r\n", mv, mv / 1000, mv % 1000);
        return 0;
    }

    printf("Unknown bat subcommand '%s' (use vget)\r\n", sub);
    return 1;
}

/* "bat" 命令描述表（无 argtable 参数，直接读 argv）。 */
static const cli_cmd_desc_t battery_commands[] = {
    { "bat", "Battery: bat vget (read voltage)", cmd_bat, NULL, 0 },  /* 命令名/帮助/处理函数/无参数表/参数个数 */
};

/* 由 framework/cli.c 调用，注册 "bat" 命令。 */
void battery_register_commands(void)
{
    cli_register_commands(battery_commands,
                          sizeof(battery_commands) / sizeof(battery_commands[0]));
}
