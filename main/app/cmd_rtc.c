/*
 * cmd_rtc.c - PCF85063 实时时钟：闹钟任务 + "rtc" 命令
 * ============================================================================
 * 分为两部分：
 *   1. pcf85063_task：等待 RTC 的 INT 引脚中断（闹钟到点触发），读时间并打印。
 *   2. cmd_rtc："rtc get|set|alarm|clear" 命令，读写时间和设置闹钟。
 *
 * 关键概念：
 *   - PCF85063 通过 I2C 访问；时间以 BCD 形式存在寄存器里。
 *   - 闹钟到点时芯片会把 INT 引脚拉低（开漏、低有效），我们用下降沿中断。
 *   - 中断服务函数(ISR)里不能做 I2C 操作，只能“通知任务”，由任务去读时间。
 *   - 具体寄存器操作在 drivers/pcf85063.c。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_log.h"
#include "driver/gpio.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "pcf85063.h"

static const char *TAG = "rtc";   /* 日志标签 */

/* ------------------------------------------------------------------ */
/* 闹钟中断任务                                                        */
/* ------------------------------------------------------------------ */
static TaskHandle_t s_int_task;   /* 等中断的任务句柄，ISR 会通知它 */

/* GPIO 中断服务函数：要尽量短，只负责通知任务（ISR 里不能做 I2C）。 */
static void IRAM_ATTR rtc_isr(void *arg)
{
    BaseType_t higher_prio_woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_int_task, &higher_prio_woken);
    if (higher_prio_woken) {
        portYIELD_FROM_ISR();
    }
}

void pcf85063_task(void *arg)
{
    /* 记住当前任务句柄，中断里用它来唤醒本任务 */
    s_int_task = xTaskGetCurrentTaskHandle();

    /* 初始化 RTC（启动晶振、24 小时制等） */
    pcf85063_init();

    /* INT 引脚：RTC 开漏输出 + 低有效，所以配成带上拉的输入，下降沿中断 */
    gpio_config_t int_cfg = {
        .pin_bit_mask = (1ULL << PCF85063_INT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_NEGEDGE,
    };
    gpio_config(&int_cfg);

    /* 安装 GPIO 中断服务（全局只装一次，重复装会返回 INVALID_STATE，忽略即可） */
    esp_err_t err = gpio_install_isr_service(0);
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGE(TAG, "gpio_install_isr_service failed: %s", esp_err_to_name(err));
    }
    /* 把 INT 引脚绑定到我们的中断处理函数 */
    err = gpio_isr_handler_add(PCF85063_INT_GPIO, rtc_isr, NULL);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "gpio_isr_handler_add failed: %s", esp_err_to_name(err));
    }

    ESP_LOGI(TAG, "task started, INT on GPIO%d (interrupt driven)", PCF85063_INT_GPIO);

    while (1) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        uint8_t ctrl2 = 0;
        if (pcf85063_get_alarm_flag(&ctrl2) == ESP_OK &&
            (ctrl2 & PCF85063_CTRL2_AF)) {
            pcf85063_time_t now;
            if (pcf85063_get_time(&now) == ESP_OK) {
                ESP_LOGI(TAG, "ALARM! %04u-%02u-%02u %02u:%02u:%02u",
                         now.year, now.month, now.day,
                         now.hour, now.minute, now.second);
            } else {
                ESP_LOGI(TAG, "ALARM!");
            }
            pcf85063_clear_alarm();
        } else {
            ESP_LOGW(TAG, "INT fired but no alarm flag set");
        }
    }
}

/* ------------------------------------------------------------------ */
/* rtc <get|set|alarm|clear> 命令                                       */
/* ------------------------------------------------------------------ */
static int cmd_rtc(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: rtc <get|set|alarm|clear> ...\r\n");
        printf("  rtc get\r\n");
        printf("  rtc set <YYYY-MM-DD> <HH:MM:SS> [weekday 0-6]\r\n");
        printf("  rtc alarm <HH:MM:SS>\r\n");
        printf("  rtc clear\r\n");
        return 1;
    }

    const char *sub = argv[1];   /* 子命令：get/set/alarm/clear */

    /* rtc get：读当前时间并打印 */
    if (strcmp(sub, "get") == 0) {
        pcf85063_time_t t;
        if (pcf85063_get_time(&t) != ESP_OK) {
            printf("RTC read failed\r\n");
            return 1;
        }
        printf("RTC: %04u-%02u-%02u %02u:%02u:%02u weekday=%u running=%d\r\n",
               t.year, t.month, t.day, t.hour, t.minute, t.second, t.weekday,
               pcf85063_is_running());
        return 0;
    }

    if (strcmp(sub, "set") == 0) {
        if (argc < 4) {
            printf("Usage: rtc set <YYYY-MM-DD> <HH:MM:SS> [weekday 0-6]\r\n");
            return 1;
        }
        pcf85063_time_t t = {0};
        int y = 0, mo = 0, d = 0, h = 0, mi = 0, s = 0;
        if (sscanf(argv[2], "%d-%d-%d", &y, &mo, &d) != 3 ||
            sscanf(argv[3], "%d:%d:%d", &h, &mi, &s) != 3) {
            printf("Invalid date/time format\r\n");
            return 1;
        }
        t.year = (uint16_t)y;
        t.month = (uint8_t)mo;
        t.day = (uint8_t)d;
        t.hour = (uint8_t)h;
        t.minute = (uint8_t)mi;
        t.second = (uint8_t)s;
        t.weekday = (argc >= 5) ? (uint8_t)strtol(argv[4], NULL, 0) : 0;
        if (pcf85063_set_time(&t) != ESP_OK) {
            printf("RTC set failed\r\n");
            return 1;
        }
        printf("RTC time set: %04u-%02u-%02u %02u:%02u:%02u\r\n",
               t.year, t.month, t.day, t.hour, t.minute, t.second);
        return 0;
    }

    if (strcmp(sub, "alarm") == 0) {
        if (argc < 3) {
            printf("Usage: rtc alarm <HH:MM:SS>\r\n");
            return 1;
        }
        pcf85063_time_t t = { .hour = 0xFF, .minute = 0xFF, .second = 0xFF,
                              .day = 0xFF, .weekday = 0xFF };
        int h = 0, mi = 0, s = 0;
        if (sscanf(argv[2], "%d:%d:%d", &h, &mi, &s) != 3) {
            printf("Invalid alarm time format\r\n");
            return 1;
        }
        t.hour = (uint8_t)h;
        t.minute = (uint8_t)mi;
        t.second = (uint8_t)s;
        if (pcf85063_set_alarm(&t) != ESP_OK) {
            printf("RTC alarm set failed\r\n");
            return 1;
        }
        printf("RTC alarm set for %02d:%02d:%02d\r\n", h, mi, s);
        return 0;
    }

    if (strcmp(sub, "clear") == 0) {
        if (pcf85063_clear_alarm() != ESP_OK) {
            printf("RTC clear failed\r\n");
            return 1;
        }
        printf("RTC alarm flag cleared\r\n");
        return 0;
    }

    printf("Unknown rtc subcommand '%s' (use get|set|alarm|clear)\r\n", sub);
    return 1;
}

/* "rtc" 命令描述表。 */
static const cli_cmd_desc_t rtc_commands[] = {
    { "rtc", "RTC: get | set <YYYY-MM-DD> <HH:MM:SS> [wd] | alarm <HH:MM:SS> | clear",
      cmd_rtc, NULL, 0 },
};

/* 由 framework/cli.c 调用，注册 "rtc" 命令。 */
void pcf85063_register_commands(void)
{
    cli_register_commands(rtc_commands, sizeof(rtc_commands) / sizeof(rtc_commands[0]));
}
