#include <stddef.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"

#include "cli.h"
#include "battery.h"
#include "pcf85063.h"
#include "qmi8658.h"
#include "sd_card.h"
#include "lvgl_port.h"
#include "wifi.h"

static const char *TAG = "app";

/**
 * @brief Description of an application task that app_main() should start.
 */
typedef struct {
    void (*entry)(void *arg); /**< task entry function */
    const char *name;         /**< task name */
    uint32_t stack_size;      /**< stack size in bytes */
    uint32_t priority;        /**< task priority */
    void *arg;                /**< argument passed to entry */
} app_task_desc_t;

/**
 * @brief All application tasks that app_main() starts, in order.
 * Add new long-running tasks here.
 */
static const app_task_desc_t g_tasks[] = {
    { .entry = cli_task, .name = "cli", .stack_size = CLI_TASK_STACK_SIZE,
      .priority = CLI_TASK_PRIORITY, .arg = NULL },
    { .entry = battery_task, .name = "bat", .stack_size = BAT_TASK_STACK_SIZE,
      .priority = BAT_TASK_PRIORITY, .arg = NULL },
    { .entry = pcf85063_task, .name = "rtc", .stack_size = PCF85063_TASK_STACK_SIZE,
      .priority = PCF85063_TASK_PRIORITY, .arg = NULL },
    { .entry = qmi8658_task, .name = "imu", .stack_size = QMI8658_TASK_STACK_SIZE,
      .priority = QMI8658_TASK_PRIORITY, .arg = NULL },
    { .entry = sd_task, .name = "sd", .stack_size = SD_TASK_STACK_SIZE,
      .priority = SD_TASK_PRIORITY, .arg = NULL },
    { .entry = lvgl_start_task, .name = "ui", .stack_size = LVGL_START_TASK_STACK_SIZE,
      .priority = LVGL_START_TASK_PRIORITY, .arg = NULL },
    { .entry = wifi_task, .name = "wifi", .stack_size = WIFI_TASK_STACK_SIZE,
      .priority = WIFI_TASK_PRIORITY, .arg = NULL },
};

void app_main(void)
{
    /* Start every task described by the application task table. */
    for (size_t i = 0; i < sizeof(g_tasks) / sizeof(g_tasks[0]); i++) {
        const app_task_desc_t *t = &g_tasks[i];
        BaseType_t ok = xTaskCreate(t->entry, t->name, t->stack_size,
                                    t->arg, t->priority, NULL);
        if (ok != pdPASS) {
            ESP_LOGE(TAG, "failed to create task '%s'", t->name);
        }
    }

    /* app_main can return; the work now runs in the spawned tasks. */
}
