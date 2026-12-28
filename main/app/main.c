/*
 * main.c - 程序入口
 * ============================================================================
 * 这是整个固件的起点：ESP-IDF 启动后会调用 app_main()。
 *
 * 本文件只做一件事：按照 g_tasks[] 表，把各个“常驻任务”创建起来。
 * 具体某个任务做什么、用多少栈、优先级多少，都在 app_tasks.h 里统一定义；
 * 任务的实现则在对应的 app/cmd_xxx.c 里（例如电池任务在 cmd_battery.c）。
 *
 * 这样分层的好处：
 *   - 想加/删一个后台任务，只改这张表即可；
 *   - app_main 本身很短，一眼能看清系统启动了哪些任务。
 * ============================================================================
 */

#include <stddef.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "nvs_flash.h"

#include "app_tasks.h"
#include "i2c_bus.h"

static const char *TAG = "app";   /* 日志标签，串口打印前缀显示为 "app" */

/*
 * 任务描述结构体：描述“要创建的一个任务”。
 * 每一项对应 xTaskCreate() 的一个参数。
 */
typedef struct {
    void (*entry)(void *arg); /* 任务入口函数（任务体） */
    const char *name;         /* 任务名字，可在 tasklist 命令里看到 */
    uint32_t stack_size;      /* 栈大小（字节） */
    uint32_t priority;        /* 任务优先级（数字越大越优先） */
    void *arg;                /* 传给入口函数的参数 */
} app_task_desc_t;

/*
 * 开机要启动的所有任务（按顺序创建）。
 * 新增后台任务时，在这里加一行即可。
 */
static const app_task_desc_t g_tasks[] = {
    /* CLI：串口命令行（REPL） */
    { .entry = cli_task, .name = "cli", .stack_size = CLI_TASK_STACK_SIZE,
      .priority = CLI_TASK_PRIORITY, .arg = NULL },
    /* 电池：电源锁存 + 电压采样 */
    { .entry = battery_task, .name = "bat", .stack_size = BAT_TASK_STACK_SIZE,
      .priority = BAT_TASK_PRIORITY, .arg = NULL },
    /* RTC：实时时钟闹钟中断处理 */
    { .entry = pcf85063_task, .name = "rtc", .stack_size = RTC_TASK_STACK_SIZE,
      .priority = RTC_TASK_PRIORITY, .arg = NULL },
    /* IMU：加速度计/陀螺仪中断轮询 */
    { .entry = qmi8658_task, .name = "imu", .stack_size = IMU_TASK_STACK_SIZE,
      .priority = IMU_TASK_PRIORITY, .arg = NULL },
    /* SD 卡：热插拔检测 + 自动挂载/卸载 */
    { .entry = sd_task, .name = "sd", .stack_size = SD_TASK_STACK_SIZE,
      .priority = SD_TASK_PRIORITY, .arg = NULL },
    /* BLE：开机启动蓝牙广播与 GATT 服务（含手机设置 RTC 时间） */
    { .entry = ble_task, .name = "ble", .stack_size = BLE_TASK_STACK_SIZE,
      .priority = BLE_TASK_PRIORITY, .arg = NULL },
    /* UI：初始化 LCD + LVGL 并显示应用主界面（时间+IMU / 音乐 / 图库） */
    { .entry = lvgl_start_task, .name = "ui", .stack_size = LVGL_TASK_STACK_SIZE,
      .priority = LVGL_TASK_PRIORITY, .arg = NULL },
    /* WiFi：开机初始化并自动连接已保存的热点 */
    { .entry = wifi_task, .name = "wifi", .stack_size = WIFI_TASK_STACK_SIZE,
      .priority = WIFI_TASK_PRIORITY, .arg = NULL },
    /* 天气：联网后自动拉取实时天气（时钟页显示） */
    { .entry = weather_task, .name = "wth", .stack_size = WEATHER_TASK_STACK_SIZE,
      .priority = WEATHER_TASK_PRIORITY, .arg = NULL },
};

/*
 * app_main - ESP-IDF 的应用入口。
 *
 * 遍历任务表，逐个创建 FreeRTOS 任务；创建失败只打印错误，不中断启动。
 * 所有任务创建完后函数直接返回（实际工作都在各任务里持续运行）。
 */
void app_main(void)
{
    /* 在创建任何任务之前先初始化 NVS（WiFi / BLE 均依赖 NVS，避免并发初始化竞态） */
    esp_err_t nvs_err = nvs_flash_init();
    if (nvs_err == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvs_err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        nvs_err = nvs_flash_init();
    }
    if (nvs_err != ESP_OK) {
        ESP_LOGE(TAG, "failed to initialize NVS: %s", esp_err_to_name(nvs_err));
    }

    /* 在创建任何任务之前先初始化共享 I2C 总线，避免多任务并发初始化竞态 */
    if (i2c_bus_init() != ESP_OK) {
        ESP_LOGE(TAG, "failed to initialize shared I2C bus");
    }

    for (size_t i = 0; i < sizeof(g_tasks) / sizeof(g_tasks[0]); i++) {
        const app_task_desc_t *t = &g_tasks[i];
        BaseType_t ok = xTaskCreate(t->entry, t->name, t->stack_size,
                                    t->arg, t->priority, NULL);
        if (ok != pdPASS) {
            ESP_LOGE(TAG, "failed to create task '%s'", t->name);
        }
    }
}
