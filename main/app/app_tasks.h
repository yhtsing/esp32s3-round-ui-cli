/*
 * app_tasks.h - 后台任务汇总
 * ============================================================================
 * 这里集中定义“有哪些常驻任务”以及它们的栈大小/优先级，并声明任务入口函数。
 * main.c 的 g_tasks[] 表会用到这些宏和函数声明；任务的实现分布在 app/cmd_*.c。
 *
 * 为什么要集中在这里？
 *   - 栈和优先级是比较敏感的调参项，集中定义便于统一查看和修改；
 *   - 各驱动/服务层不再关心“怎么创建任务”，只提供干活的函数。
 * ============================================================================
 */
#pragma once

#include "cli.h"   /* CLI_TASK_STACK_SIZE / CLI_TASK_PRIORITY */

/* 电池任务：电源锁存 + 电压采样 */
#define BAT_TASK_STACK_SIZE           4096
#define BAT_TASK_PRIORITY             2

/* RTC 任务：等待闹钟中断 */
#define RTC_TASK_STACK_SIZE           4096
#define RTC_TASK_PRIORITY             2

/* IMU 任务：轮询 INT1/INT2 并上报姿态事件 */
#define IMU_TASK_STACK_SIZE           4096
#define IMU_TASK_PRIORITY             2

/* SD 卡任务：热插拔检测 */
#define SD_TASK_STACK_SIZE            4096
#define SD_TASK_PRIORITY              2

/* LVGL 启动任务：初始化屏幕和界面 */
/* UI：开机初始化 LCD+LVGL 并现场构建主界面（构建期局部变量较多） */
#define LVGL_TASK_STACK_SIZE          (12 * 1024)
#define LVGL_TASK_PRIORITY            2

/* WiFi 启动任务：开机自动连接 */
#define WIFI_TASK_STACK_SIZE          (4 * 1024)
#define WIFI_TASK_PRIORITY            2

/* BLE 启动任务：开机启动蓝牙广播与 GATT 服务（含手机对时） */
#define BLE_TASK_STACK_SIZE           (4 * 1024)
#define BLE_TASK_PRIORITY             2

/* 天气任务：后台 HTTP 拉取实时天气（TLS 握手栈要大） */
#define WEATHER_TASK_STACK_SIZE       (10 * 1024)
#define WEATHER_TASK_PRIORITY         2

/* 各任务入口函数（实现见对应的 app/cmd_*.c） */
void battery_task(void *arg);    /* cmd_battery.c */
void pcf85063_task(void *arg);   /* cmd_rtc.c     */
void qmi8658_task(void *arg);    /* cmd_imu.c     */
void sd_task(void *arg);         /* cmd_sd.c      */
void lvgl_start_task(void *arg); /* cmd_ui.c      */
void wifi_task(void *arg);       /* cmd_wifi.c    */
void ble_task(void *arg);        /* cmd_ble.c     */
void weather_task(void *arg);    /* cmd_weather.c */
