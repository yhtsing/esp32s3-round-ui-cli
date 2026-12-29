#pragma once

#include <stdbool.h>

/**
 * @brief 天气服务（Open-Meteo，免费无需 API key）：
 *        地点经 CLI 设定 -> 后台任务每 30 分钟拉一次实时天气 ->
 *        时钟页读取快照显示。
 *
 * 一次"天气快照"，由后台刷写、UI 定时拷贝读取。
 * 有地点且成功刷到过数据才 valid==true。
 */
typedef struct {
    bool  valid;
    float temp_c;      /* 气温 °C */
    int   humidity;    /* 相对湿度 % */
    float wind_kmh;    /* 风速 km/h */
    int   code;        /* WMO 天况代码（0=晴、3=阴、61=雨...） */
    char  place[33];   /* 地点显示名（英文，Geocoding API 返回） */
} weather_snapshot_t;

/**
 * @brief 按关键词查找地点。
 *  - pick < 0：只打印候选列表（序号/名称/省市国家/坐标）
 *  - pick >= 1：选定第 pick 号候选，坐标与名称存 NVS，并触发一次刷新
 * @param query 关键词（拼音 / 英文 / 中文均可，如 "foshan" / "佛山"）
 */
void weather_locate(const char *query, int pick);

/** @brief 清除已保存的地点（含 NVS；UI 恢复占位显示）。 */
void weather_clear(void);

/** @brief 通知后台任务立刻刷新一次（无地点/未联网则静默等待）。 */
void weather_trigger_refresh(void);

/** @brief WMO 天况代码 -> 英文短词（如 0=Clear、61=Rain），UI 与 CLI 共用。 */
const char *weather_code_desc(int code);

/** @brief 拷贝最新天气快照（任意任务上下文可调用）。 */
bool weather_get_snapshot(weather_snapshot_t *out);

/** @brief 天气数据更新回调类型（成功刷新快照或清除地点时触发）。 */
typedef void (*weather_update_cb_t)(void);

/**
 * @brief 注册天气更新回调（在 weather 任务/CLI 任务上下文调用，回调内
 *        如需访问 LVGL 必须自行加 lvgl_port_lock()）。传 NULL 取消回调。
 */
void weather_set_update_callback(weather_update_cb_t cb);

/** @brief 常驻循环（由 weather_task 调用，不返回）：
 *         加载 NVS 保存的地点，然后按周期/事件刷新天气。 */
void weather_service_run(void);
