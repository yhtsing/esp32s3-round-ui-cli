/*
 * time_sync.c - 网络时间同步（SNTP）：联网后自动对时并写回 PCF85063
 * ============================================================================
 * 流程：
 *   WiFi 拿到 IP -> time_sync_start() 启动 lwIP SNTP（阻塞不占用任务，
 *   由 lwIP 在后台收发包、更新系统时间）-> 每次对时成功触发回调
 *   on_sync_done() -> 用本地时区（UTC+8）分解出年月日时分秒 ->
 *   写回 PCF85063 外置 RTC -> 时间页（每秒读 RTC）立即显示正确时间。
 *
 * 说明：
 *   - lwIP SNTP 由 sdkconfig 的 CONFIG_LWIP_SNTP_MAX_SERVERS 启用
 *     （当前 1 个服务器），对时成功后默认每小时静默重对一次
 *     （CONFIG_LWIP_SNTP_UPDATE_DELAY）。
 *   - 系统时间由 SNTP 自动维护（UTC 纪元秒）；RTC 只在启动与每次
 *     对时成功时写入，I2C 写入开销极小。
 * ============================================================================
 */

#include <time.h>
#include <stdlib.h>

#include "esp_log.h"
#include "esp_sntp.h"

#include "time_sync.h"
#include "pcf85063.h"

static const char *TAG = "time";

/* NTP 服务器与时区（北京时间 UTC+8，POSIX TZ 语法 C<时区名><偏移>）。
 * 如需换服务器，改这里即可（sdkconfig 当前只支持 1 个服务器）。 */
#define TIME_SYNC_NTP_SERVER    "ntp.aliyun.com"
#define TIME_SYNC_TZ            "CST-8"

static bool s_started;      /* SNTP 是否已启动（防止重复启动） */
static bool s_first_logged; /* 是否已打印过第一条对时结果（避免每小时刷日志） */

/* SNTP 每次对时成功都会回调（SNTP 任务上下文，含启动后的首次同步）。
 * 这里把网络时间换算成北京时间写回外置 RTC。 */
static void on_sync_done(struct timeval *tv)
{
    struct tm lt;
    localtime_r(&tv->tv_sec, &lt);

    pcf85063_time_t rtc = {
        .year    = (uint16_t)(lt.tm_year + 1900),
        .month   = (uint8_t)(lt.tm_mon + 1),      /* 0..11 -> 1..12 */
        .day     = (uint8_t)lt.tm_mday,
        .weekday = (uint8_t)lt.tm_wday,           /* 0=Sunday，与驱动约定一致 */
        .hour    = (uint8_t)lt.tm_hour,
        .minute  = (uint8_t)lt.tm_min,
        .second  = (uint8_t)lt.tm_sec,
    };

    if (pcf85063_set_time(&rtc) != ESP_OK) {
        ESP_LOGW(TAG, "failed to write RTC");
        return;
    }
    if (!s_first_logged) {
        s_first_logged = true;
        ESP_LOGI(TAG, "RTC synced: %04d-%02d-%02d %02d:%02d:%02d",
                 rtc.year, rtc.month, rtc.day, rtc.hour, rtc.minute, rtc.second);
    }
}

void time_sync_start(void)
{
    if (s_started) {
        return;
    }

    /* 时区必须在 esp_sntp_init() 之前设置好，回调里的 localtime 才正确。 */
    setenv("TZ", TIME_SYNC_TZ, 1);
    tzset();

    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, TIME_SYNC_NTP_SERVER);
    esp_sntp_set_time_sync_notification_cb(on_sync_done);
    esp_sntp_init();

    s_started = true;
    ESP_LOGI(TAG, "SNTP started (server=%s, tz=%s)", TIME_SYNC_NTP_SERVER,
             TIME_SYNC_TZ);
}

void time_sync_stop(void)
{
    if (!s_started) {
        return;
    }
    esp_sntp_stop();
    s_started = false;
    ESP_LOGI(TAG, "SNTP stopped");
}
