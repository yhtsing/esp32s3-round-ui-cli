/*
 * weather.c - 实时天气（Open-Meteo）：地点设定 + NVS 持久化 + 后台刷新
 * ============================================================================
 * 数据源：https://open-meteo.com （免费、无 key、支持 HTTPS）
 *   1. 地理编码：geocoding-api.open-meteo.com/v1/search?name=<关键词>
 *      返回候选（名称/省市/国家/经纬度），用于把 CLI 输入的关键词变成坐标；
 *      输入存在歧义（如"朝阳"）时，通过打印候选列表让用户按序号选定。
 *   2. 实时天气：api.open-meteo.com/v1/forecast?latitude=..&longitude=..
 *      取 current 节点的气温/湿度/天况代码/风速。
 *
 * 设计要点：
 *   - HTTP 请求在独立的低优先级任务里做（TLS 握手较重，绝不能在 LVGL
 *     任务或 CLI REPL 里同步做——会卡 UI/卡控制台）。
 *   - 定位/刷新结果存 NVS，重启后自动恢复地点并继续刷新。
 *   - 快照读写用 portMUX 自旋锁保护（写少读多，临界区极短）。
 * ============================================================================
 */

#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "esp_log.h"
#include "esp_err.h"
#include "esp_heap_caps.h"

#include "nvs.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"

#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "cJSON.h"

#include "wifi.h"
#include "weather.h"

static const char *TAG = "weather";

/* Open-Meteo 接口地址（%s/%f 由调用侧填充） */
#define GEO_URL_FMT \
    "https://geocoding-api.open-meteo.com/v1/search?name=%s&count=5&language=en&format=json"
#define FORECAST_URL_FMT \
    "https://api.open-meteo.com/v1/forecast?latitude=%.4f&longitude=%.4f" \
    "&current=temperature_2m,relative_humidity_2m,weather_code,wind_speed_10m"

/* 刷新节奏：
 *   - 正常：每 30 分钟一次；
 *   - 未联网 / 未设地点：不主动刷新，一直等"联网成功"事件（见 wifi.c 会
 *     调用 weather_trigger_refresh()）；
 *   - 已联网但本次拉取失败：10 分钟后再重试。 */
#define REFRESH_PERIOD_MS   (30 * 60 * 1000)
#define FAIL_RETRY_MS       (10 * 60 * 1000)
#define IDLE_WAIT_MS        (24 * 60 * 60 * 1000)   /* 无网/无地点时"无限"等待 */

#define HTTP_BUF_SIZE       8192

/* NVS 存储（namespace "weather"） */
#define WEATHER_NVS_NS      "weather"
#define NVS_KEY_LAT         "lat"
#define NVS_KEY_LON         "lon"
#define NVS_KEY_NAME        "name"

/* 事件组 bit：外部请求立刻刷新 */
#define EV_FETCH            BIT0

/* 地点查找的实际执行体（定义在文件后半部分，前向声明供任务循环调用） */
static void loc_lookup_internal(const char *query, int pick);

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */
static bool  s_loc_valid;                 /* 位置已设定 */
static float s_lat, s_lon;                /* 坐标 */
static char  s_place[33];                 /* 地点显示名 */

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static weather_snapshot_t s_snap;         /* 最新天气快照 */

static EventGroupHandle_t s_evt;          /* 定时器/触发事件 */
static weather_update_cb_t s_update_cb;   /* 快照更新/清除后的通知回调（UI 注册） */

/* CLI 递交的地点查找请求：HTTP/TLS 全部移交天气任务执行
 * （REPL 任务栈只有 8KB，不足以安全地跑一次 mbedtls 握手）。 */
static struct {
    bool pending;              /* 有待处理的查找请求 */
    int  pick;                 /* 0=只列候选；>=1=选定候选 */
    char query[64];            /* 查找关键词 */
} s_loc_req;

/* ------------------------------------------------------------------ */
/* URL 编码（汉字转 %XX、空格转 %20）                                  */
/* ------------------------------------------------------------------ */
static void url_encode(const char *src, char *dst, size_t dst_size)
{
    static const char hex[] = "0123456789ABCDEF";
    size_t d = 0;
    for (; *src != '\0' && d + 4 < dst_size; src++) {
        unsigned char c = (unsigned char)*src;
        if ((c >= 'A' && c <= 'Z') || (c >= 'a' && c <= 'z') ||
            (c >= '0' && c <= '9') || c == '-' || c == '_' ||
            c == '.' || c == '~') {
            dst[d++] = (char)c;
        } else if (c == ' ') {
            dst[d++] = '%'; dst[d++] = '2'; dst[d++] = '0';
        } else {
            dst[d++] = '%'; dst[d++] = hex[c >> 4]; dst[d++] = hex[c & 0x0F];
        }
    }
    dst[d] = '\0';
}

/* ------------------------------------------------------------------ */
/* 内存辅助                                                            */
/* ------------------------------------------------------------------ */

/* 8KB 响应缓冲优先放 PSRAM，其次才用内部 RAM：
 * 内部 RAM 还要留给 DMA / LVGL / WiFi / BLE，以及 TLS 握手栈；不要把 8KB
 * 大块缓冲钉死在内部堆里（否则会加剧碎片，导致 mbedtls_ssl_setup 分配失败）。 */
static char *weather_buf_alloc(void)
{
    char *buf = heap_caps_malloc(HTTP_BUF_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (buf == NULL) {
        buf = heap_caps_malloc(HTTP_BUF_SIZE, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    return buf;
}

/* 打印当前内部 RAM / PSRAM 的空闲与最大连续块，便于定位 TLS/HTTP 失败原因 */
static void weather_log_heap(const char *what)
{
    ESP_LOGW(TAG, "%s: heap int free=%u largest=%u | psram free=%u largest=%u",
             what,
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
}

/* ------------------------------------------------------------------ */
/* HTTP GET（TLS 走系统证书 bundle）                                   */
/* ------------------------------------------------------------------ */

/* 单次尝试 GET；成功返回 true 并填好 out */
static bool http_get_once(const char *url, char *out, size_t out_size)
{
    esp_http_client_config_t cfg = {
        .url = url,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .timeout_ms = 10000,
        .buffer_size = 2048,
        .buffer_size_tx = 1024,
    };

    esp_http_client_handle_t cli = esp_http_client_init(&cfg);
    if (cli == NULL) {
        return false;
    }
    esp_http_client_set_header(cli, "Accept", "application/json");

    bool ok = false;
    if (esp_http_client_open(cli, 0) == ESP_OK) {
        esp_http_client_fetch_headers(cli);
        int status = esp_http_client_get_status_code(cli);
        if (status == 200) {
            int total = 0;
            int n;
            while ((n = esp_http_client_read(cli, out + total,
                                             (int)(out_size - total - 1))) > 0) {
                total += n;
                if ((size_t)total >= out_size - 1) {
                    break;
                }
            }
            out[total] = '\0';
            ok = total > 0;
        }
        esp_http_client_close(cli);
    }
    esp_http_client_cleanup(cli);
    return ok;
}

/* 带一次自动重试：ESP32 WiFi 默认处于省电模式，TLS 建连偶发超时，
 * 一次重试（间隔 500ms）通常即可成功。 */
static bool http_get_json(const char *url, char *out, size_t out_size)
{
    if (http_get_once(url, out, out_size)) {
        return true;
    }
    vTaskDelay(pdMS_TO_TICKS(500));
    return http_get_once(url, out, out_size);
}

/* ------------------------------------------------------------------ */
/* cJSON 辅助                                                          */
/* ------------------------------------------------------------------ */
static const char *json_str_or(cJSON *obj, const char *key, const char *fallback)
{
    const char *v = cJSON_GetStringValue(cJSON_GetObjectItem(obj, key));
    return v ? v : fallback;
}

static double json_num_or(cJSON *obj, const char *key, double fallback)
{
    cJSON *it = cJSON_GetObjectItem(obj, key);
    return (it != NULL && cJSON_IsNumber(it)) ? cJSON_GetNumberValue(it) : fallback;
}

/* ------------------------------------------------------------------ */
/* NVS 保存/加载/清除地点                                              */
/* ------------------------------------------------------------------ */
static void nvs_save_loc(void)
{
    nvs_handle_t h;
    if (nvs_open(WEATHER_NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(TAG, "nvs open failed");
        return;
    }
    char lat[16], lon[16];
    snprintf(lat, sizeof(lat), "%.6f", s_lat);
    snprintf(lon, sizeof(lon), "%.6f", s_lon);
    nvs_set_str(h, NVS_KEY_LAT, lat);
    nvs_set_str(h, NVS_KEY_LON, lon);
    nvs_set_str(h, NVS_KEY_NAME, s_place);
    nvs_commit(h);
    nvs_close(h);
}

static bool nvs_load_loc(void)
{
    nvs_handle_t h;
    if (nvs_open(WEATHER_NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return false;
    }
    char lat[16] = {0}, lon[16] = {0};
    size_t l1 = sizeof(lat), l2 = sizeof(lon), l3 = sizeof(s_place);
    bool ok = nvs_get_str(h, NVS_KEY_LAT, lat, &l1) == ESP_OK &&
              nvs_get_str(h, NVS_KEY_LON, lon, &l2) == ESP_OK &&
              nvs_get_str(h, NVS_KEY_NAME, s_place, &l3) == ESP_OK;
    nvs_close(h);
    if (!ok) {
        return false;
    }
    s_lat = strtof(lat, NULL);
    s_lon = strtof(lon, NULL);
    s_loc_valid = true;
    return true;
}

/* ------------------------------------------------------------------ */
/* WMO 天况代码 -> 英文短词（UI 与 CLI 共用；Montserrat 无中文/图标）   */
/* ------------------------------------------------------------------ */
const char *weather_code_desc(int code)
{
    if (code == 0)  return "Clear";
    if (code <= 2)  return "Partly cloudy";
    if (code == 3)  return "Overcast";
    if (code <= 48) return "Fog";
    if (code <= 57) return "Drizzle";
    if (code <= 67) return "Rain";
    if (code <= 77) return "Snow";
    if (code <= 82) return "Showers";
    if (code <= 86) return "Snow showers";
    return "Thunderstorm";
}

/* ------------------------------------------------------------------ */
/* 快照                                                                */
/* ------------------------------------------------------------------ */
/* 通知已注册的回调（在完成数据写入并释放自旋锁之后调用，避免持锁回调） */
static void weather_notify_updated(void)
{
    weather_update_cb_t cb = s_update_cb;
    if (cb != NULL) {
        cb();
    }
}

void weather_set_update_callback(weather_update_cb_t cb)
{
    s_update_cb = cb;
}

static void snap_publish(const weather_snapshot_t *s)
{
    portENTER_CRITICAL(&s_mux);
    s_snap = *s;
    portEXIT_CRITICAL(&s_mux);

    /* 数据已更新：主动通知 UI 刷新一次（weather now / 定时刷新 / 地点选定） */
    weather_notify_updated();
}

bool weather_get_snapshot(weather_snapshot_t *out)
{
    if (out == NULL) {
        return false;
    }
    portENTER_CRITICAL(&s_mux);
    *out = s_snap;
    portEXIT_CRITICAL(&s_mux);
    return out->valid;
}

/* ------------------------------------------------------------------ */
/* 后台任务                                                            */
/* ------------------------------------------------------------------ */

/* 拉取一次实时天气并发布快照 */
static void fetch_now(void)
{
    char url[256];
    snprintf(url, sizeof(url), FORECAST_URL_FMT, s_lat, s_lon);

    char *buf = weather_buf_alloc();
    weather_snapshot_t snap = { .valid = false };
    if (buf == NULL) {
        ESP_LOGW(TAG, "out of mem for http buffer");
        weather_log_heap("fetch_now buf alloc failed");
        return;
    }

    if (!http_get_json(url, buf, HTTP_BUF_SIZE)) {
        ESP_LOGW(TAG, "http request failed (network down / TLS alloc failed?)");
        weather_log_heap("fetch_now http failed");
        free(buf);
        return;
    }

    cJSON *root = cJSON_Parse(buf);
    free(buf);
    if (root == NULL) {
        ESP_LOGW(TAG, "bad json response");
        return;
    }
    cJSON *cur = cJSON_GetObjectItem(root, "current");
    if (!cJSON_IsObject(cur)) {
        ESP_LOGW(TAG, "no 'current' in response");
        cJSON_Delete(root);
        return;
    }

    snap.valid     = true;
    snap.temp_c    = (float)json_num_or(cur, "temperature_2m", 0.0);
    snap.humidity  = (int)json_num_or(cur, "relative_humidity_2m", 0.0);
    snap.wind_kmh  = (float)json_num_or(cur, "wind_speed_10m", 0.0);
    snap.code      = (int)json_num_or(cur, "weather_code", -1.0);
    strncpy(snap.place, s_place, sizeof(snap.place) - 1);
    snap.place[sizeof(snap.place) - 1] = '\0';

    cJSON_Delete(root);

    /* 刷新期间地点可能已被清除（weather off），不要发布过期数据 */
    if (!s_loc_valid) {
        return;
    }

    snap_publish(&snap);
    ESP_LOGD(TAG, "refresh ok: temp=%.1f hum=%d code=%d wind=%.1f",
             snap.temp_c, snap.humidity, snap.code, snap.wind_kmh);
}

/* 常驻循环：不返回 */
void weather_service_run(void)
{
    /* 事件组：让 CLI/其他任务能请求"立刻刷新" */
    if (s_evt == NULL) {
        s_evt = xEventGroupCreate();
    }

    portENTER_CRITICAL(&s_mux);
    s_snap.valid = false;
    portEXIT_CRITICAL(&s_mux);

    /* 开机若有保存的地点，立刻安排一次刷新（等待 WiFi 连上） */
    if (nvs_load_loc()) {
        ESP_LOGI(TAG, "saved location: %s (%.4f, %.4f)", s_place, s_lat, s_lon);
        xEventGroupSetBits(s_evt, EV_FETCH);
    }

    /* 首轮不主动刷新：没有地点或未联网时，等事件（WiFi 连上时 wifi.c 会
     * 调用 weather_trigger_refresh()）即可。 */
    TickType_t wait = pdMS_TO_TICKS(IDLE_WAIT_MS);
    for (;;) {
        /* 等待"刷新"事件或超时；返回值不区分事件/超时 */
        xEventGroupWaitBits(s_evt, EV_FETCH, pdTRUE /* clear */,
                            pdFALSE, wait);

        /* 1) 处理 CLI 递交的地点查找请求（HTTP/TLS 在本任务栈上执行） */
        portENTER_CRITICAL(&s_mux);
        bool has_req = s_loc_req.pending;
        int pick = s_loc_req.pick;
        s_loc_req.pending = false;
        char req_query[64];
        strncpy(req_query, s_loc_req.query, sizeof(req_query) - 1);
        req_query[sizeof(req_query) - 1] = '\0';
        portEXIT_CRITICAL(&s_mux);

        if (has_req) {
            loc_lookup_internal(req_query, pick);
        }

        /* 2) 刷新天气。前置条件不满足就不刷，直接长期等事件：
         *    - 没设地点：不刷（等 weather loc 选定后会触发事件）；
         *    - 未联网：不刷（等 WiFi 拿到 IP 时 wifi.c 触发事件）。 */
        if (!s_loc_valid) {
            wait = pdMS_TO_TICKS(IDLE_WAIT_MS);
            continue;
        }
        if (!wifi_is_connected()) {
            wait = pdMS_TO_TICKS(IDLE_WAIT_MS);
            continue;
        }

        /* 已联网且有地点：拉一次。成功则 30 分钟后再刷；
         * 失败则 10 分钟后再试（超时唤醒后重新判断联网状态）。 */
        fetch_now();
        bool ok = false;
        portENTER_CRITICAL(&s_mux);
        ok = s_snap.valid;
        portEXIT_CRITICAL(&s_mux);

        wait = pdMS_TO_TICKS(ok ? REFRESH_PERIOD_MS : FAIL_RETRY_MS);
    }
}

/* ------------------------------------------------------------------ */
/* 对外：地点设定 / 清除 / 触发刷新                                    */
/* ------------------------------------------------------------------ */
void weather_locate(const char *query, int pick)
{
    /* 只递交请求：HTTP/TLS 在天气任务里执行，避免 REPL 任务栈溢出。
     * 结果（候选列表 / 选定确认）由天气任务随后直接打印。 */
    portENTER_CRITICAL(&s_mux);
    s_loc_req.pending = true;
    s_loc_req.pick = (pick < 0) ? 0 : pick;   /* 允许 0=仅列出候选 */
    strncpy(s_loc_req.query, query, sizeof(s_loc_req.query) - 1);
    s_loc_req.query[sizeof(s_loc_req.query) - 1] = '\0';
    portEXIT_CRITICAL(&s_mux);

    printf("weather: looking up \"%s\" ...\r\n", query);
    weather_trigger_refresh();
}

/* 地点查找的实际执行体（在天气任务 10KB 栈上）。
 * pick=0：只打印候选；pick>=1：选定该候选、存 NVS。
 * 返回后若已选定地点，调用方会立刻拉取一次天气。 */
static void loc_lookup_internal(const char *query, int pick)
{
    /* 1. 编码关键词并请求地理编码 */
    char eq[192];
    url_encode(query, eq, sizeof(eq));

    char *buf = weather_buf_alloc();
    if (buf == NULL) {
        printf("weather: out of mem\r\n");
        weather_log_heap("loc_lookup buf alloc failed");
        return;
    }

    char url[320];
    snprintf(url, sizeof(url), GEO_URL_FMT, eq);
    if (!http_get_json(url, buf, HTTP_BUF_SIZE)) {
        printf("weather: request failed (connect WiFi first: 'wifi sta <ssid> <pwd>')\r\n");
        weather_log_heap("loc_lookup http failed");
        free(buf);
        return;
    }

    cJSON *root = cJSON_Parse(buf);
    if (root == NULL) {
        printf("weather: bad response\r\n");
        free(buf);
        return;
    }
    cJSON *results = cJSON_GetObjectItem(root, "results");
    if (!cJSON_IsArray(results) || cJSON_GetArraySize(results) == 0) {
        printf("weather: no match for \"%s\"\r\n", query);
        cJSON_Delete(root);
        free(buf);
        return;
    }

    int n = cJSON_GetArraySize(results);
    if (pick < 1 || pick > n) {
        if (pick > 0) {
            printf("weather: pick %d out of range (1..%d)\r\n", pick, n);
        }
        /* pick==0 表示"只列出候选"，不打印越界报错 */
        printf("weather: %d candidate(s) for \"%s\":\r\n", n, query);
        for (int i = 0; i < n; i++) {
            cJSON *it = cJSON_GetArrayItem(results, i);
            printf("  %d) %-24s %s, %s, %s   (lat %.4f lon %.4f)\r\n",
                   i + 1,
                   json_str_or(it, "name", "?"),
                   json_str_or(it, "admin2", "-"),
                   json_str_or(it, "admin1", "-"),
                   json_str_or(it, "country", "-"),
                   json_num_or(it, "latitude", 0.0),
                   json_num_or(it, "longitude", 0.0));
        }
        printf("select: weather loc %s <n>\r\n", query);
        cJSON_Delete(root);
        free(buf);
        return;
    }

    /* 2. 选定候选：取坐标与显示名，保存并等待同轮调度的立即刷新 */
    cJSON *it = cJSON_GetArrayItem(results, pick - 1);
    s_lat = (float)json_num_or(it, "latitude", 0.0);
    s_lon = (float)json_num_or(it, "longitude", 0.0);
    const char *name = json_str_or(it, "name", "unknown");
    strncpy(s_place, name, sizeof(s_place) - 1);
    s_place[sizeof(s_place) - 1] = '\0';
    s_loc_valid = true;
    cJSON_Delete(root);
    free(buf);

    nvs_save_loc();
    printf("weather: location set: %s (%.4f, %.4f)\r\n", s_place, s_lat, s_lon);
}

void weather_clear(void)
{
    s_loc_valid = false;
    portENTER_CRITICAL(&s_mux);
    s_snap.valid = false;
    s_snap.place[0] = '\0';
    portEXIT_CRITICAL(&s_mux);

    nvs_handle_t h;
    if (nvs_open(WEATHER_NVS_NS, NVS_READWRITE, &h) == ESP_OK) {
        nvs_erase_all(h);
        nvs_commit(h);
        nvs_close(h);
    }
    printf("weather: location cleared\r\n");

    /* 快照已清空：通知 UI 立刻恢复占位显示 */
    weather_notify_updated();
}

void weather_trigger_refresh(void)
{
    if (s_evt != NULL) {
        xEventGroupSetBits(s_evt, EV_FETCH);
    }
}
