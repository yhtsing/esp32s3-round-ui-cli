/*
 * wifi.c - ESP32-S3 CLI 的 WiFi（STA 模式）功能
 * ============================================================================
 * 这个文件实现了：
 *   1. WiFi 的初始化（只需要做一次）
 *   2. 连接指定的 WiFi（SSID + 密码），并可保存到 NVS（掉电不丢）
 *   3. 开机时自动读取 NVS 里保存的 SSID/密码并连接
 *   4. 扫描周围的 WiFi 热点
 *   5. 断线自动重连：状态机 + 指数退避（1 秒 -> 2 -> 4 ... 封顶 10 分钟，
 *      信号类/普通断线无限重试；明确的认证失败 3 次后暂停并上报原因）。
 *      重连由常驻任务里的 wifi_reconnect_loop() 驱动（wifi_task 调用）。
 *
 * 分层说明：本文件只提供 WiFi 服务接口；"wifi" 命令和开机启动任务
 *          已移到 app/cmd_wifi.c。
 *
 * 几个重要概念（新手先读）：
 *   - STA 模式：设备像手机一样去"连接"一个路由器（AP）。
 *       （另一种是 AP 模式：设备自己当热点让别人连，本项目暂用 STA）
 *   - NVS：Flash 上的一块"键值存储"，掉电不丢，用来保存 WiFi 账号密码。
 *   - 事件回调：WiFi 连接是异步的，连上/断开时系统会"通知"我们，
 *       我们注册一个回调函数 wifi_event_handler() 来接收这些通知。
 *   - netif：网络接口，WiFi 连上后要通过 netif 分配 IP 地址。
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "esp_log.h"      /* ESP_LOGI / ESP_LOGE：打印日志 */
#include "esp_wifi.h"     /* WiFi 驱动 API */
#include "esp_event.h"    /* 事件循环（WiFi 事件通过它分发） */
#include "esp_netif.h"    /* 网络接口（分配 IP） */
#include "esp_timer.h"    /* esp_timer_get_time：退避计时用微秒时间戳 */
#include "nvs.h"          /* NVS 键值存储 */
#include "nvs_flash.h"    /* NVS 初始化 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"  /* 事件组：用 bit 表示"已连接/失败"等状态 */
#include "freertos/semphr.h"        /* 互斥锁：保护连接状态机 */

#include "wifi.h"         /* 本模块对外接口 */
#include "time_sync.h"    /* 联网后自动对时（SNTP -> RTC） */
#include "weather.h"      /* 联网成功后触发一次天气刷新 */

/* 日志打印时的标签，日志会显示为 "wifi: ..." */
static const char *TAG = "wifi";

/* ---------------------------------------------------------------------------
 * NVS 存储相关的"命名空间"和"键名"
 * NVS 类似一个字典：namespace 相当于"文件夹"，key 相当于"文件名"。
 * 所以我们把 WiFi 账号密码存在 namespace "wifi_cfg" 下的 "ssid"/"pwd" 两个键。
 * 注意：同一个 key 重复写入是"覆盖"，不会产生多份，所以永远只有一套配置。
 * ------------------------------------------------------------------------- */
#define WIFI_NVS_NAMESPACE   "wifi_cfg"
#define WIFI_NVS_KEY_SSID    "ssid"
#define WIFI_NVS_KEY_PWD     "pwd"

/* ---------------------------------------------------------------------------
 * 事件组用到的 bit（用 1 个 bit 表示一种状态/事件）：
 *   - WIFI_CONNECTED_BIT：已经连上并拿到 IP（供 wifi_wait_connected 等等待）
 *   - WIFI_FAIL_BIT：认证类失败达到上限，重连已暂停（供 wifi_wait_connected 等等待）
 *   - WIFI_EV_STATE_CHANGED：状态或退避时间变化，唤醒重连管理任务
 *   - WIFI_EV_LOCAL_DISCONN：本模块主动 esp_wifi_disconnect() 触发的断开事件已处理
 * BIT0..BIT3 是 FreeRTOS 提供的宏。
 * ------------------------------------------------------------------------- */
#define WIFI_CONNECTED_BIT    BIT0
#define WIFI_FAIL_BIT         BIT1
#define WIFI_EV_STATE_CHANGED BIT2
#define WIFI_EV_LOCAL_DISCONN BIT3

#define WIFI_SCAN_MAX_AP      20   /* 扫描结果最多显示多少个热点 */
#define WIFI_AUTH_FAIL_MAX    3    /* 明确的认证失败累计几次后暂停自动重连 */
#define WIFI_BACKOFF_MAX_MS   (10 * 60 * 1000)   /* 退避封顶 10 分钟 */
#define WIFI_STABLE_MS        (10 * 1000)        /* 连上稳定 10 秒后才重置退避计数 */
#define WIFI_CONNECT_TIMEOUT_MS 20000            /* 单次连接 20 秒无结果则强制重试 */

/* ---------------------------------------------------------------------------
 * 模块内部的状态变量（都以 s_ 开头，表示 static/本文件私有）
 * 连接状态机相关变量由 s_lock 互斥锁保护（事件回调 / 管理任务 / 调用者并发访问）。
 * ------------------------------------------------------------------------- */
static bool s_netif_ready;    /* 网络接口是否已初始化 */
static bool s_wifi_ready;     /* WiFi 驱动是否已初始化 */
static bool s_nvs_ready;      /* NVS 是否已初始化 */
static bool s_connected;      /* 当前是否已连接（拿到 IP 才算真正连上） */

static SemaphoreHandle_t s_lock;        /* 保护下面这些状态变量 */
static wifi_state_t s_state = WIFI_STATE_IDLE;  /* 当前连接/重连状态 */
static int  s_last_reason;              /* 最近一次 STA_DISCONNECTED 的 reason 码 */
static uint8_t s_attempts;              /* 本轮失败次数（决定退避时长） */
static uint8_t s_auth_fail_count;       /* 连续"明确认证失败"次数 */
static int64_t s_next_retry_us;         /* BACKOFF：下次重试的绝对时间（us，0=无） */
static int64_t s_connected_since_us;    /* 本次连上（GOT_IP）的时间（us） */
static int64_t s_connecting_since_us;   /* 本次发起连接的时间（us，CONNECTING 超时保护） */
static int  s_ignore_disconnect;        /* 需要忽略的 STADISCONNECTED 事件个数 */

static char s_ip[16];         /* 当前 IP 字符串，例如 "192.168.1.23" */
static char s_cur_ssid[33];   /* 当前正在使用/已连接的 SSID（WiFi 名最长 32 字节 +1 结束符） */
static char s_cur_pwd[65];    /* 当前密码（WiFi 密码最长 64 字节 +1 结束符） */

static EventGroupHandle_t s_wifi_event_group;  /* 事件组句柄 */
static esp_netif_t *s_netif;                   /* 网络接口句柄 */

/* ===========================================================================
 * 第一部分：NVS 读写辅助函数
 * =========================================================================== */

/*
 * 确保 NVS 已初始化（只初始化一次）。
 * NVS 是 WiFi 保存账号密码、以及 WiFi 驱动自己存配置所必需的。
 * 如果 Flash 里的 NVS 分区版本不对或没有空页，需要先擦除再重新初始化。
 */
static esp_err_t nvs_ensure(void)
{
    if (s_nvs_ready) {
        return ESP_OK;   /* 已经初始化过就直接返回，避免重复初始化 */
    }

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* 这两种错误表示 NVS 分区状态异常，擦掉重建 */
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err == ESP_OK) {
        s_nvs_ready = true;   /* 记住已初始化，下次直接返回 */
    }
    return err;
}

/*
 * 把 SSID 和密码保存到 NVS（覆盖旧值）。
 * 流程：打开 namespace -> 写入 ssid -> 写入 pwd -> commit 提交 -> 关闭。
 * 注意：nvs_set_str 只是写到内存缓存，必须调用 nvs_commit 才会真正落盘。
 */
static esp_err_t nvs_save_credentials(const char *ssid, const char *pwd)
{
    esp_err_t err = nvs_ensure();
    if (err != ESP_OK) {
        return err;
    }

    nvs_handle_t h;   /* NVS 句柄，相当于"打开的文件" */
    err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }

    err = nvs_set_str(h, WIFI_NVS_KEY_SSID, ssid);
    if (err == ESP_OK) {
        err = nvs_set_str(h, WIFI_NVS_KEY_PWD, pwd);
    }
    if (err == ESP_OK) {
        err = nvs_commit(h);   /* 提交，确保写入 Flash */
    }
    nvs_close(h);              /* 用完记得关闭句柄 */
    return err;
}

/*
 * 从 NVS 读取 SSID 和密码。
 * 读之前需要传入缓冲区地址和它的大小，NVS 会把内容拷进缓冲区。
 * 如果 NVS 里没有存过，会返回 ESP_ERR_NVS_NOT_FOUND。
 */
static esp_err_t nvs_load_credentials(char *ssid, size_t ssid_len,
                                      char *pwd, size_t pwd_len)
{
    esp_err_t err = nvs_ensure();
    if (err != ESP_OK) {
        return err;
    }

    nvs_handle_t h;
    err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READONLY, &h);   /* 只读方式打开 */
    if (err != ESP_OK) {
        return err;
    }

    size_t len = ssid_len;   /* len 是"传入缓冲区大小"，NVS 会改成"实际读取长度" */
    err = nvs_get_str(h, WIFI_NVS_KEY_SSID, ssid, &len);
    if (err == ESP_OK) {
        len = pwd_len;
        err = nvs_get_str(h, WIFI_NVS_KEY_PWD, pwd, &len);
    }
    nvs_close(h);
    return err;
}

/* 删除 NVS 里保存的 SSID 和密码（用于 "wifi clear" 命令） */
static esp_err_t nvs_clear_credentials(void)
{
    esp_err_t err = nvs_ensure();
    if (err != ESP_OK) {
        return err;
    }

    nvs_handle_t h;
    err = nvs_open(WIFI_NVS_NAMESPACE, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }

    nvs_erase_key(h, WIFI_NVS_KEY_SSID);
    nvs_erase_key(h, WIFI_NVS_KEY_PWD);
    err = nvs_commit(h);
    nvs_close(h);
    return err;
}

/* ===========================================================================
 * 第一部分补充：重连状态机辅助函数
 * =========================================================================== */

/* 加锁/解锁（初始化前 s_lock 可能还是 NULL，此时直接跳过） */
static void wifi_lock(void)
{
    if (s_lock != NULL) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
}

static void wifi_unlock(void)
{
    if (s_lock != NULL) {
        xSemaphoreGive(s_lock);
    }
}

/* 断开原因码 -> 人类可读说明（供日志 / wifi status / BLE 状态使用） */
const char *wifi_reason_text(int reason)
{
    switch (reason) {
    case WIFI_REASON_AUTH_FAIL:
        return "auth failed: wrong password or security mismatch";
    case WIFI_REASON_802_1X_AUTH_FAILED:
        return "802.1X auth failed";
    case WIFI_REASON_CIPHER_SUITE_REJECTED:
        return "cipher suite rejected: security mismatch";
    case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
        return "AP security mode not compatible";
    case WIFI_REASON_BAD_CIPHER_OR_AKM:
        return "bad cipher/AKM: security mismatch";
    case WIFI_REASON_AKMP_INVALID:
        return "invalid AKMP: security mismatch";
    case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
        return "4-way handshake timeout (wrong password or weak signal)";
    case WIFI_REASON_HANDSHAKE_TIMEOUT:
        return "handshake timeout (wrong password or weak signal)";
    case WIFI_REASON_MIC_FAILURE:
        return "MIC failure (wrong password or security issue)";
    case WIFI_REASON_SA_QUERY_TIMEOUT:
        return "SA query timeout (weak signal)";
    case WIFI_REASON_NO_AP_FOUND:
        return "AP not found (weak signal / wrong SSID / 5GHz-only AP?)";
    case WIFI_REASON_NO_AP_FOUND_IN_AUTHMODE_THRESHOLD:
        return "AP found but authmode below threshold";
    case WIFI_REASON_NO_AP_FOUND_IN_RSSI_THRESHOLD:
        return "AP found but RSSI below threshold (weak signal)";
    case WIFI_REASON_BEACON_TIMEOUT:
        return "beacon timeout (weak signal)";
    case WIFI_REASON_AUTH_EXPIRE:
        return "auth timeout (weak signal)";
    case WIFI_REASON_ASSOC_FAIL:
        return "association failed (weak signal or AP busy)";
    case WIFI_REASON_CONNECTION_FAIL:
        return "connection failed (weak signal or AP issue)";
    case WIFI_REASON_DISASSOC_DUE_TO_INACTIVITY:
        return "inactivity timeout";
    case WIFI_REASON_AUTH_LEAVE:
        return "left AP (deauth)";
    case WIFI_REASON_ASSOC_LEAVE:
        return "left AP (disassoc)";
    case WIFI_REASON_ROAMING:
        return "roaming";
    case WIFI_REASON_AP_INITIATED:
        return "AP initiated disconnect";
    case WIFI_REASON_PEER_INITIATED:
        return "peer initiated disconnect";
    case WIFI_REASON_AP_TSF_RESET:
        return "AP TSF reset";
    case WIFI_REASON_MISSING_ACKS:
        return "missing ACKs (weak signal)";
    case WIFI_REASON_EXCEEDED_TXOP:
        return "exceeded TXOP (weak signal)";
    case WIFI_REASON_TIMEOUT:
        return "timeout (weak signal)";
    default:
        return "disconnected";
    }
}

/* 是否属于"明确的认证/安全配置失败"（累计 3 次后暂停自动重连） */
static bool wifi_reason_is_auth(int reason)
{
    switch (reason) {
    case WIFI_REASON_AUTH_FAIL:
    case WIFI_REASON_802_1X_AUTH_FAILED:
    case WIFI_REASON_CIPHER_SUITE_REJECTED:
    case WIFI_REASON_NO_AP_FOUND_W_COMPATIBLE_SECURITY:
    case WIFI_REASON_BAD_CIPHER_OR_AKM:
    case WIFI_REASON_AKMP_INVALID:
        return true;
    default:
        return false;
    }
}

/*
 * 指数退避：第 1 次失败等 1s，第 2 次 2s，第 3 次 4s ... 依次翻倍，
 * 封顶 10 分钟（1,2,4,8,16,32,64,128,256,512,600,600... 秒）。
 */
static uint32_t wifi_backoff_ms(uint8_t attempt)
{
    uint32_t ms = 1000;
    for (uint8_t i = 1; i < attempt; i++) {
        if (ms >= WIFI_BACKOFF_MAX_MS / 2) {
            return WIFI_BACKOFF_MAX_MS;
        }
        ms *= 2;
    }
    return ms > WIFI_BACKOFF_MAX_MS ? WIFI_BACKOFF_MAX_MS : ms;
}

/* 状态枚举报 -> 文本 */
const char *wifi_state_text(wifi_state_t state)
{
    switch (state) {
    case WIFI_STATE_OFF:         return "off";
    case WIFI_STATE_IDLE:        return "idle";
    case WIFI_STATE_CONNECTING:  return "connecting";
    case WIFI_STATE_CONNECTED:   return "connected";
    case WIFI_STATE_BACKOFF:     return "backoff";
    case WIFI_STATE_AUTH_FAILED: return "auth_failed";
    default:                     return "unknown";
    }
}

/* 状态快照查询（CLI / BLE 状态特征使用） */
bool wifi_get_status(wifi_status_t *out)
{
    if (out == NULL) {
        return false;
    }
    memset(out, 0, sizeof(*out));

    wifi_lock();
    out->state = s_state;
    out->last_reason = s_last_reason;
    out->attempts = s_attempts;
    if (s_state == WIFI_STATE_BACKOFF && s_next_retry_us > 0) {
        int64_t remain_us = s_next_retry_us - esp_timer_get_time();
        out->next_retry_ms = remain_us > 0
                                 ? (uint32_t)((remain_us + 999) / 1000)
                                 : 0;
    }
    snprintf(out->ssid, sizeof(out->ssid), "%s", s_cur_ssid);
    snprintf(out->ip, sizeof(out->ip), "%s", s_ip);
    bool ready = s_wifi_ready;
    wifi_unlock();
    return ready;
}

/* ===========================================================================
 * 第二部分：WiFi 事件回调
 * ---------------------------------------------------------------------------
 * WiFi 连接是"异步"的：我们调用 esp_wifi_connect() 只是"发起"连接，
 * 真正的连接结果会以"事件"的形式回调到这个函数。
 *   - WIFI_EVENT_STA_START      ：WiFi 刚启动（不做连接，由管理逻辑发起）
 *   - WIFI_EVENT_STA_DISCONNECTED：断开连接（按原因决定退避重试/暂停）
 *   - IP_EVENT_STA_GOT_IP       ：成功拿到 IP -> 置为 CONNECTED
 *
 * 重连策略：
 *   - 信号类/普通断线：按 1s..10min 指数退避无限重试；
 *   - 明确的认证失败：同样退避重试，但累计 3 次后转 AUTH_FAILED 暂停，
 *     需要新凭据（wifi sta / BLE 配网）或手动 connect 才会重新开始；
 *   - 主动断开（wifi_disconnect -> OFF）不重试。
 * =========================================================================== */
static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        /* 不再无条件 esp_wifi_connect()：等配置写好后由 wifi_connect()
         * 或重连管理任务发起，避免无凭据时产生一次无意义连接/断开事件。 */
        ESP_LOGI(TAG, "STA started");
        return;
    }

    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)data;
        int reason = ev->reason;
        bool schedule_retry = false;
        uint32_t delay_ms = 0;

        /* 断网后 SNTP 无法发包，先停掉；重连拿到 IP 后会再次启动 */
        time_sync_stop();

        wifi_lock();
        s_connected = false;   /* 标记为未连接 */
        s_ip[0] = '\0';        /* 清空 IP */
        s_connecting_since_us = 0;
        s_connected_since_us = 0;
        xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);

        if (s_ignore_disconnect > 0) {
            /* 这是我们自己调用 esp_wifi_disconnect()（切换 AP/主动断开）触发的 */
            s_ignore_disconnect--;
            ESP_LOGI(TAG, "disconnected locally (reason=%d %s)",
                     reason, wifi_reason_text(reason));
            xEventGroupSetBits(s_wifi_event_group, WIFI_EV_LOCAL_DISCONN);
        } else if (s_state == WIFI_STATE_OFF || s_state == WIFI_STATE_IDLE ||
                   s_state == WIFI_STATE_AUTH_FAILED) {
            /* 主动断开 / 无凭据 / 认证已暂停：不自动重连 */
            s_last_reason = reason;
            ESP_LOGW(TAG, "disconnected (reason=%d %s), state=%s, no retry",
                     reason, wifi_reason_text(reason), wifi_state_text(s_state));
        } else {
            /* CONNECTING 或 CONNECTED 状态下断开：决定重试还是停止 */
            s_last_reason = reason;
            ESP_LOGW(TAG, "disconnected (reason=%d %s)",
                     reason, wifi_reason_text(reason));

            if (wifi_reason_is_auth(reason)) {
                s_auth_fail_count++;
                if (s_auth_fail_count >= WIFI_AUTH_FAIL_MAX) {
                    /* 明确的认证失败达到上限：暂停自动重连，等新凭据/手动 connect */
                    s_state = WIFI_STATE_AUTH_FAILED;
                    s_next_retry_us = 0;
                    s_attempts++;
                    xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
                    ESP_LOGE(TAG, "auth failed %u times -> auto reconnect paused "
                             "(fix password / security mode, then retry)",
                             (unsigned)s_auth_fail_count);
                    xEventGroupSetBits(s_wifi_event_group, WIFI_EV_STATE_CHANGED);
                } else {
                    schedule_retry = true;
                }
            } else {
                /* 信号类 / 普通断线：一直按退避重试 */
                schedule_retry = true;
            }

            if (schedule_retry) {
                s_attempts++;
                delay_ms = wifi_backoff_ms(s_attempts);
                s_next_retry_us = esp_timer_get_time() + (int64_t)delay_ms * 1000;
                s_state = WIFI_STATE_BACKOFF;
                ESP_LOGW(TAG, "retry in %u s (attempt %u)",
                         (unsigned)(delay_ms / 1000), (unsigned)s_attempts);
                xEventGroupSetBits(s_wifi_event_group, WIFI_EV_STATE_CHANGED);
            }
        }
        wifi_unlock();
        return;
    }

    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        /* 成功获得 IP 地址，说明真正连上了 */
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        wifi_lock();
        /* 把 32 位 IP 转成 "192.168.1.23" 这样的字符串存进 s_ip */
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&ev->ip_info.ip));
        s_connected = true;
        s_state = WIFI_STATE_CONNECTED;
        s_connected_since_us = esp_timer_get_time();
        s_connecting_since_us = 0;
        s_next_retry_us = 0;
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        xEventGroupClearBits(s_wifi_event_group, WIFI_FAIL_BIT);
        ESP_LOGI(TAG, "connected, IP=%s", s_ip);
        /* 唤醒管理任务：连上后稳定 10 秒才重置退避/认证失败计数 */
        xEventGroupSetBits(s_wifi_event_group, WIFI_EV_STATE_CHANGED);
        wifi_unlock();

        /* 拿到 IP 说明 UDP 出网可用：启动 SNTP 对时（对时成功写回 RTC） */
        time_sync_start();

        /* 联网成功：立即触发一次天气刷新（天气任务在无网/无地点时不刷新） */
        weather_trigger_refresh();
    }
}

/* ===========================================================================
 * 第三部分：WiFi 一次性初始化
 * ---------------------------------------------------------------------------
 * WiFi 初始化只做一次（用 s_wifi_ready 防止重复）。顺序很重要：
 *   1. 初始化 NVS
 *   2. 初始化网络接口 netif + 事件循环
 *   3. 初始化 WiFi 驱动
 *   4. 注册事件回调
 *   5. 设置为 STA 模式并启动
 * =========================================================================== */
static esp_err_t wifi_ensure_init(void)
{
    if (s_wifi_ready) {
        return ESP_OK;   /* 已经初始化过 */
    }

    /* 1. NVS */
    esp_err_t err = nvs_ensure();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs init failed: %s", esp_err_to_name(err));
        return err;
    }

    /* 创建状态互斥锁（事件回调 / 管理任务 / 调用者并发访问） */
    if (!s_lock) {
        s_lock = xSemaphoreCreateMutex();
        if (!s_lock) {
            ESP_LOGE(TAG, "failed to create state mutex");
            return ESP_ERR_NO_MEM;
        }
    }

    /* 创建事件组（用于表示已连接/失败状态），只创建一次 */
    if (!s_wifi_event_group) {
        s_wifi_event_group = xEventGroupCreate();
        if (!s_wifi_event_group) {
            ESP_LOGE(TAG, "failed to create event group");
            return ESP_ERR_NO_MEM;
        }
    }

    /* 2. 网络接口 + 默认事件循环（全局只创建一次） */
    if (!s_netif_ready) {
        ESP_ERROR_CHECK(esp_netif_init());               /* 初始化 TCP/IP 协议栈 */
        ESP_ERROR_CHECK(esp_event_loop_create_default());/* 创建默认事件循环 */
        s_netif = esp_netif_create_default_wifi_sta();   /* 创建 WiFi STA 网络接口 */
        s_netif_ready = true;
    }

    /* 3. 初始化 WiFi 驱动（使用默认配置） */
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_init failed: %s", esp_err_to_name(err));
        return err;
    }

    /* 4. 注册事件回调：WiFi 相关事件和"拿到 IP"事件都交给同一个回调 */
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    /* 5. 设置为 STA（客户端）模式并启动 WiFi */
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    /* 关闭 modem 省电模式：默认的周期性休眠会让 TLS/DNS 等操作
     * 偶发出现好几秒的延迟甚至建连超时（天气/SNTP 都受过影响）。
     * 代价是 WiFi 功耗略升，换取联网操作时延稳定。 */
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    s_wifi_ready = true;
    ESP_LOGI(TAG, "WiFi STA initialized");
    return ESP_OK;
}

/* ===========================================================================
 * 第四部分：连接 WiFi（带"智能跳过"逻辑）
 * ---------------------------------------------------------------------------
 * 参数：
 *   ssid - WiFi 名称
 *   pwd  - WiFi 密码（开放网络传空字符串 ""）
 *   save - 是否把账号密码保存到 NVS（true=下次开机自动连）
 * 智能跳过：
 *   如果当前已连接、且 SSID 和密码都没变，就什么都不做（不断网）。
 *   如果变了，就先断开旧连接，再连新的。
 * =========================================================================== */
esp_err_t wifi_connect(const char *ssid, const char *pwd, bool save)
{
    if (ssid == NULL || pwd == NULL) {
        return ESP_ERR_INVALID_ARG;   /* 参数非法 */
    }

    esp_err_t err = wifi_ensure_init();
    if (err != ESP_OK) {
        return err;
    }

    bool need_disconnect = false;

    wifi_lock();
    /* 智能跳过：已连着同一个 WiFi、密码也没变 -> 保持现状，不重连 */
    if (s_connected &&
        strcmp(ssid, s_cur_ssid) == 0 &&
        strcmp(pwd, s_cur_pwd) == 0) {
        wifi_unlock();
        ESP_LOGI(TAG, "already connected to \"%s\", no change", ssid);
        return ESP_OK;
    }

    /* 如果当前正在连接或已连接，先断开旧连接（切换 AP / 密码变化 / 重试）。
     * 断开会异步触发 DISCONNECTED 事件，用 s_ignore_disconnect 让回调忽略它，
     * 避免把"主动切换"误当成失败而去走退避重连。 */
    if (s_state == WIFI_STATE_CONNECTING || s_state == WIFI_STATE_CONNECTED) {
        s_ignore_disconnect++;
        esp_err_t derr = esp_wifi_disconnect();
        if (derr != ESP_OK) {
            s_ignore_disconnect--;
        } else {
            need_disconnect = true;
            xEventGroupClearBits(s_wifi_event_group, WIFI_EV_LOCAL_DISCONN);
        }
    }

    /* 取消正在等待的退避重试，重置计数与状态；后续以新凭据重新开始 */
    s_attempts = 0;
    s_auth_fail_count = 0;
    s_next_retry_us = 0;
    s_connected_since_us = 0;
    s_connecting_since_us = esp_timer_get_time();
    s_last_reason = 0;
    s_connected = false;
    s_ip[0] = '\0';
    s_state = WIFI_STATE_CONNECTING;
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);
    wifi_unlock();

    if (need_disconnect) {
        /* 等回调把这次"主动断开"的 DISCONNECTED 事件处理完（最多 500ms），
         * 让 WiFi 驱动先完成断开再下发新配置。 */
        EventBits_t b = xEventGroupWaitBits(s_wifi_event_group,
                                            WIFI_EV_LOCAL_DISCONN,
                                            pdTRUE, pdFALSE,
                                            pdMS_TO_TICKS(500));
        if (!(b & WIFI_EV_LOCAL_DISCONN)) {
            wifi_lock();
            if (s_ignore_disconnect > 0) {
                s_ignore_disconnect--;
            }
            wifi_unlock();
        }
    }

    /* 准备 WiFi 配置：填入 SSID 和密码
     * strncpy 的 -1 是为了给字符串结尾的 '\0' 留一个字节，防止越界 */
    wifi_config_t wc = {0};
    strncpy((char *)wc.sta.ssid, ssid, sizeof(wc.sta.ssid) - 1);
    strncpy((char *)wc.sta.password, pwd, sizeof(wc.sta.password) - 1);
    /* 允许连接任意认证方式（包括无密码的开放网络） */
    wc.sta.threshold.authmode = WIFI_AUTH_OPEN;

    /* 把配置告诉 WiFi 驱动 */
    err = esp_wifi_set_config(WIFI_IF_STA, &wc);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "set_config failed: %s", esp_err_to_name(err));
        wifi_lock();
        if (s_state == WIFI_STATE_CONNECTING) {
            s_state = WIFI_STATE_IDLE;
        }
        wifi_unlock();
        return err;
    }

    /* 记录当前使用的 SSID/密码（供"智能跳过"比对、状态显示用） */
    wifi_lock();
    strncpy(s_cur_ssid, ssid, sizeof(s_cur_ssid) - 1);
    s_cur_ssid[sizeof(s_cur_ssid) - 1] = '\0';   /* 手动补结束符，确保安全 */
    strncpy(s_cur_pwd, pwd, sizeof(s_cur_pwd) - 1);
    s_cur_pwd[sizeof(s_cur_pwd) - 1] = '\0';
    wifi_unlock();

    /* 如果需要，把账号密码存到 NVS（下次开机会自动用） */
    if (save) {
        esp_err_t serr = nvs_save_credentials(ssid, pwd);
        if (serr != ESP_OK) {
            ESP_LOGW(TAG, "failed to save credentials: %s", esp_err_to_name(serr));
        }
    }

    /* 记录本次连接开始时间（CONNECTING 超时保护用；上面的主动断开回调可能清过它） */
    wifi_lock();
    s_connecting_since_us = esp_timer_get_time();
    wifi_unlock();

    /* 开始连接（异步，结果会回调到 wifi_event_handler） */
    err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_connect failed: %s", esp_err_to_name(err));
        /* 立刻失败也按一次失败进入退避重试，避免卡在 CONNECTING 状态 */
        wifi_lock();
        if (s_state == WIFI_STATE_CONNECTING) {
            s_attempts++;
            uint32_t delay_ms = wifi_backoff_ms(s_attempts);
            s_next_retry_us = esp_timer_get_time() + (int64_t)delay_ms * 1000;
            s_connecting_since_us = 0;
            s_state = WIFI_STATE_BACKOFF;
            ESP_LOGW(TAG, "retry in %u s (attempt %u)",
                     (unsigned)(delay_ms / 1000), (unsigned)s_attempts);
            xEventGroupSetBits(s_wifi_event_group, WIFI_EV_STATE_CHANGED);
        }
        wifi_unlock();
        return err;
    }

    /* 唤醒管理任务（它会重新计算等待/稳定计时） */
    xEventGroupSetBits(s_wifi_event_group, WIFI_EV_STATE_CHANGED);
    return ESP_OK;
}

/*
 * 等待当前连接尝试的结果：连上（拿到 IP）/ 认证失败暂停（ESP_FAIL）/ 超时。
 * 信号类/普通断线会在后台继续按退避重试，调用方超时后可通过 wifi_get_status()
 * 查看 state=BACKOFF / next_retry_ms / last_reason。
 * 供 BLE 配网等需要回报结果的调用方使用；不改变连接状态。
 */
esp_err_t wifi_wait_connected(uint32_t timeout_ms)
{
    if (!s_wifi_event_group) {
        return ESP_ERR_INVALID_STATE;   /* WiFi 还没初始化，没有任何连接尝试 */
    }
    if (s_connected) {
        return ESP_OK;                  /* 已经连着，不用等 */
    }
    EventBits_t bits = xEventGroupWaitBits(s_wifi_event_group,
                                           WIFI_CONNECTED_BIT | WIFI_FAIL_BIT,
                                           pdFALSE,   /* 不清除标志位 */
                                           pdFALSE,   /* 任一位置位即返回 */
                                           pdMS_TO_TICKS(timeout_ms));
    if (bits & WIFI_CONNECTED_BIT) {
        return ESP_OK;
    }
    if (bits & WIFI_FAIL_BIT) {
        return ESP_FAIL;
    }
    return ESP_ERR_TIMEOUT;
}

/* 主动断开当前 WiFi 连接（不关闭 WiFi 驱动），并取消自动重连（进入 OFF） */
esp_err_t wifi_disconnect(void)
{
    if (!s_wifi_ready) {
        return ESP_OK;   /* 还没初始化，Nothing to do */
    }
    wifi_lock();
    s_state = WIFI_STATE_OFF;       /* 主动断开：取消退避重试，直到下次 wifi_connect */
    s_next_retry_us = 0;
    s_connected_since_us = 0;
    s_connecting_since_us = 0;
    s_connected = false;
    s_ip[0] = '\0';
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);
    esp_wifi_disconnect();          /* 产生的 DISCONNECTED 事件在回调里按 OFF 忽略 */
    wifi_unlock();
    xEventGroupSetBits(s_wifi_event_group, WIFI_EV_STATE_CHANGED);
    return ESP_OK;
}

/*
 * 重连管理循环（由 app 层的 wifi_task 常驻调用，不再返回）：
 *   - CONNECTING：等待事件；超过 WIFI_CONNECT_TIMEOUT_MS 仍无结果则强制断开重来
 *   - CONNECTED ：稳定 10 秒后清零退避/认证失败计数（防止连上即掉线导致快速循环）
 *   - BACKOFF   ：到达退避时间后调用 esp_wifi_connect() 重试（无限次）
 *   - OFF / IDLE / AUTH_FAILED：只等待状态变化事件，不自动重试
 * 重试间隔：1, 2, 4, 8, 16, 32, 64, 128, 256, 512, 600, 600 ... 秒（封顶 10 分钟）。
 */
void wifi_reconnect_loop(void)
{
    if (!s_wifi_ready || s_wifi_event_group == NULL) {
        return;   /* WiFi 没初始化成功：没有可管理的连接 */
    }

    ESP_LOGI(TAG, "reconnect manager started");

    for (;;) {
        TickType_t wait_ticks = portMAX_DELAY;

        wifi_lock();
        int64_t now = esp_timer_get_time();

        switch (s_state) {
        case WIFI_STATE_CONNECTED: {
            if (s_attempts > 0 || s_auth_fail_count > 0) {
                const int64_t stable_us = (int64_t)WIFI_STABLE_MS * 1000;
                int64_t elapsed_us = (s_connected_since_us > 0)
                                         ? (now - s_connected_since_us)
                                         : stable_us;
                if (elapsed_us >= stable_us) {
                    /* 稳定连接超过 10 秒：退避/认证失败计数清零 */
                    s_attempts = 0;
                    s_auth_fail_count = 0;
                    s_last_reason = 0;
                    s_connected_since_us = 0;
                    ESP_LOGI(TAG, "connection stable, retry counters reset");
                } else {
                    int64_t remain_us = stable_us - elapsed_us;
                    wait_ticks = pdMS_TO_TICKS((uint32_t)((remain_us + 999) / 1000));
                    if (wait_ticks == 0) {
                        wait_ticks = 1;
                    }
                }
            }
            break;
        }

        case WIFI_STATE_CONNECTING: {
            int64_t elapsed_ms = (s_connecting_since_us > 0)
                                     ? (now - s_connecting_since_us) / 1000
                                     : 0;
            if (elapsed_ms >= WIFI_CONNECT_TIMEOUT_MS) {
                /* 本次连接尝试超时没有任何结果：强制断开，按一次失败进入退避 */
                ESP_LOGW(TAG, "connect attempt timed out after %d s",
                         WIFI_CONNECT_TIMEOUT_MS / 1000);
                s_ignore_disconnect++;   /* 忽略这次主动断开触发的 DISCONNECTED 事件 */
                if (esp_wifi_disconnect() != ESP_OK) {
                    s_ignore_disconnect--;
                }
                s_attempts++;
                uint32_t delay_ms = wifi_backoff_ms(s_attempts);
                s_next_retry_us = esp_timer_get_time() + (int64_t)delay_ms * 1000;
                s_connecting_since_us = 0;
                s_connected = false;
                s_ip[0] = '\0';
                s_state = WIFI_STATE_BACKOFF;
                xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
                ESP_LOGW(TAG, "retry in %u s (attempt %u)",
                         (unsigned)(delay_ms / 1000), (unsigned)s_attempts);
                wait_ticks = pdMS_TO_TICKS(1000);   /* 1 秒后按 BACKOFF 重新计算 */
            } else {
                uint32_t remain_ms = (uint32_t)(WIFI_CONNECT_TIMEOUT_MS - elapsed_ms);
                wait_ticks = pdMS_TO_TICKS(remain_ms);
                if (wait_ticks == 0) {
                    wait_ticks = 1;
                }
            }
            break;
        }

        case WIFI_STATE_BACKOFF: {
            int64_t remain_us = s_next_retry_us - now;
            if (remain_us <= 0) {
                /* 退避时间到：发起下一次连接（保持持锁，避免和 wifi_connect() 竞争） */
                s_state = WIFI_STATE_CONNECTING;
                s_connecting_since_us = now;
                s_connected_since_us = 0;
                s_connected = false;
                xEventGroupClearBits(s_wifi_event_group, WIFI_EV_STATE_CHANGED);
                ESP_LOGI(TAG, "reconnect attempt %u (ssid=\"%s\")",
                         (unsigned)s_attempts, s_cur_ssid);
                esp_err_t err = esp_wifi_connect();
                if (err != ESP_OK) {
                    ESP_LOGE(TAG, "esp_wifi_connect failed: %s",
                             esp_err_to_name(err));
                    s_attempts++;
                    uint32_t delay_ms = wifi_backoff_ms(s_attempts);
                    s_next_retry_us = esp_timer_get_time() +
                                      (int64_t)delay_ms * 1000;
                    s_connecting_since_us = 0;
                    s_state = WIFI_STATE_BACKOFF;
                    ESP_LOGW(TAG, "retry in %u s (attempt %u)",
                             (unsigned)(delay_ms / 1000), (unsigned)s_attempts);
                    wait_ticks = pdMS_TO_TICKS(1000);
                } else {
                    /* 等事件回调；最多睡到本次连接超时，以防事件丢失 */
                    wait_ticks = pdMS_TO_TICKS(WIFI_CONNECT_TIMEOUT_MS);
                }
            } else {
                uint32_t ms = (uint32_t)((remain_us + 999) / 1000);
                if (ms > 1000) {
                    ms = 1000;   /* 最多睡 1 秒，保证及时响应状态变化 */
                }
                wait_ticks = pdMS_TO_TICKS(ms);
                if (wait_ticks == 0) {
                    wait_ticks = 1;
                }
            }
            break;
        }

        default:
            /* OFF / IDLE / AUTH_FAILED：不自动重试，只等状态变化事件唤醒 */
            break;
        }

        wifi_unlock();

        /* 等状态变化事件或超时（超时后重新检查 BACKOFF / 稳定计时 / 连接超时） */
        xEventGroupWaitBits(s_wifi_event_group, WIFI_EV_STATE_CHANGED,
                            pdTRUE,   /* 取走事件位，下次重新等 */
                            pdFALSE,  /* 任意一位 */
                            wait_ticks);
    }
}

/* 查询当前是否已连接 */
bool wifi_is_connected(void)
{
    wifi_lock();
    bool connected = s_connected;
    wifi_unlock();
    return connected;
}

/* 获取当前 IP 字符串（未连接时是空字符串） */
const char *wifi_get_ip(void)
{
    return s_ip;
}

/* ===========================================================================
 * 第五部分：开机自动连接
 * ---------------------------------------------------------------------------
 * 开机流程：初始化 WiFi -> 从 NVS 读取保存的账号密码 -> 有则连接。
 * 如果没保存过，就只初始化、不连接。
 * =========================================================================== */
esp_err_t wifi_init_and_connect(void)
{
    esp_err_t err = wifi_ensure_init();
    if (err != ESP_OK) {
        return err;
    }

    /* 从 NVS 读取保存的凭据 */
    char ssid[33] = {0};
    char pwd[65] = {0};
    err = nvs_load_credentials(ssid, sizeof(ssid), pwd, sizeof(pwd));

    /* 没存过（NOT_FOUND）或者 SSID 为空 -> 不做自动连接 */
    if (err == ESP_ERR_NVS_NOT_FOUND || ssid[0] == '\0') {
        ESP_LOGI(TAG, "no saved WiFi credentials, skipping auto-connect");
        return ESP_OK;
    }
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "failed to load credentials: %s", esp_err_to_name(err));
        return err;
    }

    /* 有保存的凭据，自动连接（save=false，因为已经存过了） */
    ESP_LOGI(TAG, "auto-connecting to saved SSID \"%s\"", ssid);
    return wifi_connect(ssid, pwd, false);
}

/* ===========================================================================
 * 第六部分：扫描周围 WiFi
 * =========================================================================== */

/* 扫描并打印周围的热点（SSID / 信号强度 / 信道 / 认证方式） */
static void wifi_do_scan(void)
{
    if (wifi_ensure_init() != ESP_OK) {
        printf("wifi: init failed\r\n");
        return;
    }
    /* WiFi 在"已连接"状态下不允许扫描，先提示用户断开 */
    if (s_connected) {
        printf("wifi: cannot scan while connected (run 'wifi off' first)\r\n");
        return;
    }

    /* 启动扫描，第二个参数 true 表示"阻塞等待扫描完成再返回" */
    wifi_scan_config_t scan_cfg = {0};
    esp_err_t err = esp_wifi_scan_start(&scan_cfg, true);
    if (err != ESP_OK) {
        printf("wifi: scan failed: %s\r\n", esp_err_to_name(err));
        return;
    }

    /* 先取数量，再按数量取每个热点的详细信息 */
    uint16_t num = 0;
    esp_wifi_scan_get_ap_num(&num);
    if (num == 0) {
        printf("wifi: no AP found\r\n");
        return;
    }
    if (num > WIFI_SCAN_MAX_AP) {
        num = WIFI_SCAN_MAX_AP;   /* 限制最多显示的数量 */
    }
    /* 动态分配数组来存放扫描结果（热点可能很多，放栈上不安全） */
    wifi_ap_record_t *recs = calloc(num, sizeof(wifi_ap_record_t));
    if (recs == NULL) {
        printf("wifi: out of memory\r\n");
        return;
    }
    esp_wifi_scan_get_ap_records(&num, recs);   /* 取详细信息 */

    /* 打印表头和每一行 */
    printf("wifi: found %u AP(s):\r\n", num);
    printf("  %-32s %4s %-4s %s\r\n", "SSID", "RSSI", "CH", "AUTH");
    for (int i = 0; i < num; i++) {
        printf("  %-32s %4d %-4d %d\r\n",
               (const char *)recs[i].ssid, recs[i].rssi, recs[i].primary,
               recs[i].authmode);
    }
    free(recs);               /* 释放动态分配的数组 */
    esp_wifi_clear_ap_list(); /* 清空驱动内部的扫描结果缓存 */
}

/* 公共包装：供 app 层 "wifi" 命令调用。 */
void wifi_scan(void)
{
    wifi_do_scan();
}

/* 读取 NVS 中保存的 SSID；没有则返回 false。 */
bool wifi_get_saved_ssid(char *ssid, size_t len)
{
    char pwd[65] = {0};
    if (nvs_load_credentials(ssid, len, pwd, sizeof(pwd)) != ESP_OK) {
        return false;
    }
    return ssid[0] != '\0';
}

/* 删除 NVS 中保存的账号密码，并停止当前的连接/自动重连（进入 IDLE）。 */
esp_err_t wifi_clear_credentials(void)
{
    if (s_wifi_ready) {
        wifi_lock();
        if (s_state == WIFI_STATE_CONNECTING || s_state == WIFI_STATE_CONNECTED) {
            s_ignore_disconnect++;   /* 忽略主动断开触发的 DISCONNECTED 事件 */
            if (esp_wifi_disconnect() != ESP_OK) {
                s_ignore_disconnect--;
            }
        }
        s_state = WIFI_STATE_IDLE;
        s_attempts = 0;
        s_auth_fail_count = 0;
        s_next_retry_us = 0;
        s_connected_since_us = 0;
        s_connecting_since_us = 0;
        s_last_reason = 0;
        s_connected = false;
        s_ip[0] = '\0';
        s_cur_ssid[0] = '\0';
        s_cur_pwd[0] = '\0';
        xEventGroupClearBits(s_wifi_event_group,
                             WIFI_CONNECTED_BIT | WIFI_FAIL_BIT |
                             WIFI_EV_LOCAL_DISCONN);
        wifi_unlock();
        xEventGroupSetBits(s_wifi_event_group, WIFI_EV_STATE_CHANGED);
    }
    return nvs_clear_credentials();
}

/* 当前连接的 SSID（未连接时是空字符串）。 */
const char *wifi_get_ssid(void)
{
    return s_cur_ssid;
}