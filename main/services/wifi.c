/*
 * wifi.c - ESP32-S3 CLI 的 WiFi（STA 模式）功能
 * ============================================================================
 * 这个文件实现了：
 *   1. WiFi 的初始化（只需要做一次）
 *   2. 连接指定的 WiFi（SSID + 密码），并可保存到 NVS（掉电不丢）
 *   3. 开机时自动读取 NVS 里保存的 SSID/密码并连接
 *   4. 扫描周围的 WiFi 热点
 *   5. 通过 "wifi" 命令在串口终端里控制以上功能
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
#include "nvs.h"          /* NVS 键值存储 */
#include "nvs_flash.h"    /* NVS 初始化 */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"  /* 事件组：用 bit 表示"已连接/失败"等状态 */

#include "commands.h"     /* 本项目的 CLI 注册框架 */
#include "wifi.h"         /* 本模块对外接口 */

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
 * 事件组用到的两个 bit（用 1 个 bit 表示一种状态）：
 *   - WIFI_CONNECTED_BIT：已经连上并拿到 IP
 *   - WIFI_FAIL_BIT：重试多次仍然失败
 * BIT0/BIT1 是 FreeRTOS 提供的宏，分别表示第 0 位和第 1 位。
 * ------------------------------------------------------------------------- */
#define WIFI_CONNECTED_BIT   BIT0
#define WIFI_FAIL_BIT        BIT1

#define WIFI_MAX_RETRY       5    /* 断开后最多自动重连几次 */
#define WIFI_SCAN_MAX_AP     20   /* 扫描结果最多显示多少个热点 */

/* ---------------------------------------------------------------------------
 * 模块内部的状态变量（都以 s_ 开头，表示 static/本文件私有）
 * ------------------------------------------------------------------------- */
static bool s_netif_ready;    /* 网络接口是否已初始化 */
static bool s_wifi_ready;     /* WiFi 驱动是否已初始化 */
static bool s_nvs_ready;      /* NVS 是否已初始化 */
static bool s_connected;      /* 当前是否已连接（拿到 IP 才算真正连上） */
static int  s_retry_num;      /* 当前已重连次数 */
static bool s_reconnect_enabled = true;   /* 是否允许自动重连（断开时可临时关掉） */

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
 * 第二部分：WiFi 事件回调
 * ---------------------------------------------------------------------------
 * WiFi 连接是"异步"的：我们调用 esp_wifi_connect() 只是"发起"连接，
 * 真正的连接结果会以"事件"的形式回调到这个函数。
 *   - WIFI_EVENT_STA_START      ：WiFi 刚启动，此时可以开始连接
 *   - WIFI_EVENT_STA_DISCONNECTED：断开连接（可能是失败，也可能是被踢）
 *   - IP_EVENT_STA_GOT_IP       ：成功拿到 IP（这才算真正连上）
 * =========================================================================== */
static void wifi_event_handler(void *arg, esp_event_base_t base,
                               int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        /* WiFi 启动完成，立刻发起连接（连哪个由之前 set_config 设定的） */
        esp_wifi_connect();

    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        /* 连接断开：记录原因，并根据需要自动重连 */
        wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)data;
        s_connected = false;   /* 标记为未连接 */
        s_ip[0] = '\0';        /* 清空 IP */
        ESP_LOGW(TAG, "disconnected (reason=%d)", ev->reason);

        /* 如果允许重连且还没超过最大次数，就再试一次 */
        if (s_reconnect_enabled && s_retry_num < WIFI_MAX_RETRY) {
            s_retry_num++;
            ESP_LOGI(TAG, "reconnect attempt %d/%d", s_retry_num, WIFI_MAX_RETRY);
            esp_wifi_connect();
        } else {
            /* 重试次数用完（或主动断开），设置"失败"标志 */
            xEventGroupSetBits(s_wifi_event_group, WIFI_FAIL_BIT);
        }

    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        /* 成功获得 IP 地址，说明真正连上了 */
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        /* 把 32 位 IP 转成 "192.168.1.23" 这样的字符串存进 s_ip */
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&ev->ip_info.ip));
        s_connected = true;
        s_retry_num = 0;   /* 连上了，重试计数清零 */
        xEventGroupSetBits(s_wifi_event_group, WIFI_CONNECTED_BIT);
        ESP_LOGI(TAG, "connected, IP=%s", s_ip);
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

    /* 创建事件组（用于表示已连接/失败状态），只创建一次 */
    if (!s_wifi_event_group) {
        s_wifi_event_group = xEventGroupCreate();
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

    /* 智能跳过：已连着同一个 WiFi、密码也没变 -> 保持现状，不重连 */
    if (s_connected &&
        strcmp(ssid, s_cur_ssid) == 0 &&
        strcmp(pwd, s_cur_pwd) == 0) {
        ESP_LOGI(TAG, "already connected to \"%s\", no change", ssid);
        return ESP_OK;
    }

    /* 如果当前连着别的 WiFi（或同一 SSID 但密码变了），先断开。
     * 断开会触发 DISCONNECTED 事件，这里临时关闭自动重连，避免它去连旧的。 */
    if (s_connected) {
        s_reconnect_enabled = false;
        esp_wifi_disconnect();
        vTaskDelay(pdMS_TO_TICKS(100));   /* 稍等一下让断开生效 */
        s_reconnect_enabled = true;
        s_connected = false;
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
        return err;
    }

    /* 记录当前使用的 SSID/密码（供上面"智能跳过"比对用） */
    strncpy(s_cur_ssid, ssid, sizeof(s_cur_ssid) - 1);
    s_cur_ssid[sizeof(s_cur_ssid) - 1] = '\0';   /* 手动补结束符，确保安全 */
    strncpy(s_cur_pwd, pwd, sizeof(s_cur_pwd) - 1);
    s_cur_pwd[sizeof(s_cur_pwd) - 1] = '\0';

    /* 如果需要，把账号密码存到 NVS（下次开机会自动用） */
    if (save) {
        esp_err_t serr = nvs_save_credentials(ssid, pwd);
        if (serr != ESP_OK) {
            ESP_LOGW(TAG, "failed to save credentials: %s", esp_err_to_name(serr));
        }
    }

    /* 开始连接（异步，结果会回调到 wifi_event_handler） */
    s_retry_num = 0;
    xEventGroupClearBits(s_wifi_event_group, WIFI_CONNECTED_BIT | WIFI_FAIL_BIT);
    err = esp_wifi_connect();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_wifi_connect failed: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

/* 主动断开当前 WiFi 连接（不关闭 WiFi 驱动） */
esp_err_t wifi_disconnect(void)
{
    if (!s_wifi_ready) {
        return ESP_OK;   /* 还没初始化，Nothing to do */
    }
    s_reconnect_enabled = false;   /* 关掉自动重连，避免刚断开又自己连回去 */
    esp_wifi_disconnect();
    s_connected = false;
    s_ip[0] = '\0';
    return ESP_OK;
}

/* 查询当前是否已连接 */
bool wifi_is_connected(void)
{
    return s_connected;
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

/*
 * 开机任务入口（由 main.c 的任务表在开机时创建）。
 * 做完初始化+自动连接后，任务自己删除（因为连接在后台异步进行，不需要这个任务常驻）。
 */
void wifi_task(void *arg)
{
    if (wifi_init_and_connect() != ESP_OK) {
        ESP_LOGE(TAG, "WiFi init/connect failed");
    }
    vTaskDelete(NULL);   /* 删除自己，释放这个任务 */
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

/* ===========================================================================
 * 第七部分："wifi" 命令处理
 * ---------------------------------------------------------------------------
 * 在串口终端输入 "wifi xxx" 时，会调用到这里。
 * 根据第二个参数（子命令）执行不同功能。
 * =========================================================================== */
static int cmd_wifi(int argc, char **argv)
{
    /* 没有参数时打印用法 */
    if (argc < 2) {
        printf("Usage: wifi <cmd>\r\n");
        printf("  wifi sta <ssid> <pwd>  connect and save for next boot\r\n");
        printf("  wifi scan              scan nearby APs\r\n");
        printf("  wifi status            show connection state / IP\r\n");
        printf("  wifi off               disconnect and stop WiFi\r\n");
        printf("  wifi clear             erase saved credentials\r\n");
        return 1;
    }

    const char *sub = argv[1];   /* 子命令，例如 "sta"/"scan" */

    /* wifi sta <ssid> <pwd>：连接并保存 */
    if (strcmp(sub, "sta") == 0) {
        if (argc < 4) {   /* 需要 ssid 和 pwd 两个参数 */
            printf("Usage: wifi sta <ssid> <pwd>\r\n");
            return 1;
        }
        esp_err_t err = wifi_connect(argv[2], argv[3], true);  /* save=true 保存到 NVS */
        if (err != ESP_OK) {
            printf("wifi: connect failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("wifi: connecting to \"%s\" (saved)\r\n", argv[2]);
        return 0;
    }

    /* wifi scan：扫描周围热点 */
    if (strcmp(sub, "scan") == 0) {
        wifi_do_scan();
        return 0;
    }

    /* wifi status：显示当前连接状态、IP、以及 NVS 里保存的 SSID */
    if (strcmp(sub, "status") == 0) {
        printf("wifi: %s\r\n", s_connected ? "connected" : "disconnected");
        if (s_connected) {
            printf("  SSID = %s\r\n", s_cur_ssid);
            printf("  IP   = %s\r\n", s_ip);
        }
        char ssid[33] = {0}, pwd[65] = {0};
        if (nvs_load_credentials(ssid, sizeof(ssid), pwd, sizeof(pwd)) == ESP_OK) {
            printf("  saved SSID = %s\r\n", ssid);
        } else {
            printf("  saved SSID = (none)\r\n");
        }
        return 0;
    }

    /* wifi off：断开连接 */
    if (strcmp(sub, "off") == 0) {
        wifi_disconnect();
        printf("wifi: disconnected\r\n");
        return 0;
    }

    /* wifi clear：删除 NVS 里保存的账号密码 */
    if (strcmp(sub, "clear") == 0) {
        if (nvs_clear_credentials() == ESP_OK) {
            printf("wifi: saved credentials cleared\r\n");
        } else {
            printf("wifi: failed to clear credentials\r\n");
        }
        return 0;
    }

    /* 都不匹配，提示未知子命令 */
    printf("Unknown wifi subcommand '%s' (use sta|scan|status|off|clear)\r\n", sub);
    return 1;
}

/* 命令表：把 "wifi" 命令登记到本项目的 CLI 框架里 */
static const cli_cmd_desc_t wifi_commands[] = {
    { "wifi", "WiFi: sta <ssid> <pwd>|scan|status|off|clear", cmd_wifi, NULL, 0 },
};

/* 供 cli.c 调用：注册 wifi 命令 */
void wifi_register_commands(void)
{
    cli_register_commands(wifi_commands,
                          sizeof(wifi_commands) / sizeof(wifi_commands[0]));
}
