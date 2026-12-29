/*
 * ble.c - ESP32-S3 CLI 的 蓝牙低功耗(BLE) 功能（GATT Server 从机）
 * ============================================================================
 * 这个文件实现了：
 *   1. BLE 协议栈(NimBLE)的启动/停止
 *   2. 对外广播，让手机能搜索到本设备
 *   3. 提供三个 GATT 服务供手机连接后读写：
 *        - 当前时间服务(标准 UUID 0x1805 / 0x2A2B)：读取或设置板载 PCF85063 RTC 时间
 *          （写支持标准 7~10 字节 CTS 二进制格式，也支持 UTF-8 文本 "YYYY-MM-DD HH:MM:SS"）
 *        - 心率服务(标准 UUID 0x180D)：手机读取心率，也可开启通知
 *        - 自定义服务(128-bit UUID)：一个"读"特征 + 一个"写"特征
 *
 * 分层说明：本文件只提供 BLE 服务接口；"ble" 命令已移到 app/cmd_ble.c。
 *
 * 几个重要概念（新手先读）：
 *   - BLE：低功耗蓝牙。ESP32-S3 只支持 BLE，不支持经典蓝牙。
 *   - GAP：管"被发现/连接"（广播、连接、断开）。相当于"门卫"。
 *   - GATT：管"连上后读写数据"（服务 Service / 特征 Characteristic）。相当于"货架"。
 *   - Service(服务)：一组相关功能的集合，用 UUID 标识。
 *   - Characteristic(特征)：服务里的一个具体数据项，手机真正读/写的就是它。
 *   - Handle(句柄)：协议栈给每个特征分配的 16 位编号，运行时用来定位某个特征。
 *   - NimBLE：Espressif 提供的轻量 BLE 协议栈（另一个是 Bluedroid，本项目用 NimBLE）。
 * ============================================================================
 */

#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "esp_log.h"      /* ESP_LOGI / ESP_LOGE：打印日志 */
#include "nvs_flash.h"    /* NVS：掉电不丢的键值存储（BLE 协议栈要用） */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

/* NimBLE 协议栈相关头文件 */
#include "nimble/nimble_port.h"           /* nimble_port_init/stop/run/deinit 等 */
#include "nimble/nimble_port_freertos.h"  /* 把 NimBLE 跑在 FreeRTOS 任务上 */
#include "host/ble_hs.h"                  /* BLE host 核心 */
#include "host/ble_hs_id.h"               /* 获取本机 BLE 地址 */
#include "host/ble_gatt.h"                /* GATT 服务/特征定义与操作 */
#include "host/ble_uuid.h"                /* UUID 定义宏 */
#include "host/util/util.h"               /* 一些工具函数 */
#include "services/gap/ble_svc_gap.h"     /* GAP 服务（设备名等） */
#include "services/gatt/ble_svc_gatt.h"   /* GATT 服务基础 */

#include "ble.h"          /* 本模块对外接口 */
#include "pcf85063.h"     /* 板载 RTC 驱动（供 BLE 读写当前时间） */
#include "wifi.h"         /* WiFi STA 服务（供 BLE 配网：输入 SSID/密码并连接） */

/* 日志标签，日志会显示成 "ble: ..." */
static const char *TAG = "ble";

/* ---------------------------------------------------------------------------
 * 模块内部状态变量（s_ 开头表示 static / 本文件私有）
 * ------------------------------------------------------------------------- */
static bool s_running;          /* BLE 协议栈是否正在运行 */
static bool s_nvs_ready;        /* NVS 是否已初始化 */
static uint8_t s_own_addr_type; /* 本机 BLE 地址类型（public / random），同步后才有值 */

/* ---- 当前时间服务（标准 Current Time Service） ---- */
/* 服务 UUID 0x1805 = Current Time Service；特征 UUID 0x2A2B = Current Time */
static const ble_uuid16_t cts_svc_uuid = BLE_UUID16_INIT(0x1805);
static const ble_uuid16_t cts_chr_uuid = BLE_UUID16_INIT(0x2A2B);
static uint16_t cts_chr_val_handle;

/* ---- 心率服务（标准服务） ---- */
/* 服务 UUID 0x180D = 标准"心率服务"；特征 UUID 0x2A37 = 标准"心率测量" */
static const ble_uuid16_t hr_svc_uuid = BLE_UUID16_INIT(0x180D);
static const ble_uuid16_t hr_chr_uuid = BLE_UUID16_INIT(0x2A37);
static uint16_t hr_chr_val_handle;   /* 心率特征的句柄，注册时由协议栈回写；订阅事件用它比对 */
static uint8_t s_heart_rate = 72;    /* 当前心率值(次/分)，可通过 ble hr 命令修改 */
static uint16_t s_hr_conn_handle = BLE_HS_CONN_HANDLE_NONE;  /* 订阅了心率的手机连接句柄；NONE=没有 */
static bool s_hr_subscribed;         /* 手机是否开启了心率通知 */

/* ---- 自定义服务（128-bit UUID） ----
 * 自定义 UUID 不占用标准号段，用 128 位随机值保证唯一。
 * 注意：BLE_UUID128_INIT 要求按"小端逆序"填 16 个字节。
 *   标准写法 12345678-1234-1234-1234-123456789abc
 *   填入顺序 bc 9a 78 56 34 12 34 12 34 12 34 12 78 56 34 12
 */
static const ble_uuid128_t custom_svc_uuid = BLE_UUID128_INIT(
    0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12, 0x34, 0x12,
    0x34, 0x12, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);
/* 读特征 UUID（...9abd）：手机读取这个特征获取 4 字节自定义数据 */
static const ble_uuid128_t custom_rd_uuid = BLE_UUID128_INIT(
    0xbd, 0x9a, 0x78, 0x56, 0x34, 0x12, 0x34, 0x12,
    0x34, 0x12, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);
/* 写特征 UUID（...9abe）：手机写入 4 字节数据到这里 */
static const ble_uuid128_t custom_wr_uuid = BLE_UUID128_INIT(
    0xbe, 0x9a, 0x78, 0x56, 0x34, 0x12, 0x34, 0x12,
    0x34, 0x12, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12);

static uint16_t custom_rd_handle;    /* 自定义读特征句柄（协议栈回写） */
static uint16_t custom_wr_handle;    /* 自定义写特征句柄（协议栈回写） */
static uint32_t s_custom_value = 0;  /* 手机读取时返回的值，可用 ble set 修改 */
static uint32_t s_custom_write = 0;  /* 手机最后写入的值，可用 ble get 查看 */

/* ---- WiFi 配网服务（128-bit 自定义 UUID） ----
 * 手机连上 BLE 后在该服务里写入 SSID 和密码，板子即保存到 NVS 并连接路由器。
 * 标准写法（UUID 字符串）与下面 BLE_UUID128_INIT 的"小端逆序"字节对应：
 *   服务:   7f8a0000-6b2c-4d3e-9f10-2a4b6c8d0e11
 *   SSID:   7f8a0001-6b2c-4d3e-9f10-2a4b6c8d0e11  读/写，UTF-8 1..32 字节
 *   PWD:    7f8a0002-6b2c-4d3e-9f10-2a4b6c8d0e11  只写，UTF-8 0..64 字节（开放网络可为空）
 *   CTRL:   7f8a0003-6b2c-4d3e-9f10-2a4b6c8d0e11  读=命令帮助，写=connect|disconnect|clear|status
 *   STATUS: 7f8a0004-6b2c-4d3e-9f10-2a4b6c8d0e11  读/通知，UTF-8 状态文本
 * 用法：写 SSID + 写 PWD（两者都写完后自动开始连接），或再写 CTRL "connect" 手动连接。
 */
static const ble_uuid128_t prov_svc_uuid = BLE_UUID128_INIT(
    0x11, 0x0e, 0x8d, 0x6c, 0x4b, 0x2a, 0x10, 0x9f,
    0x3e, 0x4d, 0x2c, 0x6b, 0x00, 0x00, 0x8a, 0x7f);
static const ble_uuid128_t prov_ssid_uuid = BLE_UUID128_INIT(
    0x11, 0x0e, 0x8d, 0x6c, 0x4b, 0x2a, 0x10, 0x9f,
    0x3e, 0x4d, 0x2c, 0x6b, 0x01, 0x00, 0x8a, 0x7f);
static const ble_uuid128_t prov_pwd_uuid = BLE_UUID128_INIT(
    0x11, 0x0e, 0x8d, 0x6c, 0x4b, 0x2a, 0x10, 0x9f,
    0x3e, 0x4d, 0x2c, 0x6b, 0x02, 0x00, 0x8a, 0x7f);
static const ble_uuid128_t prov_ctrl_uuid = BLE_UUID128_INIT(
    0x11, 0x0e, 0x8d, 0x6c, 0x4b, 0x2a, 0x10, 0x9f,
    0x3e, 0x4d, 0x2c, 0x6b, 0x03, 0x00, 0x8a, 0x7f);
static const ble_uuid128_t prov_status_uuid = BLE_UUID128_INIT(
    0x11, 0x0e, 0x8d, 0x6c, 0x4b, 0x2a, 0x10, 0x9f,
    0x3e, 0x4d, 0x2c, 0x6b, 0x04, 0x00, 0x8a, 0x7f);

static uint16_t prov_status_handle;          /* 状态特征的句柄（订阅通知时比对用） */
static char s_prov_ssid[33];                 /* 手机写进来的 SSID（空串 = 还没写） */
static char s_prov_pwd[65];                  /* 手机写进来的密码（不打印日志） */
static bool s_prov_pwd_set;                  /* 是否已经收到过密码（允许空密码） */
static volatile bool s_prov_busy;            /* 正在连接中（一次只允许一个配网请求） */
static char s_prov_last[256] = "idle";       /* 未连上时的最近状态/错误说明（含 SSID/原因文本） */
static char s_prov_req_ssid[33];             /* 交给配网任务的 SSID 副本 */
static char s_prov_req_pwd[65];              /* 交给配网任务的密码副本 */
static uint16_t s_status_conn_handle = BLE_HS_CONN_HANDLE_NONE; /* 订阅状态的手机 */
static bool s_status_subscribed;             /* 手机是否开启状态通知 */

/* 提前声明（这两个函数在后面定义，这里先声明让编译器知道） */
static void start_advertising(void);
static int gap_event_handler(struct ble_gap_event *event, void *arg);

/* ===========================================================================
 * RTC 时间校验与解析辅助（供 Current Time Service 使用）
 * =========================================================================== */

static bool is_leap_year(uint16_t y)
{
    return ((y % 4 == 0) && (y % 100 != 0)) || (y % 400 == 0);
}

static uint8_t days_in_month(uint16_t y, uint8_t m)
{
    static const uint8_t days[12] = {
        31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31
    };
    if (m < 1 || m > 12) {
        return 0;
    }
    if (m == 2 && is_leap_year(y)) {
        return 29;
    }
    return days[m - 1];
}

/* Sakamoto 算法：根据公历年月日计算星期（0=周日 .. 6=周六，与 PCF85063 一致） */
static uint8_t calc_weekday(uint16_t y, uint8_t m, uint8_t d)
{
    static const uint8_t t[12] = { 0, 3, 2, 5, 0, 3, 5, 1, 4, 6, 2, 4 };
    if (m < 3) {
        y--;
    }
    return (uint8_t)((y + y / 4 - y / 100 + y / 400 + t[m - 1] + d) % 7);
}

static bool validate_rtc_time(const pcf85063_time_t *t)
{
    if (t->year < PCF85063_YEAR_BASE || t->year > PCF85063_YEAR_BASE + 99) {
        return false;
    }
    if (t->month < 1 || t->month > 12) {
        return false;
    }
    if (t->day < 1 || t->day > days_in_month(t->year, t->month)) {
        return false;
    }
    if (t->hour > 23 || t->minute > 59 || t->second > 59 || t->weekday > 6) {
        return false;
    }
    return true;
}

/*
 * 解析手机写入的时间数据，同时兼容两种格式：
 *   1) 标准 Bluetooth CTS 二进制（7~10 字节）：
 *        [year_lo, year_hi, month, day, hour, min, sec, (weekday), (frac256), (reason)]
 *      其中 CTS 的 weekday 为 1=周一..7=周日（0=未知，自动按日期推算）。
 *   2) 人类可读 UTF-8 字符串（方便用 nRF Connect / LightBlue 直接发文本）：
 *        "YYYY-MM-DD HH:MM:SS" / "YYYY-MM-DDTHH:MM:SS" / "YYYY/MM/DD HH:MM:SS"
 *        可选末尾附加星期（0=周日..6=周六），或 14 位紧凑数字 "YYYYMMDDHHMMSS"。
 */
static bool parse_ble_rtc_payload(const uint8_t *buf, uint16_t len,
                                  pcf85063_time_t *out)
{
    if (buf == NULL || out == NULL || len == 0) {
        return false;
    }

    /* 1) 优先按标准 CTS 二进制格式识别（year 小端落在 2000..2099，高字节 0x07/0x08 不会与 ASCII 冲突） */
    if (len >= 7 && len <= 10) {
        uint16_t year = (uint16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
        if (year >= PCF85063_YEAR_BASE && year <= PCF85063_YEAR_BASE + 99) {
            pcf85063_time_t t = {
                .year   = year,
                .month  = buf[2],
                .day    = buf[3],
                .hour   = buf[4],
                .minute = buf[5],
                .second = buf[6],
                .weekday = 0,
            };
            if (len >= 8 && buf[7] >= 1 && buf[7] <= 7) {
                /* Bluetooth CTS: 1=Mon..6=Sat, 7=Sun -> PCF85063: 0=Sun, 1=Mon..6=Sat */
                t.weekday = (buf[7] == 7) ? 0 : buf[7];
            } else if (t.month >= 1 && t.month <= 12 &&
                       t.day >= 1 && t.day <= days_in_month(t.year, t.month)) {
                t.weekday = calc_weekday(t.year, t.month, t.day);
            }
            if (validate_rtc_time(&t)) {
                *out = t;
                return true;
            }
            return false;
        }
    }

    /* 2) 按 UTF-8 字符串解析 */
    if (len > 31) {
        return false;
    }
    char str[32];
    memcpy(str, buf, len);
    str[len] = '\0';

    /* 去掉首尾空白、换行和尾部 NUL */
    size_t slen = strlen(str);
    while (slen > 0 && (str[slen - 1] == '\r' || str[slen - 1] == '\n' ||
                        str[slen - 1] == ' '  || str[slen - 1] == '\t')) {
        str[--slen] = '\0';
    }
    char *p = str;
    while (*p == ' ' || *p == '\t') {
        p++;
    }
    if (*p == '\0') {
        return false;
    }

    int y = 0, mo = 0, d = 0, h = 0, mi = 0, sec = 0, wd = -1;
    bool parsed = false;

    /* 14 位紧凑格式: YYYYMMDDHHMMSS */
    if (strlen(p) == 14) {
        bool all_digits = true;
        for (size_t i = 0; i < 14; i++) {
            if (!isdigit((unsigned char)p[i])) {
                all_digits = false;
                break;
            }
        }
        if (all_digits &&
            sscanf(p, "%4d%2d%2d%2d%2d%2d", &y, &mo, &d, &h, &mi, &sec) == 6) {
            parsed = true;
        }
    }

    if (!parsed) {
        /* 将 '/' 归一化为 '-'，将 'T'/'t' 归一化为空格，便于统一 sscanf */
        for (char *q = p; *q != '\0'; q++) {
            if (*q == '/') {
                *q = '-';
            } else if (*q == 'T' || *q == 't') {
                *q = ' ';
            }
        }
        char extra = '\0';
        int n = sscanf(p, "%d-%d-%d %d:%d:%d %d %c",
                       &y, &mo, &d, &h, &mi, &sec, &wd, &extra);
        if (n == 7) {
            parsed = true;
        } else if (sscanf(p, "%d-%d-%d %d:%d:%d %c",
                          &y, &mo, &d, &h, &mi, &sec, &extra) == 6) {
            wd = -1;
            parsed = true;
        } else if (sscanf(p, "%d-%d-%d %d:%d %c",
                          &y, &mo, &d, &h, &mi, &extra) == 5) {
            sec = 0;
            wd = -1;
            parsed = true;
        }
    }

    if (!parsed || y < PCF85063_YEAR_BASE || y > PCF85063_YEAR_BASE + 99 ||
        mo < 1 || mo > 12 || d < 1 || d > days_in_month((uint16_t)y, (uint8_t)mo) ||
        h < 0 || h > 23 || mi < 0 || mi > 59 || sec < 0 || sec > 59) {
        return false;
    }

    pcf85063_time_t t = {
        .year    = (uint16_t)y,
        .month   = (uint8_t)mo,
        .day     = (uint8_t)d,
        .hour    = (uint8_t)h,
        .minute  = (uint8_t)mi,
        .second  = (uint8_t)sec,
        .weekday = (wd >= 0 && wd <= 6)
                       ? (uint8_t)wd
                       : calc_weekday((uint16_t)y, (uint8_t)mo, (uint8_t)d),
    };
    if (!validate_rtc_time(&t)) {
        return false;
    }
    *out = t;
    return true;
}

/* ===========================================================================
 * 第一部分：GATT 特征访问回调
 * ---------------------------------------------------------------------------
 * 手机"读"或"写"某个特征时，协议栈会自动调用对应特征的 access_cb。
 * 参数 ctxt 里：
 *   - ctxt->op ：操作类型（读特征 / 写特征）
 *   - ctxt->om ：数据缓冲区（读时往里塞数据，写时从里取数据）
 * 返回值：0 表示成功，非 0 是 ATT 错误码。
 * =========================================================================== */

/* 当前时间特征（0x2A2B）的访问回调：读返回标准 10 字节 CTS，写设置 PCF85063 RTC */
static int cts_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                          struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        pcf85063_time_t now = { 0 };
        if (pcf85063_get_time(&now) != ESP_OK) {
            ESP_LOGW(TAG, "CTS read: failed to read RTC");
            return BLE_ATT_ERR_UNLIKELY;
        }
        /* Bluetooth SIG Current Time (0x2A2B) 10 字节格式：
         *   [0..1] Year (uint16 LE), [2] Month, [3] Day,
         *   [4] Hour, [5] Minute, [6] Second,
         *   [7] Day of Week (1=Mon..7=Sun), [8] Fractions256, [9] Adjust Reason */
        uint8_t cts_wd = (now.weekday == 0) ? 7 : now.weekday;
        if (cts_wd > 7) {
            cts_wd = 0;
        }
        uint8_t buf[10] = {
            (uint8_t)(now.year & 0xFF),
            (uint8_t)((now.year >> 8) & 0xFF),
            now.month,
            now.day,
            now.hour,
            now.minute,
            now.second,
            cts_wd,
            0,
            0,
        };
        int rc = os_mbuf_append(ctxt->om, buf, sizeof(buf));
        return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    if (ctxt->op == BLE_GATT_ACCESS_OP_WRITE_CHR) {
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        if (len == 0 || len > 31) {
            ESP_LOGW(TAG, "CTS write: invalid length %u", (unsigned)len);
            return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
        }
        uint8_t buf[32] = { 0 };
        if (os_mbuf_copydata(ctxt->om, 0, len, buf) != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }

        pcf85063_time_t t = { 0 };
        if (!parse_ble_rtc_payload(buf, len, &t)) {
            ESP_LOGW(TAG, "CTS write: invalid time payload (len=%u)", (unsigned)len);
            return BLE_ATT_ERR_UNLIKELY;
        }

        esp_err_t err = pcf85063_set_time(&t);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "CTS write: pcf85063_set_time failed: %s",
                     esp_err_to_name(err));
            return BLE_ATT_ERR_UNLIKELY;
        }

        ESP_LOGI(TAG, "RTC updated via BLE: %04u-%02u-%02u %02u:%02u:%02u (wd=%u)",
                 t.year, t.month, t.day, t.hour, t.minute, t.second, t.weekday);
        return 0;
    }

    return BLE_ATT_ERR_UNLIKELY;
}

/* 心率特征的访问回调：只处理"读" */
static int hr_chr_access(uint16_t conn_handle, uint16_t attr_handle,
                         struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    /* 这两个参数本回调没用到，用 (void) 消除编译器"未使用"警告 */
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    /* 只处理"读特征"，其它操作不合法 */
    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    /* 心率测量数据：第 1 字节是标志(0 表示后面是 8 位 bpm)，第 2 字节是心率值 */
    uint8_t buf[2] = { 0x00, s_heart_rate };
    /* 把数据追加到回复缓冲 om 里，手机会收到这 2 字节 */
    int rc = os_mbuf_append(ctxt->om, buf, sizeof(buf));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* 自定义"读"特征的访问回调：把 s_custom_value 按小端 4 字节返回给手机 */
static int custom_rd_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    /* 把一个 32 位整数拆成 4 个字节（低字节在前） */
    uint8_t buf[4] = {
        (uint8_t)(s_custom_value & 0xFF),
        (uint8_t)((s_custom_value >> 8) & 0xFF),
        (uint8_t)((s_custom_value >> 16) & 0xFF),
        (uint8_t)((s_custom_value >> 24) & 0xFF),
    };
    int rc = os_mbuf_append(ctxt->om, buf, sizeof(buf));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* 自定义"写"特征的访问回调：把手机写来的 4 字节拼成整数存到 s_custom_write */
static int custom_wr_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    uint8_t buf[4] = { 0 };
    /* 手机实际写来的字节数（可能少于 4 字节） */
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len > sizeof(buf)) {
        len = sizeof(buf);   /* 最多只取 4 字节，防止越界 */
    }
    /* 把数据从缓冲 om 拷贝到 buf */
    if (os_mbuf_copydata(ctxt->om, 0, len, buf) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    /* 4 个字节拼回 32 位整数（低字节在前），并同步到读特征方便手机回环验证 */
    s_custom_write = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
                     ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
    s_custom_value = s_custom_write;
    ESP_LOGI(TAG, "custom write: 0x%08lx", (unsigned long)s_custom_write);
    return 0;
}

/* ===========================================================================
 * 第一部分补充：WiFi 配网特征（写 SSID / 密码 -> 连接路由器并保存到 NVS）
 * ---------------------------------------------------------------------------
 * 配网流程：
 *   1. 手机写 SSID 特征（UTF-8 字符串，1..32 字节）
 *   2. 手机写 PWD 特征（UTF-8 字符串，0..64 字节；开放网络写空）
 *   3. 两者都收到后自动开始连接（也可写 CTRL "connect" 手动触发）
 *   4. 手机读 STATUS 特征（或订阅通知）查看结果（状态文本实时来自 WiFi 状态机）：
 *        "connecting ssid=..." / "connected ssid=... ip=..." /
 *        "backoff ssid=... attempt=N next=Ns reason=R (...)" /
 *        "auth_failed ssid=... reason=R (...)" / "timeout ..." / "disconnected"
 * 连接动作放在独立的临时任务里执行，避免在 BLE 协议栈回调里阻塞。
 * =========================================================================== */

/* 生成当前配网状态文本（读 STATUS 特征和通知都用它） */
static void prov_build_status(char *out, size_t out_len)
{
    wifi_status_t st;
    wifi_get_status(&st);

    switch (st.state) {
    case WIFI_STATE_CONNECTED:
        /* 已连上：状态从 WiFi 服务实时读取，SSID/IP 都是最新值 */
        snprintf(out, out_len, "connected ssid=%s ip=%s", st.ssid, st.ip);
        return;
    case WIFI_STATE_CONNECTING:
        snprintf(out, out_len, "connecting ssid=%s", st.ssid);
        return;
    case WIFI_STATE_BACKOFF:
        /* 信号类/普通断线：后台按指数退避自动重试中 */
        snprintf(out, out_len,
                 "backoff ssid=%s attempt=%u next=%us reason=%d (%s)",
                 st.ssid, (unsigned)st.attempts,
                 (unsigned)((st.next_retry_ms + 999) / 1000),
                 st.last_reason, wifi_reason_text(st.last_reason));
        return;
    case WIFI_STATE_AUTH_FAILED:
        /* 明确的认证失败累计 3 次：自动重连已暂停，需要换密码/重新配网 */
        snprintf(out, out_len, "auth_failed ssid=%s reason=%d (%s)",
                 st.ssid, st.last_reason, wifi_reason_text(st.last_reason));
        return;
    case WIFI_STATE_OFF:
        if (!s_prov_busy) {
            snprintf(out, out_len, "%s",
                     s_prov_last[0] != '\0' ? s_prov_last : "disconnected");
            return;
        }
        break;
    default:   /* WIFI_STATE_IDLE 等 */
        break;
    }

    if (s_prov_busy) {
        snprintf(out, out_len, "connecting ssid=%s", s_prov_req_ssid);
    } else {
        snprintf(out, out_len, "%s", s_prov_last);
    }
}

/* 如果手机订阅了 STATUS 通知，就把最新状态推送过去 */
static void prov_notify_status(void)
{
    if (!s_status_subscribed || s_status_conn_handle == BLE_HS_CONN_HANDLE_NONE) {
        return;
    }
    /* 注意：ble_gatts_notify 会调用 STATUS 特征的读回调取最新值再发送 */
    ble_gatts_notify(s_status_conn_handle, prov_status_handle);
}

/*
 * 配网连接任务（一次性任务，跑完自己删除）。
 * 用副本 s_prov_req_ssid / s_prov_req_pwd，避免连接过程中手机再写特征导致数据被改。
 */
static void prov_connect_task(void *arg)
{
    (void)arg;

    esp_err_t err = wifi_connect(s_prov_req_ssid, s_prov_req_pwd, true);
    if (err != ESP_OK) {
        snprintf(s_prov_last, sizeof(s_prov_last), "failed to start: %s",
                 esp_err_to_name(err));
        ESP_LOGE(TAG, "wifi prov: %s", s_prov_last);
        s_prov_busy = false;
        prov_notify_status();
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "wifi prov: connecting to \"%s\"", s_prov_req_ssid);
    prov_notify_status();

    /* 最多等 20 秒看连接结果：
     *   ESP_OK      拿到 IP
     *   ESP_FAIL    明确的认证失败累计 3 次，自动重连已暂停（auth_failed）
     *   ESP_ERR_TIMEOUT 信号类/普通失败仍在后台按退避重试（backoff） */
    esp_err_t res = wifi_wait_connected(20000);
    wifi_status_t st;
    wifi_get_status(&st);
    if (res == ESP_OK) {
        /* 连上后的状态由 prov_build_status() 实时拼出 "connected ssid=.. ip=.."；
         * 这里把"未连接时的默认状态"设回 disconnected，方便以后掉线时显示 */
        snprintf(s_prov_last, sizeof(s_prov_last), "disconnected");
        ESP_LOGI(TAG, "wifi prov: connected, ip=%s", wifi_get_ip());
    } else if (res == ESP_FAIL) {
        /* 用 %.32s / %.48s 明确限制各字段最大长度，避免 -Wformat-truncation 误判 */
        snprintf(s_prov_last, sizeof(s_prov_last),
                 "failed ssid=%.32s reason=%d (%.48s)",
                 st.ssid[0] != '\0' ? st.ssid : s_prov_req_ssid,
                 st.last_reason, wifi_reason_text(st.last_reason));
        ESP_LOGW(TAG, "wifi prov: %s", s_prov_last);
    } else if (st.state == WIFI_STATE_BACKOFF) {
        snprintf(s_prov_last, sizeof(s_prov_last),
                 "timeout ssid=%.32s attempt=%u next=%us reason=%d (%.48s)",
                 st.ssid[0] != '\0' ? st.ssid : s_prov_req_ssid,
                 (unsigned)st.attempts,
                 (unsigned)((st.next_retry_ms + 999) / 1000),
                 st.last_reason, wifi_reason_text(st.last_reason));
        ESP_LOGW(TAG, "wifi prov: %s", s_prov_last);
    } else {
        snprintf(s_prov_last, sizeof(s_prov_last), "timeout ssid=%.32s",
                 st.ssid[0] != '\0' ? st.ssid : s_prov_req_ssid);
        ESP_LOGW(TAG, "wifi prov: %s", s_prov_last);
    }
    s_prov_busy = false;
    prov_notify_status();
    vTaskDelete(NULL);
}

/* 发起一次连接（用当前收到的 SSID / 密码） */
static void prov_start_connect(void)
{
    if (s_prov_busy) {
        ESP_LOGW(TAG, "wifi prov: connect already in progress");
        return;
    }
    if (s_prov_ssid[0] == '\0') {
        snprintf(s_prov_last, sizeof(s_prov_last), "error: SSID not set");
        ESP_LOGW(TAG, "wifi prov: %s", s_prov_last);
        prov_notify_status();
        return;
    }
    snprintf(s_prov_req_ssid, sizeof(s_prov_req_ssid), "%s", s_prov_ssid);
    snprintf(s_prov_req_pwd, sizeof(s_prov_req_pwd), "%s", s_prov_pwd);
    s_prov_busy = true;
    ESP_LOGI(TAG, "wifi prov: request connect to \"%s\"", s_prov_req_ssid);
    BaseType_t ok = xTaskCreate(prov_connect_task, "ble_prov", 4096, NULL, 2, NULL);
    if (ok != pdPASS) {
        s_prov_busy = false;
        snprintf(s_prov_last, sizeof(s_prov_last), "error: out of memory");
        ESP_LOGE(TAG, "wifi prov: %s", s_prov_last);
    }
    prov_notify_status();
}

/* SSID 特征（7f8a0001-...）：读=NVS/待配网 SSID，写=设置 SSID */
static int prov_ssid_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        /* 还没通过 BLE 写过时，返回 NVS 里已保存的 SSID，方便手机查看当前配置 */
        char saved[33] = {0};
        const char *ssid = s_prov_ssid;
        if (ssid[0] == '\0') {
            if (wifi_get_saved_ssid(saved, sizeof(saved))) {
                ssid = saved;
            }
        }
        int rc = os_mbuf_append(ctxt->om, ssid, (uint16_t)strlen(ssid));
        return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len == 0 || len > sizeof(s_prov_ssid) - 1) {
        ESP_LOGW(TAG, "wifi prov: invalid SSID length %u (need 1..32)",
                 (unsigned)len);
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    char tmp[33] = {0};
    if (os_mbuf_copydata(ctxt->om, 0, len, tmp) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    if (memchr(tmp, '\0', len) != NULL) {
        ESP_LOGW(TAG, "wifi prov: SSID contains NUL byte");
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    memcpy(s_prov_ssid, tmp, len + 1);
    ESP_LOGI(TAG, "wifi prov: SSID = \"%s\"", s_prov_ssid);

    if (s_prov_pwd_set) {
        prov_start_connect();   /* SSID 和密码都齐了 -> 自动开始连接 */
    } else {
        snprintf(s_prov_last, sizeof(s_prov_last), "SSID set, waiting for password");
        prov_notify_status();
    }
    return 0;
}

/* 密码特征（7f8a0002-...）：只写（不可读，避免密码被读走） */
static int prov_pwd_access(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len > sizeof(s_prov_pwd) - 1) {
        ESP_LOGW(TAG, "wifi prov: password too long (%u > 64)", (unsigned)len);
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    char tmp[65] = {0};
    if (len > 0 && os_mbuf_copydata(ctxt->om, 0, len, tmp) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    if (memchr(tmp, '\0', len) != NULL) {
        ESP_LOGW(TAG, "wifi prov: password contains NUL byte");
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    memcpy(s_prov_pwd, tmp, len + 1);
    s_prov_pwd_set = true;
    /* 注意：日志里只打印长度，绝不打印密码内容 */
    ESP_LOGI(TAG, "wifi prov: password set (len=%u)", (unsigned)len);

    if (s_prov_ssid[0] != '\0') {
        prov_start_connect();   /* SSID 之前已写 -> 自动开始连接 */
    } else {
        snprintf(s_prov_last, sizeof(s_prov_last), "password set, waiting for SSID");
        prov_notify_status();
    }
    return 0;
}

/* 控制特征（7f8a0003-...）：读=命令帮助，写=命令文本 */
static int prov_ctrl_access(uint16_t conn_handle, uint16_t attr_handle,
                            struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op == BLE_GATT_ACCESS_OP_READ_CHR) {
        static const char help[] = "connect|disconnect|clear|status";
        int rc = os_mbuf_append(ctxt->om, help, sizeof(help) - 1);
        return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }

    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    char cmd[24] = {0};
    if (len == 0 || len >= sizeof(cmd)) {
        return BLE_ATT_ERR_INVALID_ATTR_VALUE_LEN;
    }
    if (os_mbuf_copydata(ctxt->om, 0, len, cmd) != 0) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    /* 去掉结尾的换行/空白（nRF Connect 的文本框有时会带 \n） */
    int n = (int)strlen(cmd);
    while (n > 0 && (cmd[n - 1] == '\n' || cmd[n - 1] == '\r' ||
                     cmd[n - 1] == ' ' || cmd[n - 1] == '\t')) {
        cmd[--n] = '\0';
    }

    if (strcmp(cmd, "connect") == 0 || strcmp(cmd, "1") == 0) {
        prov_start_connect();

    } else if (strcmp(cmd, "disconnect") == 0 || strcmp(cmd, "0") == 0) {
        if (s_prov_busy) {
            snprintf(s_prov_last, sizeof(s_prov_last), "busy: connecting");
        } else {
            wifi_disconnect();
            snprintf(s_prov_last, sizeof(s_prov_last), "disconnected");
        }
        prov_notify_status();

    } else if (strcmp(cmd, "clear") == 0) {
        if (s_prov_busy) {
            snprintf(s_prov_last, sizeof(s_prov_last), "busy: connecting");
        } else {
            esp_err_t err = wifi_clear_credentials();
            s_prov_ssid[0] = '\0';
            s_prov_pwd[0] = '\0';
            s_prov_pwd_set = false;
            snprintf(s_prov_last, sizeof(s_prov_last), "%s",
                     err == ESP_OK ? "credentials cleared" : "clear failed");
        }
        prov_notify_status();

    } else if (strcmp(cmd, "status") == 0) {
        prov_notify_status();

    } else {
        snprintf(s_prov_last, sizeof(s_prov_last),
                 "unknown cmd (use connect|disconnect|clear|status)");
        ESP_LOGW(TAG, "wifi prov: %s", s_prov_last);
        prov_notify_status();
        return BLE_ATT_ERR_UNLIKELY;
    }
    return 0;
}

/* 状态特征（7f8a0004-...）：只读/通知，返回当前配网/连接状态文本 */
static int prov_status_access(uint16_t conn_handle, uint16_t attr_handle,
                              struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    (void)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_CHR) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    char status[192];
    prov_build_status(status, sizeof(status));
    int rc = os_mbuf_append(ctxt->om, status, (uint16_t)strlen(status));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* 标准描述符 UUID 0x2901 = Characteristic User Description（特征可读名称）
 * 手机 BLE 调试工具（nRF Connect / LightBlue 等）连接后会看到该描述符，
 * 读取即可直接看到每个特征的中文/英文用途说明。 */
static const ble_uuid16_t cud_dsc_uuid = BLE_UUID16_INIT(0x2901);

static int chr_user_desc_access(uint16_t conn_handle, uint16_t attr_handle,
                                struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;

    if (ctxt->op != BLE_GATT_ACCESS_OP_READ_DSC) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    const char *desc = (const char *)arg;
    if (desc == NULL) {
        return BLE_ATT_ERR_UNLIKELY;
    }
    int rc = os_mbuf_append(ctxt->om, desc, (uint16_t)strlen(desc));
    return rc == 0 ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
}

/* 简写宏：为某个特征挂一个只读的 0x2901 User Description 描述符 */
#define CHR_USER_DESC(text) \
    (struct ble_gatt_dsc_def[]) { \
        { \
            .uuid = &cud_dsc_uuid.u, \
            .att_flags = BLE_ATT_F_READ, \
            .access_cb = chr_user_desc_access, \
            .arg = (void *)(text), \
        }, \
        { 0 }, \
    }

/* ===========================================================================
 * 第二部分：GATT 服务表（仅描述"提供哪些服务/特征"，是声明式的蓝图）
 * ---------------------------------------------------------------------------
 * 数组每项描述一个服务；服务的 characteristics 数组每项描述一个特征；
 * 数组末尾都要用 { 0 } 结尾（type=0 / uuid=NULL 表示结束）。
 * =========================================================================== */
static const struct ble_gatt_svc_def gatt_svcs[] = {
    {
        /* ---- 当前时间服务（Current Time Service，用于读取/设置 RTC） ---- */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &cts_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &cts_chr_uuid.u,
                .access_cb = cts_chr_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE |
                         BLE_GATT_CHR_F_WRITE_NO_RSP,
                .val_handle = &cts_chr_val_handle,
                .descriptors = CHR_USER_DESC("RTC Time (YYYY-MM-DD HH:MM:SS)"),
            },
            { 0 },
        },
    },
    {
        /* ---- 心率服务 ---- */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,   /* 主服务：手机做服务发现时可以看到 */
        .uuid = &hr_svc_uuid.u,              /* 服务 UUID（取通用头 .u） */
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &hr_chr_uuid.u,                       /* 特征 UUID 0x2A37 */
                .access_cb = hr_chr_access,                   /* 手机读/写时调用的回调 */
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY, /* 可读 + 可主动通知 */
                .val_handle = &hr_chr_val_handle,             /* 注册时协议栈把句柄回写到这里 */
                .descriptors = CHR_USER_DESC("Heart Rate (bpm)"),
            },
            { 0 },   /* 特征数组结束标记 */
        },
    },
    {
        /* ---- 自定义服务 ---- */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &custom_svc_uuid.u,          /* 128-bit 自定义服务 UUID */
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &custom_rd_uuid.u,       /* 读特征 */
                .access_cb = custom_rd_access,
                .flags = BLE_GATT_CHR_F_READ,    /* 仅可读 */
                .val_handle = &custom_rd_handle,
                .descriptors = CHR_USER_DESC("Custom Read (uint32)"),
            },
            {
                .uuid = &custom_wr_uuid.u,       /* 写特征 */
                .access_cb = custom_wr_access,
                .flags = BLE_GATT_CHR_F_WRITE,   /* 仅可写 */
                .val_handle = &custom_wr_handle,
                .descriptors = CHR_USER_DESC("Custom Write (uint32)"),
            },
            { 0 },
        },
    },
    {
        /* ---- WiFi 配网服务：手机写 SSID / 密码，板子连接路由器并保存 ---- */
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &prov_svc_uuid.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid = &prov_ssid_uuid.u,       /* SSID（读/写） */
                .access_cb = prov_ssid_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE,
                .descriptors = CHR_USER_DESC("WiFi SSID"),
            },
            {
                .uuid = &prov_pwd_uuid.u,        /* 密码（只写，不可读） */
                .access_cb = prov_pwd_access,
                .flags = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
                .descriptors = CHR_USER_DESC("WiFi Password"),
            },
            {
                .uuid = &prov_ctrl_uuid.u,       /* 控制命令（读=帮助，写=命令） */
                .access_cb = prov_ctrl_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_WRITE |
                         BLE_GATT_CHR_F_WRITE_NO_RSP,
                .descriptors = CHR_USER_DESC("WiFi Control (connect|disconnect|clear|status)"),
            },
            {
                .uuid = &prov_status_uuid.u,     /* 状态（读/通知） */
                .access_cb = prov_status_access,
                .flags = BLE_GATT_CHR_F_READ | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &prov_status_handle,
                .descriptors = CHR_USER_DESC("WiFi Status"),
            },
            { 0 },
        },
    },
    { 0 },   /* 服务数组结束标记 */
};

/* ===========================================================================
 * 第三部分：GAP —— 广播与连接管理
 * =========================================================================== */

/*
 * 开始广播：让手机能扫描到本设备。
 * 广播内容包括：可发现标志、设备名等。
 */
static void start_advertising(void)
{
    struct ble_hs_adv_fields fields = {0};
    const char *name = ble_svc_gap_device_name();   /* 之前设置的设备名 "ESP32-S3-CLI" */

    /* flags：可被一般发现 + 不支持经典蓝牙(BREDR) */
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.name = (uint8_t *)name;      /* 广播里携带设备名 */
    fields.name_len = strlen(name);
    fields.name_is_complete = 1;        /* 是完整名称（非截断） */

    /* 广播 16-bit 标准服务 UUID（Current Time 0x1805 + Heart Rate 0x180D），
     * 方便手机 App 扫描识别；总广播包 23 字节（上限 31 字节）。 */
    static const ble_uuid16_t adv_uuids16[] = {
        BLE_UUID16_INIT(0x1805),
        BLE_UUID16_INIT(0x180D),
    };
    fields.uuids16 = (ble_uuid16_t *)adv_uuids16;
    fields.num_uuids16 = sizeof(adv_uuids16) / sizeof(adv_uuids16[0]);
    fields.uuids16_is_complete = 1;

    /* 把这些字段编码进广播包。注意广播包容量很小(约31字节) */
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_set_fields failed: %d", rc);
        return;
    }

    /* 广播参数 */
    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;   /* 可被连接（非定向） */
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;   /* 一般可发现 */
    params.itvl_min = BLE_GAP_ADV_ITVL_MS(500); /* 广播间隔最小 500ms */
    params.itvl_max = BLE_GAP_ADV_ITVL_MS(510); /* 广播间隔最大 510ms */

    /* 正式启动广播，第三个参数 BLE_HS_FOREVER 表示一直广播 */
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params,
                           gap_event_handler, NULL);
    if (rc != 0) {
        ESP_LOGE(TAG, "adv_start failed: %d", rc);
        return;
    }
    ESP_LOGI(TAG, "advertising as \"%s\"", name);
}

/*
 * GAP 事件回调：连接建立/断开、广播完成、订阅变化等事件都会进到这里。
 * 返回 0 表示已处理。
 */
static int gap_event_handler(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    struct ble_gap_conn_desc desc;   /* 连接描述信息（这里只做简单记录） */

    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        /* 有手机尝试连接 */
        if (event->connect.status == 0) {
            /* status==0 表示连接成功 */
            ble_gap_conn_find(event->connect.conn_handle, &desc);
            ESP_LOGI(TAG, "connected (handle=%d)", event->connect.conn_handle);
        } else {
            /* 连接失败，重新开始广播等待下一次连接 */
            start_advertising();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        /* 手机断开连接：清空订阅状态，并重新广播以便再次被连接 */
        ESP_LOGI(TAG, "disconnected (reason=%d)", event->disconnect.reason);
        s_hr_conn_handle = BLE_HS_CONN_HANDLE_NONE;   /* 没有连接了 */
        s_hr_subscribed = false;                       /* 订阅也失效了 */
        s_status_conn_handle = BLE_HS_CONN_HANDLE_NONE;
        s_status_subscribed = false;
        start_advertising();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        /* 广播结束（例如超时）→ 重新广播 */
        start_advertising();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        /* 手机开启/关闭某个特征的通知(notify)。判断是不是心率特征 */
        if (event->subscribe.attr_handle == hr_chr_val_handle) {
            s_hr_conn_handle = event->subscribe.conn_handle;   /* 记住是哪台手机 */
            s_hr_subscribed = event->subscribe.cur_notify;     /* 是否开启通知 */
            ESP_LOGI(TAG, "heart-rate notify %s",
                     s_hr_subscribed ? "enabled" : "disabled");
        } else if (event->subscribe.attr_handle == prov_status_handle) {
            /* WiFi 配网状态特征的通知订阅 */
            s_status_conn_handle = event->subscribe.conn_handle;
            s_status_subscribed = event->subscribe.cur_notify;
            ESP_LOGI(TAG, "wifi-prov status notify %s",
                     s_status_subscribed ? "enabled" : "disabled");
        }
        return 0;

    default:
        return 0;   /* 其它事件不处理 */
    }
}

/* ===========================================================================
 * 第四部分：Host 回调 + host 任务
 * =========================================================================== */

/* 协议栈因异常复位时被调用，仅打印原因 */
static void on_stack_reset(int reason)
{
    ESP_LOGW(TAG, "nimble stack reset, reason=%d", reason);
}

/*
 * 重要回调：当 BLE host(主机) 与 controller(控制器) 完成"同步"时被调用。
 * 同步成功 = BLE 真正可用了（地址已确定、GATT 服务已注册完毕）。
 * 所以在这之后才开始广播是正确的时机。
 */
static void on_stack_sync(void)
{
    /* 确保本机有一个可用的 BLE 地址（没有就生成） */
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ensure_addr failed: %d", rc);
        return;
    }
    /* 自动推断该用哪种地址类型（public/random），结果存到 s_own_addr_type */
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "infer_auto failed: %d", rc);
        return;
    }
    /* 一切就绪，开始广播 */
    start_advertising();
}

/*
 * NimBLE host 任务入口：BLE 协议栈主循环就跑在这个任务里。
 * nimble_port_run() 会一直循环处理事件，直到有人调用 nimble_port_stop() 才返回。
 */
static void nimble_host_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "host task started");
    nimble_port_run();               /* 阻塞在这里，处理 BLE 事件 */
    nimble_port_freertos_deinit();   /* 停止后清理任务 */
}

/* ===========================================================================
 * 第五部分：初始化 / 启动 / 停止
 * =========================================================================== */

/* 确保 NVS 已初始化（BLE 协议栈要用它保存配置） */
static esp_err_t nvs_ensure(void)
{
    if (s_nvs_ready) {
        return ESP_OK;   /* 已初始化，直接返回 */
    }
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        /* 分区状态异常：擦除后重新初始化 */
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err == ESP_OK) {
        s_nvs_ready = true;
    }
    return err;
}

/*
 * 启动 BLE：初始化协议栈、注册服务、开始广播。
 * 顺序很重要，见下面每一步注释。
 */
esp_err_t ble_start(void)
{
    if (s_running) {
        return ESP_OK;   /* 已经在运行，避免重复启动 */
    }

    /* 1. 初始化 NVS（BLE 依赖它） */
    esp_err_t err = nvs_ensure();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nvs init failed: %s", esp_err_to_name(err));
        return err;
    }

    /* 2. 初始化 NimBLE 协议栈（会一并初始化 BLE 控制器） */
    err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init failed: %s", esp_err_to_name(err));
        return err;
    }

    /* 3. 初始化 GAP / GATT 两个基础服务 */
    ble_svc_gap_init();    /* GAP：管连接（设备名、外观等） */
    ble_svc_gatt_init();   /* GATT：管数据交互（服务发现等） */

    /* 4. 把自定义服务表加入协议栈：
     *    count_cfg = 先统计数量、调好内部容量
     *    add_svcs  = 再把服务表（的指针）登记进待注册队列
     *    真正注册（分配 handle）会在 host 同步时自动进行 */
    int rc = ble_gatts_count_cfg(gatt_svcs);
    if (rc == 0) {
        rc = ble_gatts_add_svcs(gatt_svcs);
    }
    if (rc != 0) {
        ESP_LOGE(TAG, "gatt add services failed: %d", rc);
        nimble_port_deinit();
        return ESP_FAIL;
    }

    /* 5. 设置设备名（手机会看到这个名字） */
    ble_svc_gap_device_name_set(BLE_DEVICE_NAME);

    /* 6. 注册 host 回调：复位回调 + 同步回调 */
    ble_hs_cfg.reset_cb = on_stack_reset;
    ble_hs_cfg.sync_cb = on_stack_sync;

    /* 7. 创建并启动 NimBLE host 任务（协议栈主循环跑在里面） */
    nimble_port_freertos_init(nimble_host_task);

    s_running = true;
    ESP_LOGI(TAG, "BLE started");
    return ESP_OK;
}

/*
 * 停止 BLE。
 * 顺序：先 nimble_port_stop() 让 host 主循环安全退出，再 nimble_port_deinit() 释放资源。
 * 反过来（不 stop 直接 deinit）会崩溃/卡死。
 */
esp_err_t ble_stop(void)
{
    if (!s_running) {
        return ESP_OK;
    }
    /* 清空订阅状态（连接已经不存在了） */
    s_hr_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s_hr_subscribed = false;
    s_status_conn_handle = BLE_HS_CONN_HANDLE_NONE;
    s_status_subscribed = false;

    /* 1. 停止 host 运行（让 nimble_port_run 返回） */
    int rc = nimble_port_stop();
    if (rc != 0) {
        ESP_LOGW(TAG, "nimble_port_stop rc=%d", rc);
    }
    /* 2. 释放控制器和内存 */
    nimble_port_deinit();

    s_running = false;
    ESP_LOGI(TAG, "BLE stopped");
    return ESP_OK;
}

/* 查询 BLE 是否在运行 */
bool ble_is_running(void)
{
    return s_running;
}

/* 设置心率值；如果手机已订阅通知，就立刻推送新值过去 */
void ble_set_heart_rate(uint8_t bpm)
{
    s_heart_rate = bpm;
    if (s_hr_subscribed && s_hr_conn_handle != BLE_HS_CONN_HANDLE_NONE) {
        /* 向已连接的手机发送通知（推送心率特征的当前值） */
        ble_gatts_notify(s_hr_conn_handle, hr_chr_val_handle);
    }
}

/* 设置自定义"读"特征的返回值（手机下次读取时拿到这个值） */
void ble_set_custom_value(uint32_t value)
{
    s_custom_value = value;
}

/* 返回手机最后写入自定义"写"特征的值 */
uint32_t ble_get_custom_write(void)
{
    return s_custom_write;
}

/*
 * 读取本机 BLE 地址（6 字节）到 addr 数组。
 * 只有 BLE 已启动并完成同步后才有效。
 * 返回 true 表示成功。
 */
static bool ble_read_addr(uint8_t addr[6])
{
    if (!s_running) {
        return false;   /* 未启动，读不到地址 */
    }
    /* 按之前推断的地址类型读取地址 */
    if (ble_hs_id_copy_addr(s_own_addr_type, addr, NULL) != 0) {
        /* 失败则重新推断一次地址类型再读（兜底） */
        uint8_t type = 0;
        if (ble_hs_id_infer_auto(0, &type) != 0) {
            return false;
        }
        if (ble_hs_id_copy_addr(type, addr, NULL) != 0) {
            return false;
        }
    }
    return true;
}

/* 公共状态读取接口：供 app 层 "ble" 命令显示当前数值。 */
uint8_t ble_get_heart_rate(void)
{
    return s_heart_rate;
}

uint32_t ble_get_custom_value(void)
{
    return s_custom_value;
}

/* 复制本机 BLE 地址（6 字节）；未启动/未同步时返回 false。 */
bool ble_get_addr(uint8_t addr[6])
{
    return ble_read_addr(addr);
}