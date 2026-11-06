/*
 * ble.c - ESP32-S3 CLI 的 蓝牙低功耗(BLE) 功能（GATT Server 从机）
 * ============================================================================
 * 这个文件实现了：
 *   1. BLE 协议栈(NimBLE)的启动/停止
 *   2. 对外广播，让手机能搜索到本设备
 *   3. 提供两个 GATT 服务供手机连接后读写：
 *        - 心率服务(标准 UUID 0x180D)：手机读取心率，也可开启通知
 *        - 自定义服务(128-bit UUID)：一个"读"特征 + 一个"写"特征
 *   4. 通过串口终端里的 "ble" 命令控制以上功能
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

#include "commands.h"     /* 本项目的 CLI 注册框架 */
#include "ble.h"          /* 本模块对外接口 */

/* 日志标签，日志会显示成 "ble: ..." */
static const char *TAG = "ble";

/* ---------------------------------------------------------------------------
 * 模块内部状态变量（s_ 开头表示 static / 本文件私有）
 * ------------------------------------------------------------------------- */
static bool s_running;          /* BLE 协议栈是否正在运行 */
static bool s_nvs_ready;        /* NVS 是否已初始化 */
static uint8_t s_own_addr_type; /* 本机 BLE 地址类型（public / random），同步后才有值 */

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

/* 提前声明（这两个函数在后面定义，这里先声明让编译器知道） */
static void start_advertising(void);
static int gap_event_handler(struct ble_gap_event *event, void *arg);

/* ===========================================================================
 * 第一部分：GATT 特征访问回调
 * ---------------------------------------------------------------------------
 * 手机"读"或"写"某个特征时，协议栈会自动调用对应特征的 access_cb。
 * 参数 ctxt 里：
 *   - ctxt->op ：操作类型（读特征 / 写特征）
 *   - ctxt->om ：数据缓冲区（读时往里塞数据，写时从里取数据）
 * 返回值：0 表示成功，非 0 是 ATT 错误码。
 * =========================================================================== */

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
    /* 4 个字节拼回 32 位整数（低字节在前） */
    s_custom_write = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
                     ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
    ESP_LOGI(TAG, "custom write: 0x%08lx", (unsigned long)s_custom_write);
    return 0;
}

/* ===========================================================================
 * 第二部分：GATT 服务表（仅描述"提供哪些服务/特征"，是声明式的蓝图）
 * ---------------------------------------------------------------------------
 * 数组每项描述一个服务；服务的 characteristics 数组每项描述一个特征；
 * 数组末尾都要用 { 0 } 结尾（type=0 / uuid=NULL 表示结束）。
 * =========================================================================== */
static const struct ble_gatt_svc_def gatt_svcs[] = {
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
            },
            {
                .uuid = &custom_wr_uuid.u,       /* 写特征 */
                .access_cb = custom_wr_access,
                .flags = BLE_GATT_CHR_F_WRITE,   /* 仅可写 */
                .val_handle = &custom_wr_handle,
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

/* ===========================================================================
 * 第六部分："ble" 命令处理
 * ---------------------------------------------------------------------------
 * 串口终端输入 "ble xxx" 时进入这里，按第二个参数(子命令)分发。
 * =========================================================================== */
static int cmd_ble(int argc, char **argv)
{
    /* 没参数 → 打印用法 */
    if (argc < 2) {
        printf("Usage: ble <cmd>\r\n");
        printf("  ble on          start BLE (advertising + GATT server)\r\n");
        printf("  ble off         stop BLE\r\n");
        printf("  ble status      show BLE state\r\n");
        printf("  ble addr        show BLE device name and address\r\n");
        printf("  ble hr <bpm>    set heart-rate value\r\n");
        printf("  ble set <value> set custom read characteristic value\r\n");
        printf("  ble get         show last value written by the phone\r\n");
        return 1;
    }

    const char *sub = argv[1];   /* 子命令 */

    /* ble addr：显示设备名和 BLE 地址 */
    if (strcmp(sub, "addr") == 0) {
        printf("ble: name = \"%s\"\r\n", BLE_DEVICE_NAME);
        uint8_t addr[6];
        if (ble_read_addr(addr)) {
            /* 地址按"高位在前"打印，和手机 App 显示的顺序一致 */
            printf("ble: address = %02X:%02X:%02X:%02X:%02X:%02X\r\n",
                   addr[5], addr[4], addr[3], addr[2], addr[1], addr[0]);
        } else if (!s_running) {
            printf("ble: address not available (BLE stopped; run 'ble on')\r\n");
        } else {
            printf("ble: address not available (stack not synced yet)\r\n");
        }
        return 0;
    }

    /* ble on：启动 BLE */
    if (strcmp(sub, "on") == 0) {
        esp_err_t err = ble_start();
        if (err != ESP_OK) {
            printf("ble: start failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("ble: started, advertising as \"%s\"\r\n", BLE_DEVICE_NAME);
        return 0;
    }

    /* ble off：停止 BLE */
    if (strcmp(sub, "off") == 0) {
        ble_stop();
        printf("ble: stopped\r\n");
        return 0;
    }

    /* ble status：显示运行状态和当前各特征值 */
    if (strcmp(sub, "status") == 0) {
        printf("ble: %s\r\n", ble_is_running() ? "running" : "stopped");
        printf("  heart rate = %u bpm\r\n", s_heart_rate);
        printf("  custom read = %lu\r\n", (unsigned long)s_custom_value);
        printf("  custom write(last) = %lu\r\n", (unsigned long)s_custom_write);
        return 0;
    }

    /* ble hr <bpm>：设置心率值（0..255） */
    if (strcmp(sub, "hr") == 0) {
        if (argc < 3) {
            printf("Usage: ble hr <bpm>\r\n");
            return 1;
        }
        int v = atoi(argv[2]);
        if (v < 0 || v > 255) {
            printf("ble: bpm must be 0..255\r\n");
            return 1;
        }
        ble_set_heart_rate((uint8_t)v);
        printf("ble: heart rate = %d bpm\r\n", v);
        return 0;
    }

    /* ble set <value>：设置自定义读特征的值（支持 0x 十六进制） */
    if (strcmp(sub, "set") == 0) {
        if (argc < 3) {
            printf("Usage: ble set <value>\r\n");
            return 1;
        }
        uint32_t v = (uint32_t)strtoul(argv[2], NULL, 0);
        ble_set_custom_value(v);
        printf("ble: custom read = %lu\r\n", (unsigned long)v);
        return 0;
    }

    /* ble get：查看手机最后写入自定义写特征的值 */
    if (strcmp(sub, "get") == 0) {
        printf("ble: last custom write = %lu (0x%08lx)\r\n",
               (unsigned long)ble_get_custom_write(),
               (unsigned long)ble_get_custom_write());
        return 0;
    }

    /* 都不匹配 */
    printf("Unknown ble subcommand '%s' (use on|off|status|hr|set|get)\r\n", sub);
    return 1;
}

/* 命令表：把 "ble" 命令登记到本项目的 CLI 框架 */
static const cli_cmd_desc_t ble_commands[] = {
    { "ble", "BLE: on|off|status|addr|hr <bpm>|set <value>|get", cmd_ble, NULL, 0 },
};

/* 供 cli.c 调用：注册 ble 命令 */
void ble_register_commands(void)
{
    cli_register_commands(ble_commands,
                          sizeof(ble_commands) / sizeof(ble_commands[0]));
}
