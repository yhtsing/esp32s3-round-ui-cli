/*
 * lvgl_port.c - LVGL 图形库移植层（对接 SPD2010 屏 + 触摸）
 * ============================================================================
 * LVGL 是一个 GUI 库，它自己不直接操作硬件，需要通过"移植层"对接：
 *   1. 显示：LVGL 画好一块区域后，调用 flush_cb 把像素送到屏上
 *   2. 输入：LVGL 通过 read_cb 读取触摸坐标
 *   3. 心跳：LVGL 需要知道"过了多少毫秒"，用 esp_timer 定时调 lv_tick_inc
 *   4. 调度：一个任务循环调用 lv_timer_handler() 处理 LVGL 的刷新/动画
 *
 * 重要：LVGL 不是线程安全的！任何在 LVGL 任务之外调用 LVGL API 的代码
 *       （例如 lcd 命令、ui 命令）都必须用 lvgl_port_lock()/unlock() 包住，
 *       否则会和后台刷新任务同时改 LVGL 内部数据 -> 崩溃或错乱。
 *
 * 本文件还提供 "ui" 串口命令（init/boot/demo）和开机启动任务 lvgl_start_task。
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "lvgl.h"
#include "demos/lv_demos.h"
#include "esp_lcd_panel_ops.h"

#include "spd2010.h"
#include "commands.h"
#include "lvgl_port.h"

static const char *TAG = "lvgl_port";

static lv_disp_draw_buf_t s_disp_buf;
static lv_disp_drv_t s_disp_drv;
static lv_indev_drv_t s_indev_drv;
static lv_disp_t *s_disp;
static esp_timer_handle_t s_tick_timer;
static TaskHandle_t s_lvgl_task;
static bool s_ready;
static SemaphoreHandle_t s_lvgl_mutex;

#define LVGL_BUF_LINES   40
#define LVGL_TICK_MS     2

void lvgl_port_lock(void)
{
    if (s_lvgl_mutex) {
        xSemaphoreTakeRecursive(s_lvgl_mutex, portMAX_DELAY);
    }
}

void lvgl_port_unlock(void)
{
    if (s_lvgl_mutex) {
        xSemaphoreGiveRecursive(s_lvgl_mutex);
    }
}

static void tick_cb(void *arg)
{
    lv_tick_inc(LVGL_TICK_MS);
}

/* SPD2010 (QSPI) requires the draw window X range to be aligned to 4 pixels,
 * otherwise the panel ignores/misrenders the update (symptom: black/white
 * scrambled screen). Round the area like the vendor driver does. */
static void rounder_cb(lv_disp_drv_t *drv, lv_area_t *area)
{
    area->x1 = (area->x1 >> 2) << 2;
    area->x2 = ((area->x2 >> 2) << 2) + 3;
}

/* Draw buffer -> panel. LVGL color is RGB565 (2 bytes, byte-swapped via CONFIG_LV_COLOR_16_SWAP). */
static void flush_cb(lv_disp_drv_t *drv, const lv_area_t *area, lv_color_t *color_map)
{
    esp_lcd_panel_handle_t panel = (esp_lcd_panel_handle_t)drv->user_data;

    /* Sync once per frame: wait for TE only on the first flush of a frame so
     * that GRAM updates align with the panel scan (no tearing). The rest of
     * the flushes in the same frame are chained after it. */
    static bool frame_synced;
    if (!frame_synced) {
        spd2010_wait_te(20);
        frame_synced = true;
    }

    esp_lcd_panel_draw_bitmap(panel, area->x1, area->y1,
                              area->x2 + 1, area->y2 + 1, color_map);
    lv_disp_flush_ready(drv);

    /* lv_disp_flush_is_last() must be called AFTER lv_disp_flush_ready(). */
    if (lv_disp_flush_is_last(drv)) {
        frame_synced = false;   /* frame finished -> next flush re-syncs */
    }
}

/* 触摸读取回调：LVGL 每次要更新触摸状态时会调用这里。
 * spd2010_get_touch() 返回 true 表示有触摸，把坐标交给 LVGL，
 * 否则告诉 LVGL "松开"状态。注意 LVGL 一次只上报一个点。 */
static void touch_read_cb(lv_indev_drv_t *drv, lv_indev_data_t *data)
{
    uint16_t x = 0, y = 0;
    uint8_t n = 0;
    if (spd2010_get_touch(&x, &y, &n)) {
        data->point.x = x;
        data->point.y = y;
        data->state = LV_INDEV_STATE_PR;
    } else {
        data->state = LV_INDEV_STATE_REL;
    }
}

/* 后台 LVGL 任务循环：定期处理 LVGL 的刷新、动画、输入等 */
static void lvgl_task(void *arg)
{
    while (1) {
        lvgl_port_lock();                         /* 加锁，独占访问 LVGL */
        uint32_t wait = lv_timer_handler();       /* 处理一次内部定时器，返回下次需等待的毫秒 */
        lvgl_port_unlock();                       /* 解锁 */
        if (wait < 5) {
            wait = 5;                             /* 至少等 5ms，避免空转占满 CPU */
        }
        vTaskDelay(pdMS_TO_TICKS(wait));
    }
}

esp_err_t lvgl_port_init(void)
{
    if (s_ready) {
        return ESP_OK;   /* 已初始化，避免重复初始化 */
    }

    /* Display must be up first. */
    esp_err_t err = spd2010_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "spd2010_init failed");
        return err;
    }
    esp_lcd_panel_handle_t panel = (esp_lcd_panel_handle_t)spd2010_get_panel();
    if (panel == NULL) {
        return ESP_FAIL;
    }

    /* Recursive mutex: LVGL must be accessed from one context at a time. */
    s_lvgl_mutex = xSemaphoreCreateRecursiveMutex();
    if (s_lvgl_mutex == NULL) {
        ESP_LOGE(TAG, "failed to create LVGL mutex");
        return ESP_ERR_NO_MEM;
    }

    lvgl_port_lock();
    lv_init();

    /* Draw buffers must live in internal DMA-capable RAM (SPI/QSPI DMA can't
     * read PSRAM). After BLE + WiFi are enabled, internal DMA RAM is scarce,
     * so try progressively smaller buffers until allocation succeeds:
     *   40 lines x2 -> 20 x2 -> 10 x2 -> 10 x1 (single buffer).
     * Even a single small buffer works, just with more flush calls. */
    static const int candidate_lines[] = { LVGL_BUF_LINES, 20, 10 };
    lv_color_t *buf1 = NULL;
    lv_color_t *buf2 = NULL;
    size_t pixels = 0;

    for (size_t i = 0; i < sizeof(candidate_lines) / sizeof(candidate_lines[0]); i++) {
        pixels = (size_t)SPD2010_LCD_WIDTH * candidate_lines[i];
        size_t bytes = pixels * sizeof(lv_color_t);
        buf1 = heap_caps_malloc(bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (buf1 == NULL) {
            continue;
        }
        buf2 = heap_caps_malloc(bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        ESP_LOGW(TAG, "LVGL draw buffers: %d lines x%s",
                 candidate_lines[i], buf2 ? "2" : "1");
        break;
    }

    if (buf1 == NULL) {
        ESP_LOGE(TAG, "no memory for LVGL draw buffers");
        lvgl_port_unlock();
        return ESP_ERR_NO_MEM;
    }
    /* buf2 may be NULL -> single buffering (still valid for LVGL). */
    lv_disp_draw_buf_init(&s_disp_buf, buf1, buf2, pixels);

    lv_disp_drv_init(&s_disp_drv);
    s_disp_drv.hor_res = SPD2010_LCD_WIDTH;      /* 水平分辨率 */
    s_disp_drv.ver_res = SPD2010_LCD_HEIGHT;     /* 垂直分辨率 */
    s_disp_drv.flush_cb = flush_cb;              /* 把画面送到屏的回调 */
    s_disp_drv.rounder_cb = rounder_cb;          /* 对齐绘制区域(SPD2010 要求 4 像素对齐) */
    s_disp_drv.draw_buf = &s_disp_buf;           /* LVGL 的绘制缓冲 */
    s_disp_drv.user_data = panel;                /* 把面板句柄透传给 flush_cb */
    s_disp = lv_disp_drv_register(&s_disp_drv);  /* 注册显示驱动 */

    /* 注册触摸输入设备 */
    lv_indev_drv_init(&s_indev_drv);
    s_indev_drv.type = LV_INDEV_TYPE_POINTER;     /* 指针类型(触摸屏) */
    s_indev_drv.disp = s_disp;
    s_indev_drv.read_cb = touch_read_cb;         /* 读触摸坐标的回调 */
    lv_indev_drv_register(&s_indev_drv);

    /* 用 esp_timer 每 2ms 给 LVGL 累加时间(心跳)，LVGL 靠它计算动画/超时 */
    const esp_timer_create_args_t tick_args = {
        .callback = &tick_cb,
        .name = "lvgl_tick",
    };
    ESP_ERROR_CHECK(esp_timer_create(&tick_args, &s_tick_timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(s_tick_timer, LVGL_TICK_MS * 1000));

    lvgl_port_unlock();

    s_ready = true;
    xTaskCreate(lvgl_task, "lvgl", LVGL_PORT_TASK_STACK_SIZE, NULL,
                LVGL_PORT_TASK_PRIORITY, &s_lvgl_task);

    ESP_LOGI(TAG, "LVGL port ready (%dx%d, %d-line buffers)",
             SPD2010_LCD_WIDTH, SPD2010_LCD_HEIGHT, LVGL_BUF_LINES);
    return ESP_OK;
}

bool lvgl_port_is_ready(void)
{
    return s_ready;
}

void lvgl_port_show_demo(void)
{
    lvgl_port_lock();
#if CONFIG_LV_USE_DEMO_WIDGETS
    lv_demo_widgets();
#else
    ESP_LOGW(TAG, "widgets demo not enabled in sdkconfig");
#endif
    lvgl_port_unlock();
}

/* Button click -> switch to the widgets demo. Runs in the LVGL task context. */
static void demo_btn_cb(lv_event_t *e)
{
    (void)e;
    lvgl_port_show_demo();
}

/* 绘制一个简单的开机/主界面：深色背景 + 标题 + 副标题 + 一个按钮。
 * 深色背景便于一眼看出"屏正常工作"(否则未初始化时是白屏)。
 * 画界面要持有 LVGL 锁。 */
void lvgl_port_show_boot(void)
{
    lvgl_port_lock();

    lv_obj_t *scr = lv_scr_act();

    /* Dark background so a working panel is obvious (not white/uninit). */
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x102030), 0);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "ESP32-S3 CLI");
    lv_obj_set_style_text_color(title, lv_color_hex(0x00E0FF), 0);
    lv_obj_set_style_text_font(title, &lv_font_montserrat_16, 0);
    lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 40);

    lv_obj_t *sub = lv_label_create(scr);
    lv_label_set_text(sub, "SPD2010 412x412  LVGL 8.3");
    lv_obj_set_style_text_color(sub, lv_color_hex(0xE0E0E0), 0);
    lv_obj_align(sub, LV_ALIGN_TOP_MID, 0, 90);

    lv_obj_t *btn = lv_btn_create(scr);
    lv_obj_set_size(btn, 160, 60);
    lv_obj_align(btn, LV_ALIGN_CENTER, 0, 20);
    lv_obj_add_event_cb(btn, demo_btn_cb, LV_EVENT_CLICKED, NULL);

    lv_obj_t *btn_label = lv_label_create(btn);
    lv_label_set_text(btn_label, "UI demo");
    lv_obj_center(btn_label);

    lvgl_port_unlock();

    ESP_LOGI(TAG, "boot screen drawn");
}

/* ------------------------------------------------------------------ */
/* ui <init|demo> test command                                        */
/* ------------------------------------------------------------------ */
static int cmd_ui(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: ui <cmd>\r\n");
        printf("  ui init   initialize LVGL + display + touch\r\n");
        printf("  ui boot   show the boot/home screen\r\n");
        printf("  ui demo   run the LVGL widgets demo\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "init") == 0) {
        if (lvgl_port_init() != ESP_OK) {
            printf("ui: init failed\r\n");
            return 1;
        }
        printf("ui: LVGL init ok\r\n");
        return 0;
    }

    if (strcmp(sub, "boot") == 0) {
        if (lvgl_port_init() != ESP_OK) {
            printf("ui: init failed\r\n");
            return 1;
        }
        lvgl_port_show_boot();
        printf("ui: boot screen shown\r\n");
        return 0;
    }

    if (strcmp(sub, "demo") == 0) {
        if (lvgl_port_init() != ESP_OK) {
            printf("ui: init failed\r\n");
            return 1;
        }
        lvgl_port_show_demo();
        printf("ui: widgets demo started\r\n");
        return 0;
    }

    printf("Unknown ui subcommand '%s' (use init|demo)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t lvgl_port_commands[] = {
    { "ui", "LVGL: init | boot | demo", cmd_ui, NULL, 0 },
};

void lvgl_port_register_commands(void)
{
    cli_register_commands(lvgl_port_commands,
                          sizeof(lvgl_port_commands) / sizeof(lvgl_port_commands[0]));
}

/* ------------------------------------------------------------------ */
/* Startup task: bring up LCD + LVGL at boot                          */
/* ------------------------------------------------------------------ */
/* 开机任务入口：初始化 LCD + LVGL，画出开机界面，然后自删(刷新在后台任务里持续运行) */
void lvgl_start_task(void *arg)
{
    if (lvgl_port_init() != ESP_OK) {
        ESP_LOGE(TAG, "startup init failed");
        vTaskDelete(NULL);
        return;
    }
    lvgl_port_show_boot();
    ESP_LOGI(TAG, "LCD + LVGL initialized at startup");
    vTaskDelete(NULL);
}
