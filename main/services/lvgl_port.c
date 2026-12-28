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
 * 说明：本文件只做移植层，不含串口命令和任务入口。
 *       "ui" 命令和开机启动任务 lvgl_start_task 已移到 app/cmd_ui.c。
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_memory_utils.h"
#include "esp_attr.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "lvgl.h"
#include "demos/lv_demos.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_io.h"

#include "spd2010.h"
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
static lv_color_t *s_rot_dma_buf;   /* 90°/270° 旋转时的内部 DMA 中转缓冲 */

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
    if (drv->rotated == LV_DISP_ROT_90 || drv->rotated == LV_DISP_ROT_270) {
        /* 90°/270° 软件旋转时，lv_refr.c 按 max_row = (LV_DISP_ROT_MAX_BUF/2)/area_w
         * 切条刷新。这里强制整行宽(412，4 的倍数)且 y 对齐到 4，可保证 max_row=12，
         * 从而旋转后每个竖条的 X 范围严格满足 SPD2010 的 4 像素对齐要求。 */
        area->x1 = 0;
        area->x2 = SPD2010_LCD_WIDTH - 1;
        area->y1 = (area->y1 >> 2) << 2;
        area->y2 = ((area->y2 >> 2) << 2) + 3;
        if (area->y2 >= SPD2010_LCD_HEIGHT) {
            area->y2 = SPD2010_LCD_HEIGHT - 1;
        }
        return;
    }
    area->x1 = (area->x1 >> 2) << 2;
    area->x2 = ((area->x2 >> 2) << 2) + 3;
}

/* SPI DMA 颜色传输完成回调（esp_lcd 在传输完成时调用，可能在中断上下文中）：
 * 真正在这里通知 LVGL "这块缓冲可以复用了"（取代 flush_cb 里的同步通知）。
 * 在注册回调之前（面板初始化阶段也可能产色）或面板尚未挂接到 LVGL 时不动作。 */
static bool IRAM_ATTR notify_lvgl_flush_ready(esp_lcd_panel_io_handle_t panel_io,
                                              esp_lcd_panel_io_event_data_t *edata,
                                              void *user_ctx)
{
    (void)panel_io;
    (void)edata;
    (void)user_ctx;
    if (s_disp != NULL) {
        lv_disp_flush_ready(&s_disp_drv);
    }
    return false;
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

    /* Color transfer is queued on the SPI DMA queue (trans_queue_depth > 0);
     * it may still be in flight when this call returns. Do NOT render into
     * the buffer again before the transfer is actually done — reuse is
     * gated by lv_disp_flush_ready(), which is called from the DMA
     * color-transfer-done callback (notify_lvgl_flush_ready) below.
     *
     * 90°/270° 软件旋转时 LVGL 临时分配的 rot_buf（默认 10KB）大于
     * CONFIG_SPIRAM_MALLOC_ALWAYSINTERNAL(4096)，会落在 PSRAM 中；
     * SPI DMA 不能直接读取 PSRAM，因此这里拷进内部 DMA 中转缓冲。 */
    const void *src = color_map;
    if (!esp_ptr_dma_capable(color_map) && s_rot_dma_buf != NULL) {
        size_t bytes = (size_t)(area->x2 - area->x1 + 1) *
                       (size_t)(area->y2 - area->y1 + 1) * sizeof(lv_color_t);
        if (bytes <= LV_DISP_ROT_MAX_BUF) {
            memcpy(s_rot_dma_buf, color_map, bytes);
            src = s_rot_dma_buf;
        } else {
            ESP_LOGW(TAG, "rotated flush too big for DMA buf: %u > %u",
                     (unsigned)bytes, (unsigned)LV_DISP_ROT_MAX_BUF);
        }
    }

    esp_lcd_panel_draw_bitmap(panel, area->x1, area->y1,
                              area->x2 + 1, area->y2 + 1, src);

    /* lv_disp_flush_is_last(): query whether this flush is the last chunk of
     * the current frame. It only reads the rendering state, so calling it
     * here (before flush_ready arrives via the DMA callback) is fine. */
    if (lv_disp_flush_is_last(drv)) {
        frame_synced = false;   /* frame finished -> next flush re-syncs */
    }

    /* Note: lv_disp_flush_ready() is NOT called here. It is called from
     * notify_lvgl_flush_ready() when the SPI DMA transfer actually
     * completes, so LVGL never reuses a buffer still being read by DMA
     * (prevents graffiti/shifted lines from buffer overwrite racing). */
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

    /* 色彩传输完成的 DMA 回调 -> lv_disp_flush_ready。
     * 在 LVGL 开始渲染之前注册好。 */
    esp_lcd_panel_io_callbacks_t io_cbs = {
        .on_color_trans_done = notify_lvgl_flush_ready,
    };
    esp_err_t err2 = esp_lcd_panel_io_register_event_callbacks(spd2010_get_io(),
                                                               &io_cbs, NULL);
    if (err2 != ESP_OK) {
        ESP_LOGE(TAG, "register flush-ready callback failed: %s", esp_err_to_name(err2));
        return err2;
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
     *   80 lines x2 -> 40 x2 -> 20 x2 -> 10 x1 (single buffer).
     * 更大的单块缓冲 = 每帧更少的"切块"（更少的窗口命令/入队开销），
     * 全帧 GRAM 写窗口更短，滚动等大区域重绘更不易被面板扫描追上。
     * Even a single small buffer works, just with more flush calls. */
    static const int candidate_lines[] = { 80, LVGL_BUF_LINES, 20, 10 };
    lv_color_t *buf1 = NULL;
    lv_color_t *buf2 = NULL;
    size_t pixels = 0;
    int chosen_lines = LVGL_BUF_LINES;

    for (size_t i = 0; i < sizeof(candidate_lines) / sizeof(candidate_lines[0]); i++) {
        chosen_lines = candidate_lines[i];
        pixels = (size_t)SPD2010_LCD_WIDTH * candidate_lines[i];
        size_t bytes = pixels * sizeof(lv_color_t);
        buf1 = heap_caps_malloc(bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (buf1 == NULL) {
            continue;
        }
        buf2 = heap_caps_malloc(bytes, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        ESP_LOGW(TAG, "LVGL draw buffers: %d lines x%s",
                 chosen_lines, buf2 ? "2" : "1");
        break;
    }

    if (buf1 == NULL) {
        ESP_LOGE(TAG, "no memory for LVGL draw buffers");
        lvgl_port_unlock();
        return ESP_ERR_NO_MEM;
    }
    /* buf2 may be NULL -> single buffering (still valid for LVGL). */
    lv_disp_draw_buf_init(&s_disp_buf, buf1, buf2, pixels);

    /* 预先申请内部 DMA 中转缓冲，供 90°/270° 软件旋转时使用。 */
    if (s_rot_dma_buf == NULL) {
        s_rot_dma_buf = heap_caps_malloc(LV_DISP_ROT_MAX_BUF,
                                         MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (s_rot_dma_buf == NULL) {
            ESP_LOGW(TAG, "no internal DMA RAM for 90/270 rotation buffer");
        }
    }

    lv_disp_drv_init(&s_disp_drv);
    s_disp_drv.hor_res = SPD2010_LCD_WIDTH;      /* 水平分辨率 */
    s_disp_drv.ver_res = SPD2010_LCD_HEIGHT;     /* 垂直分辨率 */
    s_disp_drv.flush_cb = flush_cb;              /* 把画面送到屏的回调 */
    s_disp_drv.rounder_cb = rounder_cb;          /* 对齐绘制区域(SPD2010 要求 4 像素对齐) */
    s_disp_drv.draw_buf = &s_disp_buf;           /* LVGL 的绘制缓冲 */
    s_disp_drv.user_data = panel;                /* 把面板句柄透传给 flush_cb */
    s_disp_drv.sw_rotate = 1;                    /* 启用 LVGL 软件旋转（同步旋转触摸坐标） */
    s_disp_drv.rotated = LV_DISP_ROT_NONE;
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
             SPD2010_LCD_WIDTH, SPD2010_LCD_HEIGHT, chosen_lines);
    return ESP_OK;
}

bool lvgl_port_is_ready(void)
{
    return s_ready;
}

void lvgl_port_set_rotation(uint16_t deg)
{
    if (!s_ready || s_disp == NULL) {
        return;
    }

    lv_disp_rot_t rot;
    switch (deg) {
    case 90:
        rot = LV_DISP_ROT_90;
        break;
    case 180:
        rot = LV_DISP_ROT_180;
        break;
    case 270:
        rot = LV_DISP_ROT_270;
        break;
    default:
        rot = LV_DISP_ROT_NONE;
        break;
    }

    lvgl_port_lock();
    if (lv_disp_get_rotation(s_disp) != rot) {
        lv_disp_set_rotation(s_disp, rot);
        ESP_LOGI(TAG, "display rotation set to %u deg", (unsigned)(rot * 90));
    }
    lvgl_port_unlock();
}

uint16_t lvgl_port_get_rotation(void)
{
    if (!s_ready || s_disp == NULL) {
        return 0;
    }
    lvgl_port_lock();
    uint16_t deg = (uint16_t)(lv_disp_get_rotation(s_disp) * 90);
    lvgl_port_unlock();
    return deg;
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
