/*
 * ui_app.c - 圆形屏应用主界面：四页横向滑动（tileview），默认停在时钟页
 * ============================================================================
 *   页1 时间 + IMU：每 1s 读 PCF85063 更新时钟，每 500ms 读 QMI8658 更新数据，
 *                   每 30s 读电池电压（多次采样取平均，变化才刷新）
 *                   时间上方小字显示当前电池电压
 *   页2 音乐      ：扫描 /sdcard 根目录的 .mp3/.wav，点击行播放（pcm5101 异步
 *                   播放），播放中的行高亮 + 图标变 STOP，结束自动取消高亮
 *   页3 图库      ：扫描 /sdcard 根目录的 .jpg/.sjpg/.png/.bmp（小写扩展名，
 *                   与 LVGL 解码器识别规则一致），点击行进入全屏预览
 *                   （超尺寸自动等比缩小），点击关闭
 *
 * 页序：0=USB 模式切换  1=时钟(默认显示)  2=音乐  3=图库
 * 页面切换用 tileview（横向拖拽），屏幕下方有四个圆点指示当前页。
 * SD 卡文件列表在"进入对应页"时刷新（tile 切换即重新扫描），最多
 * UI_MAX_FILES 个，按文件名排序。音频/图片两个列表各用一份数组，避免页间串扰。
 *
 * 依赖：
 *  - CONFIG_LV_FONT_MONTSERRAT_48（大时钟字体）、14/16（默认已开）
 *  - CONFIG_LV_USE_SJPG（默认已开）、CONFIG_LV_USE_PNG / LV_USE_BMP
 *    （已在 sdkconfig.defaults 打开）
 *  - 字体为 Montserrat（无中文字形），界面文字用英文；文件名过长会"..."截断
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>
#include <strings.h>            /* strcasecmp */
#include <dirent.h>
#include <sys/stat.h>
#include <stdlib.h>

#include "esp_log.h"

#include "lvgl.h"
#include "spd2010.h"
#include "lvgl_port.h"          /* lvgl_port_lock()/unlock() */

#include "ui_app.h"

#include "pcf85063.h"
#include "qmi8658.h"
#include "pcm5101.h"
#include "sd_card.h"
#include "battery.h"   /* battery_read_voltage_mv：显示当前电量 */
#include "weather.h"
#include "wifi.h"   /* wifi_is_connected：天气行需要知道联网状态 */
#include "usb_msc.h"  /* USB U 盘 / APP 模式切换（第 4 页） */

static const char *TAG = "ui_app";

/* ------------------------------------------------------------------ */
/* 常量                                                                */
/* ------------------------------------------------------------------ */

#define UI_MAX_FILES        16        /* 每个列表最多显示的文件数 */
#define UI_PATH_LEN         220       /* 单条路径缓冲大小(FATFS LFN 255 内) */
#define UI_PREVIEW_SIZE     392       /* 预览图最长边（视区留边） */

/* 配色 */
#define COL_BG            0x000810    /* 屏幕背景（近黑） */
#define COL_PANEL         0x14202E    /* 列表面板底色 */
#define COL_ACCENT        0x00E0FF    /* 强调色（青） */
#define COL_TEXT          0xE0E0E0    /* 常规文字 */
#define COL_TEXT_DIM      0x8A97A5    /* 弱化文字 */
#define COL_DOT_OFF       0x3A4450    /* 未选中的页码点 */
#define COL_ROW_ACTIVE    0x083A4C    /* 正在播放的行 */
#define COL_WEATHER       0xFFC860    /* 天气行（暖黄，与 IMU 青色区分） */

/* 音频扩展名（大小写不敏感）/ 图片扩展名（图片须为小写：
 * LVGL 的 SJPG/PNG/BMP 解码器内部用 strcmp 区分大小写识别扩展名，
 * 保持一致才能保证列表里的每一项都能真正解码） */
static const char *const AUDIO_EXTS[] = { "mp3", "wav" };
static const char *const IMG_EXTS[]   = { "jpg", "sjpg", "png", "bmp" };

static const char *WD_NAMES[] = { "Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat" };

/* ------------------------------------------------------------------ */
/* 状态                                                                */
/* ------------------------------------------------------------------ */

static bool s_built;                  /* 界面已创建（防重复构建） */
static lv_obj_t *s_ui_scr;            /* 主界面对应的屏幕（默认屏） */

#define UI_PAGE_COUNT   4             /* 页数：时钟 / 音乐 / 图库 / 模式 */

static lv_obj_t *s_tv;                /* tileview 根对象 */
static lv_obj_t *s_dots[UI_PAGE_COUNT]; /* 底部页码指示点 */

/* 页1 时间 + IMU */
static lv_obj_t *s_batt_label;      /* 时间上方：当前电量（小字） */
static lv_obj_t *s_time_label;
static lv_obj_t *s_date_label;
static lv_obj_t *s_imu_label;
static lv_obj_t *s_weather_label;   /* 时钟页底部：城市 + 天气 */
static bool      s_rtc_retry_done;    /* RTC 失败时补 init 只做一次 */

/* 页2 音乐 */
static lv_obj_t *s_audio_title;
static lv_obj_t *s_audio_list;
static char      s_a_paths[UI_MAX_FILES][UI_PATH_LEN];
static lv_obj_t *s_playing_row;               /* 正在播放的行（NULL=无） */
static char      s_playing_path[UI_PATH_LEN]; /* 正在播放的文件 */

/* 页3 图库 */
static lv_obj_t *s_img_title;
static lv_obj_t *s_img_list;
static char      s_i_paths[UI_MAX_FILES][UI_PATH_LEN];
static lv_obj_t *s_preview;           /* 全屏预览浮层（NULL=未打开） */
static char      s_preview_src[UI_PATH_LEN + 8];  /* "A:/sdcard/xxx" 形式的 LVGL 路径 */

/* 页4 模式切换（USB U盘 / APP） */
static lv_obj_t *s_mode_status;       /* 当前模式文字 */
static lv_obj_t *s_mode_btn;          /* 切换按钮 */
static lv_obj_t *s_mode_btn_label;    /* 按钮文字 */
static lv_obj_t *s_confirm_box;       /* 确认弹窗（msgbox） */

/* ------------------------------------------------------------------ */
/* 小工具                                                              */
/* ------------------------------------------------------------------ */

/* 返回 path 中的文件名（去掉目录部分） */
static const char *file_name_of(const char *path)
{
    const char *p = strrchr(path, '/');
    return p ? p + 1 : path;
}

/*
 * 文件名是否匹配扩展名表。
 * ci=true  大小写不敏感（音频，我们自己的播放器按内容识别）。
 * ci=false 严格小写匹配（图片，和 LVGL 解码器行为一致）。
 */
static bool ext_match(const char *name, const char *const *exts, int n_ext)
{
    const char *dot = strrchr(name, '.');
    if (dot == NULL) {
        return false;
    }
    dot++;
    for (int i = 0; i < n_ext; i++) {
        if (strcmp(dot, exts[i]) == 0) {
            return true;
        }
    }
    return false;
}

/* qsort 比较器：元素是 path 字符串，按（不带目录的）文件名升序 */
static int cmp_by_name(const void *a, const void *b)
{
    return strcmp(file_name_of((const char *)a), file_name_of((const char *)b));
}

/*
 * 扫描 /sdcard 根目录，把匹配扩展名的文件路径拷进 pool 并按文件名排序，
 * 返回条数（最多 UI_MAX_FILES）。
 */
static int scan_files(char pool[][UI_PATH_LEN],
                      const char *const *exts, int n_ext, bool ci)
{
    int n = 0;

    DIR *dir = opendir(SD_MOUNT_POINT);
    if (dir == NULL) {
        return 0;
    }

    struct dirent *ent;
    struct stat    st;
    while ((ent = readdir(dir)) != NULL && n < UI_MAX_FILES) {
        if (ent->d_name[0] == '.') {
            continue;                                   /* 隐藏项 */
        }
        if (ci) {
            const char *dot = strrchr(ent->d_name, '.');
            if (dot == NULL) {
                continue;
            }
            bool ok = false;
            for (int i = 0; i < n_ext; i++) {
                if (strcasecmp(dot + 1, exts[i]) == 0) { ok = true; break; }
            }
            if (!ok) {
                continue;
            }
        } else if (!ext_match(ent->d_name, exts, n_ext)) {
            continue;                                   /* 扩展名不符 */
        }

        char path[UI_PATH_LEN];
        /* 手工拼接路径：GCC 看不见运行时长度检查，用 snprintf 会报
         * -Wformat-truncation（d_name 最多 255 字节）。 */
        size_t bn = strlen(SD_MOUNT_POINT);
        size_t fn = strlen(ent->d_name);
        if (bn + 1 + fn >= sizeof(path)) {
            continue;                                   /* 名字太长，跳过 */
        }
        memcpy(path, SD_MOUNT_POINT, bn);
        path[bn] = '/';
        memcpy(path + bn + 1, ent->d_name, fn + 1);     /* 连 '\0' 一起拷 */
        if (stat(path, &st) == 0 && S_ISDIR(st.st_mode)) {
            continue;                                   /* 跳过目录 */
        }
        strcpy(pool[n], path);
        n++;
    }
    closedir(dir);

    qsort(pool, n, UI_PATH_LEN, cmp_by_name);
    return n;
}

/* ------------------------------------------------------------------ */
/* 页2 音乐：播放控制                                                  */
/* ------------------------------------------------------------------ */

/* 某"行"进入播放态：高亮 + 图标 STOP */
static void mark_row_playing(lv_obj_t *row)
{
    lv_obj_set_style_bg_color(row, lv_color_hex(COL_ROW_ACTIVE),
                              LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_t *icon = lv_obj_get_child(row, 0);
    if (icon != NULL) {
        lv_img_set_src(icon, LV_SYMBOL_STOP);
    }
}

/* 某"行"退出播放态：图标 PLAY + 清掉本地样式（恢复默认配色） */
static void clear_row_playing(lv_obj_t *row)
{
    lv_obj_remove_local_style_prop(row, LV_STYLE_BG_COLOR,
                                   LV_PART_MAIN | LV_STATE_DEFAULT);
    lv_obj_t *icon = lv_obj_get_child(row, 0);
    if (icon != NULL) {
        lv_img_set_src(icon, LV_SYMBOL_PLAY);
    }
}

/*
 * 点击音频行：
 *   点"正在播放"的行 -> 停止；点其他行 -> 停旧的、异步播放新的并高亮。
 * pcm5101_play_file() 立即返回，实际播放走 audio player 自己的任务。
 */
static void audio_row_cb(lv_event_t *e)
{
    lv_obj_t   *row  = lv_event_get_target(e);
    const char *path = lv_event_get_user_data(e);

    if (row == s_playing_row) {
        pcm5101_stop();
        clear_row_playing(row);
        s_playing_row = NULL;
        return;
    }

    if (s_playing_row != NULL) {
        clear_row_playing(s_playing_row);
        s_playing_row = NULL;
    }
    pcm5101_stop();                     /* 相当于"暂停旧的"再切歌 */

    if (pcm5101_play_file(path) != ESP_OK) {
        ESP_LOGE(TAG, "play failed: %s", path);
        return;
    }
    s_playing_row = row;
    strncpy(s_playing_path, path, sizeof(s_playing_path) - 1);
    s_playing_path[sizeof(s_playing_path) - 1] = '\0';
    mark_row_playing(row);
}

/* 周期（400ms）检查播放状态：播完/停止后自动去掉行高亮 */
static void audio_poll_cb(lv_timer_t *timer)
{
    (void)timer;
    if (s_playing_row != NULL && !pcm5101_is_playing()) {
        clear_row_playing(s_playing_row);
        s_playing_row = NULL;
    }
}

/* ------------------------------------------------------------------ */
/* 页3 图库：预览浮层                                                  */
/* ------------------------------------------------------------------ */

/* 点浮层任意处关闭预览 */
static void preview_close_cb(lv_event_t *e)
{
    lv_obj_t *o = lv_event_get_user_data(e);
    if (o == s_preview) {
        s_preview = NULL;
    }
    lv_obj_del(o);
}

static void show_preview(const char *path);   /* 后置定义，先声明 */

/* 点击图片行：打开全屏预览（尺寸超过视区则等比缩小） */
static void img_row_cb(lv_event_t *e)
{
    show_preview((const char *)lv_event_get_user_data(e));
}

static void show_preview(const char *path)
{
    /* 已开着就先关掉，保证只有一个预览 */
    if (s_preview != NULL) {
        lv_obj_del(s_preview);
        s_preview = NULL;
    }

    /* 覆盖层：铺满屏幕，裁成圆形 */
    lv_obj_t *o = lv_obj_create(lv_layer_top());
    s_preview = o;
    lv_obj_set_size(o, SPD2010_LCD_WIDTH, SPD2010_LCD_HEIGHT);
    lv_obj_clear_flag(o, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_set_style_radius(o, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_clip_corner(o, true, 0);
    lv_obj_set_style_bg_color(o, lv_color_hex(0x000000), 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_set_style_border_width(o, 0, 0);

    /*
     * LVGL 图片源路径必须带上它的 stdio 文件系统"驱动盘符"
     * (CONFIG_LV_FS_STDIO_LETTER 'A')：POSIX 路径 /sdcard/x.jpg -> A:/sdcard/x.jpg。
     * 注意 lv_img 只保留字符串指针，解码在真正绘制时才发生，所以 src 必须
     * 放在 static 缓冲里（s_preview_src），不能用栈上临时字符串。
     */
    snprintf(s_preview_src, sizeof(s_preview_src), "A:%s", path);

    /* 图片本体（真正的解码发生在首次绘制之时） */
    lv_obj_t *img = lv_img_create(o);
    lv_img_set_src(img, s_preview_src);

    /* 读真实宽高，最长边超过视区则等比缩小到 UI_PREVIEW_SIZE */
    lv_img_header_t hdr;
    if (lv_img_decoder_get_info(s_preview_src, &hdr) == LV_RES_OK &&
        hdr.w > 0 && hdr.h > 0) {
        uint32_t bigger = (hdr.w > hdr.h) ? hdr.w : hdr.h;
        if (bigger > UI_PREVIEW_SIZE) {
            lv_img_set_zoom(img, (UI_PREVIEW_SIZE * 256) / bigger);
        }
    }
    lv_obj_clear_flag(img, LV_OBJ_FLAG_CLICKABLE);      /* 点击穿透到浮层 */
    lv_obj_center(img);

    /* 顶部关闭图标 */
    lv_obj_t *close_lbl = lv_label_create(o);
    lv_label_set_text(close_lbl, LV_SYMBOL_CLOSE);
    lv_obj_set_style_text_color(close_lbl, lv_color_hex(COL_TEXT_DIM), 0);
    lv_obj_set_style_text_font(close_lbl, &lv_font_montserrat_16, 0);
    lv_obj_align(close_lbl, LV_ALIGN_TOP_MID, 0, 66);

    /* 底部文件名 */
    lv_obj_t *name_lbl = lv_label_create(o);
    lv_label_set_text(name_lbl, file_name_of(path));
    lv_label_set_long_mode(name_lbl, LV_LABEL_LONG_DOT);
    lv_obj_set_width(name_lbl, 250);
    lv_obj_set_style_text_color(name_lbl, lv_color_hex(COL_TEXT_DIM), 0);
    lv_obj_set_style_text_font(name_lbl, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_align(name_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(name_lbl, LV_ALIGN_BOTTOM_MID, 0, -60);

    lv_obj_add_event_cb(o, preview_close_cb, LV_EVENT_CLICKED, o);
}

/* ------------------------------------------------------------------ */
/* 两个列表的构建/刷新                                                 */
/* ------------------------------------------------------------------ */

/* 重新扫描并重建音频列表；每次进入该页时调用 */
static void refresh_audio_list(void)
{
    lv_obj_clean(s_audio_list);
    s_playing_row = NULL;               /* 列表被清空，旧的行指针失效 */

    /* U 盘模式：SD 卡交给 PC，固件不能访问 */
    if (usb_msc_get_mode() == USB_MSC_MODE_DISK) {
        lv_list_add_btn(s_audio_list, LV_SYMBOL_USB, "USB disk mode (SD busy)");
        lv_label_set_text(s_audio_title, LV_SYMBOL_AUDIO " Music");
        return;
    }

    if (!sd_is_mounted()) {
        lv_list_add_btn(s_audio_list, LV_SYMBOL_SD_CARD, "No SD card");
        lv_label_set_text(s_audio_title, LV_SYMBOL_AUDIO " Music");
        return;
    }

    int n = scan_files(s_a_paths, AUDIO_EXTS, 2, true);
    if (n == 0) {
        lv_list_add_btn(s_audio_list, LV_SYMBOL_AUDIO, "No audio files");
    } else {
        for (int i = 0; i < n; i++) {
            lv_obj_t *row = lv_list_add_btn(s_audio_list, LV_SYMBOL_PLAY,
                                            file_name_of(s_a_paths[i]));
            lv_obj_add_event_cb(row, audio_row_cb, LV_EVENT_CLICKED, s_a_paths[i]);
            /* 该文件正好还在播 -> 恢复高亮 */
            if (s_playing_path[0] != '\0' &&
                strcmp(s_playing_path, s_a_paths[i]) == 0 &&
                pcm5101_is_playing()) {
                s_playing_row = row;
                mark_row_playing(row);
            }
        }
    }
    lv_label_set_text_fmt(s_audio_title, LV_SYMBOL_AUDIO " Music (%d)", n);
}

/* 重新扫描并重建图片列表；每次进入该页时调用 */
static void refresh_img_list(void)
{
    lv_obj_clean(s_img_list);

    /* U 盘模式：SD 卡交给 PC，固件不能访问 */
    if (usb_msc_get_mode() == USB_MSC_MODE_DISK) {
        lv_list_add_btn(s_img_list, LV_SYMBOL_USB, "USB disk mode (SD busy)");
        lv_label_set_text(s_img_title, LV_SYMBOL_IMAGE " Photos");
        return;
    }

    if (!sd_is_mounted()) {
        lv_list_add_btn(s_img_list, LV_SYMBOL_SD_CARD, "No SD card");
        lv_label_set_text(s_img_title, LV_SYMBOL_IMAGE " Photos");
        return;
    }

    int n = scan_files(s_i_paths, IMG_EXTS, 4, false);
    if (n == 0) {
        lv_list_add_btn(s_img_list, LV_SYMBOL_IMAGE, "No image files");
    } else {
        for (int i = 0; i < n; i++) {
            lv_obj_t *row = lv_list_add_btn(s_img_list, LV_SYMBOL_IMAGE,
                                            file_name_of(s_i_paths[i]));
            lv_obj_add_event_cb(row, img_row_cb, LV_EVENT_CLICKED, s_i_paths[i]);
        }
    }
    lv_label_set_text_fmt(s_img_title, LV_SYMBOL_IMAGE " Photos (%d)", n);
}

/* ------------------------------------------------------------------ */
/* tileview 页切换                                                     */
/* ------------------------------------------------------------------ */

/* 页切换：更新指示点；进入列表页时重新扫描文件 */
static void tile_change_cb(lv_event_t *e)
{
    lv_obj_t  *tv = lv_event_get_target(e);
    lv_coord_t w  = lv_obj_get_content_width(tv);
    if (w <= 0) {
        return;
    }

    /* 当前页索引：用滚动"终止位置"计算（此时快照动画尚未结束，
     * lv_obj_get_scroll_x 可能还停在半路），否则会算错页 */
    lv_point_t end;
    lv_obj_get_scroll_end(tv, &end);
    uint32_t idx = ((uint32_t)end.x + (uint32_t)w / 2) / (uint32_t)w;
    if (idx > UI_PAGE_COUNT - 1) {
        idx = UI_PAGE_COUNT - 1;
    }

    for (int i = 0; i < UI_PAGE_COUNT; i++) {
        lv_obj_set_style_bg_color(s_dots[i],
                                  (i == (int)idx) ? lv_color_hex(COL_ACCENT)
                                                  : lv_color_hex(COL_DOT_OFF),
                                  0);
    }

    /* 页序：0=模式 1=时钟 2=音乐 3=图库 */
    if (idx == 2) {
        refresh_audio_list();
    } else if (idx == 3) {
        refresh_img_list();
    }
}

/* ------------------------------------------------------------------ */
/* 天气显示（读后台任务的快照）                                        */
/* ------------------------------------------------------------------ */

/*
 * 天气显示：数据层后台自行刷新（联网后 30 分钟一次），UI 定时器每 30 分钟
 * 读一次快照作为兜底；weather now / weather loc / weather off 等命令完成后
 * 数据层会通过 weather_set_update_callback() 主动回调，立刻刷新一次标签。
 * 只有文本内容变化时才真正调用 lv_label_set_text()，避免无谓重绘（本屏对
 * 撕裂较敏感）。
 */
static void weather_timer_cb(lv_timer_t *timer)
{
    (void)timer;

    weather_snapshot_t s;
    char buf[96];

    if (!weather_get_snapshot(&s) || s.place[0] == '\0' ||
        !wifi_is_connected()) {
        snprintf(buf, sizeof(buf), "weather  --");
    } else {
        snprintf(buf, sizeof(buf),
                 "%s  %+.1fC\n"
                 "%s  %d%%  %+.0fkm/h",
                 s.place, s.temp_c,
                 weather_code_desc(s.code), s.humidity,
                 (double)s.wind_kmh);
    }

    /* 内容没变就不刷新 label */
    static char last[96];
    if (strcmp(last, buf) == 0) {
        return;
    }
    strncpy(last, buf, sizeof(last) - 1);
    last[sizeof(last) - 1] = '\0';
    lv_label_set_text(s_weather_label, buf);
}

/*
 * 天气数据更新回调：由 weather 服务在成功刷新快照（weather now / 定时刷新 /
 * weather loc 选定后）或 weather off 清除地点时调用，运行在 weather 任务或
 * CLI 任务上下文。这里取 LVGL 锁后复用 weather_timer_cb() 立刻重画一次标签。
 */
static void ui_weather_update_cb(void)
{
    if (!s_built) {
        return;   /* UI 还没建好，等下次定时器/回调再刷 */
    }
    lvgl_port_lock();
    weather_timer_cb(NULL);
    lvgl_port_unlock();
}

/* ------------------------------------------------------------------ */
/* 页1 时钟 + IMU 定时刷新                                             */
/* ------------------------------------------------------------------ */

static void clock_timer_cb(lv_timer_t *timer)
{
    (void)timer;

    pcf85063_time_t tm;
    esp_err_t err = pcf85063_get_time(&tm);
    if (err != ESP_OK && !s_rtc_retry_done) {
        s_rtc_retry_done = true;        /* 首次失败补一次初始化再试 */
        pcf85063_init();
        err = pcf85063_get_time(&tm);
    }

    if (err != ESP_OK) {
        lv_label_set_text(s_time_label, "--:--");
        lv_label_set_text(s_date_label, "RTC not ready");
        return;
    }

    uint8_t wd = (tm.weekday <= 6) ? tm.weekday : 0;
    /* 只显示时:分（硬币面上的 48px 大字），秒不显示；
     * 时/分及日期都没变化就跳过 set_text，避免每秒一次无谓重绘
     * （同时比对年月日/星期，确保通过 BLE 或 rtc set 只改日期时也能立刻刷新） */
    static uint16_t last_y = 0xFFFF;
    static uint8_t last_mo = 0xFF, last_d = 0xFF, last_wd = 0xFF;
    static uint8_t last_h = 0xFF, last_m = 0xFF;
    if (tm.hour != last_h || tm.minute != last_m ||
        tm.year != last_y || tm.month != last_mo ||
        tm.day != last_d || wd != last_wd) {
        last_h = tm.hour;
        last_m = tm.minute;
        last_y = tm.year;
        last_mo = tm.month;
        last_d = tm.day;
        last_wd = wd;
        lv_label_set_text_fmt(s_time_label, "%02u:%02u",
                              tm.hour, tm.minute);
        lv_label_set_text_fmt(s_date_label, "%04u-%02u-%02u  %s",
                              tm.year, tm.month, tm.day, WD_NAMES[wd]);
    }
}

static void imu_timer_cb(lv_timer_t *timer)
{
    (void)timer;

    float ax, ay, az, gx, gy, gz, temp;

    if (qmi8658_read_accel(&ax, &ay, &az) != ESP_OK) {
        lv_label_set_text(s_imu_label, "IMU unavailable");
        return;
    }
    if (qmi8658_read_gyro(&gx, &gy, &gz) != ESP_OK) {
        gx = gy = gz = 0.0f;
    }
    if (qmi8658_read_temp(&temp) != ESP_OK) {
        temp = 0.0f;
    }

    /* 注意：不要在这里用 lv_label_set_text_fmt 的 %f —— LVGL 内置 printf
     * 在未开启 CONFIG_LV_SPRINTF_USE_FLOAT 时不支持浮点，会把 "f" 原样
     * 打出来（乱码）。先用 IDF 的标准 snprintf 格式化整数/浮点即可。 */
    char buf[96];
    snprintf(buf, sizeof(buf),
             "ACC  %+.2f  %+.2f  %+.2f g\n"
             "GYRO %+.1f  %+.1f  %+.1f dps\n"
             "TEMP %+.1f C",
             (double)ax, (double)ay, (double)az,
             (double)gx, (double)gy, (double)gz, (double)temp);
    lv_label_set_text(s_imu_label, buf);
}

/*
 * 电池电压显示。
 * 电池电压变化很慢，且单次 ADC 采样有抖动，所以：
 *   - 定时器 30s 触发一次（见 ui_init 的 lv_timer_create）；
 *   - 每次连续采样 BAT_SAMPLE_N 次取平均，抑制噪声；
 *   - 只有算出的电压（按 0.1V 量化）变化时才刷新 label，避免无谓重绘。
 */
#define BAT_SAMPLE_N        8      /* 每次平均采样次数 */
static void battery_timer_cb(lv_timer_t *timer)
{
    (void)timer;

    int sum = 0;
    int cnt = 0;
    for (int i = 0; i < BAT_SAMPLE_N; i++) {
        int mv = battery_read_voltage_mv();
        if (mv >= 0) {
            sum += mv;
            cnt++;
        }
    }

    static int last_tenth_volt = -1;   /* 上次显示的电压(0.1V 为单位) */
    char buf[24];

    if (cnt == 0) {
        /* 读不到电压：只在之前有正常值时提示一次 */
        if (last_tenth_volt != -2) {
            lv_label_set_text(s_batt_label, "BAT --");
            last_tenth_volt = -2;
        }
        return;
    }

    int avg_mv = sum / cnt;
    int tenth_volt = (avg_mv + 50) / 100;   /* 四舍五入到 0.1V */
    if (tenth_volt == last_tenth_volt) {
        return;   /* 电压没变化，不刷新 */
    }
    last_tenth_volt = tenth_volt;

    snprintf(buf, sizeof(buf), LV_SYMBOL_BATTERY_FULL " %d.%dV",
             tenth_volt / 10, tenth_volt % 10);
    lv_label_set_text(s_batt_label, buf);
}

/* ------------------------------------------------------------------ */
/* 界面构建                                                            */
/* ------------------------------------------------------------------ */

/* 页1：时钟 + IMU 数据 */
static void build_clock_tile(lv_obj_t *tile)
{
    /* 当前电量（小字，位于大时钟上方） */
    s_batt_label = lv_label_create(tile);
    lv_obj_set_style_text_font(s_batt_label, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(s_batt_label, lv_color_hex(COL_TEXT_DIM), 0);
    lv_label_set_text(s_batt_label, LV_SYMBOL_BATTERY_FULL " --.-V");
    lv_obj_align(s_batt_label, LV_ALIGN_TOP_MID, 0, 60);

    /* 大号时钟 */
    s_time_label = lv_label_create(tile);
    lv_obj_set_style_text_font(s_time_label, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(s_time_label, lv_color_hex(COL_TEXT), 0);
    lv_label_set_text(s_time_label, "00:00");
    lv_obj_align(s_time_label, LV_ALIGN_TOP_MID, 0, 92);

    /* 日期 */
    s_date_label = lv_label_create(tile);
    lv_obj_set_style_text_font(s_date_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_date_label, lv_color_hex(COL_TEXT_DIM), 0);
    lv_label_set_text(s_date_label, "-----");
    lv_obj_align(s_date_label, LV_ALIGN_TOP_MID, 0, 150);

    /* IMU 数据（三行小字） */
    s_imu_label = lv_label_create(tile);
    lv_obj_set_style_text_font(s_imu_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_imu_label, lv_color_hex(COL_ACCENT), 0);
    lv_obj_set_style_text_align(s_imu_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(s_imu_label, "ACC  ---\nGYRO ---\nTEMP ---");
    lv_obj_align(s_imu_label, LV_ALIGN_TOP_MID, 0, 208);

    /* 天气（时钟页底部两行：城市+气温 / 天况+湿度+风速）。
     * 20px 暖黄色，与 IMU（20px 青色）视觉区分；数据由天气后台
     * 任务拉取，这里每 30 分钟读一次快照（内容变化才刷新）。 */
    s_weather_label = lv_label_create(tile);
    lv_obj_set_style_text_font(s_weather_label, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_weather_label, lv_color_hex(COL_WEATHER), 0);
    lv_obj_set_style_text_align(s_weather_label, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(s_weather_label, "weather  --");
    lv_obj_align(s_weather_label, LV_ALIGN_TOP_MID, 0, 296);
}

static void refresh_audio_list(void);
static void refresh_img_list(void);

/* 点击刷新按钮：重扫该页的 SD 卡文件列表 */
static void refresh_btn_cb(lv_event_t *e)
{
    void (*refresh_fn)(void) = (void (*)(void))lv_event_get_user_data(e);
    if (refresh_fn != NULL) {
        refresh_fn();
    }
}

/*
 * 列表页（音乐/图库）通用构建：顶部标题 + 圆角列表面板 + 底部刷新按钮。
 * 面板几何按圆形屏裁剪估算：宽 308、上沿 y=88、高 242，均落在圆内；
 * 刷新按钮放在面板下方居中（y=334..366，避开底部页码圆点）。
 * 首屏只放占位行，真正内容在进入该页（tile_change_cb）时扫描。
 */
static void build_list_tile(lv_obj_t *tile, lv_obj_t **title,
                            lv_obj_t **list, const char *placeholder,
                            void (*refresh_fn)(void))
{
    lv_obj_t *ttl = lv_label_create(tile);
    lv_obj_set_style_text_font(ttl, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(ttl, lv_color_hex(COL_ACCENT), 0);
    lv_label_set_text(ttl, placeholder);
    lv_obj_align(ttl, LV_ALIGN_TOP_MID, 0, 42);
    *title = ttl;

    lv_obj_t *ls = lv_list_create(tile);
    *list = ls;
    lv_obj_set_width(ls, 308);
    lv_obj_set_height(ls, 242);
    lv_obj_align(ls, LV_ALIGN_TOP_MID, 0, 88);
    lv_obj_set_style_bg_color(ls, lv_color_hex(COL_PANEL), 0);
    lv_obj_set_style_radius(ls, 24, 0);
    lv_obj_set_style_border_width(ls, 0, 0);
    lv_obj_set_style_pad_all(ls, 8, 0);
    lv_obj_set_style_text_font(ls, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(ls, lv_color_hex(COL_TEXT), 0);

    /* 刷新按钮（圆形图标按钮）：手动重扫 SD 卡文件列表 */
    lv_obj_t *btn = lv_btn_create(tile);
    lv_obj_set_size(btn, 32, 32);
    lv_obj_align(btn, LV_ALIGN_TOP_MID, 0, 334);
    lv_obj_set_style_radius(btn, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_pad_all(btn, 0, 0);
    lv_obj_add_event_cb(btn, refresh_btn_cb, LV_EVENT_CLICKED, (void *)refresh_fn);
    lv_obj_t *lbl = lv_label_create(btn);
    lv_label_set_text(lbl, LV_SYMBOL_REFRESH);
    lv_obj_set_style_text_font(lbl, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(lbl, lv_color_hex(COL_TEXT), 0);
    lv_obj_center(lbl);
}

/* 底部三个页码指示点（画在 tileview 之上，不参与滚动） */
static void build_dots(lv_obj_t *parent)
{
    for (int i = 0; i < UI_PAGE_COUNT; i++) {
        s_dots[i] = lv_obj_create(parent);
        lv_obj_set_size(s_dots[i], 10, 10);
        /* 以中心为基准，均匀分布；4 个点时用 half 偏移居中 */
        lv_obj_align(s_dots[i], LV_ALIGN_BOTTOM_MID,
                     (i - (UI_PAGE_COUNT - 1) / 2) * 24, -34);
        lv_obj_set_style_radius(s_dots[i], LV_RADIUS_CIRCLE, 0);
        lv_obj_set_style_border_width(s_dots[i], 0, 0);
        lv_obj_set_style_pad_all(s_dots[i], 0, 0);
        lv_obj_clear_flag(s_dots[i], LV_OBJ_FLAG_SCROLLABLE |
                                     LV_OBJ_FLAG_CLICKABLE);
        /* 默认显示第 1 页（时钟），故高亮第 1 个点 */
        lv_obj_set_style_bg_color(s_dots[i],
                                  (i == 1) ? lv_color_hex(COL_ACCENT)
                                           : lv_color_hex(COL_DOT_OFF),
                                  0);
        lv_obj_set_style_bg_opa(s_dots[i], LV_OPA_COVER, 0);
    }
}

/* ------------------------------------------------------------------ */
/* 页4：模式切换（APP 固件 <-> USB U盘）                              */
/* ------------------------------------------------------------------ */

/* 根据当前模式刷新状态文字与按钮文字。 */
static void mode_refresh_ui(void)
{
    bool disk = (usb_msc_get_mode() == USB_MSC_MODE_DISK);
    if (s_mode_status != NULL) {
        lv_label_set_text(s_mode_status,
                          disk ? "USB Disk mode" : "App mode");
        lv_obj_set_style_text_color(s_mode_status,
                                    lv_color_hex(disk ? COL_WEATHER : COL_ACCENT), 0);
    }
    if (s_mode_btn_label != NULL) {
        lv_label_set_text(s_mode_btn_label,
                          disk ? LV_SYMBOL_LEFT " Back to App"
                               : LV_SYMBOL_UPLOAD " USB Disk");
    }
}

/* 确认弹窗（YES/NO）。回调里执行真正的模式切换。 */
static void confirm_yes_cb(lv_event_t *e);

/*
 * 弹出“确认切换”对话框。disk_target=true 表示要切到 U 盘模式。
 * 用一个静态变量暂存目标，供 YES 回调读取。
 */
static bool s_switch_to_disk_target;
static void mode_show_confirm(bool to_disk)
{
    if (s_confirm_box != NULL) {
        return;   /* 已经有一个弹窗 */
    }
    s_switch_to_disk_target = to_disk;

    static const char *btns[] = { "Yes", "No", "" };
    s_confirm_box = lv_msgbox_create(NULL, "Switch mode",
                                     to_disk ? "Enter USB Disk mode?\n" \
                                               "The USB serial console will\n" \
                                               "disappear; the SD card will\n" \
                                               "be shared with the PC.\n" \
                                               "Music/Photos pages pause."
                                             : "Back to App mode?\n" \
                                               "The SD card returns to the\n" \
                                               "firmware; USB serial console\n" \
                                               "will be available again.",
                                     btns, false);
    lv_obj_set_style_text_font(s_confirm_box, &lv_font_montserrat_14, 0);
    /* 文字区字体 */
    lv_obj_t *txt = lv_msgbox_get_text(s_confirm_box);
    if (txt) {
        lv_obj_set_style_text_font(txt, &lv_font_montserrat_14, 0);
    }
    lv_obj_add_event_cb(s_confirm_box, confirm_yes_cb, LV_EVENT_VALUE_CHANGED, NULL);
    lv_obj_center(s_confirm_box);
}

/* YES/NO 回调：YES 执行切换，然后关闭弹窗、刷新界面。 */
static void confirm_yes_cb(lv_event_t *e)
{
    lv_obj_t *mbox = lv_event_get_current_target(e);
    const char *txt = lv_msgbox_get_active_btn_text(mbox);
    bool yes = (txt != NULL && strcmp(txt, "Yes") == 0);

    /* 先关弹窗，避免切换过程中残留 */
    lv_msgbox_close(mbox);
    s_confirm_box = NULL;

    if (!yes) {
        return;
    }

    /* 切到 U 盘前：停止播放、关闭图片预览（释放 SD 占用）。
     * 本轮已在 LVGL 锁内（回调由 LVGL 任务触发），可安全操作。 */
    if (s_switch_to_disk_target) {
        pcm5101_stop();
        if (s_preview != NULL) {
            lv_obj_del(s_preview);
            s_preview = NULL;
        }
        usb_msc_enter_disk();
    } else {
        usb_msc_back_to_app();
    }

    mode_refresh_ui();

    /* 若切回 APP 且当前停在音乐/图片页，刷新列表（SD 已重新挂载）。
     * 用滚动位置判断当前页。 */
    if (!s_switch_to_disk_target) {
        lv_point_t end;
        lv_obj_get_scroll_end(s_tv, &end);
        lv_coord_t w = lv_obj_get_content_width(s_tv);
        if (w > 0) {
            uint32_t idx = ((uint32_t)end.x + (uint32_t)w / 2) / (uint32_t)w;
            if (idx == 2) {          /* 页序：2=音乐 3=图库 */
                refresh_audio_list();
            } else if (idx == 3) {
                refresh_img_list();
            }
        }
    }
}

/* 模式页切换按钮回调：弹确认框。 */
static void mode_btn_cb(lv_event_t *e)
{
    mode_show_confirm(usb_msc_get_mode() != USB_MSC_MODE_DISK);
}

/* 构建第 4 页。 */
static void build_mode_tile(lv_obj_t *tile)
{
    lv_obj_t *ttl = lv_label_create(tile);
    lv_obj_set_style_text_font(ttl, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(ttl, lv_color_hex(COL_ACCENT), 0);
    lv_label_set_text(ttl, LV_SYMBOL_USB " USB Mode");
    lv_obj_align(ttl, LV_ALIGN_TOP_MID, 0, 58);

    /* 当前模式状态 */
    s_mode_status = lv_label_create(tile);
    lv_obj_set_style_text_font(s_mode_status, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(s_mode_status, lv_color_hex(COL_ACCENT), 0);
    lv_label_set_text(s_mode_status, "App mode");
    lv_obj_align(s_mode_status, LV_ALIGN_TOP_MID, 0, 120);

    /* 说明文字 */
    lv_obj_t *hint = lv_label_create(tile);
    lv_obj_set_style_text_font(hint, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(hint, lv_color_hex(COL_TEXT_DIM), 0);
    lv_obj_set_style_text_align(hint, LV_TEXT_ALIGN_CENTER, 0);
    lv_label_set_text(hint,
                      "USB Disk: PC can copy files\n"
                      "to/from the SD card.\n\n"
                      "App: SD card used by this device.");
    lv_obj_align(hint, LV_ALIGN_TOP_MID, 0, 165);

    /* 大按钮 */
    s_mode_btn = lv_btn_create(tile);
    lv_obj_set_size(s_mode_btn, 220, 56);
    lv_obj_set_style_radius(s_mode_btn, 28, 0);
    lv_obj_set_style_bg_color(s_mode_btn, lv_color_hex(COL_PANEL), 0);
    lv_obj_align(s_mode_btn, LV_ALIGN_TOP_MID, 0, 280);
    lv_obj_add_event_cb(s_mode_btn, mode_btn_cb, LV_EVENT_CLICKED, NULL);

    s_mode_btn_label = lv_label_create(s_mode_btn);
    lv_obj_set_style_text_font(s_mode_btn_label, &lv_font_montserrat_16, 0);
    lv_obj_set_style_text_color(s_mode_btn_label, lv_color_hex(COL_TEXT), 0);
    lv_label_set_text(s_mode_btn_label, LV_SYMBOL_UPLOAD " USB Disk");
    lv_obj_center(s_mode_btn_label);
}

void ui_app_show(void)
{
    if (!lvgl_port_is_ready()) {
        ESP_LOGE(TAG, "lvgl not initialized yet");
        return;
    }

    lvgl_port_lock();

    if (s_built) {
        /* 已经建好（例如用户先跑过 ui demo）：直接切回主界面屏幕 */
        lv_scr_load(s_ui_scr);
        lvgl_port_unlock();
        return;
    }

    /* 屏幕底色（画在默认屏幕上，深色便于确认屏正常） */
    lv_obj_t *scr = lv_scr_act();
    s_ui_scr = scr;
    lv_obj_set_style_bg_color(scr, lv_color_hex(COL_BG), 0);

    /* tileview：四页横向滑动（禁止回弹到上面的方向）
     * 页序：0=USB 模式  1=时钟(默认)  2=音乐  3=图库 */
    s_tv = lv_tileview_create(scr);
    lv_obj_set_style_bg_opa(s_tv, LV_OPA_TRANSP, 0);    /* 底色透给 scr */
    lv_obj_set_scrollbar_mode(s_tv, LV_SCROLLBAR_MODE_OFF);
    lv_obj_add_event_cb(s_tv, tile_change_cb, LV_EVENT_VALUE_CHANGED, NULL);

    lv_obj_t *t0 = lv_tileview_add_tile(s_tv, 0, 0, LV_DIR_HOR);  /* 模式 */
    lv_obj_t *t1 = lv_tileview_add_tile(s_tv, 1, 0, LV_DIR_HOR);  /* 时钟 */
    lv_obj_t *t2 = lv_tileview_add_tile(s_tv, 2, 0, LV_DIR_HOR);  /* 音乐 */
    lv_obj_t *t3 = lv_tileview_add_tile(s_tv, 3, 0, LV_DIR_HOR);  /* 图库 */

    lv_obj_set_style_bg_opa(t0, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_opa(t1, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_opa(t2, LV_OPA_TRANSP, 0);
    lv_obj_set_style_bg_opa(t3, LV_OPA_TRANSP, 0);

    build_mode_tile(t0);
    build_clock_tile(t1);
    build_list_tile(t2, &s_audio_title, &s_audio_list, LV_SYMBOL_AUDIO " Music",
                    refresh_audio_list);
    build_list_tile(t3, &s_img_title, &s_img_list, LV_SYMBOL_IMAGE " Photos",
                    refresh_img_list);
    build_dots(scr);
    mode_refresh_ui();

    /* 默认显示时钟页（第 1 页，col=1），而不是模式切换页。 */
    lv_obj_set_tile_id(s_tv, 1, 0, LV_ANIM_OFF);

    /* 定时器（都在 LVGL 任务里回调）：
     *   时钟 1s、IMU 500ms、电池 30s、播放状态 400ms；
     *   天气 30 分钟兜底轮询；weather 命令/后台刷新成功后会走
     *   ui_weather_update_cb() 主动刷新，不必等定时器。 */
    lv_timer_create(clock_timer_cb, 1000, NULL);
    lv_timer_create(imu_timer_cb, 500, NULL);
    lv_timer_create(weather_timer_cb, 30 * 60 * 1000, NULL);
    lv_timer_create(battery_timer_cb, 30000, NULL);
    lv_timer_create(audio_poll_cb, 400, NULL);
    /* 立即刷一次，避免开屏前显示占位符 */
    clock_timer_cb(NULL);
    imu_timer_cb(NULL);
    weather_timer_cb(NULL);
    battery_timer_cb(NULL);

    s_built = true;
    /* 注册天气更新回调：数据层成功刷新天气 / 清除地点后主动刷新此标签 */
    weather_set_update_callback(ui_weather_update_cb);
    lvgl_port_unlock();

    ESP_LOGI(TAG, "UI pages ready: usb-mode / clock+imu / music / photos");
}
