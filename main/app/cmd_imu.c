/*
 * cmd_imu.c - QMI8658 六轴 IMU：中断轮询任务 + "imu" 命令
 * ============================================================================
 * 分为两部分：
 *   1. qmi8658_task：后台任务，轮询 IMU 的中断引脚，识别“轻点/双击/运动”
 *      等事件并打印日志。
 *   2. cmd_imu："imu ..." 命令，用于开关传感器、读取加速度/陀螺仪/温度等。
 *
 * 关键点：
 *   - IMU 的 INT1/INT2 没有接到 ESP32 的 GPIO，而是接到 IO 扩展器 TCA9554
 *     的 P4/P3。所以没法用硬件中断，只能用软件不断去读扩展器引脚。
 *   - STATUS1 里的事件标志是“锁存”的，会一直保持，所以要检测“上升沿”
 *     （本次为 1、上次为 0）才上报，避免重复刷屏。
 *   - 具体寄存器读写在 drivers/qmi8658.c。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>      /* sqrtf / fabsf：软件重要运动判定 */

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"
#include "tca9554.h"
#include "qmi8658.h"
#include "lvgl_port.h"

static const char *TAG = "imu";   /* 日志标签 */

/* ------------------------------------------------------------------ */
/* IMU 自动屏幕旋转（基于重力方向，带阈值 + 迟滞 + 防抖）                */
/*                                                                    */
/* 根据板子上 QMI8658 的实际安装方向，如果 0/180 或 90/270 与视觉方向    */
/* 相反，只需调整下面四个分支返回的角度即可。                            */
/* ------------------------------------------------------------------ */
#define IMU_ROT_MAIN_THR_G     0.65f   /* 主轴重力分量阈值（g） */
#define IMU_ROT_CROSS_THR_G    0.45f   /* 正交水平轴上限，过滤 45° 抖动 */
#define IMU_ROT_HOLD_MS        400     /* 持续稳定多久后才切换方向（ms） */
#define IMU_POLL_MS            20      /* 任务轮询周期（ms） */

static int detect_screen_rotation(float ax, float ay)
{
    float abs_x = fabsf(ax);
    float abs_y = fabsf(ay);

    if (abs_y >= IMU_ROT_MAIN_THR_G && abs_x < IMU_ROT_CROSS_THR_G) {
        return (ay < 0.0f) ? 90 : 270;
    }
    if (abs_x >= IMU_ROT_MAIN_THR_G && abs_y < IMU_ROT_CROSS_THR_G) {
        return (ax < 0.0f) ? 180 : 0;
    }
    return -1;  /* 平放或处于斜角过渡区，保持当前方向不变 */
}

/* ------------------------------------------------------------------ */
/* IMU 中断轮询任务                                                    */
/*                                                                    */
/* INT1/INT2 接在 TCA9554 扩展器（P4/P3），不是 ESP32 GPIO，           */
/* 所以不能用硬件中断，只能通过扩展器轮询。STATUS1 事件位是锁存的，    */
/* 因此只上报“上升沿”（本次置位、上次未置位）。                         */
/* ------------------------------------------------------------------ */
void qmi8658_task(void *arg)
{
    /* 把扩展器上接 INT1/INT2 的两个引脚设成输入 */
    tca9554_set_mode(QMI8658_INT1_TCA_PIN, true);
    tca9554_set_mode(QMI8658_INT2_TCA_PIN, true);

    /* 初始化传感器 -> 配置活动检测（运动/轻点）-> 打开中断输出 */
    esp_err_t err = qmi8658_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "init failed: %s", esp_err_to_name(err));
    }
    err = qmi8658_config_activity();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "config activity failed: %s", esp_err_to_name(err));
    }
    err = qmi8658_enable_int(true, true);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "enable INT failed: %s", esp_err_to_name(err));
    }

    /* 打印初始化后的 IMU / 中断状态，方便确认传感器是否正常。 */
    uint8_t who = 0, status_int = 0;
    qmi8658_whoami(&who);                 /* 读 WHO_AM_I 芯片 ID */
    qmi8658_read_status(&status_int, NULL);
    ESP_LOGI(TAG, "IMU ready: WHO_AM_I=0x%02X", who);
    ESP_LOGI(TAG, "  sensors=%s  INT=%s",
             qmi8658_sensor_is_on() ? "ON" : "OFF",
             qmi8658_int_is_enabled() ? "on" : "off");

    uint8_t last_s1 = 0;             /* 上次的 STATUS1，用于求上升沿 */
    uint32_t last_tap_ms = 0;        /* 上次上报轻点的时间，用于冷却 */

    /* 软件重要运动判定状态 */
    float last_ax = 1.0f, last_ay = 0.0f, last_az = 0.0f;
    bool sigmo_armed = true;         /* 是否允许触发（触发后需先静止重置） */
    uint32_t sigmo_dev_ms = 0;       /* 当前连续偏离 1g 的时长 */
    TickType_t last_sigmo_ms = 0;    /* 上次触发时间（全局冷却 2s） */

    /* 自动屏幕旋转状态 */
    int cur_rot = -1;                /* 当前已应用的角度（-1=未设置） */
    int cand_rot = -1;               /* 候选角度 */
    uint32_t cand_hold_ms = 0;       /* 候选角度已稳定持续时长 */

    TickType_t now_ticks = xTaskGetTickCount();
    (void)now_ticks;

    while (1) {
        /* 传感器关了或中断关了就没必要轮询，歇一会儿 */
        if (!qmi8658_int_is_enabled() || !qmi8658_sensor_is_on()) {
            last_s1 = 0;
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        /* 通过扩展器读两条 INT 线的电平（本驱动暂时只做参考） */
        bool lvl1 = true, lvl2 = true;
        tca9554_get_level(QMI8658_INT1_TCA_PIN, &lvl1);
        tca9554_get_level(QMI8658_INT2_TCA_PIN, &lvl2);

        /* 读状态：sint=STATUS_INT，s1=STATUS1（事件位） */
        uint8_t sint = 0, s1 = 0;
        if (qmi8658_read_status(&sint, &s1) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        }

        /* 只保留“这次新置位”的位：s1 & ~last_s1 */
        uint8_t rising = s1 & (uint8_t)~last_s1;

        /* 轻点优先：敲击时 TAP 与 ANY-Motion 常在同一窗口内先后置位，
         * tap 有效就抑制紧随的 any-motion 日志（短冷却内也抑制）。 */
        bool tap_reported = false;
        now_ticks = xTaskGetTickCount();
        if (rising & QMI8658_EVT_TAP) {
            /* 读 TAP_STATUS 拿到轻点类型（单击/双击），同时清标志。
             * 只有类型是有效的 SINGLE/DOUBLE 才上报：否则 STATUS1 的
             * tap 位可能反复置位但 TAP_STATUS 为 NONE，会造成刷屏。 */
            uint8_t tap = 0;
            uint8_t type = 0;
            if (qmi8658_read_tap_status(&tap) == ESP_OK) {
                type = tap & QMI8658_TAP_TYPE_MASK;
            }
            bool cooldown = (now_ticks - last_tap_ms) < pdMS_TO_TICKS(500);
            if ((type == QMI8658_TAP_TYPE_SINGLE || type == QMI8658_TAP_TYPE_DOUBLE)
                && !cooldown) {
                ESP_LOGI(TAG, "tap: %s",
                         type == QMI8658_TAP_TYPE_DOUBLE ? "double" : "single");
                last_tap_ms = now_ticks;
                tap_reported = true;
            }
        }
        if (rising & QMI8658_EVT_WOM) {
            ESP_LOGI(TAG, "wake-on-motion");
        }
        if ((rising & QMI8658_EVT_ANYMOT) &&
            (xTaskGetTickCount() - last_tap_ms) < pdMS_TO_TICKS(250)) {
            /* 刚报过 tap：这条 any-motion 大概率是同一次敲击，跳过 */
            tap_reported = true;
        }
        if ((rising & QMI8658_EVT_ANYMOT) && !tap_reported) {
            ESP_LOGI(TAG, "any-motion");
        }
        if (rising & QMI8658_EVT_NOMOT) {
            ESP_LOGI(TAG, "no-motion");
        }
        if (rising & QMI8658_EVT_SIGMOT) {
            ESP_LOGI(TAG, "significant-motion(int)");
        }

        /* ---- 软件判定"重要运动" ----
         * 硬件 SIGMOT 引擎对本工程不可靠（需要特定 ODR/算法参数），
         * 这里自己算：每轮取一次加速度，模长偏离 1g 超过 0.55g 且
         * 持续 ~0.4s（甩动/换位置），触发一次；之后必须先"回到
         * 静态"再重新武装，避免携带中反复刷屏。 */
        if (qmi8658_read_accel(&last_ax, &last_ay, &last_az) == ESP_OK) {
            float mag = sqrtf(last_ax * last_ax + last_ay * last_ay +
                              last_az * last_az);
            float dev = fabsf(mag - 1.0f);
            if (!sigmo_armed) {
                if (dev < 0.25f) {           /* 静止 -> 重新武装 */
                    sigmo_dev_ms = 0;
                    sigmo_armed = true;
                }
            } else if (dev > 0.55f) {
                sigmo_dev_ms += 20;
                if (sigmo_dev_ms >= 400 &&
                    (xTaskGetTickCount() - last_sigmo_ms) >= pdMS_TO_TICKS(2000)) {
                    ESP_LOGI(TAG, "significant-motion (accel dev=%.2fg)",
                             dev);
                    last_sigmo_ms = xTaskGetTickCount();
                    sigmo_armed = false;
                }
            } else {
                sigmo_dev_ms = 0;
            }

            /* ---- IMU 自动屏幕旋转 ---- */
            if (lvgl_port_is_ready()) {
                int target = detect_screen_rotation(last_ax, last_ay);
                if (target < 0 || target == cur_rot) {
                    cand_rot = -1;
                    cand_hold_ms = 0;
                } else if (target != cand_rot) {
                    cand_rot = target;
                    cand_hold_ms = IMU_POLL_MS;
                } else {
                    cand_hold_ms += IMU_POLL_MS;
                    if (cand_hold_ms >= IMU_ROT_HOLD_MS) {
                        lvgl_port_set_rotation((uint16_t)target);
                        cur_rot = target;
                        cand_rot = -1;
                        cand_hold_ms = 0;
                    }
                }
            }
        }

        last_s1 = s1;
        vTaskDelay(pdMS_TO_TICKS(IMU_POLL_MS));
    }
}

/* ------------------------------------------------------------------ */
/* imu <on|off|activity|inton|intoff|reset|whoami|accel|gyro|temp|stream> */
/* ------------------------------------------------------------------ */
static int cmd_imu(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: imu <cmd>\r\n");
        printf("  imu on       turn sensors on (start sampling)\r\n");
        printf("  imu off      turn sensors off (stop sampling)\r\n");
        printf("  imu activity configure any-motion + tap INT (data-ready off)\r\n");
        printf("  imu inton    enable INT1/INT2 output\r\n");
        printf("  imu intoff   disable INT1/INT2 output\r\n");
        printf("  imu reset    reset and re-initialize the sensor\r\n");
        printf("  imu whoami   read WHO_AM_I register\r\n");
        printf("  imu accel    read accelerometer (g)\r\n");
        printf("  imu gyro     read gyroscope (dps)\r\n");
        printf("  imu temp     read die temperature (C)\r\n");
        printf("  imu tapstat  read raw TAP_STATUS (tap type/axis debug)\r\n");
        printf("  imu stream   print accel/gyro for a short time\r\n");
        return 1;
    }

    const char *sub = argv[1];   /* 子命令 */
    esp_err_t err;

    if (strcmp(sub, "on") == 0) {
        err = qmi8658_sensor_on();
        if (err != ESP_OK) {
            printf("imu: on failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: sensors ON\r\n");
        return 0;
    }

    if (strcmp(sub, "off") == 0) {
        err = qmi8658_sensor_off();
        if (err != ESP_OK) {
            printf("imu: off failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: sensors OFF\r\n");
        return 0;
    }

    if (strcmp(sub, "inton") == 0) {
        err = qmi8658_enable_int(true, true);
        if (err != ESP_OK) {
            printf("imu: inton failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: INT1/INT2 enabled\r\n");
        return 0;
    }

    if (strcmp(sub, "activity") == 0) {
        err = qmi8658_init();
        if (err == ESP_OK) {
            err = qmi8658_config_activity();
        }
        if (err != ESP_OK) {
            printf("imu: config activity failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: activity detection configured (any-motion + tap), "
               "data-ready disabled\r\n");
        return 0;
    }

    if (strcmp(sub, "intoff") == 0) {
        err = qmi8658_enable_int(false, false);
        if (err != ESP_OK) {
            printf("imu: intoff failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: INT1/INT2 disabled\r\n");
        return 0;
    }

    if (strcmp(sub, "reset") == 0) {
        err = qmi8658_reset();
        if (err != ESP_OK) {
            printf("imu: reset failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: reset + init ok\r\n");
        return 0;
    }

    if (strcmp(sub, "whoami") == 0) {
        uint8_t id = 0;
        err = qmi8658_whoami(&id);
        if (err != ESP_OK) {
            printf("imu: whoami failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: WHO_AM_I = 0x%02X\r\n", id);
        return 0;
    }

    if (strcmp(sub, "accel") == 0) {
        float x, y, z;
        err = qmi8658_read_accel(&x, &y, &z);
        if (err != ESP_OK) {
            printf("imu: accel failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: accel x=%.4f g  y=%.4f g  z=%.4f g\r\n", x, y, z);
        return 0;
    }

    if (strcmp(sub, "gyro") == 0) {
        float x, y, z;
        err = qmi8658_read_gyro(&x, &y, &z);
        if (err != ESP_OK) {
            printf("imu: gyro failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: gyro x=%.2f dps  y=%.2f dps  z=%.2f dps\r\n", x, y, z);
        return 0;
    }

    if (strcmp(sub, "temp") == 0) {
        float c;
        err = qmi8658_read_temp(&c);
        if (err != ESP_OK) {
            printf("imu: temp failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: temp = %.2f C\r\n", c);
        return 0;
    }

    if (strcmp(sub, "tapstat") == 0) {
        uint8_t tap = 0;
        err = qmi8658_read_tap_status(&tap);
        if (err != ESP_OK) {
            printf("imu: tapstat failed: %s\r\n", esp_err_to_name(err));
            return 1;
        }
        printf("imu: TAP_STATUS=0x%02X (type=%u, axis=%u)\r\n",
               tap, (uint8_t)(tap & QMI8658_TAP_TYPE_MASK),
               (uint8_t)((tap >> 2) & 0x07));
        return 0;
    }

    if (strcmp(sub, "stream") == 0) {
        qmi8658_init();
        for (int i = 0; i < 20; i++) {
            float ax, ay, az, gx, gy, gz;
            if (qmi8658_read_accel(&ax, &ay, &az) == ESP_OK &&
                qmi8658_read_gyro(&gx, &gy, &gz) == ESP_OK) {
                printf("acc[%.2f %.2f %.2f] g  gyro[%.2f %.2f %.2f] dps\r\n",
                       ax, ay, az, gx, gy, gz);
            }
            vTaskDelay(pdMS_TO_TICKS(100));
        }
        return 0;
    }

    printf("Unknown imu subcommand '%s' (use on|off|activity|inton|intoff|reset|whoami|accel|gyro|temp|stream)\r\n", sub);
    return 1;
}

/* "imu" 命令描述表。 */
static const cli_cmd_desc_t qmi8658_commands[] = {
    { "imu", "QMI8658 IMU: on|off|activity|inton|intoff|reset|whoami|accel|gyro|temp|stream",
      cmd_imu, NULL, 0 },
};

/* 由 framework/cli.c 调用，注册 "imu" 命令。 */
void qmi8658_register_commands(void)
{
    cli_register_commands(qmi8658_commands,
                          sizeof(qmi8658_commands) / sizeof(qmi8658_commands[0]));
}
