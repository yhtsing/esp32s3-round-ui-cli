#pragma once

/**
 * @brief 应用主界面（圆形屏，412x412，tileview 三页横向滑动）。
 *
 *   页1 时间 + IMU：PCF85063 时钟、QMI8658 加速度/角速度/温度
 *   页2 音乐      ：SD 卡根目录音频文件（.mp3/.wav），点击播放 / 再点停止
 *   页3 图库      ：SD 卡根目录图片文件（.jpg/.sjpg/.png/.bmp，小写扩展名），
 *                   点击全屏预览，再点任意处关闭
 *
 * 必须在 lvgl_port_init() 之后调用（建议顺带持有 lvgl_port_lock，
 * 本函数内部自己加锁，可裸调用）。
 */
void ui_app_show(void);
