/*
 * app_commands.h - 命令注册入口汇总
 * ============================================================================
 * 每个 app/cmd_xxx.c 都实现一个“注册函数”，把该模块的命令表交给 CLI 框架。
 * framework/cli.c 只包含本头文件，然后依次调用这些注册函数，
 * 这样 CLI 框架就不需要知道各个具体模块的头文件。
 *
 * 分层说明：
 *   - framework：通用 CLI 引擎（表驱动 + argtable 参数解析）
 *   - app：各模块的命令实现，通过本文件把注册函数暴露给 cli.c
 * ============================================================================
 */
#pragma once

/* 系统命令：version / free / heap / tasklist / restart / gpio */
void cli_register_system_commands(void);

/* 各外设/服务的命令注册函数（一个模块一个） */
void i2c_register_commands(void);      /* i2c  扫描/读写总线 */
void tca9554_register_commands(void);  /* exio IO 扩展器 */
void pcf85063_register_commands(void); /* rtc  实时时钟 */
void battery_register_commands(void);  /* bat  电池电压 */
void qmi8658_register_commands(void);  /* imu  六轴姿态传感器 */
void dmic_register_commands(void);     /* mic  数字麦克风 */
void sd_register_commands(void);       /* sd   SD 卡文件系统 */
void pcm5101_register_commands(void);  /* spk  音频 DAC */
void spd2010_register_commands(void);  /* lcd  显示屏/触摸 */
void lvgl_port_register_commands(void);/* ui   LVGL 界面 */
void ble_register_commands(void);      /* ble  蓝牙 */
void wifi_register_commands(void);     /* wifi 无线网络 */
void weather_register_commands(void);  /* weather 天气（时钟页显示） */
