#pragma once

/**
 * @brief 网络时间同步（SNTP -> 系统时间 -> PCF85063 RTC）。
 *
 * 在 WiFi 拿到 IP（IP_EVENT_STA_GOT_IP）时调用 time_sync_start()；
 * 断开 WiFi 时调用 time_sync_stop() 停止。连接成功后的对时回调里，
 * 会把北京时间写入外置 RTC（时间页显示即随之更新）。
 */
void time_sync_start(void);

/** @brief 停止 SNTP（重复调用安全）。 */
void time_sync_stop(void);
