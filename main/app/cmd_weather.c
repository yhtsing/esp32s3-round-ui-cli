/*
 * cmd_weather.c - 天气命令 + 常驻刷新任务
 * ============================================================================
 * weather <loc|now|off|status>：
 *   weather loc <名或拼音>          查询并打印候选（含省/市/国家/坐标）
 *   weather loc <名或拼音> <序号>   选定第序号号候选（存 NVS，立即刷新）
 *   weather now                     立刻刷新一次
 *   weather status                  查看当前地点与最新数据
 *   weather off                     清除地点
 *
 * 分层说明：HTTP/解析/持久化都在 services/weather.c；本文件只做命令
 * 解析和后台任务包装（ weather_task -> weather_service_run()）。
 * ============================================================================
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>

#include "commands.h"
#include "weather.h"

static void cmd_weather_status(void)
{
    weather_snapshot_t s;
    bool ok = weather_get_snapshot(&s);
    if (s.place[0] != '\0') {
        printf("weather: location = %s\r\n", s.place);
    } else {
        printf("weather: location = (not set)\r\n");
        return;
    }
    if (!ok) {
        printf("weather: no data yet (will refresh when connected)\r\n");
        return;
    }
    printf("  temp=%.1fC  hum=%d%%  wind=%.1fkm/h  cond=%s (code %d)\r\n",
           s.temp_c, s.humidity, s.wind_kmh,
           weather_code_desc(s.code), s.code);
}

/* weather <loc|now|off|status> */
static int cmd_weather(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: weather <cmd>\r\n");
        printf("  weather loc <name> [n]  list/set location (n = pick candidate)\r\n");
        printf("  weather now             refresh now\r\n");
        printf("  weather status          show location and latest data\r\n");
        printf("  weather off             clear saved location\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "loc") == 0) {
        if (argc < 3) {
            printf("Usage: weather loc <name|pinyin|chinese> [pick]\r\n");
            printf("  e.g. weather loc foshan      -> list candidates\r\n");
            printf("       weather loc foshan 1    -> pick candidate 1\r\n");
            return 1;
        }
        int pick = (argc >= 4) ? atoi(argv[3]) : 0;
        weather_locate(argv[2], pick);   /* 0 表示只列出候选 */
        return 0;
    }

    if (strcmp(sub, "now") == 0) {
        weather_trigger_refresh();
        printf("weather: refresh scheduled\r\n");
        return 0;
    }

    if (strcmp(sub, "status") == 0) {
        cmd_weather_status();
        return 0;
    }

    if (strcmp(sub, "off") == 0) {
        weather_clear();
        return 0;
    }

    printf("Unknown weather subcommand '%s' (use loc|now|status|off)\r\n", sub);
    return 1;
}

static const cli_cmd_desc_t weather_commands[] = {
    { "weather", "Weather: loc <name> [n]|now|status|off", cmd_weather, NULL, 0 },
};

void weather_register_commands(void)
{
    cli_register_commands(weather_commands,
                          sizeof(weather_commands) / sizeof(weather_commands[0]));
}

/* 常驻任务入口（main.c 任务表） */
void weather_task(void *arg)
{
    weather_service_run();
}
