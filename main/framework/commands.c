/*
 * commands.c - 表驱动 CLI 引擎
 * ============================================================================
 * 这是 CLI 框架的“引擎”，与具体业务无关：
 *   - 每个命令用一条 cli_cmd_desc_t 描述（名字、帮助、处理函数、参数）。
 *   - 注册时根据参数描述自动构建 argtable3 参数表。
 *   - 命令处理函数里通过 cli_parse()/cli_arg_int() 等读取解析结果。
 *
 * 数据流：
 *   命令行输入 -> esp_console(内置 help) -> 我们的命令处理函数
 *             -> cli_parse() 用 argtable3 解析
 *             -> cli_arg_xxx() 取出参数值
 *
 * 具体命令（version/bat/wifi/...）不在这里，而在 app/cmd_*.c。
 * ============================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "esp_console.h"
#include "esp_log.h"
#include "argtable3/argtable3.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "commands.h"

static const char *TAG = "commands";

/* 最多支持注册多少条命令（数组容量）。 */
#define CLI_MAX_CMDS        32

/*
 * 运行时绑定：把“命令描述”和“它对应的 argtable3 参数表”关联起来。
 * argtable 在注册时根据描述构建，之后一直保留（控制台存活期间不释放）。
 */
typedef struct {
    const cli_cmd_desc_t *desc;   /* 指向静态命令描述 */
    void **argtable;              /* nargs 个参数 + 末尾 arg_end 终止项 */
    struct arg_end *end;         /* 指向末尾的 arg_end，用于打印解析错误 */
} cli_cmd_runtime_t;

static cli_cmd_runtime_t s_runtime[CLI_MAX_CMDS]; /* 已注册命令表 */
static size_t s_runtime_count;                    /* 已注册数量 */
static cli_cmd_runtime_t *s_current;              /* 当前正在解析的命令 */

/* ------------------------------------------------------------------ */
/* 根据“参数描述”构造对应的 argtable3 参数对象                        */
/* ------------------------------------------------------------------ */
static struct arg_hdr *make_arg(const cli_arg_desc_t *a)
{
    switch (a->type) {
    case CLI_ARG_INT:      /* <pin>  必选整数 */
        return (struct arg_hdr *)arg_int1(NULL, NULL, a->name, a->help);
    case CLI_ARG_OPT_INT:  /* [speed] 可选整数 */
        return (struct arg_hdr *)arg_int0(NULL, NULL, a->name, a->help);
    case CLI_ARG_STR:      /* <name> 必选字符串 */
        return (struct arg_hdr *)arg_str1(NULL, NULL, a->name, a->help);
    case CLI_ARG_OPT_STR:  /* [mode] 可选字符串 */
        return (struct arg_hdr *)arg_str0(NULL, NULL, a->name, a->help);
    case CLI_ARG_LIT:      /* --force 字面开关 */
        return (struct arg_hdr *)arg_lit0(NULL, a->name, a->help);
    default:
        return NULL;
    }
}

/*
 * build_argtable - 按命令描述构建 argtable3 参数表。
 *
 * 分配 (nargs + 1) 个指针：前 nargs 个是参数对象，最后一个是 arg_end
 * 终止标记（argtable3 的约定）。
 */
static void build_argtable(cli_cmd_runtime_t *rt)
{
    const cli_cmd_desc_t *d = rt->desc;
    size_t n = d->nargs;

    rt->argtable = calloc(n + 1, sizeof(void *));
    if (rt->argtable == NULL) {
        ESP_LOGE(TAG, "no mem for argtable of '%s'", d->command);
        return;
    }

    size_t built = 0;
    for (size_t i = 0; i < n; i++) {
        struct arg_hdr *h = make_arg(&d->args[i]);
        if (h == NULL) {
            ESP_LOGE(TAG, "bad arg type for '%s' arg %u", d->command, (unsigned)i);
            continue;
        }
        rt->argtable[built++] = h;
    }

    /* 末尾放一个 arg_end，参数个数至少为 1（argtable3 要求） */
    rt->end = arg_end((int)(built > 0 ? built : 1));
    rt->argtable[built] = rt->end;
}

/* ------------------------------------------------------------------ */
/* 命令处理函数使用的公共辅助函数                                     */
/* ------------------------------------------------------------------ */

/*
 * cli_parse - 解析当前命令的参数。
 *
 * 先根据 argv[0]（命令名）找到对应的运行时记录，再调用 arg_parse。
 * 返回解析错误个数（0 表示成功）。
 */
int cli_parse(int argc, char **argv)
{
    s_current = NULL;
    /* 在已注册命令里按名字匹配 */
    for (size_t i = 0; i < s_runtime_count; i++) {
        if (strcmp(argv[0], s_runtime[i].desc->command) == 0) {
            s_current = &s_runtime[i];
            break;
        }
    }
    /* 没找到或该命令没有参数：视为解析成功 */
    if (s_current == NULL || s_current->argtable == NULL) {
        return 0;
    }
    return arg_parse(argc, argv, s_current->argtable);
}

/* 打印当前命令的参数解析错误（用法提示）。 */
void cli_print_errors(void)
{
    if (s_current != NULL && s_current->end != NULL) {
        arg_print_errors(stderr, s_current->end, s_current->desc->command);
    }
}

/* 取第 idx 个整数参数（没有则返回 0）。 */
int cli_arg_int(int idx)
{
    if (s_current == NULL || idx < 0 || idx >= s_current->desc->nargs) {
        return 0;
    }
    struct arg_int *a = (struct arg_int *)s_current->argtable[idx];
    return (a->count > 0) ? a->ival[0] : 0;
}

/* 取第 idx 个字符串参数（没有则返回 NULL）。 */
const char *cli_arg_str(int idx)
{
    if (s_current == NULL || idx < 0 || idx >= s_current->desc->nargs) {
        return NULL;
    }
    struct arg_str *a = (struct arg_str *)s_current->argtable[idx];
    return (a->count > 0) ? a->sval[0] : NULL;
}

/* 取第 idx 个字面开关的匹配次数（0 或 1）。 */
int cli_arg_lit(int idx)
{
    if (s_current == NULL || idx < 0 || idx >= s_current->desc->nargs) {
        return 0;
    }
    struct arg_lit *a = (struct arg_lit *)s_current->argtable[idx];
    return a->count;
}

/* 第 idx 个参数是否在命令行上出现过。 */
int cli_arg_present(int idx)
{
    if (s_current == NULL || idx < 0 || idx >= s_current->desc->nargs) {
        return 0;
    }
    /* arg_lit/arg_int/arg_str 的结构都以 arg_hdr + int count 开头，
     * 所以用 arg_lit* 强转即可读出计数。 */
    struct arg_lit *a = (struct arg_lit *)s_current->argtable[idx];
    return a->count > 0;
}

/* ------------------------------------------------------------------ */
/* 命令注册                                                            */
/* ------------------------------------------------------------------ */

/*
 * cli_register_commands - 把一张命令表注册到控制台。
 *
 * 对表中每条命令：建立运行时记录、构建参数表，再调用
 * esp_console_cmd_register() 真正注册。可多次调用以追加不同模块的命令。
 */
void cli_register_commands(const cli_cmd_desc_t *commands, size_t count)
{
    /* 超过容量则截断，避免越界 */
    if (count > CLI_MAX_CMDS - s_runtime_count) {
        ESP_LOGE(TAG, "too many commands (%u > %d), truncating",
                 (unsigned)(s_runtime_count + count), CLI_MAX_CMDS);
        count = CLI_MAX_CMDS - s_runtime_count;
    }

    for (size_t i = 0; i < count; i++) {
        cli_cmd_runtime_t *rt = &s_runtime[s_runtime_count];
        rt->desc = &commands[i];
        rt->argtable = NULL;
        rt->end = NULL;

        /* 有参数才构建 argtable */
        if (rt->desc->nargs > 0) {
            build_argtable(rt);
        }

        esp_console_cmd_t cmd = {
            .command = rt->desc->command,
            .help = rt->desc->help,
            .func = rt->desc->func,
            .argtable = rt->argtable, /* 无参数时为 NULL */
        };

        esp_err_t err = esp_console_cmd_register(&cmd);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "failed to register '%s': %s",
                     rt->desc->command, esp_err_to_name(err));
            free(rt->argtable);
            continue;
        }
        s_runtime_count++;
    }
}
