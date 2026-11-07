/*
 * commands.h - 表驱动 CLI 框架的对外接口
 * ============================================================================
 * 定义“一条命令如何描述”以及注册/解析相关的函数。
 * 各模块只需要写一张 cli_cmd_desc_t 命令表，然后调用 cli_register_commands()。
 * ============================================================================
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_console.h"

/*
 * 单个参数的类型。
 * INT/STR 是位置参数，LIT 是 --xxx 形式的开关。
 */
typedef enum {
    CLI_ARG_INT,      /**< 必选位置整数，例如 <pin>   */
    CLI_ARG_OPT_INT,  /**< 可选位置整数，例如 [speed] */
    CLI_ARG_STR,      /**< 必选位置字符串，例如 <name>  */
    CLI_ARG_OPT_STR,  /**< 可选位置字符串，例如 [mode]  */
    CLI_ARG_LIT,      /**< 可选字面开关，例如 --force */
} cli_arg_type_t;

/* 单个参数的描述：类型 + 用于帮助显示的占位名 + 帮助文本。 */
typedef struct {
    cli_arg_type_t type;
    const char *name; /**< 位置参数写 "<pin>"/"[mode]"；开关写 "force" */
    const char *help;
} cli_arg_desc_t;

/*
 * 一条命令的完整描述。
 * command：命令名；help：一行帮助；func：处理函数；
 * args/nargs：参数描述数组及其长度（无参数时 args=NULL、nargs=0）。
 */
typedef struct {
    const char *command;
    const char *help;
    esp_console_cmd_func_t func;
    const cli_arg_desc_t *args; /**< 参数描述，可为 NULL */
    uint8_t nargs;              /**< args 数组长度 */
} cli_cmd_desc_t;

/*
 * 把一张命令表注册到 CLI。
 *
 * 对表中每条命令，按参数描述构建 argtable3 参数表并注册到控制台。
 * 可以多次调用，逐个追加不同模块的命令。
 *
 * 必须在校验控制台环境创建之后（esp_console_new_repl_xxx 内部已初始化）
 * 且 esp_console_start_repl() 之前调用。
 *
 * @param commands 命令表指针
 * @param count    表项数量
 */
void cli_register_commands(const cli_cmd_desc_t *commands, size_t count);

/* -------------------------------------------------------------------------
 * 命令处理函数里使用的辅助函数。
 *
 * 处理函数通常先调用 cli_parse(argc, argv) 解析自己的参数（用的是注册时
 * 建好的 argtable），再用 cli_arg_int()/cli_arg_str()/cli_arg_lit() 读取值，
 * 索引就是该参数在命令描述数组里的下标。
 * ------------------------------------------------------------------------- */

/** 解析当前命令参数，返回解析错误个数（0=成功）。 */
int cli_parse(int argc, char **argv);

/** 打印当前命令的参数错误提示。 */
void cli_print_errors(void);

/** 第 idx 个整数参数的值（不存在时为 0）。 */
int cli_arg_int(int idx);

/** 第 idx 个字符串参数的值（不存在时为 NULL）。 */
const char *cli_arg_str(int idx);

/** 第 idx 个字面开关的匹配次数（0 或 1）。 */
int cli_arg_lit(int idx);

/** 第 idx 个参数是否在命令行上出现。 */
int cli_arg_present(int idx);
