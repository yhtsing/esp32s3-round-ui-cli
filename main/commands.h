#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_console.h"

/**
 * @brief Type of a single command argument.
 */
typedef enum {
    CLI_ARG_INT,      /**< required positional integer,  e.g. <pin>   */
    CLI_ARG_OPT_INT,  /**< optional positional integer,  e.g. [speed] */
    CLI_ARG_STR,      /**< required positional string,   e.g. <name>  */
    CLI_ARG_OPT_STR,  /**< optional positional string,   e.g. [mode]  */
    CLI_ARG_LIT,      /**< optional literal flag option, e.g. --force */
} cli_arg_type_t;

/**
 * @brief Description of a single command argument.
 */
typedef struct {
    cli_arg_type_t type;
    const char *name; /**< "<pin>" / "[mode]" for positional, "force" for flag */
    const char *help;
} cli_arg_desc_t;

/**
 * @brief Description of one console command.
 *
 * A table of these descriptors fully describes the CLI: command name, help
 * text, handler, number of arguments and the type/name/help of each argument.
 */
typedef struct {
    const char *command;
    const char *help;
    esp_console_cmd_func_t func;
    const cli_arg_desc_t *args; /**< argument descriptors, may be NULL */
    uint8_t nargs;              /**< number of entries in args */
} cli_cmd_desc_t;

/**
 * @brief Append every command described by the given table to the CLI.
 *
 * For each entry an argtable3 table is built from the argument descriptors,
 * the command is registered with esp_console_cmd_register() and bound so the
 * handler can retrieve its parsed arguments.
 *
 * Several tables (one per module) may be registered one after another; each
 * call appends to the set of known commands.
 *
 * Must be called after the console REPL environment has been created
 * (esp_console_new_repl_xxx() calls esp_console_init() internally) and
 * before esp_console_start_repl().
 *
 * @param commands  command table to register
 * @param count     number of entries in the table
 */
void cli_register_commands(const cli_cmd_desc_t *commands, size_t count);

/**
 * @brief Register the built-in system commands defined in commands.c
 *        (version, free, heap, tasklist, restart, gpio).
 */
void cli_register_system_commands(void);

/* -------------------------------------------------------------------------
 * Helpers used by command handlers.
 *
 * A handler first calls cli_parse(argc, argv) which parses its own arguments
 * using the argtable3 table built during registration. It then reads the
 * parsed values through cli_arg_int()/cli_arg_str()/cli_arg_lit(), where the
 * index is the position of the argument in the command's descriptor array.
 * ------------------------------------------------------------------------- */

/** Parse the current command's arguments. Returns the number of parse errors. */
int cli_parse(int argc, char **argv);

/** Print the argtable3 error messages for the current command. */
void cli_print_errors(void);

/** Value of the idx-th integer argument (0 if absent). */
int cli_arg_int(int idx);

/** Value of the idx-th string argument (NULL if absent). */
const char *cli_arg_str(int idx);

/** Match count of the idx-th literal/flag argument (0 or 1). */
int cli_arg_lit(int idx);

/** Whether the idx-th argument was supplied on the command line. */
int cli_arg_present(int idx);
