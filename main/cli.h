#pragma once

/** Stack size (bytes) for the CLI task. */
#define CLI_TASK_STACK_SIZE  (8 * 1024)
/** Priority for the CLI task. */
#define CLI_TASK_PRIORITY    2

/**
 * @brief CLI task entry: brings up the console REPL and runs it.
 *
 * Creates the console REPL environment (which initializes esp_console and
 * registers the built-in 'help' command), registers the system commands and
 * every module's command table, then starts the REPL. The REPL loop itself
 * runs in the console component's own internal task, so this setup task
 * deletes itself.
 */
void cli_task(void *arg);
