#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <inttypes.h>

#include "esp_console.h"
#include "esp_heap_caps.h"
#include "esp_system.h"
#include "esp_chip_info.h"
#include "esp_log.h"
#include "driver/gpio.h"
#include "argtable3/argtable3.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "commands.h"

static const char *TAG = "commands";

#define CLI_MAX_CMDS        32
#define TASK_LIST_BUF_SIZE  4096

#if CONFIG_IDF_TARGET_ESP32S3
#define CONSOLE_TARGET_STR "esp32s3"
#else
#define CONSOLE_TARGET_STR "unknown"
#endif

/* ------------------------------------------------------------------ */
/* Runtime binding between a descriptor and its argtable3 table.       */
/* The argtable is built from the descriptor at registration time and  */
/* kept alive for the whole lifetime of the console.                   */
/* ------------------------------------------------------------------ */
typedef struct {
    const cli_cmd_desc_t *desc;
    void **argtable;              /* nargs entries + arg_end terminator */
    struct arg_end *end;
} cli_cmd_runtime_t;

static cli_cmd_runtime_t s_runtime[CLI_MAX_CMDS];
static size_t s_runtime_count;
static cli_cmd_runtime_t *s_current; /* command currently being parsed */

/* ------------------------------------------------------------------ */
/* Command handlers                                                    */
/* ------------------------------------------------------------------ */
static int cmd_version(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    esp_chip_info_t info;
    esp_chip_info(&info);
    printf("IDF Version : %s\r\n", esp_get_idf_version());
    printf("Chip        : %s, Revision %d\r\n", CONSOLE_TARGET_STR, info.revision);
    printf("Cores       : %d\r\n", info.cores);
    return 0;
}

static int cmd_free(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    multi_heap_info_t info;
    heap_caps_get_info(&info, MALLOC_CAP_8BIT);
    printf("Free heap (internal 8-bit) : %" PRIu32 " bytes\r\n", (uint32_t)info.total_free_bytes);
    printf("Largest free block         : %" PRIu32 " bytes\r\n", (uint32_t)info.largest_free_block);
    return 0;
}

static int cmd_heap(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    printf("Free heap(ram+psram) : %" PRIu32 " bytes\r\n", (uint32_t)esp_get_free_heap_size());
    printf("Free internal heap(ram) : %" PRIu32 " bytes\r\n",
           (uint32_t)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
    printf("Largest free block : %" PRIu32 " bytes\r\n",
           (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT));
    return 0;
}

static int cmd_tasklist(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    char *task_list = calloc(1, TASK_LIST_BUF_SIZE);
    if (task_list == NULL) {
        printf("Failed to allocate buffer\r\n");
        return 1;
    }

    printf("%-20s %5s %10s %8s\r\n", "Name", "State", "StackFree", "Prio");
    vTaskList(task_list);
    printf("%s", task_list);

    free(task_list);
    return 0;
}

static int cmd_restart(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    printf("Restarting...\r\n");
    fflush(stdout);
    esp_restart();
    return 0;
}

static int cmd_gpio(int argc, char **argv)
{
    if (cli_parse(argc, argv) != 0) {
        cli_print_errors();
        return 1;
    }

    const char *action = cli_arg_str(0); /* <on|off|read> */
    int pin = cli_arg_int(1);            /* <pin> */

    if (pin < 0 || pin >= GPIO_NUM_MAX) {
        printf("Invalid pin: %d\r\n", pin);
        return 1;
    }

    if (action != NULL && strcmp(action, "read") == 0) {
        /* Do NOT reconfigure the pin: another module may already own it
         * (e.g. configured as output=1). gpio_get_level() just samples the
         * current input level, so leave the pin's mode/pull untouched. */
        printf("GPIO%d = %d\r\n", pin, gpio_get_level(pin));
    } else if (action != NULL && strcmp(action, "on") == 0) {
        gpio_config_t cfg = {
            .pin_bit_mask = (1ULL << pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&cfg);
        gpio_set_level(pin, 1);
        printf("GPIO%d set to HIGH\r\n", pin);
    } else if (action != NULL && strcmp(action, "off") == 0) {
        gpio_config_t cfg = {
            .pin_bit_mask = (1ULL << pin),
            .mode = GPIO_MODE_OUTPUT,
            .pull_up_en = GPIO_PULLUP_DISABLE,
            .pull_down_en = GPIO_PULLDOWN_DISABLE,
            .intr_type = GPIO_INTR_DISABLE,
        };
        gpio_config(&cfg);
        gpio_set_level(pin, 0);
        printf("GPIO%d set to LOW\r\n", pin);
    } else {
        printf("Unknown action '%s' (use on|off|read)\r\n", action ? action : "");
        return 1;
    }
    return 0;
}

/* ------------------------------------------------------------------ */
/* Command table: built-in system commands.                            */
/* Module commands (bat/rtc/i2c, ...) live in their own module files.  */
/* ------------------------------------------------------------------ */
static const cli_arg_desc_t gpio_args[] = {
    { CLI_ARG_STR, "<on|off|read>", "Action: set HIGH, set LOW, or read level" }, // first argument
    { CLI_ARG_INT, "<pin>",         "GPIO number to control" }, // second argument
};

static const cli_cmd_desc_t s_sys_commands[] = {
    { "version",  "Print chip and IDF version info",         cmd_version,  NULL,      0 },
    { "free",     "Get the current internal free heap size", cmd_free,     NULL,      0 },
    { "heap",     "Get the current overall heap summary",    cmd_heap,     NULL,      0 },
    { "tasklist", "List all running tasks and stack usage",  cmd_tasklist, NULL,      0 },
    { "restart",  "Software reset of the chip",              cmd_restart,  NULL,      0 },
    { "gpio",     "Read or write a GPIO pin",                cmd_gpio,     gpio_args, 2 },
};

void cli_register_system_commands(void)
{
    cli_register_commands(s_sys_commands,
                          sizeof(s_sys_commands) / sizeof(s_sys_commands[0]));
}

/* ------------------------------------------------------------------ */
/* argtable construction from descriptors                              */
/* ------------------------------------------------------------------ */
static struct arg_hdr *make_arg(const cli_arg_desc_t *a)
{
    switch (a->type) {
    case CLI_ARG_INT:
        return (struct arg_hdr *)arg_int1(NULL, NULL, a->name, a->help);
    case CLI_ARG_OPT_INT:
        return (struct arg_hdr *)arg_int0(NULL, NULL, a->name, a->help);
    case CLI_ARG_STR:
        return (struct arg_hdr *)arg_str1(NULL, NULL, a->name, a->help);
    case CLI_ARG_OPT_STR:
        return (struct arg_hdr *)arg_str0(NULL, NULL, a->name, a->help);
    case CLI_ARG_LIT:
        return (struct arg_hdr *)arg_lit0(NULL, a->name, a->help);
    default:
        return NULL;
    }
}

/* Build an argtable3 table (nargs pointers + arg_end) from a descriptor. */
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

    rt->end = arg_end((int)(built > 0 ? built : 1));
    rt->argtable[built] = rt->end; /* terminator */
}

/* ------------------------------------------------------------------ */
/* Public helpers used by handlers                                     */
/* ------------------------------------------------------------------ */
int cli_parse(int argc, char **argv)
{
    s_current = NULL;
    for (size_t i = 0; i < s_runtime_count; i++) {
        if (strcmp(argv[0], s_runtime[i].desc->command) == 0) {
            s_current = &s_runtime[i];
            break;
        }
    }
    if (s_current == NULL || s_current->argtable == NULL) {
        return 0; /* command has no arguments */
    }
    return arg_parse(argc, argv, s_current->argtable);
}

void cli_print_errors(void)
{
    if (s_current != NULL && s_current->end != NULL) {
        arg_print_errors(stderr, s_current->end, s_current->desc->command);
    }
}

int cli_arg_int(int idx)
{
    if (s_current == NULL || idx < 0 || idx >= s_current->desc->nargs) {
        return 0;
    }
    struct arg_int *a = (struct arg_int *)s_current->argtable[idx];
    return (a->count > 0) ? a->ival[0] : 0;
}

const char *cli_arg_str(int idx)
{
    if (s_current == NULL || idx < 0 || idx >= s_current->desc->nargs) {
        return NULL;
    }
    struct arg_str *a = (struct arg_str *)s_current->argtable[idx];
    return (a->count > 0) ? a->sval[0] : NULL;
}

int cli_arg_lit(int idx)
{
    if (s_current == NULL || idx < 0 || idx >= s_current->desc->nargs) {
        return 0;
    }
    struct arg_lit *a = (struct arg_lit *)s_current->argtable[idx];
    return a->count;
}

int cli_arg_present(int idx)
{
    if (s_current == NULL || idx < 0 || idx >= s_current->desc->nargs) {
        return 0;
    }
    /* struct arg_lit/arg_int/arg_str all start with arg_hdr followed by an
     * int "count" at the same offset, so casting gives the match count. */
    struct arg_lit *a = (struct arg_lit *)s_current->argtable[idx];
    return a->count > 0;
}

/* ------------------------------------------------------------------ */
/* Registration                                                        */
/* ------------------------------------------------------------------ */
void cli_register_commands(const cli_cmd_desc_t *commands, size_t count)
{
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

        if (rt->desc->nargs > 0) {
            build_argtable(rt);
        }

        esp_console_cmd_t cmd = {
            .command = rt->desc->command,
            .help = rt->desc->help,
            .func = rt->desc->func,
            .argtable = rt->argtable, /* NULL when no arguments */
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

