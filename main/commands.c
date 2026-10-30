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
#include "driver/i2c_master.h"
#include "argtable3/argtable3.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "sdkconfig.h"

#include "commands.h"
#include "battery.h"
#include "i2c_bus.h"
#include "pcf85063.h"

static const char *TAG = "commands";

#define CLI_MAX_CMDS        32
#define TASK_LIST_BUF_SIZE  4096

#if CONFIG_IDF_TARGET_ESP32S3
#define CONSOLE_TARGET_STR "esp32s3"
#else
#define CONSOLE_TARGET_STR "unknown"
#endif

/* I2C master defaults now live in i2c_bus.h (shared with the RTC driver). */
#define I2C_XFER_TIMEOUT_MS  I2C_BUS_TIMEOUT_MS
#define I2C_DEFAULT_SPEED    I2C_BUS_DEFAULT_SPEED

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

    printf("Free heap          : %" PRIu32 " bytes\r\n", (uint32_t)esp_get_free_heap_size());
    printf("Free internal heap : %" PRIu32 " bytes\r\n",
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

static int cmd_bat(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: bat <vget>\r\n");
        printf("  bat vget   Read the battery voltage\r\n");
        return 1;
    }

    const char *sub = argv[1];
    if (strcmp(sub, "vget") == 0) {
        int mv = battery_read_voltage_mv();
        if (mv < 0) {
            printf("Failed to read battery voltage\r\n");
            return 1;
        }
        printf("Battery voltage: %d mV (%d.%03d V)\r\n", mv, mv / 1000, mv % 1000);
        return 0;
    }

    printf("Unknown bat subcommand '%s' (use vget)\r\n", sub);
    return 1;
}

/* rtc <get|set|alarm|clear> ... */
static int cmd_rtc(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: rtc <get|set|alarm|clear> ...\r\n");
        printf("  rtc get\r\n");
        printf("  rtc set <YYYY-MM-DD> <HH:MM:SS> [weekday 0-6]\r\n");
        printf("  rtc alarm <HH:MM:SS>   (0xFF/-- wildcard a field)\r\n");
        printf("  rtc clear              (clear alarm flag & interrupt)\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "get") == 0) {
        pcf85063_time_t t;
        if (pcf85063_get_time(&t) != ESP_OK) {
            printf("RTC read failed\r\n");
            return 1;
        }
        printf("RTC: %04u-%02u-%02u %02u:%02u:%02u weekday=%u running=%d\r\n",
               t.year, t.month, t.day, t.hour, t.minute, t.second, t.weekday,
               pcf85063_is_running());
        return 0;
    }

    if (strcmp(sub, "set") == 0) {
        if (argc < 4) {
            printf("Usage: rtc set <YYYY-MM-DD> <HH:MM:SS> [weekday 0-6]\r\n");
            return 1;
        }
        pcf85063_time_t t = {0};
        int y = 0, mo = 0, d = 0, h = 0, mi = 0, s = 0;
        if (sscanf(argv[2], "%d-%d-%d", &y, &mo, &d) != 3 ||
            sscanf(argv[3], "%d:%d:%d", &h, &mi, &s) != 3) {
            printf("Invalid date/time format\r\n");
            return 1;
        }
        t.year = (uint16_t)y;
        t.month = (uint8_t)mo;
        t.day = (uint8_t)d;
        t.hour = (uint8_t)h;
        t.minute = (uint8_t)mi;
        t.second = (uint8_t)s;
        t.weekday = (argc >= 5) ? (uint8_t)strtol(argv[4], NULL, 0) : 0;
        if (pcf85063_set_time(&t) != ESP_OK) {
            printf("RTC set failed\r\n");
            return 1;
        }
        printf("RTC time set: %04u-%02u-%02u %02u:%02u:%02u\r\n",
               t.year, t.month, t.day, t.hour, t.minute, t.second);
        return 0;
    }

    if (strcmp(sub, "alarm") == 0) {
        if (argc < 3) {
            printf("Usage: rtc alarm <HH:MM:SS>\r\n");
            return 1;
        }
        pcf85063_time_t t = { .hour = 0xFF, .minute = 0xFF, .second = 0xFF,
                              .day = 0xFF, .weekday = 0xFF };
        int h = 0, mi = 0, s = 0;
        if (sscanf(argv[2], "%d:%d:%d", &h, &mi, &s) != 3) {
            printf("Invalid alarm time format\r\n");
            return 1;
        }
        t.hour = (uint8_t)h;
        t.minute = (uint8_t)mi;
        t.second = (uint8_t)s;
        if (pcf85063_set_alarm(&t) != ESP_OK) {
            printf("RTC alarm set failed\r\n");
            return 1;
        }
        printf("RTC alarm set for %02d:%02d:%02d\r\n", h, mi, s);
        return 0;
    }

    if (strcmp(sub, "clear") == 0) {
        if (pcf85063_clear_alarm() != ESP_OK) {
            printf("RTC clear failed\r\n");
            return 1;
        }
        printf("RTC alarm flag cleared\r\n");
        return 0;
    }

    printf("Unknown rtc subcommand '%s' (use get|set|alarm|clear)\r\n", sub);
    return 1;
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
/* I2C master helpers (share the single bus from i2c_bus.c)            */
/* ------------------------------------------------------------------ */
static i2c_master_bus_handle_t s_i2c_bus;

static int ensure_i2c_bus(void)
{
    if (s_i2c_bus != NULL) {
        return 0;
    }
    s_i2c_bus = i2c_bus_get();
    if (s_i2c_bus == NULL) {
        printf("i2c bus init failed\r\n");
        return -1;
    }
    return 0;
}

/* Add a temporary device handle for the given 7-bit address. */
static i2c_master_dev_handle_t i2c_add_dev(uint16_t addr, uint32_t speed_hz)
{
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = speed_hz,
    };
    i2c_master_dev_handle_t dev = NULL;
    if (i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &dev) != ESP_OK) {
        return NULL;
    }
    return dev;
}

/* i2c scan */
static int i2c_do_scan(void)
{
    if (ensure_i2c_bus() != 0) {
        return 1;
    }

    printf("Scanning I2C bus 0x08..0x77 ...\r\n");
    int found = 0;
    for (uint8_t addr = 0x08; addr < 0x78; addr++) {
        if (i2c_master_probe(s_i2c_bus, addr, I2C_XFER_TIMEOUT_MS) == ESP_OK) {
            printf("  found device at 0x%02X\r\n", addr);
            found++;
        }
    }
    printf("%d device(s) found\r\n", found);
    return 0;
}

/* i2c read <addr> <reg> <len> */
static int i2c_do_read(int addr, int reg, int len)
{
    if (len <= 0 || len > 256) {
        printf("Invalid length: %d (1..256)\r\n", len);
        return 1;
    }
    if (ensure_i2c_bus() != 0) {
        return 1;
    }

    i2c_master_dev_handle_t dev = i2c_add_dev((uint16_t)addr, I2C_DEFAULT_SPEED);
    if (dev == NULL) {
        printf("Failed to add device 0x%02X\r\n", addr);
        return 1;
    }

    uint8_t buf[256];
    uint8_t reg8 = (uint8_t)reg;
    esp_err_t err = i2c_master_transmit_receive(dev, &reg8, 1, buf, len, I2C_XFER_TIMEOUT_MS);

    if (err != ESP_OK) {
        printf("i2c read failed: %s\r\n", esp_err_to_name(err));
        i2c_master_bus_rm_device(dev);
        return 1;
    }

    printf("Read %d byte(s) from 0x%02X reg 0x%02X:", len, addr, reg);
    for (int i = 0; i < len; i++) {
        printf(" %02X", buf[i]);
    }
    printf("\r\n");
    i2c_master_bus_rm_device(dev);
    return 0;
}

/* i2c write <addr> <reg> <val>  (reg/val: decimal or 0x hex) */
static int i2c_do_write(int addr, int reg, int val)
{
    if (ensure_i2c_bus() != 0) {
        return 1;
    }

    i2c_master_dev_handle_t dev = i2c_add_dev((uint16_t)addr, I2C_DEFAULT_SPEED);
    if (dev == NULL) {
        printf("Failed to add device 0x%02X\r\n", addr);
        return 1;
    }

    uint8_t buf[2] = { (uint8_t)reg, (uint8_t)val };
    esp_err_t err = i2c_master_transmit(dev, buf, sizeof(buf), I2C_XFER_TIMEOUT_MS);
    if (err != ESP_OK) {
        printf("i2c write failed: %s\r\n", esp_err_to_name(err));
        i2c_master_bus_rm_device(dev);
        return 1;
    }

    printf("Wrote 0x%02X to 0x%02X reg 0x%02X\r\n", (uint8_t)val, addr, (uint8_t)reg);
    i2c_master_bus_rm_device(dev);
    return 0;
}

/*
 * i2c <scan|read|write> ...
 *   i2c scan
 *   i2c read  <addr> <reg> <len>
 *   i2c write <addr> <reg> <val>
 *
 * Arguments are parsed directly from argv; addr/reg/val/len accept decimal
 * or 0x-prefixed hexadecimal.
 */
static int cmd_i2c(int argc, char **argv)
{
    if (argc < 2) {
        printf("Usage: i2c <scan|read|write> ...\r\n");
        printf("  i2c scan\r\n");
        printf("  i2c read  <addr> <reg> <len>\r\n");
        printf("  i2c write <addr> <reg> <val>\r\n");
        return 1;
    }

    const char *sub = argv[1];

    if (strcmp(sub, "scan") == 0) {
        return i2c_do_scan();
    }

    if (strcmp(sub, "read") == 0) {
        if (argc < 5) {
            printf("Usage: i2c read <addr> <reg> <len>\r\n");
            return 1;
        }
        int addr = (int)strtol(argv[2], NULL, 0);
        int reg = (int)strtol(argv[3], NULL, 0);
        int len = (int)strtol(argv[4], NULL, 0);
        return i2c_do_read(addr, reg, len);
    }

    if (strcmp(sub, "write") == 0) {
        if (argc < 5) {
            printf("Usage: i2c write <addr> <reg> <val>\r\n");
            return 1;
        }
        int addr = (int)strtol(argv[2], NULL, 0);
        int reg = (int)strtol(argv[3], NULL, 0);
        int val = (int)strtol(argv[4], NULL, 0);
        return i2c_do_write(addr, reg, val);
    }

    printf("Unknown i2c subcommand '%s' (use scan|read|write)\r\n", sub);
    return 1;
}

/* ------------------------------------------------------------------ */
/* Command table: this single array describes every registered command.*/
/* For each entry: command name, help text, handler, argument count    */
/* and the type/name/help of every argument.                           */
/* ------------------------------------------------------------------ */
static const cli_arg_desc_t gpio_args[] = {
    { CLI_ARG_STR, "<on|off|read>", "Action: set HIGH, set LOW, or read level" }, // first argument
    { CLI_ARG_INT, "<pin>",         "GPIO number to control" }, // second argument
};

const cli_cmd_desc_t g_cli_commands[] = {
    { "version",  "Print chip and IDF version info",         cmd_version,  NULL,      0 },
    { "free",     "Get the current internal free heap size", cmd_free,     NULL,      0 },
    { "heap",     "Get the current overall heap summary",    cmd_heap,     NULL,      0 },
    { "tasklist", "List all running tasks and stack usage",  cmd_tasklist, NULL,      0 },
    { "restart",  "Software reset of the chip",              cmd_restart,  NULL,      0 },
    { "bat",      "Battery: bat vget (read voltage)",        cmd_bat,      NULL,      0 },
    { "rtc",      "RTC: get | set <YYYY-MM-DD> <HH:MM:SS> [wd] | alarm <HH:MM:SS> | clear", cmd_rtc, NULL, 0 },
    { "gpio",     "Read or write a GPIO pin",                cmd_gpio,     gpio_args, 2 },
    { "i2c",      "I2C master: scan | read <addr> <reg> <len> | write <addr> <reg> <val>", cmd_i2c, NULL, 0 },
};

const size_t g_cli_commands_count = sizeof(g_cli_commands) / sizeof(g_cli_commands[0]);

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
void register_commands(const cli_cmd_desc_t *commands, size_t count)
{
    s_runtime_count = 0;

    if (count > CLI_MAX_CMDS) {
        ESP_LOGE(TAG, "too many commands (%u > %d), truncating",
                 (unsigned)count, CLI_MAX_CMDS);
        count = CLI_MAX_CMDS;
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

