/*
 * i2c_bus.c - 共享 I2C 主机总线 + 通用读写辅助
 * ============================================================================
 * 板子上所有 I2C 设备（RTC、IO 扩展器、触摸、IMU）共用同一条总线，
 * 所以这里提供一个全局单例总线，第一次调用 i2c_bus_get() 时创建。
 *
 * 另外提供三个“临时设备句柄”的通用操作（probe/read/write），
 * 供 i2c 调试命令随意访问任意地址，用完即删，不影响各驱动自己的句柄。
 * ============================================================================
 */

#include "esp_log.h"
#include "driver/i2c_master.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"

#include "i2c_bus.h"

static const char *TAG = "i2c_bus";

static i2c_master_bus_handle_t s_bus;   /* 全局唯一的总线句柄 */
static portMUX_TYPE s_init_spinlock = portMUX_INITIALIZER_UNLOCKED;
static SemaphoreHandle_t s_bus_mutex;

static SemaphoreHandle_t get_bus_mutex(void)
{
    if (s_bus_mutex != NULL) {
        return s_bus_mutex;
    }
    SemaphoreHandle_t m = xSemaphoreCreateMutex();
    if (m == NULL) {
        return NULL;
    }
    portENTER_CRITICAL(&s_init_spinlock);
    if (s_bus_mutex == NULL) {
        s_bus_mutex = m;
        m = NULL;
    }
    portEXIT_CRITICAL(&s_init_spinlock);
    if (m != NULL) {
        vSemaphoreDelete(m);
    }
    return s_bus_mutex;
}

esp_err_t i2c_bus_init(void)
{
    if (s_bus != NULL) {
        return ESP_OK;
    }
    SemaphoreHandle_t mtx = get_bus_mutex();
    if (mtx != NULL) {
        xSemaphoreTake(mtx, portMAX_DELAY);
    }

    esp_err_t err = ESP_OK;
    if (s_bus == NULL) {
        i2c_master_bus_config_t cfg = {
            .i2c_port = I2C_BUS_PORT,
            .sda_io_num = I2C_BUS_SDA_GPIO,
            .scl_io_num = I2C_BUS_SCL_GPIO,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .flags.enable_internal_pullup = true,
        };
        i2c_master_bus_handle_t bus = NULL;
        err = i2c_new_master_bus(&cfg, &bus);
        if (err == ESP_OK) {
            s_bus = bus;
            ESP_LOGI(TAG, "I2C bus ready: port=%d SDA=%d SCL=%d",
                     I2C_BUS_PORT, I2C_BUS_SDA_GPIO, I2C_BUS_SCL_GPIO);
        } else {
            ESP_LOGE(TAG, "i2c bus init failed: %s", esp_err_to_name(err));
        }
    }

    if (mtx != NULL) {
        xSemaphoreGive(mtx);
    }
    return err;
}

/*
 * 获取共享 I2C 总线；未创建则创建（线程安全的懒初始化）。
 * 返回 NULL 表示初始化失败。
 */
i2c_master_bus_handle_t i2c_bus_get(void)
{
    if (s_bus == NULL) {
        i2c_bus_init();
    }
    return s_bus;
}

/* ------------------------------------------------------------------ */
/* 通用总线辅助函数（供 i2c 调试命令使用）                             */
/* ------------------------------------------------------------------ */

/* 给某个 7 位地址临时添加一个设备句柄（用完需删除）。 */
static i2c_master_dev_handle_t i2c_add_dev(uint16_t addr, uint32_t speed_hz)
{
    i2c_master_bus_handle_t bus = i2c_bus_get();
    if (bus == NULL) {
        return NULL;
    }
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = addr,
        .scl_speed_hz = speed_hz,
    };
    i2c_master_dev_handle_t dev = NULL;
    if (i2c_master_bus_add_device(bus, &dev_cfg, &dev) != ESP_OK) {
        return NULL;
    }
    return dev;
}

/* 探测某个地址上是否有设备应答（有则 ESP_OK）。 */
esp_err_t i2c_bus_probe(uint16_t addr)
{
    i2c_master_bus_handle_t bus = i2c_bus_get();
    if (bus == NULL) {
        return ESP_FAIL;
    }
    return i2c_master_probe(bus, addr, I2C_BUS_TIMEOUT_MS);
}

/* 从设备 addr 的寄存器 reg 开始读 len 个字节。 */
esp_err_t i2c_bus_read(uint16_t addr, uint8_t reg, uint8_t *buf, size_t len)
{
    i2c_master_dev_handle_t dev = i2c_add_dev(addr, I2C_BUS_DEFAULT_SPEED);
    if (dev == NULL) {
        return ESP_FAIL;
    }
    esp_err_t err = i2c_master_transmit_receive(dev, &reg, 1, buf, len, I2C_BUS_TIMEOUT_MS);
    i2c_master_bus_rm_device(dev);
    return err;
}

/* 向设备 addr 的寄存器 reg 写一个字节 val。 */
esp_err_t i2c_bus_write(uint16_t addr, uint8_t reg, uint8_t val)
{
    i2c_master_dev_handle_t dev = i2c_add_dev(addr, I2C_BUS_DEFAULT_SPEED);
    if (dev == NULL) {
        return ESP_FAIL;
    }
    uint8_t buf[2] = { reg, val };
    esp_err_t err = i2c_master_transmit(dev, buf, sizeof(buf), I2C_BUS_TIMEOUT_MS);
    i2c_master_bus_rm_device(dev);
    return err;
}
