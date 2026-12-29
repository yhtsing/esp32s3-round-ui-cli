# esp32s3-cli

基于微雪 **[ESP32-S3-Touch-LCD-1.46](https://docs.waveshare.net/ESP32-S3-Touch-LCD-1.46/)** 开发板（ESP32-S3，16 MB Flash / 8 MB Octal PSRAM）与 **ESP-IDF** 的多功能圆形屏固件，集成 LVGL 8.3 触摸界面、USB-Serial-JTAG 交互式命令行（CLI）、IMU 自动屏幕旋转、音频播放、图库预览、WiFi/BLE、SNTP 对时、天气显示以及 SD 卡 USB 大容量存储（U 盘）模式。

## 主要特性

- **4 页横向滑动 LVGL 界面**（412×412 圆形屏，默认停在时钟页）
  - **USB Mode**：在固件 `App mode` 与 `USB Disk mode`（TinyUSB MSC，将 SD 卡挂载到 PC）间一键切换
  - **Clock + IMU**：显示电池电压、PCF85063 实时时钟、QMI8658 加速度/陀螺仪/温度、联网后的实时天气
  - **Music**：扫描 `/sdcard` 根目录下的 `.mp3` / `.wav` 并异步播放（PCM5101A DAC）
  - **Photos**：扫描 `/sdcard` 根目录下的图片并全屏圆形预览（超尺寸自动等比缩小）
- **IMU 四向自动屏幕旋转**（0° / 90° / 180° / 270°）：基于 QMI8658 重力方向（阈值 + 迟滞 + 400 ms 防抖），使用 LVGL 软件旋转同步旋转显示画面与触摸坐标，并内置 4 像素对齐与内部 DMA 中转缓冲处理
- **BLE 手机对时（Current Time Service）**：开机自动开启 BLE 广播（设备名 `ESP32-S3-CLI`），提供标准 `0x1805` / `0x2A2B` 特征供手机读取与设置板载 PCF85063 RTC 时间
- **BLE WiFi 配网**：手机连上 BLE 后通过 `7f8a0000-...` 配网服务写入 SSID 和密码，板子保存到 NVS 并自动连接路由器（与 `wifi sta` 等效），状态特征可读/可通知
- **交互式 CLI**：通过原生 USB-Serial-JTAG 提供丰富调试命令，覆盖系统、I2C、IO 扩展、RTC、IMU、LCD/触摸、SD 卡、麦克风、扬声器、WiFi、BLE、天气、UI
- **电池电源管理**：支持电池启动电源锁存（`BAT_CONTROL`）、长按电源键 6 秒关机、ADC 电压采样（含 eFuse 校准与分压比换算）
- **分层软件架构**：`framework`（CLI 框架）→ `drivers`（外设驱动）→ `services`（GUI/网络/USB 服务）→ `app`（任务入口与命令实现）

---

## 目录结构

```text
esp32s3-cli/
├── CMakeLists.txt
├── partitions.csv            # 自定义分区表（16 MB Flash）
├── sdkconfig.defaults        # 默认配置（USB-Serial-JTAG、PSRAM、BLE、LVGL、TinyUSB 等）
├── components/               # 本地依赖组件（LVGL 8.3、音频解码与播放等）
└── main/
    ├── app/                  # 程序入口、任务定义（app_tasks.h）与各模块 CLI 命令（cmd_*.c）
    ├── framework/            # 串口 REPL 与表驱动命令注册框架
    ├── drivers/              # 硬件驱动（i2c_bus、tca9554、pcf85063、qmi8658、spd2010、sd_card、dmic、pcm5101、battery）
    └── services/             # 业务服务（lvgl_port、ui_app、wifi、ble、time_sync、weather、usb_msc）
```

---

## 硬件接口

适用开发板：**微雪 ESP32-S3-Touch-LCD-1.46**，官方资料详见 [ESP32-S3-Touch-LCD-1.46 | 微雪文档](https://docs.waveshare.net/ESP32-S3-Touch-LCD-1.46/)。

| 模块 | 接口 | 引脚 / 地址 |
| :--- | :--- | :--- |
| **共享 I2C 总线** | I2C0 (400 kHz) | SDA: `GPIO11`, SCL: `GPIO10` |
| **TCA9554PWR** (IO 扩展) | I2C | 地址 `0x20`；P1=`TP_RST`, P2=`LCD_RST`, P3=`SD_CD`, P4=`IMU_INT2`, P5=`IMU_INT1` |
| **PCF85063** (RTC) | I2C + INT | 地址 `0x51`, INT: `GPIO9` |
| **QMI8658C** (6 轴 IMU) | I2C | 地址 `0x6B`；INT1/INT2 接 TCA9554 P5/P4 |
| **SPD2010** (412×412 LCD) | QSPI (SPI2) | CS: `GPIO21`, SCK: `GPIO40`, D0~D3: `GPIO46/45/42/41`, TE: `GPIO18`, BL(PWM): `GPIO5` |
| **SPD2010** (触摸) | I2C + INT | 地址 `0x53`, INT: `GPIO4`, RST: TCA9554 P1 |
| **SD 卡** | SDMMC (1-bit) | CLK: `GPIO14`, CMD: `GPIO17`, D0: `GPIO16`, CD: TCA9554 P3 |
| **数字麦克风** (DMIC) | I2S0 RX | WS: `GPIO2`, SCK: `GPIO15`, SD: `GPIO39`（16 kHz，右声道） |
| **PCM5101A** (DAC) | I2S1 TX | LRCK/WS: `GPIO38`, DIN: `GPIO47`, BCK: `GPIO48`（默认 44.1 kHz） |
| **电池与电源键** | GPIO / ADC | `KEY_BAT`: `GPIO6`（低有效），`BAT_CONTROL`: `GPIO7`，`BAT_ADC`: `GPIO8`（分压比 `3.0`） |
| **控制台 / USB** | 原生 USB PHY | USB-Serial-JTAG（App 模式） / TinyUSB MSC（U 盘模式） |

---

## 编译与烧录

### 环境要求
- ESP-IDF（支持 `esp32s3`、`driver/i2c_master.h`、`espressif/tinyusb`）
- 硬件配置：16 MB Flash、8 MB Octal PSRAM

### 构建命令

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p COM15 flash monitor   # 请将 COM15 替换为实际串口号
```

### 分区表（`partitions.csv`）

| 名称 | 类型 | 子类型 | 偏移 | 大小 |
| :--- | :--- | :--- | :--- | :--- |
| `nvs` | data | nvs | `0x9000` | 24 KB (`0x6000`) |
| `factory` | app | factory | `0x10000` | 3 MB |
| `flash_test` | data | fat | 自动 | 528 KB |
| `model` | data | spiffs | 自动 | 5900 KB |

---

## 图库与音频支持说明

- 扫描路径：仅扫描 `/sdcard` **根目录**（不递归子目录），跳过以 `.` 开头的隐藏文件。
- 列表上限：音频与图片列表各自最多显示 **16** 个文件，单条路径最长 **220** 字节。
- **音频格式**（大小写不敏感）：`.mp3`、`.wav`
- **图片格式**（**须为小写扩展名**）：
  - `.jpg` / `.sjpg`（`CONFIG_LV_USE_SJPG=y`，`.sjpg` 需含 `_SJPG__` 头）
  - `.png`（`CONFIG_LV_USE_PNG=y`，整图解码为 RGBA 占用内存较大，建议控制分辨率）
  - `.bmp`（`CONFIG_LV_USE_BMP=y`，当前为 RGB565 16 位色深，要求 **16 bpp**）
  - 不支持 `.gif`、`.jpeg`、`.webp` 及大写扩展名。
- **图片尺寸**：屏幕分辨率 `412 × 412`，预览最长边超过 `392` px 时会自动等比缩小到 `392` px；硬性像素上限受 8 MB PSRAM 可用空间限制。

---

## IMU 自动屏幕旋转

`qmi8658_task` 每 `20 ms` 采集加速度，按重力方向切换屏幕朝向（阈值 `0.65 g`，正交轴 `< 0.45 g`，稳定保持 `400 ms` 才切换；平放或斜角过渡时保持当前方向）：

- 默认启用 LVGL `sw_rotate = 1`，显示与触摸坐标同步旋转。
- 映射关系位于 [main/app/cmd_imu.c](main/app/cmd_imu.c) 的 `detect_screen_rotation()`：
  - `ax >= 0.65` → `0°`（竖放）
  - `ay >= 0.65` → `270°`（左竖放）
  - `ax <= -0.65` → `180°`（倒置）
  - `ay <= -0.65` → `90°`（右倒置）

---

## BLE 手机设置 RTC 时间

开机后设备默认启动 BLE 广播（设备名 `ESP32-S3-CLI`，也可用串口命令 `ble off` / `ble on` 控制），并暴露标准 **Current Time Service**：

- **Service UUID**：`0x1805`（Current Time Service）
- **Characteristic UUID**：`0x2A2B`（Current Time，属性：`Read | Write | Write Without Response`）
- **读取（Read）**：返回标准 10 字节 Bluetooth CTS 时间（nRF Connect / LightBlue 可自动解析显示）。
- **写入（Write）**：同时支持两种格式，写入后立即更新板载 PCF85063，屏幕时钟在 1 秒内刷新：
  1. **UTF-8 文本格式**（在 nRF Connect / LightBlue 中选 `UTF-8` 直接输入最方便）：
     - `2026-12-28 17:30:00`（也支持 `2026-12-28T17:30:00`、`2026/12/28 17:30:00`、`20261228173000`，星期会自动推算，也可在末尾追加 `0`~`6` 手动指定）
  2. **标准 Bluetooth CTS 二进制格式**（7~10 字节）：
     - `[Year_L, Year_H, Month, Day, Hour, Minute, Second, (DayOfWeek 1=Mon..7=Sun), (Fractions256), (AdjustReason)]`
     - 例如 `2026-12-28 17:30:00`（周一）：`EA 07 0C 1C 11 1E 00 01 00 00`

---

## BLE WiFi 配网（输入 SSID / 密码）

设备 BLE 服务里新增一个 **WiFi Provisioning Service**（128-bit 自定义 UUID），用 nRF Connect / LightBlue 等通用 BLE 工具即可配网：

- **Service UUID**：`7f8a0000-6b2c-4d3e-9f10-2a4b6c8d0e11`

| 特征 | UUID | 属性 | 说明 |
| :--- | :--- | :--- | :--- |
| SSID | `7f8a0001-6b2c-4d3e-9f10-2a4b6c8d0e11` | Read / Write | UTF-8 文本，1~32 字节；读取时若尚未写入则返回 NVS 中已保存的 SSID |
| Password | `7f8a0002-6b2c-4d3e-9f10-2a4b6c8d0e11` | Write | UTF-8 文本，0~64 字节（开放网络留空）；**只写不可读**，日志不打印密码内容 |
| Control | `7f8a0003-6b2c-4d3e-9f10-2a4b6c8d0e11` | Read / Write | 读=命令帮助；写=`connect`（或 `1`）\| `disconnect`（或 `0`）\| `clear` \| `status` |
| Status | `7f8a0004-6b2c-4d3e-9f10-2a4b6c8d0e11` | Read / Notify | UTF-8 状态文本，订阅通知后状态变化会自动推送 |

**操作步骤**：

1. 手机连上 BLE 设备 `ESP32-S3-CLI`，找到 Service `7f8a0000-...`。
2. 在 **SSID** 特征写入 WiFi 名称（选 UTF-8 文本格式）。
3. 在 **Password** 特征写入 WiFi 密码（选 UTF-8 文本格式）。
   - SSID 和密码**都写完后会自动开始连接**（先写哪个都行），并保存到 NVS，下次开机自动连接。
   - 开放网络：写 SSID 后向 **Control** 写 `connect`。
4. 读 **Status**（或先点 Notify 订阅）查看进度/结果（状态文本实时来自 WiFi 状态机）：
   - `connected ssid=<名称> ip=<IP>`：连接成功（同时触发 SNTP 对时与天气刷新）
   - `connecting ssid=<名称>`：正在连接
   - `backoff ssid=<名称> attempt=N next=<秒>s reason=<码> (<说明>)`：本次失败，正在按指数退避等待第 N 次重试（仍在后台自动重试）
   - `auth_failed ssid=<名称> reason=<码> (<说明>)`：明确的认证失败累计 3 次，自动重连已暂停，需更换密码/加密方式后重新写入凭据
   - `disconnected` / `credentials cleared` / `error: SSID not set` 等
5. 其他 Control 命令：`disconnect` 断开当前连接并关闭自动重连；`clear` 清除 NVS 里保存的凭据并停止重连；`status` 触发一次状态通知。

> 说明：密码最长 64 字节，若手机默认 MTU 较小（如 23），客户端需使用长写（Long Write / Prepare Write，nRF Connect 会自动处理）或先协商更大 MTU。

---

## WiFi 自动重连策略

由常驻任务 `wifi_task` 中的 `wifi_reconnect_loop()` 驱动（状态机：`CONNECTING` / `CONNECTED` / `BACKOFF` / `AUTH_FAILED` / `OFF` / `IDLE`）：

- **信号类 / 普通断线**（找不到 AP、信标超时、关联失败、握手超时、被踢/漫游等）：按指数退避无限重试，间隔 `1 → 2 → 4 → 8 → 16 → 32 → 64 → 128 → 256 → 512 → 600 → 600 ...` 秒（封顶 **10 分钟**）。
- **明确的认证失败**（`WIFI_REASON_AUTH_FAIL=202`、`802_1X_AUTH_FAILED=23`、`CIPHER_SUITE_REJECTED=24`、`NO_AP_FOUND_W_COMPATIBLE_SECURITY=210`、`BAD_CIPHER_OR_AKM=29`、`AKMP_INVALID=20`）：同样按退避重试，但累计 **3 次**后进入 `AUTH_FAILED` 暂停自动重连，避免反复认证被 AP 拉黑；更换凭据（`wifi sta` / BLE 配网）或手动 `wifi sta` 立即重新开始。
- **稳定判定**：拿到 IP 后连续稳定 **10 秒**才清零退避次数与认证失败计数，避免“连上即掉线”导致快速重连循环。
- **主动断开**：`wifi off` / BLE Control `disconnect` 进入 `OFF` 并取消自动重连，直到下次 `wifi sta` / BLE `connect`；不会删除 NVS 中保存的凭据。
- **连接超时保护**：单次 `esp_wifi_connect()` 超过 20 秒无任何结果时强制断开并按一次失败进入退避。
- **原因可观测**：`wifi status` 输出当前状态、SSID、IP、退避重试次数/剩余时间、最近一次断开原因码及文字说明；BLE Status 特征同步显示 `backoff` / `auth_failed` 及原因。

---

## CLI 命令一览

连接串口后（提示符 `cli> `），可使用以下命令（`help` 可查看全部帮助）：

| 命令 | 用法说明 |
| :--- | :--- |
| `version` | 打印芯片与 ESP-IDF 版本信息 |
| `free` / `heap` | 查看内部空闲堆内存 / 总体堆信息 |
| `tasklist` | 查看所有运行中的 FreeRTOS 任务及栈使用情况 |
| `restart` | 软件复位芯片 |
| `gpio` | 读/写指定 GPIO 引脚 |
| `i2c` | `scan` \| `read <addr> <reg> <len>` \| `write <addr> <reg> <val>` |
| `exio` | TCA9554：`init` \| `mode` \| `set` \| `get` \| `read` \| `write` \| `dump` |
| `bat` | `bat vget` 读取电池电压 |
| `rtc` | `get` \| `set <YYYY-MM-DD> <HH:MM:SS> [wd]` \| `alarm <HH:MM:SS>` \| `clear` |
| `imu` | `on` \| `off` \| `activity` \| `inton` \| `intoff` \| `reset` \| `whoami` \| `accel` \| `gyro` \| `temp` \| `tapstat` \| `stream` |
| `lcd` | `init` \| `fill <c>` \| `pattern` \| `te` \| `bl <0-100>` \| `touch` \| `touchloop [sec]` |
| `ui` | `init` \| `boot` \| `demo` |
| `sd` | `init` \| `deinit` \| `info` \| `ls` \| `cat` \| `write` \| `rm` |
| `mic` | `init` \| `deinit` \| `read` \| `level` \| `rec <path> [sec]` \| `loop [sec]` |
| `spk` | `init` \| `deinit` \| `vol <0-100>` \| `tone <hz> [ms]` \| `play <path>` \| `stop` \| `status` |
| `wifi` | `sta <ssid> <pwd>` \| `scan` \| `status` \| `off` \| `clear` |
| `ble` | `on` \| `off` \| `status` \| `addr` \| `hr <bpm>` \| `set <value>` \| `get` |
| `weather` | `loc <name> [n]` \| `now` \| `status` \| `off` |

---

## 注意事项

- **USB 模式互斥**：开发板只有一个 USB 口，内部 USB PHY 在 `USB-Serial-JTAG` 控制台和 `TinyUSB MSC`（U 盘）之间二选一；切换到 U 盘模式后串口控制台会暂时断开，切回 App 模式后会重新枚举。