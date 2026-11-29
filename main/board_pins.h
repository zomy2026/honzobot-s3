/**
 * @file  board_pins.h
 * @brief 主机（D56 新板，ESP32-S3RH2/R2 裸片）引脚单一真源
 *        —— 全部数值来自实读网表 Netlist_寻迹小车主机_2026-11-17.enet（190 件/146 网，11-17 终局审核通过）
 *
 * 数据来源（唯一权威）：
 *   03_硬件设计/原理图/Netlist_寻迹小车主机_2026-11-17.enet
 *   03_硬件设计/D56_更改清单_v5.0_删U2版_2026-11-15.md  §五 U1 引脚总表 + §十二 11-17 终局审核
 *
 * ★ 铁律：本文件是固件里唯一定义引脚号的地方。
 *   任何 .c 都不得出现裸 GPIO 数字；改板只改这一个文件 + 对应表。
 * ★ 铁律：封装脚号 ≠ GPIO 号（如 U1.50 = GPIO44，U1.52 = GPIO46）。
 *   本表统一只写 GPIO 号；封装脚号见注释备查。
 *
 * ── D56 相对旧板（D51/11-11 网表）的 14 处变化（2026-11-17 定案）──
 *   SIG3~6 顺移（4/5/6/7 → 5/6/7/13）；5VEN 删（5V 常开）；CHG_STAT 删（改 CDET+BADC 判充电）；
 *   BADC 8→4；CDET 18→8；KEY2 21→46；AMPEN 44→45；新增 MCLK=43 / RST=44 / LCS=33 / LSDO=18；
 *   GPIO3 由"备用下拉"改为 IXRST（R39 10k 上拉）。
 */

#ifndef BOARD_PINS_H_INCLUDED
#define BOARD_PINS_H_INCLUDED

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ───────────── 1. 已用 GPIO（45 个，全满） ───────────── */

/* strapping（0/3/45/46）—— 上电电平决定启动模式，硬件已按安全侧处理 */
#define PIN_BOOT_STRAP      0    /* U1.5  BOOT；R35 10k↑3V3，无实体按键，上电恒=1 → SPI boot */
#define PIN_IXRST_STRAP     3    /* U1.8  IXRST；R39 10k↑3V3 → GPIO3=1 → JTAG 源=USB。
                                  * ★ 严禁配置为输出低：GPIO3=0 会把 JTAG 源切到 GPIO39~42，
                                  *   而 39~42 已被 SCL/SDA/屏 SCK/屏 MOSI 占用 → I²C 与屏全乱。
                                  *   固件仅作输入，不初始化、不驱动。 */
#define PIN_AMP_EN          45   /* U1.51 AMPEN；NS4150B CTRL，R80 1k↓ 默认关。
                                  * ★ strapping 脚（VDD_SPI 电压选择）：上电禁止为高，
                                  *   否则 flash 供电变 1.8V 整板不启动。只能在初始化后期拉高。 */
#define PIN_KEY_2           46   /* U1.52 KEY2；SW1 低有效，R18 10k↑3V3。
                                  * ★ strapping 脚（启动模式+ROM log）：上电被 R18 拉高安全
                                  *   （GPIO0=1 时启动模式不看 GPIO46）。输入态使用，勿驱动输出。 */

/* 十口通用口 J1~J10 的 Pin2 = SIGn（直连 MCU，经 220R / 10k↑ / BAT54S） */
#define PIN_SIG_1           1    /* U1.6  J1  ADC1_CH0 */
#define PIN_SIG_2           2    /* U1.7  J2  ADC1_CH1 */
#define PIN_SIG_3           5    /* U1.10 J3  ADC1_CH4（D56 由 GPIO4 顺移） */
#define PIN_SIG_4           6    /* U1.11 J4  ADC1_CH5（D56 顺移） */
#define PIN_SIG_5           7    /* U1.12 J5  ADC1_CH6（D56 顺移） */
#define PIN_SIG_6           13   /* U1.18 J6  ADC2_CH2（D56 顺移；WiFi 下不可模拟采集） */
#define PIN_SIG_7           9    /* U1.14 J7  ADC1_CH8 */
#define PIN_SIG_8           10   /* U1.15 J8  ADC1_CH9 */
#define PIN_SIG_9           11   /* U1.16 J9  ADC2_CH0（BLE 下可用） */
#define PIN_SIG_10          12   /* U1.17 J10 ADC2_CH1（BLE 下可用） */

/* 电源 / 电池 */
#define PIN_BATT_ADC        4    /* U1.9  BADC；R46 22.1k / R47 10k 分压 BAT_P，ADC1_CH3。
                                  * 8.4V→2.63V；充电判定与电量估算都用它（D56 由 GPIO8 迁来） */
#define PIN_PWR_HOLD        35   /* U1.40 PWR_HOLD；Q2 AO3400A 栅极，高=保持开机；R97 100k↓ */
#define PIN_CHG_DET         8    /* U1.13 CDET；R48/R49 10k/10k 分压 VBUS ≈2.5V，ADC1_CH7。
                                  * 数字读：>1.5V 判充电器插入（D56 由 GPIO18 迁来，进入 ADC1） */
#define PIN_KEY_PWR         36   /* U1.41 MCU_KEY；开关机键读回（经 BAV70 D1 A2→K3 读 KEY3）。
                                  * SW2 按下 = 低电平；低电关机检测用 */

/* 人机 */
#define PIN_KEY_1           17   /* U1.23 KEY1；SW3 低有效，R37 10k↑ */
#define PIN_LCD_BL          14   /* U1.19 背光 Q20 栅极（LBL），R85 1k↓，高=亮 */
#define PIN_WS2812          34   /* U1.39 WSDIN，R98 100R；5VB 供电，VIH 卡边界（首件必测） */

/* 屏（ST7789P3，ZHJ280V-18C-A12）—— 厂家 RGB666 18 条 init，详见 ui.c */
#define PIN_LCD_SCLK        41   /* U1.47 LSCK，SPI 时钟 */
#define PIN_LCD_MOSI        42   /* U1.48 LMOSI，SPI 数据出 */
#define PIN_LCD_DC          37   /* U1.42 LDC，命令/数据切换 */
#define PIN_LCD_CS          33   /* U1.38 LCS，R17 10k↑3V3（D56 新增：旧板 CS 硬件接地不可控） */
#define PIN_LCD_MISO        18   /* U1.24 LSDO，屏 SDO 回读（D56 新增；当前固件不读，留输入） */
#define PIN_LCD_RST         44   /* U1.50 RST；屏+触摸共用复位（D56 新增：旧板为 R38+C76 纯 RC，
                                  * USB/烧录复位后屏必黑只能拔电池）。低有效，≥12ms。 */

/* 触摸（GT911，J15B）—— 复位与屏共用 PIN_LCD_RST；INT 进 MCU 可做中断（D56 新增） */
#define PIN_TP_INT          21   /* U1.27 TINT；R86 10k↑3V3。复位序列中需输出低 55ms（T5），
                                  * 之后转输入；运行期可选中断（GT911 触点就绪时输出脉冲/低电平） */
#define PIN_I2C_SCL         39   /* U1.44 主总线 SCL，R43 4.7k↑（注意：GPIO39=JTAG MTCK，
                                  * GPIO3=1 时 JTAG 源已切 USB，此脚释放作 IO） */
#define PIN_I2C_SDA         40   /* U1.45 主总线 SDA，R42 4.7k↑（GPIO40=JTAG MTDO，同上） */

/* 音频（ES8311 + NS4150B）—— MCLK 由 GPIO43 输出，ES8311 REG01 bit7=0 走外部主时钟 */
#define PIN_I2S_MCLK        43   /* U1.49 MCLK → ES8311 U12.2（D56 新增：旧板 U12.2 悬空，
                                  * 只能从 BCLK 取时钟；GPIO43=原 U0TXD，log 必须走 USB CDC） */
#define PIN_I2S_ASDO        15   /* U1.21 IASDO，ES8311 ADC 数据（麦克风） */
#define PIN_I2S_DSDI        16   /* U1.22 IDSDI，ES8311 DAC 数据（播放） */
#define PIN_I2S_LRCK        47   /* U1.37 ILRCK */
#define PIN_I2S_BCLK        48   /* U1.36 ISCLK */
/* 功放使能见 strapping 段 PIN_AMP_EN */

/* 舵机（非统一口，J11/J12 XH2.54-3P，5VB 供电） */
#define PIN_SERVO           38   /* U1.43 SRVIO，R50 1k 串阻 */

/* USB（原生 USB-Serial-JTAG，烧录/日志/CDC 全靠它；UART0 已被 MCLK/RST 占用） */
#define PIN_USB_DM          19   /* U1.25 UDM */
#define PIN_USB_DP          20   /* U1.26 UDP */

/* ───────────── 2. 禁止使用的脚（写错就是踩坑） ───────────── */
/* GPIO26(U1.28) : 封装内 PSRAM 片选 SPICS1（R2/RH2 的 2MB PSRAM），板上悬空禁接，
 *                  接任何外设都会在 PSRAM 访问时被拉地 → 总线崩坏（11-16 审出，KEY2 曾踩）
 * GPIO27~32     : 封装内 flash 总线 SPIHD/SPIWP/SPCS0/SPCLK/SPIQ/SPID（U1.30~35）
 * GPIO3         : IXRST strapping，禁输出低（JTAG 源切换，见上）
 * GPIO45        : AMPEN strapping，上电禁高（VDD_SPI 电压选择）
 * GPIO19/20     : USB D-/D+，不能当 IO
 * GPIO43/44     : 已占 MCLK/RST，UART0 不复存在 → log 走 USB CDC（sdkconfig 已配）
 * ADC2（GPIO11/12/13 = SIG9/SIG10/SIG6）：WiFi 工作期间不可模拟采集，数字读不受影响
 */

/* ───────────── 3. 十口 → mux 通道 → SIG（U4 0x70：CH0~5=J1~6；U16 0x71：CH0~3=J7~10） ───────────── */

#define PORT_COUNT          10
#define MUX_U4_ADDR         0x70
#define MUX_U16_ADDR        0x71

typedef struct {
    uint8_t  port;       /* 1~10，对应 J1~J10 */
    uint8_t  sig_gpio;   /* Pin2 直连的 MCU 脚 */
    uint8_t  mux_addr;   /* 0x70 / 0x71 */
    uint8_t  mux_ch;     /* 0~7 */
} board_port_map_t;

extern const board_port_map_t g_board_ports[PORT_COUNT];

/* ───────────── 4. 板级 I²C 地址 ───────────── */
#define I2C_ADDR_GRAY       0x5D   /* 灰度传感器（幻尔兼容段 0x05~0x25） */
#define I2C_ADDR_MOTOR_BASE 0x60   /* 电机/码盘模块（D48 编码） */
#define I2C_ADDR_CAM        0x3C   /* 摄像头模块 */
#define I2C_ADDR_ES8311     0x18   /* 音频编解码，主总线 */
#define I2C_ADDR_GT911      0x14   /* 触摸，主总线；复位时序 INT 输出低 → 地址锁存 0x14 */
#define I2C_ADDR_MUX_U4     0x70   /* TCA9548A #1（A2A1A0=000） */
#define I2C_ADDR_MUX_U16    0x71   /* TCA9548A #2（A2=1） */

/* ───────────── 5. 编译期自检（引脚重复/越界） ───────────── */
#if (PIN_SIG_1 == PIN_SIG_2) || (PIN_SIG_1 == PIN_SIG_3) || (PIN_SIG_1 == PIN_SIG_4)
#error "SIG 引脚定义重复"
#endif

/* ★★ 致命配置防护：
 *   本板 GPIO33~37 = LCS(33) / WS2812(34) / PWR_HOLD(35) / MCU_KEY(36) / LDC(37)。
 *   一旦 sdkconfig 打开 Octal PSRAM，这 5 个脚会被 SPI 总线吃掉 → 屏 CS/WS2812/开关机/按键/屏 DC 全废。
 *   本板 PSRAM 为封装内 2MB Quad，必须 QUAD。这里直接编译报错拦住。 */
#if defined(CONFIG_SPIRAM_MODE_OCT) && CONFIG_SPIRAM_MODE_OCT
#error "禁止 Octal PSRAM：会占用 GPIO33~37（LCS=33 / WS2812=34 / PWR_HOLD=35 / MCU_KEY=36 / LDC=37），本板必须用 QUAD"
#endif

#ifdef __cplusplus
}
#endif

#endif /* BOARD_PINS_H_INCLUDED */
