/**
 * @file  drv_touch.c
 * @brief GT911 电容触摸驱动（轮询式，主 I²C 0x14）
 *
 * 为什么是轮询：板上 TINT 只接 10k 上拉做地址选择，没有进 MCU（网表 J15B.3），
 * 拿不到中断就只能定时读状态寄存器。25ms 一轮 = 40Hz，人手点击足够。
 *
 * 已验证/待验证边界：
 *   ✓ 寄存器地址 16 位、状态位含义、坐标 8 字节/点 —— 按 GT911 数据手册
 *   △ X/Y 满量程取配置表 0x8048~0x804B（出厂按 240×320 配），init 时打印出来核对
 *   △ 是否需要交换 XY / 翻转，取决于屏的装配方向，实测后按 TOUCH_SWAP_XY 等开关调
 */

#include "drv_touch.h"

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "driver/gpio.h"
#include "esp_rom_sys.h"
#include "esp_log.h"
#include "esp_timer.h"

#include "bsp_i2c.h"
#include "board_pins.h"

static const char *TAG = "touch";

/* ── 复位/中断脚定义（D56 硬件定案，2026-11-17 网表）──
 * D56 起两脚都进了 MCU：
 *   TP_RST_GPIO = PIN_LCD_RST(GPIO44) —— **屏+触摸共用复位**（春哥定案：屏与触共用）。
 *     本驱动的复位序列是主约束（GT911 T5 期 INT 必须拉低），执行时屏一并被复位；
 *     调用顺序上 drv_touch_start() 先于屏初始化（main.c ⑤b → ⑦），两者互不冲突。
 *   TP_INT_GPIO = PIN_TP_INT(GPIO21)  —— R86 10k↑3V3，复位期输出低（地址 0x14 + T5），
 *     之后交回输入。运行期仍用 25ms 轮询（40Hz 足够，中断模式留待实测后开启）。
 * 旧板两脚均未接 MCU（网表无 U1 引脚），定义为 -1 时跳过硬件复位（AFE 起不来，
 * 旧板触摸永远只有 ROM 态 —— 这就是 11-13 定案的根因）。
 * 🔴 历史教训：这两个宏曾未定义，#if 中未定义标识符按 0 展开会命中 GPIO0（BOOT
 *    strap 脚）。必须显式给出定义，禁止依赖"未定义=0"的隐式行为。 */
#define TP_RST_GPIO      PIN_LCD_RST
#define TP_INT_GPIO      PIN_TP_INT

/* 运行时 I²C 地址：默认 0x14；若复位时 INT 被拉低，芯片会锁到 0x5D，探到就切过去 */
static uint8_t s_addr = I2C_ADDR_GT911;

/* ── GT911 寄存器 ── */
#define GT_REG_PRODUCT_ID   0x8140   /* '9','1','1',0 */
#define GT_REG_STATUS       0x814E   /* bit7 数据就绪，bit3~0 点数 */
#define GT_REG_POINT1       0x8150
#define GT_REG_CONFIG       0x8047   /* 配置表起始（186 字节），首字节=配置版本 */
#define GT_REG_CFG_VER      0x8047   /* ★配置版本就在这里（首字节） */
#define GT_REG_CFG_CHKSUM   0x80FF   /* 配置校验和（🔴 曾错写成 0x8100=Fresh，复验白验） */
#define GT_REG_CFG_FRESH    0x8100   /* Config_Fresh：写 1 固化到芯片 flash，完成自动清 0 */

#define UI_W_TOUCH          240    /* 屏逻辑宽（与 ui.c 的 UI_W 一致） */
#define UI_H_TOUCH          320

#define GT_POINT_BYTES      8
#define GT_MAX_POINTS       5

/* GT911 检测矩阵：26 驱动 × 14 感应 = 364 个节点，差值从 0x8150 起每节点 2 字节 */
#define GT_DRV_CH           26
#define GT_SEN_CH           14
#define GT_RAW_NODES        (GT_DRV_CH * GT_SEN_CH)

/* ── 坐标变换开关（实测方向不对时改这里，不改逻辑）── */
#define TOUCH_SWAP_XY       0    /* 1 = 交换 X/Y */
#define TOUCH_FLIP_X        1    /* 1 = X 镜像（2026-11-22 屏旋转180°，与显示同步） */
#define TOUCH_FLIP_Y        1    /* 1 = Y 镜像（2026-11-22 屏旋转180°，与显示同步） */
/* GT911 配置目标版本（写进 0x8047 首字节）。读回==此值 ⇒ 跳过下发。
 * 2026-11-21：从「每次 +1」改为固定值，杜绝每次上电都固化 flash 的死循环。 */
#define GT_CFG_TARGET_VER   0x60

#define TOUCH_PERIOD_MS     25
#define TAP_MOVE_MAX        12   /* 轻点允许的最大位移（px） */
#define TAP_TIME_MAX_MS     800
#define LONG_TIME_MS        800

static bool     s_inited;
static uint16_t s_x_max = 240;   /* 配置表读出的满量程，用于换算 */
static uint16_t s_y_max = 320;

static QueueHandle_t s_q;

/* 最近一次原始读数（调试） */
static volatile uint16_t s_last_x, s_last_y;
static volatile uint8_t  s_last_n;

/* 事件判定状态机 */
static bool     s_down;
static uint16_t s_down_x, s_down_y;
static int64_t  s_down_ms;
static bool     s_long_sent;

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

/* ── 底层读（必须持总线锁：port_manager 扫描 / 巡线 / 音频都在抢同一条 I²C）── */
static esp_err_t gt_read(uint16_t reg, uint8_t *buf, size_t len)
{
    bsp_i2c_lock();
    const esp_err_t e = bsp_i2c_main_read16(s_addr, reg, buf, len);
    bsp_i2c_unlock();
    return e;
}

static esp_err_t gt_write_status(uint8_t v)
{
    bsp_i2c_lock();
    const esp_err_t e = bsp_i2c_main_write16(s_addr, GT_REG_STATUS, &v, 1);
    bsp_i2c_unlock();
    return e;
}

/* ── ★ 原始差值探测（唯一能区分「AFE 没采集」与「采到了但没上报」的手段）──
 * GT911 Programming Guide：向 0x8040 写 1 → 芯片进入 Diff 数据模式，
 * 差值从 0x8150 起连续排列，节点数 = (DrvA + DrvB) × Sensor，
 * 本屏 14 驱动 × 26 感应位宽 → 按满配 26×14 = 364 节点、每节点 2 字节 = 728B。
 * 读完向 0x8040 写 0 → 回 Normal 坐标模式。
 *
 * 判据（这是决定性的）：
 *   · 手指按住时 max 明显抬高（几十~几百）⇒ AFE 在采集、ITO 通，
 *     问题在「检测/上报」环节，是软件可继续查的。
 *   · 静置与按住读数完全一样（全 0 或全同值）⇒ AFE 根本没在做 ADC 转换。
 */
static void gt_probe_diff(const char *when)
{
    static uint8_t buf[728];
    const uint8_t one = 1, zero = 0;

    bsp_i2c_lock();
    bsp_i2c_main_write16(s_addr, 0x8040, &one, 1);
    bsp_i2c_unlock();
    vTaskDelay(pdMS_TO_TICKS(100));          /* 等至少一帧差值数据 */

    const esp_err_t e = gt_read(0x8150, buf, sizeof(buf));

    bsp_i2c_lock();
    bsp_i2c_main_write16(s_addr, 0x8040, &zero, 1);
    bsp_i2c_unlock();

    if (e != ESP_OK) {
        ESP_LOGW(TAG, "@@TPDIFF[%s] 读失败 err=%d", when, (int)e);
        return;
    }

    int mn = 0x7FFF, mx = -0x8000, nz = 0;
    int32_t sum = 0;
    for (int i = 0; i < 364; i++) {
        const int16_t v = (int16_t)(buf[2 * i] | (buf[2 * i + 1] << 8));
        if (v < mn) { mn = v; }
        if (v > mx) { mx = v; }
        if (v != 0) { nz++; }
        sum += v;
    }
    ESP_LOGW(TAG, "@@TPDIFF[%s] 节点364 非零%d min=%d max=%d avg=%d",
             when, nz, mn, mx, (int)(sum / 364));
}

/* ── 运行时配置表缓冲 ──
 * 原表是 const，版本号固定 0x42。GT911 手册明确：新写配置的版本号
 * 「必须比当前大，或相等但其他参数有变化，否则不会生效」。
 * 每一版固件都写同一个 0x42 ⇒ 芯片认为没变化 ⇒ 配置根本没重载。
 * ⇒ 每次开机把版本号改成「当前值 +1」，checksum 现算，保证一定生效。 */
static uint8_t s_cfg[GT911_CFG_LEN];

static void gt_cfg_build(uint8_t new_ver)
{
    memcpy(s_cfg, gt911_cfg, GT911_CFG_LEN);
    s_cfg[0] = new_ver;

    /* 🔴 2026-11-13 18:05 恢复原厂表全部参数：17:20 那次「阈值 20/10 + 低功耗 0」
     *    的灵敏度实验已实测无效，参数留着只会让表偏离原厂值，全部撤回。 */

    /* 0x80FF = (0x8047~0x80FE 共 184 字节求和) 的补码 */
    uint8_t sum = 0;
    for (int i = 0; i < 184; i++) {
        sum = (uint8_t)(sum + s_cfg[i]);
    }
    s_cfg[184] = (uint8_t)(0u - sum);
    /* Config_Fresh（0x8100）：1 = 让芯片把这份配置存进自己的 flash，0 = 只写 RAM。
     * 🔴 2026-11-13 17:50 改回 1，并改成「固定版本号，只写一次」：
     *    GT911 的数字核在**上电/复位那一刻**读取配置并初始化模拟前端（AFE）。
     *    之前我们「先写 0x8040=2 复位、再写配置」，芯片是拿旧配置（出厂是空表）启动的，
     *    等我们把配置写进 RAM 时 AFE 早已初始化完毕 ⇒ 配置对、AFE 不工作。
     *    正确做法：配置存进芯片 flash（Fresh=1）→ 复位一次 → 芯片用这份配置重新启动。 */
    s_cfg[185] = 0x01;
}

/* ── 状态快照：把 GT911 的"是否真的初始化过"打出来 ──
 * 判据说明（GT911 手册 §5 寄存器表）：
 *   0x8140 产品ID  ← 出厂 ROM，任何状态都读得到，**不能证明芯片工作**
 *   0x8144 固件版本 ← 同上
 *   0x8146/48 X/Y 分辨率 ← **运行时寄存器**，芯片真正初始化后才有值（0 或 240/320/480）
 *   0x814E 状态    ← bit7 有新数据 / bit3~0 点数
 *   0x8040 命令    ← 0=正常，5=休眠，2=软复位中
 * 只有 0x8146/0x8148 从 0 变成非 0，才能证明「复位真的把 AFE 拉起来了」。 */
static void gt_dump(const char *when)
{
    uint8_t id[4] = { 0 }, fw[2] = { 0 }, res[4] = { 0 };
    uint8_t st = 0, cmd = 0, ver = 0;
    gt_read(0x8140, id, sizeof(id));
    gt_read(0x8144, fw, sizeof(fw));
    gt_read(0x8146, res, sizeof(res));
    gt_read(0x814E, &st, 1);
    gt_read(0x8040, &cmd, 1);
    gt_read(0x8047, &ver, 1);
    /* 0x804D Module_Switch1 = AFE 通道/上报使能，写错就整块屏不扫。
     * 0x8048~0x804B = X/Y 输出满量程。这两个必须回读确认，不能只看下发成功。 */
    uint8_t sw1 = 0, mm[4] = { 0 };
    gt_read(0x804D, &sw1, 1);
    gt_read(0x8048, mm, sizeof(mm));
    /* 0x814A Vendor_id：由模组上 sensor_opt1/opt2 接法决定（0~5），能反查模组身份 */
    uint8_t vid = 0;
    gt_read(0x814A, &vid, 1);
    ESP_LOGW(TAG, "@@TP[%s] ID=%c%c%c FW=0x%02X%02X 分辨率=%u,%u 状态=0x%02X 命令=0x%02X 版本=0x%02X SW1=0x%02X 满量程=%u,%u VID=%u",
             when, id[0], id[1], id[2], fw[0], fw[1],
             (unsigned)(res[0] | (res[1] << 8)), (unsigned)(res[2] | (res[3] << 8)),
             st, cmd, ver, sw1,
             (unsigned)(mm[0] | (mm[1] << 8)), (unsigned)(mm[2] | (mm[3] << 8)), vid);
}

/* ── 下发配置表（GT911 手册 §4.4）──
 * 时序：0x8040=2 开始软复位 → 写 0x8047 起 186B → 0x8040=0 结束 → 等芯片重载
 *
 * 🔴 2026-11-13 16:30 改成「每次开机必下发」：
 *   本板 TPRST = R57 10k↑ + C32 2.2µF，上升时间 ≈ 50ms —— 远超 GT911 要求的
 *   陡峭上升沿，芯片上电复位其实没有干净执行过（同屏那边 ST7789 的病）。
 *   所以不能指望芯片内部状态，只能靠这条 I²C 软复位命令强制它重启一次 AFE。
 *   I²C 与屏的 SPI 相互独立，软复位命令一定能被正确执行。 */
static esp_err_t gt_load_config(uint8_t new_ver)
{
    const uint8_t two = 2, zero = 0;

    gt_cfg_build(new_ver);

    bsp_i2c_lock();
    esp_err_t e = bsp_i2c_main_write16(s_addr, 0x8040, &two, 1);
    bsp_i2c_unlock();
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "@@TP 配置下发失败：软复位命令写不进 err=%d", (int)e);
        return e;
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    bsp_i2c_lock();
    e = bsp_i2c_main_write16_long(s_addr, 0x8047, s_cfg, GT911_CFG_LEN);
    bsp_i2c_unlock();
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "@@TP 配置下发失败：写 %dB 出错 err=%d", GT911_CFG_LEN, (int)e);
        return e;
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    bsp_i2c_lock();
    bsp_i2c_main_write16(s_addr, 0x8040, &zero, 1);
    bsp_i2c_unlock();

    vTaskDelay(pdMS_TO_TICKS(300));   /* 等芯片把配置写进自己的 flash（Fresh=1 需要时间）*/

    /* ★★ 关键补丁（2026-11-13 17:50）：写完配置必须再复位一次，
     *    让芯片「用这份配置重新启动」——AFE 只在启动那一刻按配置初始化。
     *    之前只做 0x8040=0 结束软复位，配置留在 RAM，AFE 早已按旧表初始化完毕。*/
    bsp_i2c_lock();
    bsp_i2c_main_write16(s_addr, 0x8040, &two, 1);
    bsp_i2c_unlock();
    vTaskDelay(pdMS_TO_TICKS(60));
    bsp_i2c_lock();
    bsp_i2c_main_write16(s_addr, 0x8040, &zero, 1);
    bsp_i2c_unlock();

    vTaskDelay(pdMS_TO_TICKS(500));   /* 等芯片重载配置 + AFE 上电校准 */
    ESP_LOGW(TAG, "@@TP 软复位 + 配置表已下发（%dB，版本 0x%02X，校验和 0x%02X，Fresh=%u，阈值=%u/%u，低功耗=%us）",
             GT911_CFG_LEN, s_cfg[0], s_cfg[184], s_cfg[185],
             s_cfg[0x8053 - 0x8047], s_cfg[0x8054 - 0x8047], s_cfg[0x8055 - 0x8047]);
    return ESP_OK;
}

/* ── AFE 唤醒周期（GT911 手册 §7.1 工作模式 / §7.3 睡眠模式 / §7.6 自动校准）──
 *
 * 0x8040 Command 的完整定义（手册 §6.2 a，Write Only）：
 *   0 = 读坐标状态（正常模式）
 *   1 = 读差值/原始值
 *   2 = 软件复位
 *   3 = 基准更新（内部测试用，但真实存在）
 *   4 = 基准校准（内部测试用，但真实存在）
 *   5 = 关屏（进入 sleep）
 *
 * 🔴 关键：软件复位(2) 只重置数字状态机，**AFE 模拟前端与基线校准不会重跑**。
 *    进 sleep(5) 再唤醒(0) 走的是完整的上电初始化流程，手册 §7.6 明确
 *    「初始化校准」在唤醒后自动执行 —— 这是唯一能纯软件把 AFE 重新拉起来的手段。
 *    ↑ 本板上电时 TPRST 是 R57 10k + C32 2.2µF 的 RC 缓升，硬件复位沿不成立，
 *      所以这条软件路径是触摸能不能活的唯一指望。 */
__attribute__((unused)) static esp_err_t gt_wake_cycle(uint16_t settle_ms)
{
    const uint8_t sleep_cmd = 5, normal_cmd = 0;

    bsp_i2c_lock();
    esp_err_t e = bsp_i2c_main_write16(s_addr, 0x8040, &sleep_cmd, 1);
    bsp_i2c_unlock();
    if (e != ESP_OK) {
        return e;
    }
    vTaskDelay(pdMS_TO_TICKS(80));          /* sleep 建立时间 */

    bsp_i2c_lock();
    e = bsp_i2c_main_write16(s_addr, 0x8040, &normal_cmd, 1);
    bsp_i2c_unlock();
    if (e != ESP_OK) {
        return e;
    }
    vTaskDelay(pdMS_TO_TICKS(settle_ms));   /* 手册：唤醒 <200ms，给足余量 */
    return ESP_OK;
}

/* 基准更新(3) / 基准校准(4)：AFE 基线重建，用于「扫描在跑但采不到触摸」 */
__attribute__((unused)) static esp_err_t gt_baseline_cmd(uint8_t cmd, uint16_t settle_ms)
{
    bsp_i2c_lock();
    const esp_err_t e = bsp_i2c_main_write16(s_addr, 0x8040, &cmd, 1);
    bsp_i2c_unlock();
    if (e == ESP_OK) {
        vTaskDelay(pdMS_TO_TICKS(settle_ms));
    }
    return e;
}

/* ── 原始差值探测（GT911 手册 §6.2 a：0x8040=1 进入读差值模式）──
 *
 * 目的：把「触摸到底坏在哪一层」一刀切开。
 *   GT911 是 D26×S14 = 364 个检测节点，每个节点 2 字节差值，从 0x8150 起连续排。
 *   判据：
 *     · 手指按着时，对应区域节点差值明显变大（max 远大于静置基线）⇒ AFE 在扫、ITO 通，
 *       问题只在上报链路（配置/寄存器/清除时序），软件可救。
 *     · 全部节点完全相同（全 0 或全同一个常数）⇒ AFE 根本没在采集
 *       （未启动 / RSTB 复位没执行 / 触摸 FPC 或 ITO 断），软件无解，必须动硬件。
 *   这是唯一能把「软件问题」和「硬件问题」分开的硬证据，比猜寄存器可靠。 */
__attribute__((unused)) static void gt_probe_raw(const char *when)
{
    const uint8_t one = 1, zero = 0;

    bsp_i2c_lock();
    const esp_err_t e0 = bsp_i2c_main_write16(s_addr, 0x8040, &one, 1);
    bsp_i2c_unlock();
    if (e0 != ESP_OK) {
        ESP_LOGW(TAG, "@@TPRAW[%s] 进入差值模式失败 err=%d", when, (int)e0);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(30));

    uint8_t buf[56];
    uint16_t vmin = 0xFFFF, vmax = 0;
    uint32_t vsum = 0;
    int cnt = 0, nonzero = 0;
    const int total = GT_RAW_NODES * 2;          /* 364 × 2 = 728 字节 */

    for (int off = 0; off < total; off += (int)sizeof(buf)) {
        int len = total - off;
        if (len > (int)sizeof(buf)) {
            len = (int)sizeof(buf);
        }
        if (gt_read((uint16_t)(0x8150 + off), buf, (size_t)len) != ESP_OK) {
            break;
        }
        for (int i = 0; i + 1 < len; i += 2) {
            const uint16_t v = (uint16_t)(buf[i] | (buf[i + 1] << 8));
            if (v < vmin) { vmin = v; }
            if (v > vmax) { vmax = v; }
            vsum += v;
            cnt++;
            if (v != 0) { nonzero++; }
        }
    }

    bsp_i2c_lock();
    bsp_i2c_main_write16(s_addr, 0x8040, &zero, 1);   /* 必须回正常模式 */
    bsp_i2c_unlock();

    if (cnt <= 0) {
        ESP_LOGW(TAG, "@@TPRAW[%s] 差值读取失败（I²C 无响应）", when);
        return;
    }
    ESP_LOGW(TAG, "@@TPRAW[%s] 节点%u 非零%u min=%u max=%u avg=%u %s",
             when, (unsigned)cnt, (unsigned)nonzero, vmin, vmax,
             (unsigned)(vsum / (uint32_t)cnt),
             (vmax == vmin) ? "⇒ 全同值：AFE 没在采集（硬件层）" : "⇒ 有离散度：AFE 在扫");
}

/* ── ESD 自检回环（GT911 Programming Guide §3.1：0x8040 的 0xAA 机制）──
 * 官方做法：写 0xAA 到 0x8040 再读回，等于 0xAA 说明 I²C 写通路与芯片寄存器都正常；
 * 不等于 0xAA ⇒ 芯片内部状态机异常（被锁死 / 没正常启动）。
 * 这是软件层唯一能区分「命令真的被执行」和「寄存器只是存了个值」的硬手段 ——
 * 之前写 0x8040=3 读回 0x03，两种可能分不清。 */
__attribute__((unused)) static void gt_esd_check(void)
{
    const uint8_t aa = 0xAA, zero = 0;
    uint8_t rb = 0, esd = 0;

    bsp_i2c_lock();
    const esp_err_t e = bsp_i2c_main_write16(s_addr, 0x8040, &aa, 1);
    bsp_i2c_unlock();
    if (e != ESP_OK) {
        ESP_LOGE(TAG, "@@TPESD 写 0xAA 失败 err=%d", (int)e);
        return;
    }
    vTaskDelay(pdMS_TO_TICKS(10));

    gt_read(0x8040, &rb, 1);
    gt_read(0x8041, &esd, 1);

    bsp_i2c_lock();
    bsp_i2c_main_write16(s_addr, 0x8040, &zero, 1);
    bsp_i2c_unlock();

    ESP_LOGW(TAG, "@@TPESD 写0xAA→读回0x%02X ESD_Check(0x8041)=0x%02X ⇒ %s",
             rb, esd, (rb == 0xAA) ? "写通路正常" : "✗写命令未被接受");
}

/* ── 硬件复位（照智能床垫项目 0.13.0-PV1 实机跑通的时序）──
 *
 *   RST=0，INT=地址电平（高→0x14 / 低→0x5D）
 *   → 12ms  (T1 ≥10ms)
 *   → RST=1 （上升沿锁地址）
 *   → 10ms  (T4 >5ms)
 *   → ★INT=0 → 55ms (T5 ≥50ms)      ← 旧版在这里保持高，就是"写不通"的根因
 *   → INT 交回输入 → 50ms
 *
 * 旧版（mattress_fw/main/touch/touch_gt911.c）在 T5 期间让 INT 保持高电平，
 * 结果：I²C 能通、ID 读到 '911'、但配置区全 0、永远没有触点帧。
 * 旧板 TINT 只有 R86 10k 上拉（等价于"INT 恒高"），现象完全一致 ⇒ 同一根因。
 * ★ D56：TP_RST_GPIO=PIN_LCD_RST 与屏共用，本序列执行时屏同时被硬件复位
 *   （屏侧之后由 bb_init/ui_init 再发 SWRESET+厂家序列，不冲突）。
 *
 * 返回 true = 真正做了硬件复位；false = 硬件未接 RST/INT，跳过（只能靠上电 RC）。
 */
static bool gt911_hw_reset(int int_high_at_release)
{
#if (TP_RST_GPIO >= 0) && (TP_INT_GPIO >= 0)
    const gpio_config_t io = {
        .pin_bit_mask = (1ULL << TP_RST_GPIO) | (1ULL << TP_INT_GPIO),
        .mode         = GPIO_MODE_INPUT_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&io);

    /* ── 时序逐拍对齐 Goodix 官方驱动 gt9xx.c gtp_reset_guitar() (v2.8.5) ── */
    gpio_set_level(TP_INT_GPIO, 0);                             /* 官方：复位期间 INT 先拉低 */
    gpio_set_level(TP_RST_GPIO, 0);
    vTaskDelay(pdMS_TO_TICKS(50));                              /* T2 >10ms（官方取 50ms） */

    gpio_set_level(TP_INT_GPIO, int_high_at_release ? 1 : 0);   /* 摆地址电平 */
    esp_rom_delay_us(1000);                                     /* T3 >100us（官方取 1ms） */

    gpio_set_level(TP_RST_GPIO, 1);                             /* 上升沿锁地址 */
    esp_rom_delay_us(5000);                                     /* T4：5ms~10ms（官方取 5ms） */

    gpio_set_level(TP_INT_GPIO, 0);                             /* ★T5 int-sync：必须拉低 */
    vTaskDelay(pdMS_TO_TICKS(50));                              /* T5 ≥50ms */

    gpio_set_direction(TP_INT_GPIO, GPIO_MODE_INPUT);           /* 交回输入 */
    vTaskDelay(pdMS_TO_TICKS(50));

    ESP_LOGW(TAG, "@@TP 硬件复位完成（RST=GPIO%d INT=GPIO%d，地址电平=%d）",
             TP_RST_GPIO, TP_INT_GPIO, int_high_at_release);
    return true;
#else
    (void)int_high_at_release;
    return false;
#endif
}

/* ── 初始化 ── */
esp_err_t drv_touch_init(void)
{
    if (s_inited) {
        return ESP_OK;
    }

    /* ① 硬件复位：D56 起两脚都进 MCU，T5 拉低序列可完整执行（旧板的根因已由硬件消除） */
    if (!gt911_hw_reset(1)) {
        ESP_LOGW(TAG, "@@TP 本板 TINT/TPRST 未接 MCU（TP_*_GPIO=-1），"
                      "跳过硬件复位：无法执行 T5 拉低 INT，AFE 起不来（智能床垫项目已实证）");
    }

    /* ② 地址确认：0x14 / 0x5D 都探 —— 能分清"地址选错"和"没插/没上电" */
    if (!bsp_i2c_main_probe(s_addr)) {
        if (bsp_i2c_main_probe(0x5D)) {
            s_addr = 0x5D;
            ESP_LOGW(TAG, "@@TP 0x14 无应答、0x5D 有应答 ⇒ 复位时 INT 被拉低，地址锁到 0x5D");
        } else {
            ESP_LOGE(TAG, "@@TP 0x14/0x5D 都无应答 ⇒ 触摸 FPC 未插好 / 未上电 / 芯片坏");
            return ESP_ERR_NOT_FOUND;
        }
    }

    uint8_t id[4] = { 0 };
    if (gt_read(GT_REG_PRODUCT_ID, id, sizeof(id)) == ESP_OK) {
        ESP_LOGW(TAG, "@@TP 产品ID '%c%c%c' (0x%02X%02X%02X)",
                 id[0], id[1], id[2], id[0], id[1], id[2]);
    } else {
        ESP_LOGW(TAG, "@@TP 读产品ID失败");
    }

    /* ★ 关键诊断：复位前的运行时寄存器状态（ID/FW 是 ROM，恒有值；分辨率 0 说明没初始化） */
    gt_dump("复位前");

    /* ── ★★ 2026-11-21 定案：**固定目标版本，读回相同就跳过下发** ──
     *
     * 🔴 v0.20.0 旧逻辑（「版本取现值+1，每次必下发」）在 D56 实测出死循环：
     *   每次上电版本 +1 重新下发（0x45→0x46→0x47…），芯片每次都要往自己
     *   flash 固化配置（Config_Fresh=1），固化期间 AFE 不扫描触摸 ⇒
     *   触点永远不来。且每次开机烧一次芯片 flash，白损寿命。
     * ⇒ 正确做法：目标版本定常量 GT_CFG_TARGET_VER。
     *   读回 == 目标 ⇒ 配置早已固化，直接跳过（AFE 正常扫描）；
     *   读回 != 目标（首次/芯片换料/配置内容更新）⇒ 下发一次并复验。
     *   首块板上电后【拔电池断电 5s 再上电】一次让固化落定，此后永不再写。 */
    {
        uint8_t cfg_head[8] = { 0 };
        gt_read(GT_REG_CFG_VER, cfg_head, sizeof(cfg_head));
        const uint8_t cur_ver = cfg_head[0];

        uint8_t mm[4] = { 0 };
        gt_read(0x8048, mm, sizeof(mm));
        s_x_max = (uint16_t)(mm[0] | (mm[1] << 8));
        s_y_max = (uint16_t)(mm[2] | (mm[3] << 8));
        if (s_x_max == 0) { s_x_max = 240; }
        if (s_y_max == 0) { s_y_max = 320; }

        if (cur_ver == GT_CFG_TARGET_VER && cfg_head[6] == 0x35) {
            ESP_LOGW(TAG, "@@TP 配置版本 0x%02X 已是目标版本（SW1=0x35 ✓）⇒ 跳过下发，"
                          "芯片用固化配置直接扫描", cur_ver);
        } else {
            ESP_LOGW(TAG, "@@TP 配置区现状：版本 0x%02X 满量程 %u×%u SW1=0x%02X ⇒ 下发目标版本 0x%02X"
                          "（下电重启一次后固化生效）",
                     cur_ver,
                     (unsigned)(cfg_head[1] | (cfg_head[2] << 8)),
                     (unsigned)(cfg_head[3] | (cfg_head[4] << 8)),
                     cfg_head[6], GT_CFG_TARGET_VER);

            if (gt_load_config(GT_CFG_TARGET_VER) == ESP_OK) {
                /* 复验四项，缺一项都不能算「配置生效」 */
                uint8_t v = 0, sw1 = 0, chk = 0, fresh = 0;
                gt_read(GT_REG_CFG_VER, &v, 1);
                gt_read(0x804D, &sw1, 1);
                gt_read(GT_REG_CFG_CHKSUM, &chk, 1);
                gt_read(0x8100, &fresh, 1);

                const bool accepted = (v == GT_CFG_TARGET_VER) && (sw1 == 0x35);
                ESP_LOGW(TAG, "@@TP 复验：版本=0x%02X(期望0x%02X) SW1=0x%02X(期望0x35) "
                              "校验和=0x%02X Fresh=0x%02X 满量程=%u×%u ⇒ %s",
                         v, GT_CFG_TARGET_VER, sw1, chk, fresh, s_x_max, s_y_max,
                         accepted ? "✓芯片已接收（需断电重启一次固化）" : "✗芯片拒收");
                if (!accepted) {
                    ESP_LOGE(TAG, "@@TP 配置被拒 ⇒ AFE 仍按芯片固化的旧表运行，触摸不可能有数据");
                }
            }
            gt_dump("配置下发后");
        }
    }

    uint8_t head[8] = { 0 };
    if (gt_read(GT_REG_CFG_VER, head, sizeof(head)) == ESP_OK) {
        ESP_LOGW(TAG, "@@TP 配置版本 0x%02X（0x8047 首字节）", head[0]);
        ESP_LOGW(TAG, "@@TP 配置表前8字节 %02X %02X %02X %02X %02X %02X %02X %02X",
                 head[0], head[1], head[2], head[3], head[4], head[5], head[6], head[7]);
    }
    uint8_t chk = 0;
    if (gt_read(GT_REG_CFG_CHKSUM, &chk, 1) == ESP_OK) {
        ESP_LOGW(TAG, "@@TP 配置校验和 0x%02X（0x80FF）", chk);
    }
    uint8_t fresh = 0;
    if (gt_read(GT_REG_CFG_FRESH, &fresh, 1) == ESP_OK) {
        ESP_LOGW(TAG, "@@TP Config_Fresh 0x%02X（0x8100：为 1 表示"
                 "配置待写入芯片 flash，写完应自动清 0）", fresh);
    }
    uint8_t cmd = 0;
    if (gt_read(0x8040, &cmd, 1) == ESP_OK) {
        ESP_LOGW(TAG, "@@TP 命令寄存器 0x8040 = 0x%02X（0=正常）", cmd);
    }

    /* 清一次状态，避免上电残留把第一次读报成"有数据" */
    gt_write_status(0);
    s_inited = true;

    ESP_LOGW(TAG, "@@TP 就绪（轮询 %dms，地址 0x%02X）", TOUCH_PERIOD_MS, s_addr);
    /* ★ 本板 TPRST 没接 MCU，芯片唯一的「用新配置重启」机会就是断电重上电。
     *   配置已按 Fresh=1 固化进芯片自己的 flash，下一次冷启动才会按 SW1=0x35
     *   重新初始化 AFE 并重建检测基准（规格书 §8.6a）。 */
    ESP_LOGW(TAG, "@@TP 若本次仍无触点：配置刚固化，需【拔电池断电 5 秒再上电】一次");
    return ESP_OK;
}

/* ── 取一次点 ── */
static uint8_t gt_poll_raw(uint16_t *x, uint16_t *y)
{
    /* ★ 2026-11-13 18:35 照跑通实现改：**一次事务读 0x814E + 5×8B 触点（41 字节）**。
     * 原来分两次读（先读状态、再读坐标），两次事务之间芯片可能已经把帧换掉，
     * 表现为「永远读到 0」。参考实现（2.8inch_ESP32_LVGL / 用户提供的同款代码）
     * 是一次 transmit_receive 把 41 字节全读回来：
     *   buf[0]      = 0x814E 状态（bit7 有新帧 / bit3~0 点数）
     *   buf[1]      = 0x814F TrackID
     *   buf[2..3]   = 0x8150 X（低字节在前）
     *   buf[4..5]   = 0x8152 Y
     *   buf[6..7]   = size
     *   buf[8] 起    = 第 2 点（结构连续，8 字节/点） */
    uint8_t buf[1 + GT_POINT_BYTES * GT_MAX_POINTS] = { 0 };
    uint8_t got = 0;

    if (gt_read(GT_REG_STATUS, buf, sizeof(buf)) != ESP_OK) {
        return 0;
    }

    const uint8_t st = buf[0];
    uint8_t n = st & 0x0F;
    if (n > GT_MAX_POINTS) {
        n = 0;                     /* 越界=坏帧，丢弃 */
    }

        if ((st & 0x80) && n > 0) {
        uint16_t rx = (uint16_t)(buf[2] | (buf[3] << 8));
        uint16_t ry = (uint16_t)(buf[4] | (buf[5] << 8));

        /* 🔴 坐标校准诊断（2026-11-21）：打原始值+映射值，用于定 SWAP/FLIP 组合 */
        ESP_LOGW(TAG, "@@TPRAW raw=%u,%u full=%u,%u", rx, ry, s_x_max, s_y_max);

        /* 满量程 → 屏坐标 */
        if (s_x_max != UI_W_TOUCH && s_x_max > 0) {
            rx = (uint16_t)((uint32_t)rx * UI_W_TOUCH / s_x_max);
        }
        if (s_y_max != UI_H_TOUCH && s_y_max > 0) {
            ry = (uint16_t)((uint32_t)ry * UI_H_TOUCH / s_y_max);
        }

#if TOUCH_SWAP_XY
        const uint16_t t = rx; rx = ry; ry = t;
#endif
#if TOUCH_FLIP_X
        rx = (uint16_t)((UI_W_TOUCH - 1) - rx);
#endif
#if TOUCH_FLIP_Y
        ry = (uint16_t)((UI_H_TOUCH - 1) - ry);
#endif
        if (rx >= UI_W_TOUCH) { rx = UI_W_TOUCH - 1; }
        if (ry >= UI_H_TOUCH) { ry = UI_H_TOUCH - 1; }

        /* 🔴 坐标校准诊断：映射后值（与 @@TPRAW 对照定 SWAP/FLIP） */
        ESP_LOGW(TAG, "@@TPMAP x=%u y=%u", rx, ry);

        *x = rx;
        *y = ry;
        got = n;
        s_last_x = rx;
        s_last_y = ry;
    }
    s_last_n = got;

    /* ★ 无条件写 0 清状态（参考实现同样如此）。
     * GT911 只有在 0x814E 被主控写 0 之后才准备下一帧；只在 bit7=1 时才清，
     * 一旦某一帧漏取就永久停摆 —— 这很可能就是我们「1900 次全 0」的原因之一。 */
    gt_write_status(0);
    return got;
}

bool drv_touch_last(uint16_t *x, uint16_t *y, uint8_t *points)
{
    if (!s_inited) {
        return false;
    }
    if (x) { *x = s_last_x; }
    if (y) { *y = s_last_y; }
    if (points) { *points = s_last_n; }
    return s_last_n > 0;
}

bool drv_touch_get(touch_msg_t *out)
{
    if (s_q == NULL || out == NULL) {
        return false;
    }
    return xQueueReceive(s_q, out, 0) == pdTRUE;
}

static void push(touch_evt_t evt, uint16_t x, uint16_t y)
{
    if (s_q == NULL) {
        return;
    }
    const touch_msg_t m = { evt, x, y };
    /* 队列满就丢最旧的：UI 只关心最新状态，不能因为 UI 慢就把触摸卡住 */
    if (xQueueSend(s_q, &m, 0) != pdTRUE) {
        touch_msg_t drop;
        xQueueReceive(s_q, &drop, 0);
        xQueueSend(s_q, &m, 0);
    }
}

/* 临时调试：往真实事件队列注入一个事件（DBG_AUTO_BACK 自检用，用完删除） */
void drv_touch_inject(touch_evt_t evt, uint16_t x, uint16_t y)
{
    push(evt, x, y);
}

/* ── 轮询任务 ── */
static void touch_task(void *arg)
{
    (void)arg;
    uint16_t x = 0, y = 0;

    uint32_t dbg_st_sum = 0, dbg_poll = 0;
    uint32_t idle_ms = 0;          /* 连续无触摸数据的时长 */
    int      heal = 0;             /* 自愈次数，最多 5 次，防止无限重试 */
    uint32_t diff_tick = 0;        /* 每 10s 跑一次差值探测的节拍计数 */

    while (1) {
        /* ── 诊断：每 2s 汇总一次 0x814E 原始值，判定芯片有没有上报 ── */
        {
            uint8_t raw = 0;
            const esp_err_t e = gt_read(GT_REG_STATUS, &raw, 1);
            dbg_poll++;
            if (e == ESP_OK) {
                if (raw != 0) {
                    dbg_st_sum++;
                }
                static int64_t s_tdbg;
                const int64_t tnow = now_ms();
                if ((tnow - s_tdbg) >= 2000) {
                    s_tdbg = tnow;
                    /* ★v0.23.4 加 INT 电平（GPIO21）：触发模式下 GT911 有触点会拉低 INT。
                     * 按住屏看 INT：INT=0 而 st 恒0 ⇒ I²C 读路径问题；
                     * INT 恒1 ⇒ 芯片内部判定无触点（配置/通道映射层），软件读没问题。 */
                    ESP_LOGW(TAG, "@@TPDBG 2s内轮询%u次，非零状态%u次，当前st=0x%02X INT=%d",
                             (unsigned)dbg_poll, (unsigned)dbg_st_sum, raw,
                             gpio_get_level(TP_INT_GPIO));
                    dbg_st_sum = 0;
                    dbg_poll = 0;
                }
            } else {
                ESP_LOGW(TAG, "@@TPDBG I2C读失败 err=%d", (int)e);
                dbg_poll = 0;
                vTaskDelay(pdMS_TO_TICKS(500));
            }
        }

        const uint8_t n = gt_poll_raw(&x, &y);
        const int64_t t = now_ms();

        if (n > 0) {
            if (!s_down) {
                s_down = true;
                s_down_x = x;
                s_down_y = y;
                s_down_ms = t;
                s_long_sent = false;
                push(TOUCH_EVT_DOWN, x, y);
                ESP_LOGW(TAG, "@@TP DOWN x=%u y=%u", x, y);
            } else {
                push(TOUCH_EVT_MOVE, x, y);
                if (!s_long_sent && (t - s_down_ms) >= LONG_TIME_MS) {
                    const int dx = (int)x - (int)s_down_x;
                    const int dy = (int)y - (int)s_down_y;
                    if (dx * dx + dy * dy < TAP_MOVE_MAX * TAP_MOVE_MAX) {
                        s_long_sent = true;
                        push(TOUCH_EVT_LONG, s_down_x, s_down_y);
                    }
                }
            }
        } else if (s_down) {
            /* 抬起：判断是轻点还是拖动 */
            const int dx = (int)x - (int)s_down_x;
            const int dy = (int)y - (int)s_down_y;
            const int64_t dur = t - s_down_ms;
            push(TOUCH_EVT_UP, x, y);
            ESP_LOGW(TAG, "@@TP UP x=%u y=%u dur=%dms", x, y, (int)(t - s_down_ms));
            if (!s_long_sent &&
                dx * dx + dy * dy < TAP_MOVE_MAX * TAP_MOVE_MAX &&
                dur < TAP_TIME_MAX_MS) {
                push(TOUCH_EVT_TAP, s_down_x, s_down_y);
            }
            s_down = false;
        }

        /* ── 🔴 2026-11-13 17:50 删除「自愈」逻辑 ──
         * 之前的写法：连续 8~15s 没有触摸数据就认为 AFE 卡死，于是自动做
         *   sleep→wake / 基准更新 / 基准校准 / 重下发配置，最多 6 次。
         * 但 **没触摸时 0x814E 本来就是 0**（bit7 只在有触点时才置位），
         * 所以这个判断恒成立 ⇒ 芯片每 8 秒被我们自己打断一次，
         * 正在初始化/标定的 AFE 永远做不完。这条是纯粹的自伤，已整段删除。
         * 现在只做一件事：老老实实轮询，等人真的摸屏幕。 */
        /* ── 🔴 2026-11-13 20:20 删除「每 10s 差值探测」──
         * 0x8040=1 是**独占模式**：芯片进 Diff 上报后，0x814E 坐标帧就停发。
         * 我们每 10 秒切进去一次、再切回来，等于自己把唯一的正常上报通道
         * 反复掐断（和之前 8s 自愈一个毛病）。证据已收齐，改为开机只探一次。 */
        (void)diff_tick;
        (void)idle_ms;
        (void)heal;
        (void)n;

        vTaskDelay(pdMS_TO_TICKS(TOUCH_PERIOD_MS));
    }
}

esp_err_t drv_touch_start(void)
{
    esp_err_t err = drv_touch_init();
    if (err != ESP_OK) {
        return err;
    }
    if (s_q == NULL) {
        s_q = xQueueCreate(16, sizeof(touch_msg_t));
        if (s_q == NULL) {
            return ESP_ERR_NO_MEM;
        }
    }
    /* 开机只做一次差值体检（结果仅打印，用于判定 AFE 是否在扫），做完立刻回坐标模式 */
    gt_probe_diff("开机");

    if (xTaskCreatePinnedToCore(touch_task, "touch", 3072, NULL, 4, NULL, 0) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

