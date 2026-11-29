/**
 * @file  bsp_power.c
 * @brief 电源链 / 电池 / 开关机（D56 新板）
 *
 * 硬件链（2026-11-17 网表定案）：
 *   KEY3 按下 → D1(BAV70 A1→K3) → PWRG 钳 0.6V → Q1(AO4407A PMOS) 导通 → BAT_P
 *   MCU 起来后 GPIO35(PWR_HOLD) 拉高 → Q2(AO3400A) 把 PWRG 拉地 → 松手不断电
 *   3V3 由 U11 直挂 BAT_P 立即起
 *   ★ D56：5V 链 U10 的 EN 经 R19 10k 直上 BAT_P（常开），固件不再控制 5V；
 *     背光/功放/WS2812/十口模块上电即有 5VB，由各自使能脚（LBL/AMPEN）单独管。
 *
 * ★ 开关机逻辑**取自「蓝牙语音输入器」既有量产固件**（D:/蓝牙输入器/单键版本/
 *   蓝牙语音输入/firmware/main/power.c），那条链路已在客户机跑过一年以上：
 *     ① power_init()      —— 先把 PWR_HOLD 配成输出并**保持低**（未锁存态）
 *     ② power_latch_on()  —— 起来立刻置高锁住，比配其它外设更早
 *     ③ power_off()       —— 先给反馈 → 关外设 → 拉低 PWR_HOLD → 延时 →
 *                            **再进软关机兜底**（万一没断干净，别留一块"假关机"在跑）
 *     ④ 长按检测 50ms 轮询，按住累计到阈值才关机，松手清零
 *   本文件逐条对应移植，差异只在硬件：本板按键读回是 MCU_KEY=GPIO36 普通 GPIO
 *   （**不是** RTC IO，没法像输入器那样用 ext0 睡眠唤醒），所以兜底段不带唤醒源，
 *   见 bsp_power_off() 末尾的说明。
 *
 * ★ 充电判定（D56：IP2325 pin5 的 CHGLD 已断开，不能给 MCU 读）：
 *   CDET=GPIO8 数字读（VBUS 经 R48/R49 10k/10k 分压 ≈2.5V，>1.5V 判插入）；
 *   充电中 = CDET 有效且电池电压未到充满平台；充满 = CDET 有效且电压 ≥ 充满阈值。
 */
#include "bsp_power.h"
#include "bsp_io.h"
#include "bsp_audio.h"
#include "board_pins.h"
#include "app_config.h"

#include "driver/gpio.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "power";

static adc_oneshot_unit_handle_t s_adc;
static adc_cali_handle_t         s_cali;
static bool                      s_cali_ok;
static int64_t                   s_low_since_ms = -1;
static esp_sleep_wakeup_cause_t  s_wake_cause = ESP_SLEEP_WAKEUP_UNDEFINED;

/* ── 内部 ── */

static int raw_to_mv(int raw)
{
    int mv = 0;
    if (s_cali_ok && adc_cali_raw_to_voltage(s_cali, raw, &mv) == ESP_OK) {
        return mv;
    }
    /* 回退：12dB 衰减下 0~4095 约对应 0~3100mV */
    return raw * 3100 / 4095;
}

/**
 * @brief 读一次电池电压（16 次采样 → 取中值 → 一阶滤波）
 * @return 电池电压 mV（VBAT 母线端），读失败返回 -1
 *
 * ★ v0.3.19：原来直接对 16 次取**算术平均**。平均挡不住「偶发大偏点」：
 *   实测同一条充电状态下，两次抓日志读到 8.42V 与 8.15V（差 270mV），
 *   UI 上就是电量数字莫名跳 10%。原因是 12dB 衰减下 8.4V 经 3.21 分压
 *   得到 2.62V，已贴近 ADC 满量程（~2.9V），这一段线性度差、且容易被
 *   屏/功放的开关噪声打偏；只要 16 次里有 3~4 次被抬高，平均值就整体上移。
 *   改中值：16 个数排序取中位，坏点直接被丢掉；再叠一阶滤波 0.5 权重，
 *   让 1s 刷新时数字是平滑爬动而不是跳。
 */
static int read_vbat_mv_once(void)
{
    int raw[16];
    int n = 0;
    for (int i = 0; i < 16; i++) {
        int r = 0;
        /* PIN_BATT_ADC=GPIO4 = ADC1_CH3（D56 由 GPIO8/CH7 迁来） */
        if (adc_oneshot_read(s_adc, ADC_CHANNEL_3, &r) == ESP_OK) {
            raw[n++] = r;
        }
    }
    if (n == 0) {
        return -1;
    }
    for (int i = 0; i < n - 1; i++) {
        for (int j = i + 1; j < n; j++) {
            if (raw[j] < raw[i]) {
                const int t = raw[i];
                raw[i] = raw[j];
                raw[j] = t;
            }
        }
    }
    const int med = raw[n / 2];

    const int v = (int)(raw_to_mv(med) * VBAT_DIV_RATIO);

    /* 一阶滤波（0.5）：插拔充电器的阶跃 2~3 次采样内跟上，正常波动被压平 */
    static int s_ema = -1;
    s_ema = (s_ema < 0) ? v : (s_ema + v) / 2;
    return s_ema;
}

/* ── 对外 ── */

esp_err_t bsp_power_init(void)
{
    /* ① 记录本次是"冷上电"还是"从睡里醒的"（对应输入器 power_is_wakeup_from_deep_sleep） */
    s_wake_cause = esp_sleep_get_wakeup_cause();

    /* ② ★ 第一步：锁电源。必须在任何耗时初始化之前完成，否则松手就断电。
     *    顺序同输入器 power_init() → power_latch_on()：先把脚配成输出并保持低，
     *    再单独置高，避免配置瞬间输出高把 Q2 抢先导通（上电抖一下）。 */
    gpio_config_t hold = {
        .pin_bit_mask = 1ULL << PIN_PWR_HOLD,
        .mode         = GPIO_MODE_INPUT_OUTPUT,  /* 输入输出双向：以后要回读锁存状态 */
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,   /* 与 R97 100k 一致，默认关 */
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&hold));
    gpio_set_level(PIN_PWR_HOLD, 0);            /* 先明确低，再锁 */
    gpio_set_level(PIN_PWR_HOLD, 1);            /* ← power_latch_on() 等价动作 */
    /* ★ 2026-11-21 补上电刺激 app_power.c 的关键一句（2026-09-27 语音板 V3 血案移植）：
     *   RTC 域 pad hold —— GPIO35 的输出电平写进 RTC_IO_DIG_PAD_HOLD_REG，
     *   **扛过 esp_restart()/崩溃/看门狗重启**：重启窗口内 R96/R97 拉不回 PWRG，
     *   不会"崩溃瞬间断电"。上电复位（真断电再开机）自动清 hold，无副作用。
     *   D55→D56 一直漏了这句 ⇒ 崩溃即断电，表现为"有时候一会就自己灭了"。
     *   关机侧对应动作见 bsp_power_off()：先 hold_dis 再拉低，否则拉低无效。 */
    gpio_hold_en(PIN_PWR_HOLD);
    /* 回读校验（单元库 01_开关机电路 README「锁存函数关键写法」条：!=期望值就报错查链路） */
    if (gpio_get_level(PIN_PWR_HOLD) != 1) {
        ESP_LOGE(TAG, "@@PWRWD PWR_HOLD 回读=0！锁存链路异常（查 GPIO35/Q2/R97）");
    }
    vTaskDelay(pdMS_TO_TICKS(T_PWR_HOLD_MS));

    /* ③ 充电插入检测 CDET：数字输入，板上 R48/R49 10k/10k 分压自偏置，无软件上下拉 */
    gpio_config_t in = {
        .pin_bit_mask = 1ULL << PIN_CHG_DET,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&in));

    /* ④ 电池 ADC：GPIO4 = ADC1_CH3（R46 22.1k / R47 10k 分压，8.4V→2.63V） */
    adc_oneshot_unit_init_cfg_t unit_cfg = {
        .unit_id  = ADC_UNIT_1,
        .ulp_mode = ADC_ULP_MODE_DISABLE,
    };
    ESP_ERROR_CHECK(adc_oneshot_new_unit(&unit_cfg, &s_adc));

    adc_oneshot_chan_cfg_t ch_cfg = {
        .atten    = ADC_ATTEN_DB_12,      /* 0~3.1V，2.63V 满电落在量程内 */
        .bitwidth = ADC_BITWIDTH_12,
    };
    ESP_ERROR_CHECK(adc_oneshot_config_channel(s_adc, ADC_CHANNEL_3, &ch_cfg));

    adc_cali_curve_fitting_config_t cali_cfg = {
        .unit_id  = ADC_UNIT_1,
        .atten    = ADC_ATTEN_DB_12,
        .bitwidth = ADC_BITWIDTH_12,
    };
    s_cali_ok = (adc_cali_create_scheme_curve_fitting(&cali_cfg, &s_cali) == ESP_OK);
    if (!s_cali_ok) {
        ESP_LOGW(TAG, "ADC 校准不可用，用线性回退（电池读数偏粗）");
    }

    ESP_LOGI(TAG, "电源已锁定 PWR_HOLD=1（唤醒源=%d），VBAT=%d mV，5V 轨常开(R19→BAT_P)",
             (int)s_wake_cause, bsp_power_vbat_mv());
    return ESP_OK;
}

/**
 * @brief 5V 轨使能 —— D56 起保留 API 但为空操作
 *
 * D56 硬件把 U10(SY8113) 的 EN 经 R19 10k 直上 BAT_P（EN=VIN，厂家手册认可），
 * 5VB 上电即常供，固件不再开关。保留函数壳是为了调用方（main.c）不用改：
 * 关机流程里调用它只打日志，真正的下电靠 PWR_HOLD 释放后整机断电。
 * 旧板（5VEN=GPIO13 受控）的历史行为见 git/旧版存档，勿在本板恢复。
 */
void bsp_power_5v_enable(bool on)
{
    ESP_LOGD(TAG, "5V 轨常开（D56 硬件改版），5v_enable(%d) 为空操作", (int)on);
}

int bsp_power_vbat_mv(void)
{
    return read_vbat_mv_once();
}

/* 2S 锂电 OCV 曲线 → 百分比（节点间线性插值）
 * 每节 4.20/4.15/4.10… 折算整包；真正掉得快的是 7.6~8.0V 段。 */
static int ocv_pct(int mv)
{
    static const struct { int16_t mv, pct; } k_curve[] = {
        { 8400, 100 }, { 8300, 97 }, { 8200, 92 }, { 8100, 86 },
        { 8000, 79 },  { 7900, 71 }, { 7800, 62 }, { 7700, 52 },
        { 7600, 41 },  { 7500, 30 }, { 7400, 20 }, { 7300, 12 },
        { 7200,  6 },  { 6950,  0 },
    };
    const int n = (int)(sizeof(k_curve) / sizeof(k_curve[0]));
    if (mv >= k_curve[0].mv) {
        return 100;
    }
    if (mv <= k_curve[n - 1].mv) {
        return 0;
    }
    for (int i = 0; i < n - 1; i++) {
        if (mv <= k_curve[i].mv && mv >= k_curve[i + 1].mv) {
            const int hi = k_curve[i].mv, lo = k_curve[i + 1].mv;
            const int ph = k_curve[i].pct, pl = k_curve[i + 1].pct;
            return pl + (mv - lo) * (ph - pl) / (hi - lo);
        }
    }
    return 0;
}

/**
 * @brief 电池百分比（屏上那个数字就是它）
 *
 * ★ v0.3.22 核心修正 —— **充电时按"充电峰值电压"算，不按瞬时端电压**。
 *
 *   实测（2026-11-27）：同一块电池
 *     烧录停机（负载极小）8429mV → 100%
 *     正常运行（屏+功放+BLE 吃电）8158~8200mV → 88~90%
 *   差的 200mV 不是电池掉了 10%，是**系统负载把端电压拽下来了**。
 *   拿这个瞬时值去查 OCV 曲线，插着电也会显示"越充越少"，
 *   春哥看到的就是"一直充着电还 87%"。
 *
 *   所以：插着充电器（CDET=1）时只记录并采用**出现过的最高端电压**，
 *   显示值只升不降 —— 与手机一致（手机插着电时电量不会倒退）。
 *   拔掉充电器立刻回到实时 OCV（峰值清零）。
 *   兜底：若峰值 5 分钟没被刷新，缓慢下调 15mV（≈0.6%），
 *   防止用一个陈旧的峰值把"其实在掉电"掩盖成满电。
 */
int bsp_power_vbat_percent(void)
{
    const int mv = bsp_power_vbat_mv();
    if (mv < 0) {
        return -1;
    }

    const bool chg = bsp_power_charging();

    int calc = ocv_pct(mv);
    if (chg && mv >= VBAT_CHG_FULL_MV) {
        calc = 100;                 /* 恒压平台 ≥ 8.3V：直判满 */
    }

    static int     s_shown    = -1;
    static int     s_peak_mv  = 0;
    static int64_t s_peak_us  = 0;
    const int64_t  now        = esp_timer_get_time();

    if (s_shown < 0) {              /* 首次调用：用实时值起步 */
        s_shown   = calc;
        s_peak_mv = mv;
        s_peak_us = now;
    }

    if (chg) {
        if (mv >= s_peak_mv) {
            s_peak_mv = mv;         /* 刷新峰值 */
            s_peak_us = now;
        } else if ((now - s_peak_us) > 300000000LL) {   /* 5min 无新高 → 缓慢下调 */
            s_peak_mv -= 15;
            if (s_peak_mv < 6000) {
                s_peak_mv = 6000;
            }
            s_peak_us = now;
        }
        const int pk = (s_peak_mv >= VBAT_CHG_FULL_MV) ? 100 : ocv_pct(s_peak_mv);
        if (pk > s_shown) {
            s_shown = pk;           /* 充电中只升不降 */
        } else if (s_shown - pk >= 8) {
            s_shown = pk;           /* 差 8% 以上说明真在掉电，允许下修 */
        }
    } else {
        s_peak_mv = mv;             /* 拔线：峰值复位，之后全看实时 OCV */
        /* ±2% 滞回：浮充/切换页面时的 ±60mV 抖动不再变成 88/89/90 每秒乱跳 */
        if (calc <= s_shown - 2 || calc >= s_shown + 2) {
            s_shown = calc;
        }
    }
    return s_shown;
}

/**
 * @brief 充电器/USB 是否插着（CDET=GPIO8 数字读，>1.5V 判高）
 *
 * 🔴 2026-11-13 实测教训：PWR_HOLD=0 之后 CDET 读数不可信（供电 collapsing 中），
 *    关机流程里只当参考，不作为判断依据（见 bsp_power_off()）。
 */
bool bsp_power_usb_present(void)
{
    return gpio_get_level(PIN_CHG_DET) != 0;
}

/**
 * @brief 是否正在充电（D56 判定法：CDET 有效 + 电压未到充满平台）
 *
 * IP2325 的 LED 驱动脚 pin5 已断开不接 MCU，只能靠 CDET+BADC 推：
 *   CDET 无效          → 没插充电器，肯定没充
 *   CDET 有效 + <充满阈值 → 充电中（恒压段前电压持续爬升，平台判定足够）
 *   CDET 有效 + ≥充满阈值 → 充满（或接近充满，IP2325 恒压 8.4V 截止）
 */
bool bsp_power_charging(void)
{
    /* ★ v0.3.19：只要 CDET 有效就报「充电中」，不再判电压。
     *   原来的 `mv < VBAT_FULL_MV` 有个反效果：电池真充满（8.42V）时反而
     *   报「未充电」，顶栏电池从绿变白，用户以为充电坏了、电量卡在 89% 不动。
     *   满电后 IP2325 只是停止灌电流，插头还插着，按手机的做法仍显示充电。 */
    return bsp_power_usb_present();
}

bool bsp_power_should_cutoff(void)
{
    int mv = bsp_power_vbat_mv();
    int64_t now = esp_timer_get_time() / 1000;

    if (mv < 0 || mv >= VBAT_CUTOFF_MV) {   /* 等于阈值也算正常，别在临界点反复报低 */
        s_low_since_ms = -1;
        return false;
    }
    if (s_low_since_ms < 0) {
        s_low_since_ms = now;
        return false;
    }
    return (now - s_low_since_ms) >= VBAT_LOW_CONFIRM_MS;
}

/**
 * @brief 软关机：硬件断不了电时（USB 在位）的兜底状态机
 *
 * 背景见 bsp_power_off() 顶部说明：本板电源键读回 = GPIO36 不在 RTC IO 域，
 * 一旦 esp_deep_sleep_start() 就**没有任何唤醒源**，按键永远叫不醒。
 *
 * 所以这里不睡，只做三件事：
 *   ① 屏已由调用方关掉，视觉上等同关机
 *   ② 50ms 轮询电源键，按住 SOFT_OFF_WAKE_MS 就 esp_restart() 重新开机（等同重新上电）
 *   ③ 用户随时拔 USB → 3V3 消失 → 芯片断电，等于真关机
 *
 * 为什么用 esp_restart 而不是"退出循环继续跑"：关机流程已经把背光、
 * 外设全关了，就地恢复不干净；重启一次等于走完整上电路径，状态最确定。
 */
static void bsp_power_soft_off_loop(void)
{
    /* ★ 2026-11-12 v0.4.2 重写（春哥定：短按 0.5s 开机 / 长按 2s 关机）
     *
     * 三个必须解决的坑：
     *   ① 「关机后又自己开机」：长按 2s 触发关机后，用户往往还按着不松，
     *      直接进本循环就会立刻满足 500ms → 又重启。所以**先等松手**再武装。
     *   ② 门槛必须与开机语义一致：短按 0.5s（SOFT_OFF_WAKE_MS）就开机，
     *      不能再复用 2s 长按，否则"按不到就不开"。
     *   ③ 不依赖 keys_poll()：它刷的是另一套状态机（关机那一下 long_reported
     *      已置 true），共用会"按了不认"。这里直接读原始电平自己计时。 */
    ESP_LOGW(TAG, "@@PWR 软关机中（USB 在位断电不了）：按住电源键 %d ms 开机",
             SOFT_OFF_WAKE_MS);

    /* ★ 2026-11-21 修"屏灭灯不灭"：do_power_off 里 led_set_off 只灭一次，
     * ctrl 任务 250ms tick 又把电量色/充电闪刷回来了。置 LED 抑制锁——
     * 之后所有彩灯写被拒绝，只允许灭灯；开机重启后 app 重新初始化自动解锁。 */
    led_suppress(true);
    led_set_off();

    /* ① 先等松手 —— 必须无限期等，不能设"超时放行"
     *   长按 2s 已在按住状态下关机（屏灭/灯灭），用户此时手指往往还没松。
     *   若这里等几秒就放行，按着不放的人会被判成"又按了 500ms"→ 自己又开机，
     *   表现就是"关了又开、关不掉"。所以：不松手就永远保持关机态。 */
    while (gpio_get_level(PIN_KEY_PWR) == 0) {
        vTaskDelay(pdMS_TO_TICKS(BSP_SOFT_OFF_POLL_MS));
    }

    /* ② 武装完成，开始计短按时长 */
    ESP_LOGW(TAG, "@@PWR 已就绪：短按 %d ms 开机（长按 %d ms 关机）",
             SOFT_OFF_WAKE_MS, KEY_LONG_MS);
    int64_t down_since = 0;
    while (1) {
        bool down = (gpio_get_level(PIN_KEY_PWR) == 0);    /* 低有效 */
        if (down) {
            if (down_since == 0) {
                down_since = esp_timer_get_time() / 1000;
            } else if ((esp_timer_get_time() / 1000 - down_since) >= SOFT_OFF_WAKE_MS) {
                ESP_LOGW(TAG, "@@PWR 电源键按住 %d ms → 重启开机", SOFT_OFF_WAKE_MS);
                vTaskDelay(pdMS_TO_TICKS(60));            /* 让日志先出去 */
                /* 🔴 先关功放+停 I²S 再重启：复位瞬间 DAC 毛刺经功放会变成尖叫 */
                bsp_audio_deinit();
                esp_restart();
            }
        } else {
            down_since = 0;                               /* 松手清零，防误触发 */
        }
        vTaskDelay(pdMS_TO_TICKS(BSP_SOFT_OFF_POLL_MS));
    }
}

/**
 * @brief 主动关机 —— 移植自「蓝牙语音输入器」power_off()，四步一条不省
 *
 *   ① 反馈：灭背光（输入器用振动马达，本板用屏+喇叭，由调用方先响一声）
 *   ② （D56 无 5V 开关，跳过旧板"先关 5V 轨"步骤；断电路径统一靠 PWR_HOLD 释放）
 *   ③ 释放锁存：PWR_HOLD=0 → Q2 截止 → PWRG 被 R96 1M 上拉到 VBAT（C85 1µF，τ≈1s）
 *      → Q1 Vgs→0 关断 → BAT_P 断
 *   ④ 兜底：等 300ms，如果**还能跑**说明电没断干净（插着 USB 时
 *      IP2325 仍从 VBUS 灌 BAT_P）。这时必须进软关机，否则用户以为关了，
 *      屏却还亮着 —— 输入器同样有这个兜底。
 *
 * ★ 为什么不照抄输入器的 `esp_sleep_enable_ext0_wakeup(BTN, ...)`：
 *   输入器的电源键在 RTC IO 域（0~21）。本板电源键读回 = GPIO36，
 *   **不在 RTC 域**，ext0/ext1 都绑不上。
 *
 * 🔴 2026-11-11 真板踩坑修正（"关得了、开不了"）：
 *   原实现在 PWR_HOLD=0 后一律 esp_deep_sleep_start()。但插着 USB 时
 *   VBUS 经充电 IC 灌 BAT_P，3V3 根本不会掉 → 芯片进深睡，
 *   而电源键又不在 RTC 域、**没有唤醒源**，于是按键永远叫不醒，
 *   只能拔 USB 断电重上电。现场表现就是"关机成功了，然后开不了机"。
 *   正解：走到这里还活着 = 电断不掉，一律软关机——
 *   关屏，50ms 轮询电源键，按住 0.5s 就 esp_restart() 重新开机；
 *   一旦用户拔掉 USB，3V3 自然消失，等同真关机。
 */
void bsp_power_off(void)
{
    ESP_LOGW(TAG, "关机流程开始：灭屏 → 释放 PWR_HOLD（D56 无 5V 开关）");

    /* ① 先把屏压黑：不然断电瞬间背光会闪一下白 */
    backlight_set(0);

    /* ② 释放锁存（PWRG 经 R96 充电有 τ≈1s，断电会延迟 1~2s，属正常）
     *    ★ 顺序同电刺激 app_power_shutdown()：先 hold_dis 再拉低，
     *      否则 hold 锁住 pad 输出电平，拉低无效（关不了机） */
    gpio_hold_dis(PIN_PWR_HOLD);
    gpio_set_level(PIN_PWR_HOLD, 0);
    ESP_LOGW(TAG, "PWR_HOLD 已拉低（电池供电应立即断电）");

    /* ③ 兜底：还在跑 = 没断干净 */
    vTaskDelay(pdMS_TO_TICKS(300));

    /* 🔴 2026-11-13 实测踩坑（不要误判）：USB 在位时也可能被判"不在位"——
     *   PWR_HOLD=0 后 CDET 读数不可信，曾把插着 USB 的板子送进深睡；
     *   电源键不在 RTC 域，深睡无唤醒源 → 长按短按都开不了机，只能断电池重上电。
     *   新策略：走到这里还活着 = 电断不掉，一律软关机循环，**永不深睡**。
     *   拔了 USB/电池，芯片自然彻底断电，循环自然结束，无需处理。 */
    ESP_LOGW(TAG, "PWR_HOLD=0 后仍在运行（USB判定=%d 不可信）⇒ 软关机：短按电源键 %d ms 开机",
             (int)bsp_power_usb_present(), SOFT_OFF_WAKE_MS);
    bsp_power_soft_off_loop();       /* 不返回 */
}

bool bsp_power_wake_from_sleep(void)
{
    return (s_wake_cause == ESP_SLEEP_WAKEUP_EXT0 ||
            s_wake_cause == ESP_SLEEP_WAKEUP_EXT1 ||
            s_wake_cause == ESP_SLEEP_WAKEUP_TIMER ||
            s_wake_cause == ESP_SLEEP_WAKEUP_GPIO);
}

/* ── 锁存看门狗（v0.23.3，照单元库 01_开关机电路 README「锁存看门狗」条）──
 * 任何代码误配置/复位残留把 PWR_HOLD 弄低，200ms 内驱回 + 报警。
 * 关机开始（bsp_power_off_begin）后必须让路——否则看门狗会把关机撤销、
 * 板子关不掉（单元库实锤事故 2026-09-28 电刺激板）。 */
static volatile bool s_power_off_started = false;

void bsp_power_off_begin(void)
{
    s_power_off_started = true;
}

void bsp_power_latch_watchdog(void)
{
    if (s_power_off_started) {
        return;
    }
    if (gpio_get_level(PIN_PWR_HOLD) == 0) {
        gpio_hold_dis(PIN_PWR_HOLD);           /* 先解锁才能改电平 */
        gpio_set_level(PIN_PWR_HOLD, 1);
        gpio_hold_en(PIN_PWR_HOLD);            /* 重新锁住，扛过重启 */
        ESP_LOGW(TAG, "@@PWRWD PWR_HOLD 意外变低，已驱回并重新锁定（锁存看门狗）");
    }
}

bool bsp_power_hold_released(void)
{
    /* INPUT_OUTPUT 配置下可回读：0 = 已被拉低（正在关机） */
    return gpio_get_level(PIN_PWR_HOLD) == 0;
}
