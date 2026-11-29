/**
 * @file  bsp_io.c
 * @brief 按键 / WS2812B / 舵机 / 背光 / 功放
 *
 * 注意两点（D56）：
 *   1. WS2812B 由 5VB 供电、数据 3.3V（VIH=3.5V 卡边界）→ 首件必测；点不亮不要先怀疑代码
 *   2. 功放 AMPEN(GPIO45) 是 strapping 脚（VDD_SPI 电压选择），上电必须为低——
 *      硬件 R80 1k↓ 已保证，固件 io_init_amp 再明确压一次低；初始化后期才允许拉高
 */
#include "bsp_io.h"
#include "board_pins.h"
#include "app_config.h"

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "rom/ets_sys.h"
#include <string.h>

static const char *TAG = "io";

/* ───────── 按键 ───────── */
typedef struct {
    bool     stable;      /* 消抖后电平：true=按下 */
    bool     raw_last;
    int64_t  raw_change_ms;
    int64_t  press_ms;
    bool     long_reported;
} key_state_t;

/* 按键表与 key_id_t 顺序一一对应（见 bsp_io.h 注释） */
static const uint8_t s_key_gpio[KEY_ID_MAX] = { PIN_KEY_1, PIN_KEY_2, PIN_KEY_PWR };
static key_state_t   s_keys[KEY_ID_MAX];

/* ★ 电源键（KEY_ID_3）既是开机键又是关机键：用户用电源键开机时手指会一直按着，
 *   如果直接按 KEY_LONG_MS 判长按，就会「开机 2 秒后自己关机」。
 *   这里强制要求：上电时若电源键已经按下，必须**松开一次**之后长按才算数。 */
static bool s_key3_armed;

static int64_t now_ms(void)
{
    return esp_timer_get_time() / 1000;
}

/* ───────── WS2812 ───────── */
static rmt_channel_handle_t s_rmt;
static rmt_encoder_handle_t s_enc;
static uint8_t              s_led_buf[3];      /* GRB */
static bool                 s_led_dirty;

/* ───────── 舵机 / 背光 ───────── */
#define LEDC_SERVO_CH    LEDC_CHANNEL_0
#define LEDC_SERVO_TMR   LEDC_TIMER_0
#define LEDC_BL_CH       LEDC_CHANNEL_1
#define LEDC_BL_TMR      LEDC_TIMER_1

/* ═════════ 内部：按外设分块初始化（每块只干一件事） ═════════ */

/**
 * @brief 配置三个按键为输入 + 内部上拉，并把消抖状态机复位到"当前真实电平"
 * @note  必须初始化 press_ms：否则上电时按着 KEY3，press_ms=0 会让长按判定
 *        在第一个 tick 就命中 → 开机即关机（已修 bug，勿回退）。
 */
static esp_err_t io_init_keys(void)
{
    uint64_t key_mask = 0;
    for (int i = 0; i < KEY_ID_MAX; i++) {
        key_mask |= (1ULL << s_key_gpio[i]);
    }
    gpio_config_t kcfg = {
        .pin_bit_mask = key_mask,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&kcfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "按键 GPIO 配置失败: %s", esp_err_to_name(err));
        return err;
    }

    for (int i = 0; i < KEY_ID_MAX; i++) {
        s_keys[i].stable        = (gpio_get_level(s_key_gpio[i]) == 0);
        s_keys[i].raw_last      = s_keys[i].stable;
        s_keys[i].raw_change_ms = now_ms();
        s_keys[i].press_ms      = now_ms();
        s_keys[i].long_reported = false;
    }

    /* KEY3 上电时按着（正常开机动作）→ 先锁住长按，等松开再说 */
    s_key3_armed = !s_keys[KEY_ID_3].stable;
    ESP_LOGI(TAG, "KEY3 上电状态：%s（%s）",
             s_keys[KEY_ID_3].stable ? "按住" : "松开",
             s_key3_armed ? "长按关机已使能" : "等松开后才使能");
    return ESP_OK;
}

/**
 * @brief 功放使能脚拉到关断电平
 * @note  上电默认静音，避免 NS4150B 在 5V 未稳时放出口水声。
 */
static esp_err_t io_init_amp(void)
{
    gpio_config_t outcfg = {
        .pin_bit_mask = (1ULL << PIN_AMP_EN),
        .mode         = GPIO_MODE_OUTPUT,
        .pull_down_en = GPIO_PULLDOWN_ENABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&outcfg);
    if (err != ESP_OK) {
        return err;
    }
    gpio_set_level(PIN_AMP_EN, 0);
    return ESP_OK;
}

/**
 * @brief 背光 PWM + 舵机 PWM（两个独立 LEDC 定时器，互不影响频率）
 */
static esp_err_t io_init_pwm(void)
{
    ledc_timer_config_t bl_timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = (ledc_timer_bit_t)LCD_BL_PWM_BITS,
        .timer_num       = LEDC_BL_TMR,
        .freq_hz         = LCD_BL_PWM_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&bl_timer));
    ledc_channel_config_t bl_ch = {
        .gpio_num   = PIN_LCD_BL,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_BL_CH,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_BL_TMR,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&bl_ch));

    ledc_timer_config_t sv_timer = {
        .speed_mode      = LEDC_LOW_SPEED_MODE,
        .duty_resolution = (ledc_timer_bit_t)SERVO_PWM_BITS,
        .timer_num       = LEDC_SERVO_TMR,
        .freq_hz         = SERVO_PWM_HZ,
        .clk_cfg         = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&sv_timer));
    ledc_channel_config_t sv_ch = {
        .gpio_num   = PIN_SERVO,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel    = LEDC_SERVO_CH,
        .intr_type  = LEDC_INTR_DISABLE,
        .timer_sel  = LEDC_SERVO_TMR,
        .duty       = 0,
        .hpoint     = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&sv_ch));
    return ESP_OK;
}

/**
 * @brief WS2812B 单总线（RMT 硬件外设，禁止手写延时——规则 4.10）
 */
static esp_err_t io_init_ws2812(void)
{
    if (s_rmt != NULL) {
        return ESP_OK;                  /* 幂等：重复调用不再抢第二个通道 */
    }

    /* ★ 2026-11-11 上板实测报过 `W rmt: GPIO 34 is not usable, maybe conflict with others`。
     *   这条告警的含义是「这一位已经被别的驱动 esp_gpio_reserve() 占过」，
     *   **不是**「这颗芯片不能用这个脚」——S3 全系 GPIO34 都是合法可输出脚，
     *   同组的 33/35/36/37 分别是 CHG_STAT/PWR_HOLD/KEY3/LCD_DC，实测都在正常工作。
     *   RMT 建通道时仍会用 GPIO Matrix 接管该脚输出，所以功能不受影响；
     *   若后续要查是谁先占的，在调试时读 esp_gpio_reserve(0) 的返回掩码即可
     *   （属 IDF 私有接口，业务层不引入，避免破坏分层）。 */

    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num          = PIN_WS2812,
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = WS2812_RMT_RES_HZ,
        .mem_block_symbols = WS2812_RMT_SYMBOLS,
        .trans_queue_depth = WS2812_RMT_QUEUE,
    };
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &s_rmt);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RMT 通道创建失败: %s", esp_err_to_name(err));
        return err;
    }

    rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = { .level0 = 1, .duration0 = WS2812_T0H_TICKS,
                  .level1 = 0, .duration1 = WS2812_T0L_TICKS },
        .bit1 = { .level0 = 1, .duration0 = WS2812_T1H_TICKS,
                  .level1 = 0, .duration1 = WS2812_T1L_TICKS },
        .flags = { .msb_first = 1 },
    };
    ESP_ERROR_CHECK(rmt_new_bytes_encoder(&enc_cfg, &s_enc));
    ESP_ERROR_CHECK(rmt_enable(s_rmt));
    ESP_LOGI(TAG, "WS2812 通道就绪：GPIO%d @%dMHz", PIN_WS2812, WS2812_RMT_RES_HZ / 1000000);
    return ESP_OK;
}

/* ═════════ 对外：IO 总初始化（只做编排，不写细节） ═════════ */

esp_err_t bsp_io_init(void)
{
    esp_err_t err;

    err = io_init_keys();
    if (err != ESP_OK) {
        return err;
    }
    err = io_init_amp();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "功放使能脚配置失败: %s", esp_err_to_name(err));
        return err;
    }
    io_init_pwm();
    err = io_init_ws2812();
    if (err != ESP_OK) {
        return err;
    }

    /* ★ 这里不发灯数据：WS2812B 与舵机都挂在 5VB 上，而 5VB 受 5VEN 控制，
     *   bsp_io_init() 执行时 5V 还没开。此时向没供电的 WS2812B 灌 3.3V 数据，
     *   首颗容易半亮或累积损伤。点灯统一放到 5V 起来之后（main.c ③ 之后）。 */
    ESP_LOGI(TAG, "IO 就绪（按键 %d 个 / WS2812 单颗 / 舵机 / 背光；灯等 5V 起来再点）", KEY_ID_MAX);
    return ESP_OK;
}

/* ───────── 按键扫描 ───────── */

static void led_flush(void)
{
    if (!s_led_dirty || s_rmt == NULL) {
        return;
    }
    ets_delay_us(80);   /* 保证 ≥50µs 复位间隔 */
    rmt_transmit_config_t tx_conf = { .loop_count = 0 };
    if (rmt_transmit(s_rmt, s_enc, s_led_buf, sizeof(s_led_buf), &tx_conf) == ESP_OK) {
        rmt_tx_wait_all_done(s_rmt, 50);
    }
    s_led_dirty = false;
}

key_event_t keys_poll(key_id_t *id_out)
{
    key_event_t evt = KEY_EVT_NONE;
    int64_t t = now_ms();

    for (int i = 0; i < KEY_ID_MAX; i++) {
        bool raw = (gpio_get_level(s_key_gpio[i]) == 0);   /* 低有效 */
        if (raw != s_keys[i].raw_last) {
            s_keys[i].raw_last = raw;
            s_keys[i].raw_change_ms = t;
        }
        /* 消抖：电平稳定超过 KEY_DEBOUNCE_MS 才认 */
        if (raw != s_keys[i].stable && (t - s_keys[i].raw_change_ms) >= KEY_DEBOUNCE_MS) {
            s_keys[i].stable = raw;
            if (raw) {
                s_keys[i].press_ms = t;
                s_keys[i].long_reported = false;
            } else {
                /* KEY3 松开一次 → 长按关机才解锁 */
                /* ★ v0.3.3 修：中键 SW2 是电源键，开机那一下必然是按着上电的。
                 *   原来这段只在"松开时"解锁长按，但**同一时刻还会补报一次短按**
                 *   （按住 < 2s 就松）⇒ 用户按电源键开机，松手后固件收到一次
                 *   KEY3 短按 = 主页"确认"⇒ 直接跳进第一张卡（编程页），
                 *   看起来就是"没按什么却自己跳页"。开机这一次必须整下吞掉。 */
                const bool boot_press = ((key_id_t)i == KEY_ID_3 && !s_key3_armed);
                if (boot_press) {
                    s_key3_armed = true;
                    ESP_LOGI(TAG, "KEY3 已松开（开机那一下，吞掉本次短按），长按关机使能");
                }
                if (!boot_press && !s_keys[i].long_reported &&
                    (t - s_keys[i].press_ms) < KEY_LONG_MS) {
                    if (evt == KEY_EVT_NONE) {
                        evt = KEY_EVT_SHORT;
                        if (id_out) *id_out = (key_id_t)i;
                    }
                }
            }
        }
        /* 长按：按住不放超过阈值，只报一次 */
        if (s_keys[i].stable && !s_keys[i].long_reported &&
            (t - s_keys[i].press_ms) >= KEY_LONG_MS) {
            s_keys[i].long_reported = true;
            /* KEY3 未解锁（就是按着开机的那一下）→ 吞掉，不报长按 */
            if ((key_id_t)i == KEY_ID_3 && !s_key3_armed) {
                ESP_LOGW(TAG, "KEY3 开机按住未松开，忽略本次长按");
                continue;
            }
            if (evt == KEY_EVT_NONE) {
                evt = KEY_EVT_LONG;
                if (id_out) *id_out = (key_id_t)i;
            }
        }
    }
    return evt;
}

bool key_is_down(key_id_t id)
{
    if (id >= KEY_ID_MAX) {
        return false;
    }
    return s_keys[id].stable;
}

/* ───────── LED ───────── */

/* ★ 2026-11-21 新增：软关机 LED 抑制锁。
 * 病根：do_power_off() 里 led_set_off() 只灭一次，而 LED 由 ctrl 任务
 * 每 250ms tick 重刷（电量色/充电闪）——软关机循环里 ctrl 任务还在跑，
 * 下一拍就把 LED 点回去了，表现就是"屏灭了灯不灭"。
 * 抑制锁置位后：所有非零颜色写一律拒绝，只放行 led_set_off()。 */
static bool s_led_suppress = false;

void led_suppress(bool on)
{
    s_led_suppress = on;
    if (on) {
        led_set_rgb(0, 0, 0);      /* 置位瞬间立即灭灯（灭灯写不被抑制） */
        ESP_LOGI(TAG, "LED 抑制锁已置位（软关机）");
    }
}

void led_set_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    /* 抑制锁：非零颜色一律拒绝（见 led_suppress() 注释） */
    if (s_led_suppress && (r != 0 || g != 0 || b != 0)) {
        return;
    }
#if WS2812_DISABLE
    /* 定位用：完全不驱动 WS2812（连 RMT 都不发数据）。
     * 实测点灯会把 VBAT 从 8.37V 拉到 3.4V，见 app_config.h 里 WS2812_DISABLE 的说明。 */
    (void)r;
    (void)g;
    (void)b;
    return;
#else
    /* 单颗 WS2812B 全白 60mA，这里做亮度限幅，防止 5VB 与屏背光抢电 */
    const uint16_t scale = LED_BRIGHT_DEFAULT;
    s_led_buf[0] = (uint8_t)((uint16_t)g * scale / 255);
    s_led_buf[1] = (uint8_t)((uint16_t)r * scale / 255);
    s_led_buf[2] = (uint8_t)((uint16_t)b * scale / 255);
    s_led_dirty = true;
    led_flush();
#endif
}

void led_set_idle(void)    { led_set_rgb(0, 0, 140); }   /* 待机蓝：140×200/255≈110，肉眼明显 */
void led_set_running(void) { led_set_rgb(0, 40, 0); }
void led_set_fault(void)   { led_set_rgb(60, 0, 0); }
void led_set_off(void)     { led_set_rgb(0, 0, 0); }

void led_set_battery(int pct)
{
    /* 七档电量色：红→橙→黄→绿→青→蓝→紫，最低电量红、最高紫。
     * 阈值留出均匀间隔，UI 换算 2S 6.0~8.4V 线性映射 0~100%。 */
    uint8_t r, g, b;
    if (pct < 10)       { r = 255; g = 0;   b = 0;   }  /* 红  0~9%   */
    else if (pct < 25)  { r = 255; g = 60;  b = 0;   }  /* 橙 10~24%  */
    else if (pct < 40)  { r = 255; g = 140; b = 0;   }  /* 黄 25~39%  */
    else if (pct < 55)  { r = 0;   g = 255; b = 0;   }  /* 绿 40~54%  */
    else if (pct < 70)  { r = 0;   g = 255; b = 255; }  /* 青 55~69%  */
    else if (pct < 85)  { r = 0;   g = 80;  b = 255; }  /* 蓝 70~84%  */
    else                { r = 150; g = 0;   b = 255; }  /* 紫 85~100% */
    led_set_rgb(r, g, b);
}

/* ───────── 舵机 / 背光 / 功放 ───────── */

esp_err_t servo_set_angle(uint8_t deg)
{
    if (deg > SERVO_ANGLE_MAX) {
        deg = SERVO_ANGLE_MAX;
    }

    /* 先把角度换算成脉宽（µs），再换算成 LEDC 计数 —— 两步不能合并。
     * ★ 旧实现把 µs 当 counts 用：180° 输出 2500 counts = 3.05ms，
     *   超出 2.5ms 机械上限，舵机会顶死堵转烧线圈。 */
    const uint32_t pulse_us = SERVO_PULSE_MIN_US +
                              ((uint32_t)deg * (SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US))
                              / SERVO_ANGLE_MAX;
    const uint32_t full_scale = 1UL << SERVO_PWM_BITS;          /* 16384 */
    uint32_t duty = (pulse_us * full_scale) / SERVO_PERIOD_US;  /* 0°→409, 180°→2048 */

    esp_err_t err = ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_SERVO_CH, duty);
    if (err == ESP_OK) {
        err = ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_SERVO_CH);
    }
    return err;
}

/* ★ v0.3.11：记录当前背光百分比。ledc 只能写不能读，黑屏排查时
 *   「是背光被关了还是内容没刷出来」必须能当场分辨，否则只能靠猜。 */
static volatile uint8_t s_bl_pct = 0xFF;

void backlight_set(uint8_t percent)
{
    if (percent > PCT_MAX) {
        percent = PCT_MAX;
    }
    s_bl_pct = percent;
    uint32_t duty = (uint32_t)percent * LCD_BL_DUTY_MAX / PCT_MAX;
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_BL_CH, duty);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_BL_CH);
}

int backlight_get(void)
{
    return (s_bl_pct == 0xFF) ? -1 : (int)s_bl_pct;
}

/* ★ v0.3.11 背光硬件直推：停掉 LEDC，把 GPIO14 钉成恒定高电平。
 *   用途只有一个——把「LEDC 没输出」和「背光电路本身不亮」彻底分开：
 *   恒高还不亮 ⇒ 与 PWM/软件再无关系，只能是 Q20/R85/LED 串/5VB。
 *   注意：调用后 LEDC 通道停止，backlight_set() 不会自动恢复，需重新 io_init_pwm
 *   或重启；测试专用。 */
void backlight_force_on(void)
{
    ledc_stop(LEDC_LOW_SPEED_MODE, LEDC_BL_CH, 1);   /* 1 = 引脚输出恒高 */
    ESP_LOGW(TAG, "@@BL 已停 PWM，GPIO%d 强制恒高（100%%）", PIN_LCD_BL);
}

void amp_enable(bool on)
{
    gpio_set_level(PIN_AMP_EN, on ? 1 : 0);
}
