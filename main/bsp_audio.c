/**
 * @file  bsp_audio.c
 * @brief 音频通路实现：I²S 全双工 + ES8311（官方 esp_codec_dev 组件接管）+ MIC/喇叭收发
 *
 * @details ★★ 2026-11-22 定案（春哥拍板，规则 3/130）：麦克风/音频链路全部换参考代码。
 *            ES8311 初始化/增益/音量**整体交给乐鑫官方 esp_codec_dev 组件**
 *            （版本 ~1.6.2，与 xiaozhi-esp32 同款钉死；xiaozhi 的 Es8311AudioCodec
 *            就是这套流程：I²S 双工通道 → i2s_data_if + i2c_ctrl_if → es8311_codec_new
 *            → esp_codec_dev_open → set_in_gain/set_out_vol）。本项目是 C 工程，
 *            按其 C++ 实现等价翻译，逐条对照过官方源码：
 *              - use_mclk=true  ⇒ REG01 bit7=0（MCLK 从 GPIO43 引脚进，256×Fs=4.096MHz）
 *              - es8311_config_sample 用 cfg.mclk_div(默认256) 查 coeff_div，命中 4.096M/16k 档
 *              - set_in_gain(dB)：官方按 6dB 档归到 REG16[2:0]
 *              - set_out_vol(0~100)：官方 vol_curve 映射 REG32
 *            此前手写的 260 行寄存器序列/系数表全部删除（以官方驱动为唯一事实）。
 *
 *          数据通路（I²S DMA 收发）仍走 IDF 官方 i2s_std 驱动，帧格式与
 *          xiaozhi CreateDuplexChannels 一致（16bit / 立体声帧 / MCLK 256×Fs）：
 *            录音：ES8311 ASDOUT → MCU DIN，ES8311 单声道数据在左 slot，取左；
 *            放音：MCU DOUT → ES8311 DSDIN，单声道复制到双 slot。
 *          对外 API（bsp_audio.h）不变，voice_kws/ui/main/voice.c 零改动。
 *
 * @board  寻迹小车主板 (D56, 2026-11-17 网表)；U12.2(MCLK) ← U1.49(GPIO43)
 *
 * @section 开机尖叫 / 播放底噪 根因（★ v0.3.17 定案，别再改了）
 *
 *   🔴 一、开机/重启那声「尖叫」= I²S DMA 里的**未初始化堆内存**被功放当场放大。
 *     证据链（时间戳来自实测启动日志）：
 *       t=1314  es8311_open 内部 enable I²S 通道（日志 "Work in Slave mode"）
 *       t=1345  MIC 增益设置
 *       t=1346  音量设置
 *       t=1347  bsp_audio_chime(BOOT) → amp_enable(true)
 *     1314→1347 只有 **33ms**，而 I²S TX 的 DMA 深度 = dma_desc_num × dma_frame_num
 *     = 6 × 240 帧 ÷ 16000 = **90ms**。auto_clear 只在 underrun 之后才补零，
 *     通道刚使能时描述符里装的是 malloc 出来的**堆垃圾**（满幅随机 int16）。
 *     功放在 t=1347 打开的那一刻，垃圾还有 ~57ms 没播完 ⇒ 宽带白噪被 24dB 功放放大
 *     = 刺耳尖啸。与音量无关（数字音量压不掉已经进入模拟级的满幅噪声）。
 *     旧版把 settle 从 10ms 加到 100ms 只是"运气好盖住"，根因一直在。
 *     ✅ 修法：open 之后**先 mute DAC，再显式写 300ms 零**把 DMA 冲干净；
 *        此后任何一次开功放之前，队列里都保证是零（见 bsp_audio_amp_on/off）。
 *
 *   🔴 二、播放时的「滋」底噪不是软件能全消的，但有两个软件成因已掐掉：
 *     a) 队列尾部残留：旧版播完只补 15ms 零就关 amp，DMA 里还有 75ms 音频没播完，
 *        硬切 = 每段提示音尾巴上挂一个"咔/啪"。→ 现在关 amp 前灌满 100ms 零。
 *     b) ADC 参考串扰：es8311 默认 no_dac_ref=false ⇒ REG44=0x58，把 DAC 的
 *        内部参考和 ADC（MIC 前级，24dB 增益，KWS 全程在跑）**接在一起**，
 *        MIC 前级的噪声直接调制 DAC 参考 ⇒ 持续的"嘶"。
 *        → 改 no_dac_ref=true（REG44=0x08，DAC 参考独立）。代价：录音右声道不再
 *        填 DAC 输出——本项目只取左声道，无影响。
 *     剩下的模拟底噪（NS4150B 24dB 固定增益 + 5VB 升压纹波）属硬件，软件只能靠
 *     缩短功放开启时间缓解；D57 应在功放输入加衰减网络让 DAC 工作在高电平段。
 */

#include "bsp_audio.h"

#include "app_config.h"
#include "board_pins.h"
#include "bsp_i2c.h"
#include "bsp_io.h"
#include "es8311_reg.h"    /* dump_regs 的寄存器宏（初始化已交给官方组件） */

#include "driver/i2s_std.h"
#include "esp_codec_dev.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"
#include "esp_timer.h"     /* v0.3.32 全局发声静默时间戳 */
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include <math.h>
#include <string.h>

/* newlib 的 math.h 在严格 C 标准下不保证定义 M_PI，自己兜一个 */
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

static const char *TAG = "audio";

/* ═════════ 内部状态 ═════════ */

/* I²S 双工通道（数据通路，xiaozhi CreateDuplexChannels 同款） */
static i2s_chan_handle_t s_tx;
static i2s_chan_handle_t s_rx;

/* 官方 esp_codec_dev 四件套 + 设备句柄（控制通路，接管 ES8311） */
static const audio_codec_data_if_t *s_data_if;
static const audio_codec_ctrl_if_t *s_ctrl_if;
static const audio_codec_if_t      *s_codec_if;
static const audio_codec_gpio_if_t *s_gpio_if;
static esp_codec_dev_handle_t       s_dev;

static bool   s_ready;
static uint8_t s_vol_pct;
static uint8_t s_mic_gain_db;

/* ★ v0.3.40：音量调节不再播任何提示音。
 *   历史：v0.3.35 加 <20% 跳过 / v0.3.37 全段 beep / v0.3.39 改异步任务，
 *   逐版都在"调音量滴一声"上打转 —— 同步版阻塞 UI 240ms（灌零20+音120+灌零100）
 *   导致"卡住"，异步版独立任务抢占 UI 又引出"卡死关机"。
 *   根因是**不该在调音量时发声**：音量大小由 ES8311 REG32 曲线决定，
 *   滴声只是反馈，屏幕 [XX%] 数字已是反馈。彻底去掉，从根上消除卡/死。
 *   试听改走语音测试页 K2 长按（播"停车"）或 BLE SAY 命令。 */

/* ★ v0.3.32 全局发声静默截止时刻（esp_timer 微秒）：任何一次功放发声后，
 *   麦克风在接下来的 VOICE_ECHO_MUTE_MS 内听到的都是喇叭自己，必须屏蔽识别。
 *   ★ 关键：v0.3.26 的静默只打在 voice_post_act()（播命令词）一条路上，
 *     bsp_audio_chime()（STOP / POWOFF / OK / ESTOP）和 bsp_audio_beep() 这些
 *     路径完全没打 —— 关机提示音、停车提示音一响，KWS 立刻把喇叭声回采成
 *     「停车」（日志铁证：命中距离 3 / 门限 20，真人发音不可能这么低），
 *     于是"关机跳停车""莫名说停车"。把打点下沉到 amp_off() 这个所有发声
 *     路径的公共出口，一次性堵死全部漏网路径。 */
static volatile int64_t s_speaker_mute_until_us;
/* ★ v0.3.33：播放"期间"也要标记。v0.3.32 只在 amp_off() 打戳，
 *   而 chime 从 amp_on() 到 amp_off() 之间（几十~几百 ms）KWS 正在采音，
 *   那段时间 cooldown=false ⇒ 喇叭声被采进句子 ⇒ 命中停车。
 *   busy 在 amp_on() 置位、amp_off() 清除，识别侧查 cooldown() 自然覆盖。 */
static volatile bool s_speaker_busy;

/* ★ v0.13.6 左右声道诊断统计（bsp_audio_mic_read 内顺带累积） */
static double   s_lr_l2, s_lr_r2;
static int32_t  s_lr_lmax, s_lr_rmax;
static uint32_t s_lr_n;

/* 单块收发帧数：160 帧 = 10ms @16k，栈上 640B 缓冲，够小又不会太碎 */
#define AUDIO_CHUNK_FRAMES   160

/* ═════════ ES8311 寄存器直读（仅诊断 dump_regs 用） ═════════ */

static esp_err_t es_read(uint8_t reg, uint8_t *val)
{
    return bsp_i2c_main_read_byte(AUDIO_I2C_ADDR, reg, val);
}

/* 前向声明：bsp_audio_init 要在 open 之后冲 DMA，而实现在 bsp_audio_play 之后 */
static void i2s_zero_ms(uint16_t ms);

/* ═════════ I²S 双工通道（xiaozhi CreateDuplexChannels 同款） ═════════ */

/**
 * @brief 创建并配置 I²S std 双工通道
 * @note  通道使能交给 esp_codec_dev_open（官方 data_if 会做 enable/disable），
 *        这里只建通道 + init，不 enable —— 否则官方再 enable 会报 INVALID_STATE。
 */
static esp_err_t i2s_bring_up(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_0, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num  = AUDIO_DMA_DESC_NUM;
    chan_cfg.dma_frame_num = AUDIO_DMA_FRAME_NUM;
    chan_cfg.auto_clear    = true;

    esp_err_t err = i2s_new_channel(&chan_cfg, &s_tx, &s_rx);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I²S 通道创建失败: %s", esp_err_to_name(err));
        return err;
    }

    /* 16k × 2 slot × 16bit：BCLK=512kHz，MCLK=256×Fs=4.096MHz 由 mclk 脚输出。
     * ES8311 从机吃 BCLK/LRCK，主时钟走独立 MCLK 线（官方标准接法）。 */
    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(AUDIO_SAMPLE_RATE_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT,
                                                       I2S_SLOT_MODE_STEREO),
        .gpio_cfg = {
#if AUDIO_MCLK_GPIO >= 0
            .mclk = (gpio_num_t)AUDIO_MCLK_GPIO,
#else
            .mclk = I2S_GPIO_UNUSED,
#endif
            .bclk = (gpio_num_t)PIN_I2S_BCLK,
            .ws   = (gpio_num_t)PIN_I2S_LRCK,
            .dout = (gpio_num_t)PIN_I2S_DSDI,   /* MCU → ES8311 DSDIN（放音） */
            .din  = (gpio_num_t)PIN_I2S_ASDO,   /* ES8311 ASDOUT → MCU（录音） */
            .invert_flags = { false, false, false },
        },
    };

    err = i2s_channel_init_std_mode(s_tx, &std_cfg);
    if (err == ESP_OK) {
        err = i2s_channel_init_std_mode(s_rx, &std_cfg);
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "I²S std 模式初始化失败: %s", esp_err_to_name(err));
        return err;
    }
    return ESP_OK;
}

/* ═════════ 官方 esp_codec_dev 接管 ES8311（xiaozhi 同款流程） ═════════ */

/**
 * @brief 组装官方组件三接口 + 打开设备
 * @note  对照 xiaozhi Es8311AudioCodec 构造函数 + UpdateDeviceState()：
 *          i2s_data_if（挂现成 I²S 通道）→ i2c_ctrl_if（挂主总线 0x18）
 *          → es8311_codec_new（use_mclk=true）→ esp_codec_dev_new/open。
 *        open 内部：官方 ES8311 驱动写全套寄存器 + 使能 I²S 通道。
 */
static esp_err_t codec_dev_start(void)
{
    /* 1. I²S 数据接口（xiaozhi: audio_codec_new_i2s_data） */
    audio_codec_i2s_cfg_t i2s_cfg = {
        .port      = I2S_NUM_0,
        .rx_handle = s_rx,
        .tx_handle = s_tx,
    };
    s_data_if = audio_codec_new_i2s_data(&i2s_cfg);
    if (s_data_if == NULL) {
        ESP_LOGE(TAG, "audio_codec_new_i2s_data 失败");
        return ESP_FAIL;
    }

    /* 2. I²C 控制接口：直接挂主总线（xiaozhi: audio_codec_new_i2c_ctrl）。
     *    官方内部 i2c_master_bus_add_device(0x18) —— IDF 允许同地址多设备句柄，
     *    与本层 dump_regs 用的 bsp_i2c 句柄互不干扰。
     *    🔴 地址必须传 8 位格式（0x30）：官方 ctrl 层内部 addr>>1 还原成 7 位 0x18；
     *       传 7 位 0x18 会被打到 0x0C，芯片无应答。 */
    audio_codec_i2c_cfg_t i2c_cfg = {
        .port      = 0,
        .addr      = (uint8_t)(AUDIO_I2C_ADDR << 1),   /* 0x18(7位) → 0x30(8位) */
        .bus_handle = bsp_i2c_main_bus_handle(),
    };
    s_ctrl_if = audio_codec_new_i2c_ctrl(&i2c_cfg);
    if (s_ctrl_if == NULL) {
        ESP_LOGE(TAG, "audio_codec_new_i2c_ctrl 失败");
        return ESP_FAIL;
    }

    /* 3. ES8311 编解码器实例（xiaozhi: es8311_codec_new）
     *    use_mclk=true ⇒ REG01 bit7=0，MCLK 从 GPIO43 引脚进（256×Fs）。
     *    pa_pin=-1：NS4150B 功放由本层 amp_enable()（★D56=PIN_AMP_EN=GPIO45；D55 旧板才是 GPIO44，勿抄错）控制，不交给组件。 */
    s_gpio_if = audio_codec_new_gpio();
    if (s_gpio_if == NULL) {
        ESP_LOGE(TAG, "audio_codec_new_gpio 失败");
        return ESP_FAIL;
    }
    es8311_codec_cfg_t es_cfg = {
        .ctrl_if    = s_ctrl_if,
        .gpio_if    = s_gpio_if,
        .codec_mode = ESP_CODEC_DEV_WORK_MODE_BOTH,
        .pa_pin     = -1,
        .use_mclk   = (AUDIO_MCLK_GPIO >= 0),
        /* ★ v0.3.17 切断 ADC→DAC 的内部参考串扰（官方 REG44 0x58→0x08）。
         *   KWS 全程录音、MIC 前级 24dB，共用参考时 MIC 噪声会调制 DAC 输出，
         *   表现为播放时持续的「嘶」。本项目录音只取左声道，右声道空着无影响。 */
        .no_dac_ref = true,
        .hw_gain    = {
            .pa_voltage        = 5.0f,   /* NS4150B 供电 5VB */
            .codec_dac_voltage = 3.3f,
        },
    };
    s_codec_if = es8311_codec_new(&es_cfg);
    if (s_codec_if == NULL) {
        ESP_LOGE(TAG, "es8311_codec_new 失败");
        return ESP_FAIL;
    }

    /* 4. 设备句柄 + 打开（xiaozhi: esp_codec_dev_new + open）
     *    立体声帧 open：数据通路仍是 16bit 双 slot 原始帧（与旧版逐字节一致），
     *    左 slot 提取/右 slot 填充沿用既有代码，KWS 与诊断页零改动。 */
    esp_codec_dev_cfg_t dev_cfg = {
        .dev_type = ESP_CODEC_DEV_TYPE_IN_OUT,
        .codec_if = s_codec_if,
        .data_if  = s_data_if,
    };
    s_dev = esp_codec_dev_new(&dev_cfg);
    if (s_dev == NULL) {
        ESP_LOGE(TAG, "esp_codec_dev_new 失败");
        return ESP_FAIL;
    }
    esp_codec_dev_sample_info_t fs = {
        .bits_per_sample = 16,
        .channel         = 2,      /* 原始立体声帧；单声道提取在 mic_read/play 里做 */
        .sample_rate     = AUDIO_SAMPLE_RATE_HZ,
        .mclk_multiple   = AUDIO_MCLK_DIV,   /* 256 → 官方按 256×Fs 查系数表 */
    };
    esp_err_t err = esp_codec_dev_open(s_dev, &fs);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_codec_dev_open 失败: %s", esp_err_to_name(err));
        return err;
    }

    /* ★ v0.3.37：重做音量曲线（春哥 11-28「20% 以下没音量，正常 0% 才静音、
     *   5% 要有声很小，5~100% 阶梯均匀」）。
     *   v0.3.36 的坑：0% 占位点填了 -47.6dB，导致 1~20% 插值全落在 -40dB 以下，
     *   加上 v0.3.35 在设置页 `if (v>=20)` 主动跳过试听 beep ⇒ 20% 以下彻底没声。
     *   新曲线：dB 从 5%(-30dB) 到 100%(0dB) 严格线性 ⇒ 感知响度均匀递增；
     *     0% 官方硬编码 -96dB 静音；1~4% 由 0% 占位点(-40)插值到 5%(-33.6)，
     *     是一段"很小但能听"的过渡，不再是死区。
     *   ⚠️ es8311_set_vol 里 db_value -= hw_gain，本机 hw_gain=20log10(3.3/5.0)=-3.61dB，
     *      所以曲线 dB 要比目标衰减再低 3.61dB，100% 才恰好 0dB(reg 0xBF) 不削顶。
     *   ⚠️ reg = (db + 95.5)*2（官方 vol_range 0x0@-95.5dB / 0xFF@+32dB）。
     */
    static esp_codec_dev_vol_map_t k_vol_curve[] = {
        {  0, -40.0f},   /* 占位：0% 官方强制静音；此值让 1~4% 从很小平滑进入 5% */
        {  5, -33.6f},   /* 实际 -30dB：很小但清晰可听 */
        { 25, -27.3f},   /* 实际 -23.7dB */
        { 50, -19.4f},   /* 实际 -15.8dB */
        { 75, -11.5f},   /* 实际  -7.9dB */
        {100,  -3.6f},   /* 实际   0dB = REG32 0xBF，满幅不削顶 */
    };
    esp_codec_dev_vol_curve_t curve = {
        .vol_map = k_vol_curve,
        .count   = (int)(sizeof(k_vol_curve) / sizeof(k_vol_curve[0])),
    };
    int cr = esp_codec_dev_set_vol_curve(s_dev, &curve);
    if (cr != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "自定义音量曲线设置失败: %d（退回官方曲线，音量范围仍会偏）", cr);
    } else {
        ESP_LOGI(TAG, "音量曲线已换成 6 点感知折线（0%静音 / 100%=0dB 不削顶）");
    }
    return ESP_OK;
}

/* ═════════ 对外接口 ═════════ */

esp_err_t bsp_audio_init(void)
{
    if (s_ready) {
        return ESP_OK;
    }

    /* ① 先确认编码器在总线上：不在就别去建 I²S，省得报了错还占资源 */
    if (!bsp_i2c_main_probe(AUDIO_I2C_ADDR)) {
        ESP_LOGW(TAG, "ES8311(0x%02X) 无应答 —— 未贴片或 I²C 故障，音频不可用",
                 AUDIO_I2C_ADDR);
        return ESP_ERR_NOT_FOUND;
    }

    /* ② I²S 通道建好（不使能，交给官方 open） */
    esp_err_t err = i2s_bring_up();
    if (err != ESP_OK) {
        return err;
    }

    /* ③ 官方 esp_codec_dev 接管 ES8311（寄存器序列/时钟/格式全官方） */
    err = codec_dev_start();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ES8311 官方组件初始化失败，音频不可用");
        return err;
    }

    /* ④ 音量与增益：走官方 API（esp_codec_dev_set_out_vol / set_in_gain） */
    bsp_audio_set_volume_pct(AUDIO_VOLUME_PCT);
    bsp_audio_set_mic_gain_db(AUDIO_MIC_GAIN_DB);

    s_ready = true;
    /* ★ v0.3.14 音量优先用 NVS 里用户调过的值（春哥：「太大了好吵」） */
    {
        nvs_handle_t h;
        uint8_t v = 0;
        if (nvs_open("audio", NVS_READONLY, &h) == ESP_OK) {
            if (nvs_get_u8(h, "vol", &v) == ESP_OK && v <= 100) {
                /* v0.3.31：下限已撤销，NVS 里 0~100 的值一律照用（含 0% 静音档） */
                bsp_audio_set_volume_pct(v);
                ESP_LOGI(TAG, "音量从 NVS 恢复：%d%%", v);
            }
            nvs_close(h);
        }
    }
    /* 🔴 v0.3.17 开机尖叫的根治点（详见文件头 @section）：
     *   open 已经把 I²S TX 使能，DMA 里装的是未初始化的堆内存（满幅随机数），
     *   要 90ms 才能播完。这里先 mute DAC 再显式写 300ms 零（>3 倍 DMA 深度），
     *   保证此后队列里永远是零 —— 任何时刻开功放都不会再放出垃圾。
     *   注意顺序：**先 mute 再冲**，否则冲的过程本身会被功放听到。 */
    esp_codec_dev_set_out_mute(s_dev, true);
    i2s_zero_ms(300);

    ESP_LOGI(TAG, "音频就绪（官方 esp_codec_dev）：ES8311 0x%02X / I²S %dHz 16bit / "
             "音量 %d%% / MIC %ddB / DAC 已静音 + DMA 已冲零",
             AUDIO_I2C_ADDR, AUDIO_SAMPLE_RATE_HZ, s_vol_pct, s_mic_gain_db);
    return ESP_OK;
}

void bsp_audio_deinit(void)
{
    amp_enable(false);
    if (s_dev) {
        esp_codec_dev_close(s_dev);      /* 官方：关编码器 + disable I²S 通道 */
        esp_codec_dev_delete(s_dev);
        s_dev = NULL;
    }
    if (s_codec_if) { audio_codec_delete_codec_if(s_codec_if); s_codec_if = NULL; }
    if (s_ctrl_if)  { audio_codec_delete_ctrl_if(s_ctrl_if);   s_ctrl_if  = NULL; }
    if (s_gpio_if)  { audio_codec_delete_gpio_if(s_gpio_if);   s_gpio_if  = NULL; }
    if (s_data_if)  { audio_codec_delete_data_if(s_data_if);   s_data_if  = NULL; }
    if (s_tx) {
        i2s_del_channel(s_tx);
        s_tx = NULL;
    }
    if (s_rx) {
        i2s_del_channel(s_rx);
        s_rx = NULL;
    }
    s_ready = false;
}

bool bsp_audio_ready(void)
{
    return s_ready;
}

esp_err_t bsp_audio_mic_read(int16_t *dst, size_t samples, uint32_t timeout_ms)
{
    if (!s_ready || dst == NULL || samples == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    int16_t chunk[AUDIO_CHUNK_FRAMES * 2];   /* 立体声帧：L/R 交错 */
    size_t  got = 0;
    const TickType_t tmo = (timeout_ms == 0) ? portMAX_DELAY : pdMS_TO_TICKS(timeout_ms);

    while (got < samples) {
        size_t want = samples - got;
        if (want > AUDIO_CHUNK_FRAMES) {
            want = AUDIO_CHUNK_FRAMES;
        }
        size_t bytes_read = 0;
        esp_err_t err = i2s_channel_read(s_rx, chunk, want * 2 * sizeof(int16_t),
                                         &bytes_read, tmo);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "I²S 读超时/出错: %s（已取 %u 点）", esp_err_to_name(err), (unsigned)got);
            return err;
        }
        const size_t frames = bytes_read / (2 * sizeof(int16_t));
        for (size_t i = 0; i < frames; i++) {
            dst[got + i] = chunk[i * 2];     /* ES8311 单声道数据在左 slot */
            /* ★ v0.13.6 声道诊断：两路能量/峰值统计，语音测试页分开展示 */
            const int32_t l = chunk[i * 2], r = chunk[i * 2 + 1];
            s_lr_l2 += (double)l * l;
            s_lr_r2 += (double)r * r;
            const int32_t al = (l < 0) ? -l : l, ar = (r < 0) ? -r : r;
            if (al > s_lr_lmax) { s_lr_lmax = al; }
            if (ar > s_lr_rmax) { s_lr_rmax = ar; }
            s_lr_n++;
        }
        got += frames;
        if (frames == 0) {
            break;                            /* 防死循环 */
        }
    }
    return (got == samples) ? ESP_OK : ESP_ERR_TIMEOUT;
}

/* ★ v0.3.26 播放结束后清空 RX 积压（见 bsp_audio.h 的说明）。
 *   RX 与 TX 是两条独立 DMA 通道，播放时没人读 RX，环形缓冲里那 ~90ms
 *   全是喇叭自己的声音；不丢掉，识别任务会先"听见"自己刚说的话。 */
void bsp_audio_rx_flush(void)
{
    if (!s_ready || s_rx == NULL) {
        return;
    }
    int16_t chunk[AUDIO_CHUNK_FRAMES * 2];
    for (int i = 0; i < 32; i++) {              /* 32×15ms ≈ 480ms，防死循环 */
        size_t got = 0;
        const esp_err_t err = i2s_channel_read(s_rx, chunk, sizeof(chunk), &got, 0);
        if (err != ESP_OK || got == 0) {
            break;                              /* 读空 / 超时 → 已经干净 */
        }
    }
}

void bsp_audio_mic_lr_stats(float *l_db, float *r_db, int32_t *l_pk, int32_t *r_pk)
{
    const uint32_t n = s_lr_n;
    if (l_db) { *l_db = (n > 0) ? (float)log(s_lr_l2 / n + 1.0) : 0.0f; }
    if (r_db) { *r_db = (n > 0) ? (float)log(s_lr_r2 / n + 1.0) : 0.0f; }
    if (l_pk) { *l_pk = s_lr_lmax; }
    if (r_pk) { *r_pk = s_lr_rmax; }
    s_lr_l2 = s_lr_r2 = 0.0;
    s_lr_lmax = s_lr_rmax = 0;
    s_lr_n = 0;
}

esp_err_t bsp_audio_play(const int16_t *src, size_t samples)
{
    if (!s_ready || src == NULL || samples == 0) {
        return ESP_ERR_INVALID_STATE;
    }

    int16_t chunk[AUDIO_CHUNK_FRAMES * 2];
    size_t  sent = 0;

    while (sent < samples) {
        size_t n = samples - sent;
        if (n > AUDIO_CHUNK_FRAMES) {
            n = AUDIO_CHUNK_FRAMES;
        }
        for (size_t i = 0; i < n; i++) {
            chunk[i * 2]     = src[sent + i];
            chunk[i * 2 + 1] = src[sent + i];
        }
        size_t written = 0;
        esp_err_t err = i2s_channel_write(s_tx, chunk, n * 2 * sizeof(int16_t),
                                          &written, portMAX_DELAY);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "I²S 写失败: %s", esp_err_to_name(err));
            return err;
        }
        sent += written / (2 * sizeof(int16_t));
    }
    return ESP_OK;
}

/* 显式写 ms 毫秒零到 I²S。存在的理由：DMA 是环形缓冲，只有写进去的零才算数，
 * 干等 vTaskDelay 并不会清掉队列里已有的音频数据。 */
static void i2s_zero_ms(uint16_t ms)
{
    if (s_tx == NULL) {
        return;
    }
    const size_t total = ((size_t)AUDIO_SAMPLE_RATE_HZ * ms) / 1000;
    int16_t chunk[AUDIO_CHUNK_FRAMES * 2];
    memset(chunk, 0, sizeof(chunk));
    size_t done = 0;
    while (done < total) {
        size_t n = total - done;
        if (n > AUDIO_CHUNK_FRAMES) {
            n = AUDIO_CHUNK_FRAMES;
        }
        size_t written = 0;
        if (i2s_channel_write(s_tx, chunk, n * 2 * sizeof(int16_t), &written,
                              pdMS_TO_TICKS(300)) != ESP_OK) {
            break;
        }
        if (written == 0) {
            break;
        }
        done += written / (2 * sizeof(int16_t));
    }
}

/* ★ v0.3.17 唯一允许的开功放路径。三步顺序不可换：
 *   ① 解 DAC 静音（此前队列已被零填满，解静音不会出声）
 *   ② 用零填满建立期（DAC 模拟级建立 + I²S 时钟稳定，不是空等）
 *   ③ 最后开 AMPEN —— 此时功放输入确定是 0V，不会放任何冲击 */
void bsp_audio_amp_on(void)
{
    /* ★ v0.3.33 播放开始就立标志：整个发声期间 KWS 必须丢弃采样 */
    s_speaker_busy = true;
    if (s_dev != NULL) {
        esp_codec_dev_set_out_mute(s_dev, false);
    }
    i2s_zero_ms(AUDIO_AMP_SETTLE_MS);
    amp_enable(true);
}

/* ★ v0.3.17 唯一允许的关功放路径。顺序：
 *   ① 灌 100ms 零 —— 大于 DMA 深度(90ms)，写完时队列里 100% 是零，
 *      既让尾音自然播完（不硬切），又把队列恢复到"干净"状态给下一次用
 *   ② 关 AMPEN（输入是 0V，无 pop）
 *   ③ 静音 DAC（关掉模拟输出，彻底消除静态底噪） */
void bsp_audio_amp_off(void)
{
    i2s_zero_ms(100);
    amp_enable(false);
    if (s_dev != NULL) {
        esp_codec_dev_set_out_mute(s_dev, true);
    }

    /* ★ v0.3.32 所有发声路径统一打静默 + 清 RX 积压。
     *   amp_off() 是 chime / beep / 语音 clip / diag 的唯一公共出口，
     *   在这里打点才能保证"只要喇叭响过，KWS 就一定静默"。
     *   ① rx_flush：丢掉这 100ms 零填充期间 RX 里残留的喇叭尾音；
     *   ② 时间戳：静默 VOICE_ECHO_MUTE_MS 覆盖尾音 + 房间混响。
     *   voice.c 里原有的同样两步保留（幂等，不冲突），双保险。 */
    bsp_audio_rx_flush();
    s_speaker_mute_until_us = esp_timer_get_time() + (int64_t)VOICE_ECHO_MUTE_MS * 1000;
    s_speaker_busy = false;
    ESP_LOGI(TAG, "@@SPKMUTE 静默 %dms（防喇叭回声自激）", VOICE_ECHO_MUTE_MS);
}

bool bsp_audio_speaker_cooldown(void)
{
    return s_speaker_busy || (esp_timer_get_time() < s_speaker_mute_until_us);
}

esp_err_t bsp_audio_beep(uint16_t freq_hz, uint16_t ms)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (freq_hz == 0 || freq_hz >= AUDIO_SAMPLE_RATE_HZ / 2) {
        return ESP_ERR_INVALID_ARG;
    }

    const size_t total = ((size_t)AUDIO_SAMPLE_RATE_HZ * ms) / 1000;
    if (total == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    size_t fade = ((size_t)AUDIO_SAMPLE_RATE_HZ * 3) / 1000;   /* 3ms 淡入淡出 */
    if (fade * 2 > total) {
        fade = total / 2;
    }

    /* ★ v0.3.17 统一时序：解静音 → 零填建立期 → 开功放 */
    bsp_audio_amp_on();

    /* 32 位相位累加器：块与块之间相位连续，不会每块爆一次 */
    const uint32_t step = (uint32_t)(((uint64_t)freq_hz << 32) / AUDIO_SAMPLE_RATE_HZ);
    uint32_t phase = 0;
    int16_t  chunk[AUDIO_CHUNK_FRAMES];
    size_t   done = 0;
    esp_err_t ret = ESP_OK;

    /* 幅度取满量程的 1/4：够响又不至于被 NS4150B 削顶 */
    const float amp = 8191.0f;

    while (done < total) {
        size_t n = total - done;
        if (n > AUDIO_CHUNK_FRAMES) {
            n = AUDIO_CHUNK_FRAMES;
        }
        for (size_t i = 0; i < n; i++) {
            phase += step;
            float s = sinf((float)((double)phase * 2.0 * M_PI / 4294967296.0));
            /* ★ v0.3.15 首尾各 3ms 淡入淡出：原来直接截断，播完相位不为 0
             *   ⇒ 扬声器"嗒"一声（春哥说的"播放时旁边还有噪音"里的一种）。 */
            const size_t idx = done + i;
            float env = 1.0f;
            if (idx < fade) {
                env = (float)idx / (float)fade;
            } else if (total - idx < fade) {
                env = (float)(total - idx) / (float)fade;
            }
            chunk[i] = (int16_t)(s * amp * env);
        }
        ret = bsp_audio_play(chunk, n);
        if (ret != ESP_OK) {
            break;
        }
        done += n;
    }

    /* ★ v0.3.17 统一时序：灌满 100ms 零 → 关功放 → 静音 DAC */
    bsp_audio_amp_off();
    return ret;
}

/* ───────── 提示音词表（audio_chime_t）─────────
 * 每条 = 最多 3 段正弦（0 表示段不存在）+ 段间静音 gap。
 * 选型原则见 bsp_audio.h：危险=高频急促连响，确认=单短，接受/拒绝=上行/下行。
 * ★ 幅度沿用 beep 的 1/4 满量程：够响且不被 NS4150B 削顶。 */
typedef struct {
    uint16_t freq[3];       /* 各段频率（0 = 该段不播） */
    uint16_t ms[3];         /* 各段时长 */
    uint16_t gap_ms;        /* 段间静音 */
} chime_def_t;

static const chime_def_t k_chimes[AUDIO_CHIME_MAX] = {
    /* BOOT   开机完成：上行两音 880→1320（★ v0.3.17 从 1500→2300 降下来：
     *        原频率在 2~2.3kHz，正是人耳最敏感段，配 45% 幅度后是柔和"叮咚"）*/
    [AUDIO_CHIME_BOOT]   = { { 880,  1320, 0    }, { 90, 140, 0   }, 45  },
    /* OK     确认：单短音 */
    [AUDIO_CHIME_OK]     = { { 1800, 0,    0    }, { 60, 0,   0   }, 0   },
    /* NACK   没听懂：低音两短 */
    [AUDIO_CHIME_NACK]   = { { 700,  700,  0    }, { 90, 90,  0   }, 100 },
    /* ESTOP  急停：急促三连（全表最刺耳） */
    [AUDIO_CHIME_ESTOP]  = { { 2400, 2400, 2400 }, { 100, 100, 100 }, 80 },
    /* RESUME 起步/解除：上行两音 */
    [AUDIO_CHIME_RESUME] = { { 1000, 1800, 0    }, { 60, 90,  0   }, 40  },
    /* STOP   停车：下行两音 */
    [AUDIO_CHIME_STOP]   = { { 1600, 900,  0    }, { 60, 100, 0   }, 40  },
    /* LOWBAT 低电：慢三连 */
    [AUDIO_CHIME_LOWBAT] = { { 900,  900,  900  }, { 200, 200, 200 }, 250 },
    /* POWOFF 关机：下行两音 */
    [AUDIO_CHIME_POWOFF] = { { 1400, 700,  0    }, { 80, 150, 0   }, 40  },
};

/** 播一段带 3ms 淡入淡出的正弦（段间/首尾不爆音），phase 跨段连续
 *  @param amp_pct 幅度百分比（相对 1/4 满量程）。★ v0.3.17 开机音单独压低：
 *         BOOT 用 45%，别的提示音用 100% —— 用户明确说开机音"吓死人"。 */
static esp_err_t chime_seg(uint16_t freq_hz, uint16_t ms, uint32_t *phase, int amp_pct)
{
    const size_t total = ((size_t)AUDIO_SAMPLE_RATE_HZ * ms) / 1000;
    if (total == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    /* 淡入淡出窗：3ms，不够一半时长时取一半 */
    size_t fade = ((size_t)AUDIO_SAMPLE_RATE_HZ * 3) / 1000;
    if (fade * 2 > total) {
        fade = total / 2;
    }
    const uint32_t step = (uint32_t)(((uint64_t)freq_hz << 32) / AUDIO_SAMPLE_RATE_HZ);
    float amp = 8191.0f;                    /* 与 beep 同：1/4 满量程 */
    amp = amp * (float)amp_pct / 100.0f;    /* ★ v0.3.17 按 pct 缩放 */
    int16_t chunk[AUDIO_CHUNK_FRAMES];
    size_t done = 0;
    esp_err_t ret = ESP_OK;

    while (done < total) {
        size_t n = total - done;
        if (n > AUDIO_CHUNK_FRAMES) {
            n = AUDIO_CHUNK_FRAMES;
        }
        for (size_t i = 0; i < n; i++) {
            *phase += step;
            float s = sinf((float)((double)*phase * 2.0 * M_PI / 4294967296.0));
            size_t idx = done + i;                       /* 全局帧号 */
            float g = 1.0f;
            if (idx < fade) {
                g = (float)idx / (float)fade;            /* 淡入 */
            } else if (idx >= total - fade) {
                g = (float)(total - idx) / (float)fade;  /* 淡出 */
            }
            chunk[i] = (int16_t)(s * amp * g);
        }
        ret = bsp_audio_play(chunk, n);
        if (ret != ESP_OK) {
            return ret;
        }
        done += n;
    }
    return ESP_OK;
}

/** 播 gap 毫秒静音（写零而不是空等：I²S DMA 不停，避免重复最后一帧出杂音） */
static esp_err_t chime_silence(uint16_t ms)
{
    const size_t total = ((size_t)AUDIO_SAMPLE_RATE_HZ * ms) / 1000;
    int16_t chunk[AUDIO_CHUNK_FRAMES];
    memset(chunk, 0, sizeof(chunk));
    size_t done = 0;
    while (done < total) {
        size_t n = total - done;
        if (n > AUDIO_CHUNK_FRAMES) {
            n = AUDIO_CHUNK_FRAMES;
        }
        esp_err_t ret = bsp_audio_play(chunk, n);
        if (ret != ESP_OK) {
            return ret;
        }
        done += n;
    }
    return ESP_OK;
}

/* ★ v0.3.30 喇叭底噪 5 段阶梯自检（春哥 2026-11-27 令）
 *
 * 背景：春哥实测「每个音量段都有噪声，音量越大噪声越大」。
 *   这句话本身就把范围收窄了 —— 数字音量（REG32）在 DAC 之前，
 *   如果噪声来自 DAC 之后（功放自噪、5VB 纹波），调音量时它**不该变**；
 *   既然它随音量一起变，噪声要么在数字数据里，要么在 DAC 自身/其后的
 *   信号相关失真里。光靠推理分不开，所以做成按一次听 5 段：
 *
 *   ① 功放开 + DAC 硬静音 + 数字零 1.0s
 *        有声 ⇒ 与 DAC、数据、音量全无关 = 功放/5VB 自身底噪（只能改硬件）
 *   ② 功放开 + DAC 解除静音 + 数字零 1.0s
 *        ① 干净而 ② 有声 ⇒ ES8311 DAC 自噪 / MCLK-BCLK 时钟质量问题
 *   ③ 1kHz 正弦 -12dBFS 1.0s（与提示音同幅度）
 *        这里才嘶 ⇒ 信号相关：功放削顶 / 5VB 被音频电流拉跌
 *   ④ 1kHz 正弦 -32dBFS 1.0s（小 20dB）
 *        ④ 也嘶 ⇒ 不是削顶，是模拟级底噪跟着 D 类开关一起被调制
 *   ⑤ 收尾静音 0.6s —— 看尾巴有没有残留
 *
 * ⚠️ 正弦是数字算出来的，16bit 量化噪声 ≤ -90dBFS，任何音量下都听不见；
 *    所以只要正弦段有"沙"，就一定不是素材、不是量化，而是模拟级。
 * ⚠️ 本测试**按当前音量**播（日志里有百分比）。要判得准，先把音量调到
 *    你觉得噪声最明显的那一档，再进来点试听。
 */
/* ★ v0.3.43 逐段诊断音：一段一次 amp_on/off，播完即停，可被 UI 逐段反复调用。
 *   段号语义见 bsp_audio.h 的 audio_diag_seg_t。段 4/5 是真实语音，在 voice 层。 */
esp_err_t bsp_audio_diag_seg(int seg)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (seg < 0 || seg >= AUDIO_DIAG_SEG_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    static const char *const k_name[] = {
        "0 功放开+DAC静音+零", "1 DAC开+零",
        "2 1kHz -32dBFS", "3 1kHz -12dBFS"
    };
    ESP_LOGW(TAG, "@@DIAGPLAY seg=%d %s（当前音量 %d%%）", seg,
             k_name[seg], s_vol_pct);

    /* amp_on 已按铁律做了「解静音→灌零建立→开 AMPEN」三步；
     * 段 0 要在功放开之后再把 DAC 硬静音，才测得到纯功放/5VB 底噪。 */
    bsp_audio_amp_on();
    esp_err_t ret = ESP_OK;
    uint32_t phase = 0;

    switch (seg) {
    case AUDIO_DIAG_SEG_SILENT:
        if (s_dev != NULL) {
            esp_codec_dev_set_out_mute(s_dev, true);   /* DAC 静音，数据仍为零 */
        }
        i2s_zero_ms(1000);
        break;
    case AUDIO_DIAG_SEG_DAC0:
        /* amp_on 已解除静音，数据全零 → 听 DAC/时钟自噪 */
        i2s_zero_ms(1000);
        break;
    case AUDIO_DIAG_SEG_TONE_LO:
        ret = chime_seg(1000, 1000, &phase, 10);       /* -32dBFS：小信号 */
        break;
    case AUDIO_DIAG_SEG_TONE_HI:
        ret = chime_seg(1000, 1000, &phase, 100);      /* -12dBFS：大信号 */
        break;
    default:
        ret = ESP_ERR_INVALID_ARG;
        break;
    }

    /* amp_off 会统一静音 DAC + 关功放 + 清 RX + 打回采静默戳；
     * 段 0 留下的 DAC 静音状态随之归位，不影响后续任何发声。 */
    bsp_audio_amp_off();
    return ret;
}

/* v0.3.43：连播版退化为逐段函数的包装，保留给 BLE/旧调用点，不再手写四遍。 */
esp_err_t bsp_audio_diag_tone(void)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    ESP_LOGW(TAG, "@@DIAG 开始 4 段阶梯自检（当前音量 %d%%）", s_vol_pct);
    static const int k_order[] = {
        AUDIO_DIAG_SEG_SILENT, AUDIO_DIAG_SEG_DAC0,
        AUDIO_DIAG_SEG_TONE_HI, AUDIO_DIAG_SEG_TONE_LO
    };
    esp_err_t ret = ESP_OK;
    for (size_t i = 0; i < sizeof(k_order) / sizeof(k_order[0]) && ret == ESP_OK; i++) {
        ret = bsp_audio_diag_seg(k_order[i]);
    }
    ESP_LOGW(TAG, "@@DIAG 结束（哪段有沙请记段号）");
    return ret;
}

esp_err_t bsp_audio_chime(audio_chime_t id)
{
    if (!s_ready) {
        return ESP_ERR_INVALID_STATE;
    }
    if (id < 0 || id >= AUDIO_CHIME_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    const chime_def_t *c = &k_chimes[id];

    /* ★ v0.20.3 诊断日志：排查"后面没声音"。每次播音都留痕——
     *   有这行日志=固件确实播了；没这行=调用方根本没触发（比如触摸没对准按错）。 */
    ESP_LOGI(TAG, "@@CHIME id=%d %uHz×%ums amp=on", (int)id,
             (unsigned)c->freq[0], (unsigned)c->ms[0]);
    bsp_audio_amp_on();

    uint32_t phase = 0;
    esp_err_t ret = ESP_OK;
    for (int seg = 0; seg < 3 && ret == ESP_OK; seg++) {
        if (c->freq[seg] == 0) {
            break;
        }
        /* 开机音幅度 45%（用户反馈"很尖叫、吓死人"），其余 100% */
        /* v0.3.33：关机音 POWOFF 也从 100% 降到 45%（1400Hz 满幅听着像尖叫，春哥反馈） */
        const int pct = ((id == AUDIO_CHIME_BOOT) || (id == AUDIO_CHIME_POWOFF)) ? 45 : 100;
        ret = chime_seg(c->freq[seg], c->ms[seg], &phase, pct);
        if (ret == ESP_OK && seg < 2 && c->freq[seg + 1] != 0 && c->gap_ms > 0) {
            ret = chime_silence(c->gap_ms);
        }
    }

    bsp_audio_amp_off();
    return ret;
}

esp_err_t bsp_audio_set_mic_gain_db(uint8_t db)
{
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 官方 esp_codec_dev_set_in_gain：内部按 6dB 档落到 REG16[2:0] */
    int err = esp_codec_dev_set_in_gain(s_dev, (float)db);
    if (err == ESP_CODEC_DEV_OK) {
        s_mic_gain_db = db;
        ESP_LOGI(TAG, "MIC 增益 → %ddB（官方组件）", db);
        return ESP_OK;
    }
    ESP_LOGE(TAG, "esp_codec_dev_set_in_gain(%d) 失败: %d", db, err);
    return ESP_FAIL;
}

uint8_t bsp_audio_get_volume_pct(void)
{
    return s_vol_pct;
}

esp_err_t bsp_audio_save_volume(void)
{
    nvs_handle_t h;
    esp_err_t e = nvs_open("audio", NVS_READWRITE, &h);
    if (e != ESP_OK) {
        ESP_LOGW(TAG, "NVS 打开失败，音量只在本次生效（%s）", esp_err_to_name(e));
        return e;
    }
    e = nvs_set_u8(h, "vol", s_vol_pct);
    if (e == ESP_OK) {
        e = nvs_commit(h);
    }
    nvs_close(h);
    if (e == ESP_OK) {
        ESP_LOGI(TAG, "音量 %d%% 已存 NVS", s_vol_pct);
    }
    return e;
}

esp_err_t bsp_audio_set_volume_pct(uint8_t pct)
{
    if (pct > 100) {
        pct = 100;
    }
    /* v0.3.31：下限撤销（现为 0），uint8_t 无需再钳下限；只需钳上限 100 */
    if (s_dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    /* 官方 esp_codec_dev_set_out_vol：0~100 → vol_curve → REG32 */
    int err = esp_codec_dev_set_out_vol(s_dev, (int)pct);
    if (err == ESP_CODEC_DEV_OK) {
        s_vol_pct = pct;
        ESP_LOGD(TAG, "音量 → %d%%（官方组件）", pct);
        return ESP_OK;
    }
    ESP_LOGE(TAG, "esp_codec_dev_set_out_vol(%d) 失败: %d", pct, err);
    return ESP_FAIL;
}

void bsp_audio_dump_regs(void)
{
    static const uint8_t regs[] = {
        ES8311_RESET_REG00, ES8311_CLK_MANAGER_REG01, ES8311_CLK_MANAGER_REG02,
        ES8311_CLK_MANAGER_REG03, ES8311_CLK_MANAGER_REG04, ES8311_CLK_MANAGER_REG05,
        ES8311_CLK_MANAGER_REG06, ES8311_CLK_MANAGER_REG07, ES8311_CLK_MANAGER_REG08,
        ES8311_SDPIN_REG09, ES8311_SDPOUT_REG0A, ES8311_ADC_REG16,
        ES8311_DAC_REG32,
    };
    char line[128];
    int  pos = 0;

    ESP_LOGI(TAG, "──── ES8311 寄存器回读（官方组件配置后） ────");
    for (size_t i = 0; i < sizeof(regs); i++) {
        uint8_t v = 0;
        if (es_read(regs[i], &v) != ESP_OK) {
            ESP_LOGE(TAG, "读 0x%02X 失败（I²C 断了？）", regs[i]);
            return;
        }
        pos += snprintf(line + pos, sizeof(line) - (size_t)pos, "%02X=%02X ", regs[i], v);
        if (pos > 90) {
            ESP_LOGI(TAG, "%s", line);
            pos = 0;
            line[0] = '\0';
        }
    }
    if (pos > 0) {
        ESP_LOGI(TAG, "%s", line);
    }

    uint8_t v = 0;
    if (es_read(ES8311_CLK_MANAGER_REG01, &v) == ESP_OK) {
        /* 🔴 D56：MCLK=GPIO43 实际输出 256×Fs（外部主时钟）→ REG01 bit7=0 才是正确配置。
         * 旧板（D55）MCLK 悬空才需要 bit7=1 从 BCLK 取时钟，别把两个板搞混。 */
        if ((v & ES8311_REG01_MCLK_SEL_BCLK) == 0) {
            ESP_LOGI(TAG, "MCLK 来源 = MCLK 引脚（正确，D56 GPIO43 输出 256×Fs）");
        } else {
            ESP_LOGE(TAG, "MCLK 来源 = BCLK（★ D56 错误！应为外部 MCLK 引脚，检查 REG01 bit7）");
        }
    }
    if (es_read(ES8311_CHIP_ID1, &v) == ESP_OK) {
        ESP_LOGI(TAG, "CHIP_ID1=0x%02X（ES8311 通常 0x83）", v);
    }
}
