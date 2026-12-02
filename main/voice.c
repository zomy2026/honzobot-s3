/**
 * @file  voice.c
 * @brief 离线语音命令识别 —— 关键词表 + 引擎抽象实现
 *
 * @details 分三块：
 *          1. 词表（k_words[]）：中文 + 拼音双写。中文用于文本注入调试，
 *             拼音串用于 ESP-SR MultiNet（它输出的是无声调拼音单元）。
 *          2. 匹配（voice_match）：先查急停词，再按"最长词优先"逐条比对，
 *             避免「不要前进」被「前进」抢先命中。
 *          3. 分发（voice_inject）：命中即 app_cmd_submit()，
 *             语音层永远不直接碰电机 —— 执行权在命令总线。
 *
 * @note  STUB 引擎不建任务、不开 I²S，只在 BLE 收到 `VOICE <文本>` 时被调用，
 *        因此打开它零风险（不占 PSRAM、不占 CPU）。
 */

#include "voice.h"

#include "app_config.h"
#include "bsp_audio.h"
#include "bsp_io.h"          /* v0.3.0：语音回读需 amp_enable() 开功放 */
#include "voice_clips.h"     /* v0.3.42：提示语后接命令词 */
#include "voice_prompt.h"    /* v0.3.42：训练引导共享前缀「请说」 */
#include "esp_log.h"
#include "esp_timer.h"       /* v0.3.26 播报冷却用单调时钟 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "voice_kws.h"
#include "voice_sr.h"
#include "voice_uart.h"
#include "voice_clips.h"

#include <string.h>
#include <math.h>

static const char *TAG = "voice";

/* ───────── 词表 ─────────
 * 选词原则（写给以后改词的人）：
 *   ① 双字词优先：MultiNet 对 2 音节词识别率最高，单字「停」容易与「听/挺」混；
 *   ② 危险动作给两套：普通停（可恢复）+ 三连停（急停锁存，须喊「前进」解除）；
 *   ③ 拼音串必须与 ESP-SR 命令词配置**逐字一致**，否则永远匹配不上。
 */
typedef struct {
    const char *cn;       /* 中文写法（文本注入 / UI 显示用） */
    const char *py;       /* 无声调拼音串（MultiNet 实际输出） */
    cmd_act_t   act;
    int16_t     arg;
} voice_word_t;

static const voice_word_t k_words[] = {
    /* 急停优先：三连停 = 锁存，必须人工解除 */
    { "停停停",     "ting ting ting",  CMD_ACT_ESTOP,      0 },
    { "急停",       "ji ting",         CMD_ACT_ESTOP,      0 },

    /* 常规动作 */
    { "停车",       "ting che",        CMD_ACT_STOP,       0 },
    { "停止",       "ting zhi",        CMD_ACT_STOP,       0 },
    { "停",         "ting",            CMD_ACT_STOP,       0 },
    { "前进",       "qian jin",        CMD_ACT_FORWARD,    0 },
    { "往前",       "wang qian",       CMD_ACT_FORWARD,    0 },
    { "开始",       "kai shi",         CMD_ACT_FORWARD,    0 },
    { "后退",       "hou tui",         CMD_ACT_BACKWARD,   0 },
    { "倒车",       "dao che",         CMD_ACT_BACKWARD,   0 },
    { "左转",       "zuo zhuan",       CMD_ACT_TURN_LEFT,  0 },
    { "右转",       "you zhuan",       CMD_ACT_TURN_RIGHT, 0 },
    { "加速",       "jia su",          CMD_ACT_SPEED_UP,   0 },
    { "快一点",     "kuai yi dian",    CMD_ACT_SPEED_UP,   0 },
    { "减速",       "jian su",         CMD_ACT_SPEED_DOWN, 0 },
    { "慢一点",     "man yi dian",     CMD_ACT_SPEED_DOWN, 0 },
    /* ★ 2026-11-22 编程场景扩充（与 voice_kws.c 动作表同步） */
    { "巡线",       "xun xian",        CMD_ACT_LINE,       0 },
    { "运行",       "yun xing",        CMD_ACT_RUN,        0 },
    { "执行",       "zhi xing",        CMD_ACT_RUN,        0 },
    { "暂停",       "zan ting",        CMD_ACT_PAUSE,      0 },
};

#define WORD_COUNT  (sizeof(k_words) / sizeof(k_words[0]))

/* ───────── 内部状态 ───────── */

static voice_engine_t s_engine = VOICE_ENGINE_NONE;
static voice_stats_t  s_stats;
static bool           s_inited;
static portMUX_TYPE   s_mux = portMUX_INITIALIZER_UNLOCKED;

/* ★ v0.3.26 播报冷却截止时刻（esp_timer 微秒）。0 = 从没播报过。 */
static volatile int64_t s_echo_mute_until_us;

bool voice_echo_cooldown(void)
{
    /* ★ v0.3.32 两套打点都要查：
     *   ① s_echo_mute_until_us —— voice_post_act() 播命令词时打的（原有）
     *   ② bsp_audio_speaker_cooldown() —— amp_off() 统一打的，覆盖 chime/beep
     *      （STOP / POWOFF / OK 提示音——"关机跳停车"就是这条漏网路径）
     *   漏掉②时，关机提示音一响 KWS 就把喇叭声回采成「停车」（日志命中距离 3）。 */
    return (esp_timer_get_time() < s_echo_mute_until_us) ||
           bsp_audio_speaker_cooldown();
}

/* ───────── 内部工具 ───────── */

/**
 * @brief 忽略大小写与空格的子串查找（"Qian Jin" 也能命中 "qian jin"）
 * @return 命中返回 true
 * @note  只处理 ASCII，中文按字节原样比较（UTF-8 下等价于整词比对）。
 */
static bool contains_ci(const char *hay, const char *needle)
{
    if (hay == NULL || needle == NULL || *needle == '\0') {
        return false;
    }
    const size_t nl = strlen(needle);
    for (const char *p = hay; *p != '\0'; p++) {
        size_t i = 0;
        while (i < nl && p[i] != '\0') {
            char a = p[i];
            char b = needle[i];
            if (a >= 'A' && a <= 'Z') {
                a = (char)(a - 'A' + 'a');
            }
            if (b >= 'A' && b <= 'Z') {
                b = (char)(b - 'A' + 'a');
            }
            if (a != b) {
                break;
            }
            i++;
        }
        if (i == nl) {
            return true;
        }
    }
    return false;
}

/**
 * @brief 在词表里找命中项
 * @param text  识别文本
 * @param by_py true 只在拼音列里找；false 两列都找
 * @return 命中词条指针；无命中 NULL
 * @note  按"先长后短"遍历：三连停 → 停车 → 停，保证长词不被短词抢走。
 *        词表已按长度从长到短人工排序，此处顺序遍历即是优先级。
 */
static const voice_word_t *match_table(const char *text, bool by_py)
{
    const char *key = text;
    /* 跳过前导空白 */
    while (*key == ' ') {
        key++;
    }
    if (*key == '\0') {
        return NULL;
    }

    for (size_t i = 0; i < WORD_COUNT; i++) {
        if (by_py) {
            if (contains_ci(key, k_words[i].py)) {
                return &k_words[i];
            }
        } else {
            if (contains_ci(key, k_words[i].cn) || contains_ci(key, k_words[i].py)) {
                return &k_words[i];
            }
        }
    }
    return NULL;
}

/* ───────── 对外接口 ───────── */

const char *voice_engine_name(voice_engine_t e)
{
    switch (e) {
    case VOICE_ENGINE_NONE:   return "NONE";
    case VOICE_ENGINE_STUB:   return "STUB";
    case VOICE_ENGINE_ESPSR:  return "ESP-SR";
    case VOICE_ENGINE_UART:   return "UART";
    case VOICE_ENGINE_KWS:    return "KWS";
    default:                  return "?";
    }
}

cmd_act_t voice_match(const char *text)
{
    if (text == NULL) {
        return CMD_ACT_NONE;
    }
    /* 先按拼音找（MultiNet 的真实输出格式），再回退到中文（文本注入） */
    const voice_word_t *w = match_table(text, true);
    if (w == NULL) {
        w = match_table(text, false);
    }
    return (w != NULL) ? w->act : CMD_ACT_NONE;
}

#if AUDIO_LOOPBACK_TEST
/**
 * @brief MIC → 喇叭 实时直通（回声）测试
 * @note  目的：一次性判定「板载麦克风是否真的拾音」。
 *        说话能听到自己的声音 = MIC + ES8311 ADC + I²S 全链路活着；
 *        完全听不到、只有底噪 = 麦克风/其供电路径没工作。
 *        20ms 一块，数字增益 ×4，硬限幅防削顶爆音。
 */
static void audio_loopback_task(void *arg)
{
    enum { LB_N = 320 };                 /* 20 ms @ 16 kHz */
    static int16_t buf[LB_N];
    uint32_t tick = 0;

    (void)arg;
    for (;;) {
        if (bsp_audio_mic_read(buf, LB_N, 200) != ESP_OK) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        int64_t acc = 0;
        int32_t pk = 0;
        for (int i = 0; i < LB_N; i++) {
            const int32_t v = buf[i];
            acc += v * v;
            const int32_t a = (v < 0) ? -v : v;
            if (a > pk) { pk = a; }
        }
        const int32_t rms = (int32_t)sqrtf((float)(acc / LB_N));

        for (int i = 0; i < LB_N; i++) {
            int32_t v = (int32_t)buf[i] * 4;      /* 数字补 12dB */
            if (v > 32767) { v = 32767; }
            if (v < -32768) { v = -32768; }
            buf[i] = (int16_t)v;
        }
        bsp_audio_play(buf, LB_N);

        if (++tick >= 50) {                       /* 每约 1s 打一行 */
            tick = 0;
            ESP_LOGW(TAG, "@@LB rms=%ld pk=%ld", (long)rms, (long)pk);
        }
    }
}
#endif

esp_err_t voice_init(void)
{
    memset(&s_stats, 0, sizeof(s_stats));
    s_stats.last_act = CMD_ACT_NONE;

#if AUDIO_LOOPBACK_TEST
    /* 回声直通模式：不启动 KWS，避免两个任务抢同一个 I²S 读通道 */
    s_engine = VOICE_ENGINE_STUB;
    s_inited = true;
    s_stats.ready = true;
    bsp_audio_set_volume_pct(45);
    if (xTaskCreatePinnedToCore(audio_loopback_task, "lb", 4096, NULL, 6, NULL, 1) == pdPASS) {
        ESP_LOGW(TAG, "@@LB 回声直通已启动：对着麦克风说话，喇叭应能听到自己");
    } else {
        ESP_LOGE(TAG, "@@LB 任务创建失败");
    }
    return ESP_OK;
#endif

#if (VOICE_ENGINE_SEL == 0)
    s_engine = VOICE_ENGINE_NONE;
    s_inited = true;
    ESP_LOGI(TAG, "语音关闭（VOICE_ENGINE_SEL=0）");
    return ESP_OK;

#elif (VOICE_ENGINE_SEL == 1)
    s_engine = VOICE_ENGINE_STUB;
    s_inited = true;
    s_stats.ready = true;
    ESP_LOGI(TAG, "语音引擎 = STUB（BLE 发 `VOICE 停` 可验证全链路，%d 条命令词）",
             (int)WORD_COUNT);
    return ESP_OK;

#elif (VOICE_ENGINE_SEL == 2)
    /* 真引擎：真正的模型加载与任务创建放到 voice_task_start()，
     * 因为那一步要读模型分区、需几十 KB 栈，放在 init 里会拖慢启动编排。
     * 这里只标记意图，起不来由 voice_task_start() 降级为 STUB。 */
    s_engine = VOICE_ENGINE_ESPSR;
    s_inited = true;
    ESP_LOGI(TAG, "语音引擎 = ESP-SR（MultiNet 中文命令词，共 %d 条）", (int)WORD_COUNT);
    return ESP_OK;

#elif (VOICE_ENGINE_SEL == 3)
    /* 外挂语音模块：真正的串口初始化与接收任务放到 voice_task_start()，
     * 与 ESPSR 分支同理 —— init 阶段只标记意图，保持启动编排轻。 */
    s_engine = VOICE_ENGINE_UART;
    s_inited = true;
    ESP_LOGI(TAG, "语音引擎 = UART 外挂模块（J%d，共 %d 条命令词）",
             VOICE_UART_PORT, (int)WORD_COUNT);
    return ESP_OK;

#elif (VOICE_ENGINE_SEL == 4)
    /* 板上自研 KWS：用板载 MIC + ES8311 + I²S，引擎级初始化同样后置。 */
    s_engine = VOICE_ENGINE_KWS;
    s_inited = true;
    ESP_LOGI(TAG, "语音引擎 = 板上 KWS（MFCC+DTW，用板载 MIC，%d 个动作）",
             voice_kws_action_count());
    return ESP_OK;

#else
#error "VOICE_ENGINE_SEL 取值非法（只允许 0/1/2/3/4）"
#endif
}

esp_err_t voice_task_start(void)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }

    if (s_engine == VOICE_ENGINE_STUB || s_engine == VOICE_ENGINE_NONE) {
        /* STUB 由 BLE 命令驱动，不需要常驻任务 */
        return ESP_OK;
    }

    if (s_engine == VOICE_ENGINE_UART) {
        /* 外挂模块：开串口 + 建接收任务。
         * ★ 起不来同样降级：模块没插、线接反、波特率不对，都不能影响行车。 */
        esp_err_t uerr = voice_uart_start();
        if (uerr != ESP_OK) {
            ESP_LOGW(TAG, "UART 语音模块启动失败（%s）→ 降级 STUB；"
                          "检查模块是否插在 J%d、Pin2 是否接模块 TX、IO 是否 3.3V",
                     esp_err_to_name(uerr), VOICE_UART_PORT);
            s_engine = VOICE_ENGINE_STUB;
            return uerr;
        }
        return ESP_OK;
    }

    if (s_engine == VOICE_ENGINE_KWS) {
        /* 板上自研：用板载 MIC 采集 + MFCC/DTW 识别。
         * ★ 模板为空不算失败 —— 任务照常跑（要维持噪声底自适应并接受训练请求），
         *   只是暂时不产出动作。真正的失败只有"音频通路不通"和"内存不足"。 */
        esp_err_t kerr = voice_kws_start();
        if (kerr != ESP_OK) {
            ESP_LOGW(TAG, "板上 KWS 启动失败（%s）→ 降级 STUB；"
                          "先查音频通路（上电应有 2kHz「嘀」），再看 PSRAM 余量",
                     esp_err_to_name(kerr));
            s_engine = VOICE_ENGINE_STUB;
            return kerr;
        }
        return ESP_OK;
    }

    /* ESP-SR：加载模型 → 注册命令词 → 建采集识别任务。
     * ★ 本板 2MB PSRAM 跑不了现役模型（MultiNet4 已被 esp-sr 删除），
     *   这条路径只在换 PSRAM 型号或钉老库时才可能走通。 */
    esp_err_t err = voice_sr_start();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "ESP-SR 启动失败（%s）→ 降级 STUB；仍可用 BLE `VOICE <词>` 联调",
                 esp_err_to_name(err));
        s_engine = VOICE_ENGINE_STUB;
        return err;
    }
    return ESP_OK;
}

cmd_act_t voice_inject(const char *text)
{
    if (text == NULL || !s_inited) {
        return CMD_ACT_NONE;
    }

    const voice_word_t *w = match_table(text, true);
    if (w == NULL) {
        w = match_table(text, false);
    }

    taskENTER_CRITICAL(&s_mux);
    s_stats.heard++;
    strncpy(s_stats.last_text, text, sizeof(s_stats.last_text) - 1);
    s_stats.last_text[sizeof(s_stats.last_text) - 1] = '\0';
    if (w == NULL) {
        s_stats.rejected++;
    } else {
        s_stats.matched++;
        s_stats.last_act = w->act;
    }
    taskEXIT_CRITICAL(&s_mux);

    if (w == NULL) {
        ESP_LOGW(TAG, "识别到「%s」，不在命令词表内", text);
        bsp_audio_chime(AUDIO_CHIME_NACK);   /* 低音两短 = 没听懂，用户不用看屏 */
        return CMD_ACT_NONE;
    }

    ESP_LOGI(TAG, "识别「%s」→ %s", text, app_cmd_act_name(w->act));

    /* 语音只提交意图，不直接驱动电机 —— 执行权统一在命令总线 */
    if (w->act == CMD_ACT_ESTOP) {
        app_cmd_estop(CMD_SRC_VOICE);
    } else {
        app_cmd_submit(CMD_SRC_VOICE, w->act, w->arg);
    }
    return w->act;
}

void voice_stats(voice_stats_t *out)
{
    if (out == NULL) {
        return;
    }
    taskENTER_CRITICAL(&s_mux);
    *out = s_stats;
    out->engine = s_engine;
    taskEXIT_CRITICAL(&s_mux);
}

/* ───────── 词表访问（ESP-SR 后端注册命令词用） ───────── */

size_t voice_word_count(void)
{
    return WORD_COUNT;
}

bool voice_word_at(size_t i, const char **py, cmd_act_t *act)
{
    if (i >= WORD_COUNT) {
        return false;
    }
    if (py != NULL) {
        *py = k_words[i].py;
    }
    if (act != NULL) {
        *act = k_words[i].act;
    }
    return true;
}

const char *voice_word_py(size_t i)
{
    return (i < WORD_COUNT) ? k_words[i].py : NULL;
}

const char *voice_word_cn(size_t i)
{
    return (i < WORD_COUNT) ? k_words[i].cn : NULL;
}

cmd_act_t voice_post_act(cmd_act_t act, const char *text)
{
    if (!s_inited || act <= CMD_ACT_NONE || act >= CMD_ACT_MAX) {
        return CMD_ACT_NONE;
    }

    taskENTER_CRITICAL(&s_mux);
    s_stats.heard++;
    s_stats.matched++;
    s_stats.last_act = act;
    if (text != NULL) {
        strncpy(s_stats.last_text, text, sizeof(s_stats.last_text) - 1);
        s_stats.last_text[sizeof(s_stats.last_text) - 1] = '\0';
    } else {
        s_stats.last_text[0] = '\0';
    }
    taskEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "引擎命中「%s」→ %s", (text != NULL) ? text : "?",
             app_cmd_act_name(act));

    /* 与文本注入走同一条出口：只提交意图，执行权在命令总线 */
    if (act == CMD_ACT_ESTOP) {
        app_cmd_estop(CMD_SRC_VOICE);
    } else {
        app_cmd_submit(CMD_SRC_VOICE, act, 0);
    }

#if VOICE_ECHO_CLIP
    /* ★ 喇叭回读命令词（v0.13.0 语音测试）：
     *   提交完命令再播，不耽误控制路径；KWS 任务在播音期间不读 MIC，
     *   自己的声音不会回流成二次识别。下标与 voice_kws.c 动作表一一对应。 */
    {
        int ci = -1;
        switch (act) {
        case CMD_ACT_ESTOP:      ci = 0; break;   /* 急停 */
        case CMD_ACT_STOP:       ci = 1; break;   /* 停车 */
        case CMD_ACT_FORWARD:    ci = 2; break;   /* 前进 */
        case CMD_ACT_BACKWARD:   ci = 3; break;   /* 后退 */
        case CMD_ACT_TURN_LEFT:  ci = 4; break;   /* 左转 */
        case CMD_ACT_TURN_RIGHT: ci = 5; break;   /* 右转 */
        case CMD_ACT_SPEED_UP:   ci = 6; break;   /* 加速 */
        case CMD_ACT_SPEED_DOWN: ci = 7; break;   /* 减速 */
        case CMD_ACT_LINE:       ci = 8; break;   /* 巡线 */
        case CMD_ACT_RUN:        ci = 9; break;   /* 运行 */
        case CMD_ACT_PAUSE:      ci = 10; break;  /* 暂停 */
        default: break;
        }
        if (ci >= 0 && ci < VOICE_CLIP_COUNT) {
            /* ★ v0.3.36 收敛到唯一入口 voice_say_clip()：
             *   回读、BLE `SAY`、语音测试页 K2 长按三条路径共用同一套
             *   AMPEN 时序 + 清 RX + 回采静默，避免各写一份漏掉冷却。 */
            voice_say_clip(ci);
            ESP_LOGI(TAG, "@@ECHO ci=%d amp=on→off mute=%dms", ci, VOICE_ECHO_MUTE_MS);
        }
    }
#endif
    return act;
}

/**
 * @brief 播一段离线语音片段（★ v0.3.36「让它说话」测试入口）
 * @param ci 下标 0..VOICE_CLIP_COUNT-1，见 voice_clips.h
 * @note  喇叭说话的唯一入口。原样照抄 voice_post_act() 的时序：
 *        开功放 → 播 PCM → 关功放 → 清麦克风积压 → 打回采静默戳，
 *        这样自己的声音不会被 KWS 二次识别成命令。
 */
void voice_say_clip(int ci)
{
    if (ci < 0 || ci >= VOICE_CLIP_COUNT) {
        return;
    }
    ESP_LOGW(TAG, "SAY [%d] %d samples（当前音量 %d%%）", ci,
             (int)g_voice_clips[ci].samples, (int)bsp_audio_get_volume_pct());
    bsp_audio_amp_on();
    bsp_audio_play(g_voice_clips[ci].pcm, g_voice_clips[ci].samples);
    bsp_audio_amp_off();
    bsp_audio_rx_flush();
    s_echo_mute_until_us = esp_timer_get_time() + (int64_t)VOICE_ECHO_MUTE_MS * 1000;
}

/**
 * @brief 训练引导播报：「请说」+ 命令词（如「请说运行」）★ v0.3.42
 * @param ci 命令词下标 0..VOICE_CLIP_COUNT-1
 * @note  一次 amp_on/off 内连续播两段，中间不关功放、不打静默戳，
 *        否则「请说」和词名之间会插入 600ms 断裂变成"请说…（卡）…运行"。
 *        播完统一走 amp_off 的清 RX + 600ms 回采静默，训练采集在
 *        KWS_TRAIN_GAP_MS(600ms) 之后才开始，回声不会污染模板。
 */
/* ★ v0.3.48 一键试听：后台任务依次播完 11 词，播完自删。
 *   为什么必须独立任务：11 词各约 1.5s + 400ms 间隔 ≈ 20s，同步调用会
 *   把 ui_task 卡死 20s（v0.3.37 阻塞 240ms 就卡死的教训）。触摸只发信号。 */
static volatile bool s_say_all_busy = false;

static void say_all_task(void *arg)
{
    (void)arg;
    ESP_LOGW(TAG, "@@SAYALL 开始：依次播 %d 个词", VOICE_CLIP_COUNT);
    for (int i = 0; i < VOICE_CLIP_COUNT; i++) {
        voice_say_clip(i);
        vTaskDelay(pdMS_TO_TICKS(300));
    }
    s_say_all_busy = false;
    ESP_LOGW(TAG, "@@SAYALL 完成");
    vTaskDelete(NULL);
}

void voice_say_all_async(void)
{
    /* 连点保护：正在播就忽略，不叠播、不重启 */
    if (s_say_all_busy) {
        ESP_LOGW(TAG, "@@SAYALL 忽略：正在播");
        return;
    }
    s_say_all_busy = true;
    if (xTaskCreatePinnedToCore(say_all_task, "sayall", 4096, NULL, 3, NULL, 1) != pdPASS) {
        s_say_all_busy = false;
        ESP_LOGE(TAG, "@@SAYALL 任务创建失败");
    }
}

bool voice_say_all_busy(void)
{
    return s_say_all_busy;
}

void voice_say_prompt(int ci)
{
    if (ci < 0 || ci >= VOICE_CLIP_COUNT) {
        return;
    }
    ESP_LOGW(TAG, "PROMPT 请说 + [%d]（当前音量 %d%%）", ci,
             (int)bsp_audio_get_volume_pct());
    bsp_audio_amp_on();
    bsp_audio_play(g_voice_prompt_pcm, g_voice_prompt_samples);
    bsp_audio_play(g_voice_clips[ci].pcm, g_voice_clips[ci].samples);
    bsp_audio_amp_off();
    bsp_audio_rx_flush();
    s_echo_mute_until_us = esp_timer_get_time() + (int64_t)VOICE_ECHO_MUTE_MS * 1000;
}

/* ★ v0.3.43 音频检测页逐段播放：0~3 纯音/静音走底层，4/5 真实语音走 clip。
 *   每条路径自己 amp_on/off 闭合，播完即停，用户可逐段反复听、自行判断。 */
void voice_diag_play(int seg)
{
    if (seg < 0 || seg > 5) {
        return;
    }
    if (seg < AUDIO_DIAG_SEG_MAX) {
        bsp_audio_diag_seg(seg);
    } else if (seg == 4) {
        voice_say_clip(1);              /* 停车 */
    } else {
        voice_say_clip(9);              /* 运行 */
    }
    ESP_LOGW(TAG, "@@DIAGPLAY 完成 seg=%d", seg);
}

float voice_live_db(void)
{
    return (s_engine == VOICE_ENGINE_KWS) ? voice_kws_live_db() : -99.0f;
}

float voice_noise_floor(void)
{
    return (s_engine == VOICE_ENGINE_KWS) ? voice_kws_noise_floor() : 0.0f;
}

int voice_last_word_idx(void)
{
    return (s_engine == VOICE_ENGINE_KWS) ? voice_kws_last_idx() : -1;
}

