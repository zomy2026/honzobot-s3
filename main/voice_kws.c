/**
 * @file  voice_kws.c
 * @brief 板上自研命令词识别 —— MFCC + DTW 后端实现
 *
 * @details 全链路（全部在板上完成，不联网、不外挂模块）：
 *
 *   板载 MIC1 ─ C66 ─ U12.18(MINP)
 *     └ ES8311(0x18) ─ I²S(ASDO=GPIO15/LRCK=GPIO47/SCLK=GPIO48) ─ PCM 16k/16bit
 *         └ bsp_audio_mic_read()
 *             └ 逐帧 kws_dsp_frame()  →  26 维特征
 *                 └ VAD 双门限切句（自适应噪声底）
 *                     └ DTW 与 8 个动作 × 3 模板比距离
 *                         └ distance ≤ KWS_ACCEPT_THRESH
 *                             └ voice_post_act()  →  app_cmd 命令总线
 *
 * @note  ★ 为什么不预置出厂模板（重要设计取舍）：
 *          模板是"这个人的这段嗓音"的指纹。换人、换腔调、换 MIC 增益都会失效，
 *          预置模板反而会给人「能识别」的错觉，最后怪硬件。所以**强制现场训练**：
 *          没训练时识别任务照常跑（保持噪声底自适应），但不产出动作，
 *          日志与 BLE `KWS` 命令都会明确说"模板为空"。
 *
 *        ★ 训练为什么按「动作」而不是按「词」：
 *          voice.c 的 16 条词表里有同义词（停车/停止/停 → STOP）。
 *          按动作训 8 组共 24 遍（约 2 分钟），按词训要 48 遍（约 4 分钟），
 *          而且同义词之间的模板会互相打架。识别结果也直接是动作，不经过文本匹配。
 *
 * @target ESP32-S3RH2
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#include "voice_kws.h"

#include "app_config.h"
#include "bsp_audio.h"
#include "voice.h"          /* ★ v0.3.38 训练回读：voice_say_clip() */
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_partition.h"
#include "esp_timer.h"       /* v0.3.26 命中去抖用单调时钟 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "kws_dsp.h"
#include "voice.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

/* 特征按 16kHz 算的死数；采样率一变，Mel 边界与帧长全部错位，识别率归一 */
#if (KWS_SAMPLE_RATE != AUDIO_SAMPLE_RATE_HZ)
#error "KWS_SAMPLE_RATE 必须等于 AUDIO_SAMPLE_RATE_HZ，否则特征分布全错"
#endif

/* 帧长必须是帧移的整数倍，且是 2 的幂（radix-2 FFT 的要求） */
#if (KWS_FRAME_LEN % KWS_FRAME_HOP) != 0
#error "KWS_FRAME_LEN 必须是 KWS_FRAME_HOP 的整数倍"
#endif

static const char *TAG = "voice_kws";

/* ───────── 动作表（顺序固定，序号进存储格式，改序会让旧模板错位） ───────── */
typedef struct {
    cmd_act_t   act;
    const char *train_cn;   /* 训练提示词：选最清晰、最不易与别的词混的双音节词 */
} kws_act_t;

static const kws_act_t k_acts[] = {
    { CMD_ACT_ESTOP,      "急停" },   /* 安全第一，排最前 */
    { CMD_ACT_STOP,       "停车" },   /* 训练用「停车」而不是单字「停」：单字只有 20~30 帧，模板太短易误触 */
    { CMD_ACT_FORWARD,    "前进" },
    { CMD_ACT_BACKWARD,   "后退" },
    { CMD_ACT_TURN_LEFT,  "左转" },
    { CMD_ACT_TURN_RIGHT, "右转" },
    { CMD_ACT_SPEED_UP,   "加速" },
    { CMD_ACT_SPEED_DOWN, "减速" },
    /* ★ 2026-11-22 编程场景扩充（追加在末尾，序号进存储格式不许插中间）。
     * 注意：巡线(xun xian)/运行(yun xing) 韵母相近，若现场实测混淆，
     * "运行"改训"执行"，只换这个提示词，动作映射不动。 */
    { CMD_ACT_LINE,       "巡线" },
    { CMD_ACT_RUN,        "运行" },
    { CMD_ACT_PAUSE,      "暂停" },   /* 尾字"ting"与"停车"相近，训练时念清楚第二字"ting"前的"zan" */
};

#define KWS_N_ACT   ((int)(sizeof(k_acts) / sizeof(k_acts[0])))

/* ───────── 内部常量 ───────── */
#define KWS_DTW_INF             100000000L   /* DTW 的「不可达」初值（远大于任何真实路径） */
#define KWS_TMPL_BYTES          (KWS_MAX_FRAMES * KWS_DIM)
#define KWS_STORE_HDR_BYTES     16
#define KWS_REC_HDR_BYTES       4
#define KWS_TRAIN_NONE          (-1)         /* s_train_req 的空值 */
#define KWS_TRAIN_ALL           (-2)         /* 训练全部剩余 */
#define KWS_GATE_RELAX          0.9f         /* 训练门限放宽量：怕人紧张说小声，漏采比采歪更麻烦 */
#define KWS_NAME_MAX            24
#define KWS_NEAR_MISS_RATIO     2            /* 距离 < 门限×此值时打「差一点」日志 */
#define KWS_THRESH_STEP         5            /* 调门限时建议的步长 */
#define KWS_NEAR_MISS_EVERY     8            /* 上述日志限频：每 8 次最多打一条 */
#define KWS_Q8_MAX              127.0f       /* int8 饱和上限 */
#define KWS_Q8_MIN              (-128.0f)

/* ───────── 存储格式 ───────── */
typedef struct {
    uint32_t magic;
    uint16_t version;
    uint8_t  n_act;
    uint8_t  n_tmpl;
    uint8_t  dim;
    uint8_t  max_frames;
    uint8_t  reserved[6];
} kws_store_hdr_t;

typedef struct {
    uint8_t act;
    uint8_t slot;
    uint8_t valid;
    uint8_t frames;
} kws_rec_hdr_t;

/* ───────── 运行时状态 ───────── */
static kws_dsp_t   *s_dsp;
static TaskHandle_t s_task;
static volatile bool s_run;
static volatile bool s_training;
static volatile int  s_train_req = KWS_TRAIN_NONE;
static volatile bool s_cancel;               /* ★ v0.14.3 训练中途取消（K3 短按） */

static int8_t *s_tmpl_buf;                                  /* n_act×3×2600 */
static uint8_t s_frames[KWS_ACT_MAX][KWS_TMPL_PER_ACT];
static bool    s_valid [KWS_ACT_MAX][KWS_TMPL_PER_ACT];

static uint8_t *s_store;                                    /* model 分区镜像 64KB，放 PSRAM（2026-11-13 改：BLE 启动后内部 RAM 拼不出 64KB 连续块，曾致 KWS 启动失败） */

/* flash 写入的内部 RAM bounce 缓冲：esp_partition_write 要求源必须在内部 RAM */
static uint8_t s_flash_bounce[4096];

static int16_t s_win[KWS_FRAME_LEN];                        /* 滑动窗 PCM */
static int16_t s_ceps[KWS_MAX_FRAMES * KWS_N_CEPS];         /* 当前这句话的倒谱（未归一化） */
static int     s_sent_n;
static int8_t  s_sent[KWS_TMPL_BYTES];                      /* 归一化+差分+量化后的最终特征 */
static float   s_noise;                                     /* 自适应噪声底（ln 能量） */

static int32_t s_row0[KWS_MAX_FRAMES];                      /* DTW 滚动行，避免每帧 malloc */
static int32_t s_row1[KWS_MAX_FRAMES];

static int  s_thresh = KWS_ACCEPT_THRESH;    /* 运行时可调（BLE `KWS THR <n>`） */
static char s_last_name[KWS_NAME_MAX];
static int  s_last_dist;
static uint32_t s_near_cnt;
static float   s_live_db;        /* 最近一帧 ln 能量（语音测试页麦克风电平表用） */
static int     s_last_idx = -1;  /* 最近命中词在 k_acts[] 的下标（语音测试页高亮用） */
static volatile kws_train_state_t s_ts;   /* 训练进度快照（UI 轮询渲染） */

/* ───────── 小工具 ───────── */

/**
 * @brief 必须落在**内部 RAM** 的分配（flash 读写缓冲）
 * @note  🔴 esp_partition_read / esp_partition_write 的缓冲区要求在内部 RAM：
 *        操作 flash 期间 cache 会被禁用，此时若 buffer 在 PSRAM 里根本读不到 —— 
 *        表现是写入返回错误、或更糟：直接崩在 cache 访问上。
 *        模板本体（s_tmpl_buf）只被 CPU 读写、不参与 flash 操作，可以放 PSRAM，
 *        由它 memcpy 到这个内部缓冲再落盘。
 */
static void *alloc_internal(size_t n)
{
    return heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
}

/** @brief 优先 PSRAM 分配（大块），失败退回内部 RAM */
static void *alloc_big(size_t n)
{
    void *p = heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (p == NULL) {
        p = heap_caps_malloc(n, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (p != NULL) {
            ESP_LOGW(TAG, "PSRAM 不可用，%u 字节改放内部 RAM", (unsigned)n);
        }
    }
    return p;
}

/** @brief 第 a 个动作第 t 个模板的特征首地址 */
static int8_t *tmpl_ptr(int a, int t)
{
    const size_t idx = ((size_t)a * KWS_TMPL_PER_ACT + (size_t)t) * (size_t)KWS_TMPL_BYTES;
    return s_tmpl_buf + idx;
}

/** @brief 已训练模板总数 */
static int tmpl_count(void)
{
    int n = 0;
    for (int a = 0; a < KWS_N_ACT; a++) {
        for (int t = 0; t < KWS_TMPL_PER_ACT; t++) {
            if (s_valid[a][t]) {
                n++;
            }
        }
    }
    return n;
}

/**
 * @brief float → int8，饱和而非回绕
 * @note  回绕会把「很大的正数」变成「很大的负数」，DTW 会给出完全错误的距离。
 *        整句特征只允许在极少数极端帧上饱和（tools/kws_selftest.py 会检查）。
 */
static int8_t q_i8(float v)
{
    if (v > KWS_Q8_MAX) {
        return (int8_t)KWS_Q8_MAX;
    }
    if (v < KWS_Q8_MIN) {
        return (int8_t)KWS_Q8_MIN;
    }
    return (int8_t)lrintf(v);
}

/* ───────── 持久化（model 分区） ───────── */

/** @brief 找 model 分区；没烧分区表或名字不对时返回 NULL */
static const esp_partition_t *store_part(void)
{
    return esp_partition_find_first(ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_ANY, "model");
}

/**
 * @brief 从 model 分区加载模板到内存
 * @note  任何一项对不上（magic/版本/动作数/维数/帧数）都整体丢弃并要求重训。
 *        「部分加载」比「全丢」更危险：动作序号错位会让「前进」匹配到「停车」。
 */
static void store_load(void)
{
    memset(s_valid, 0, sizeof(s_valid));
    memset(s_frames, 0, sizeof(s_frames));

    const esp_partition_t *p = store_part();
    if (p == NULL || s_store == NULL) {
        ESP_LOGW(TAG, "model 分区不可用 —— 模板无法保存，训练结果只留在内存");
        return;
    }

    esp_err_t err = esp_partition_read(p, KWS_STORE_OFFSET, s_store, KWS_STORE_MAX_BYTES);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "读 model 分区失败：%s", esp_err_to_name(err));
        return;
    }

    const kws_store_hdr_t *h = (const kws_store_hdr_t *)s_store;
    if (h->magic != KWS_STORE_MAGIC) {
        ESP_LOGI(TAG, "model 分区里没有模板（首次上电正常，发 `KWS TRAIN` 训练）");
        return;
    }
    if (h->version != KWS_STORE_VERSION || h->n_act != (uint8_t)KWS_N_ACT ||
        h->dim != (uint8_t)KWS_DIM || h->max_frames != (uint8_t)KWS_MAX_FRAMES) {
        ESP_LOGW(TAG, "模板参数不匹配（存的是 v%u act=%u dim=%u frames=%u）→ 需重新训练",
                 (unsigned)h->version, (unsigned)h->n_act,
                 (unsigned)h->dim, (unsigned)h->max_frames);
        return;
    }

    /* ★ v0.14.2：恢复上次自动标定的门限（存在 h->reserved[0]） */
    if (h->reserved[0] >= KWS_THRESH_MIN && h->reserved[0] <= KWS_THRESH_MAX) {
        s_thresh = (int)h->reserved[0];
        ESP_LOGI(TAG, "门限沿用上次标定值 %d", s_thresh);
    }

    int off = KWS_STORE_HDR_BYTES;
    for (int i = 0; i < KWS_N_ACT * KWS_TMPL_PER_ACT; i++) {
        if (off + KWS_REC_HDR_BYTES > KWS_STORE_MAX_BYTES) {
            break;
        }
        const kws_rec_hdr_t *r = (const kws_rec_hdr_t *)(s_store + off);
        off += KWS_REC_HDR_BYTES;
        if (!r->valid || r->act >= (uint8_t)KWS_N_ACT || r->slot >= (uint8_t)KWS_TMPL_PER_ACT) {
            continue;
        }
        const int n = r->frames;
        if (n < KWS_VAD_MIN_FRAMES || n > KWS_MAX_FRAMES) {
            continue;
        }
        if (off + n * KWS_DIM > KWS_STORE_MAX_BYTES) {
            break;
        }
        memcpy(tmpl_ptr(r->act, r->slot), s_store + off, (size_t)n * KWS_DIM);
        off += n * KWS_DIM;
        s_frames[r->act][r->slot] = (uint8_t)n;
        s_valid [r->act][r->slot] = true;
    }

    ESP_LOGI(TAG, "模板已加载：%d/%d 个（%d 个动作）",
             tmpl_count(), KWS_N_ACT * KWS_TMPL_PER_ACT, KWS_N_ACT);
}

/**
 * @brief 把内存里的模板整体写回 model 分区
 * @return ESP_OK 成功；其他为分区不可用/写失败
 * @note  先擦 64KB 再按 4KB 分块写。整块重写而不是增量写：
 *        模板总量才 62KB，整写一次约 120ms，比维护增量一致性便宜得多。
 */
static esp_err_t store_save(void)
{
    const esp_partition_t *p = store_part();
    if (p == NULL || s_store == NULL) {
        return ESP_ERR_NOT_FOUND;
    }

    memset(s_store, 0xFF, KWS_STORE_MAX_BYTES);

    kws_store_hdr_t *h = (kws_store_hdr_t *)s_store;
    h->magic = KWS_STORE_MAGIC;
    h->version = KWS_STORE_VERSION;
    h->n_act = (uint8_t)KWS_N_ACT;
    h->n_tmpl = (uint8_t)KWS_TMPL_PER_ACT;
    h->dim = (uint8_t)KWS_DIM;
    h->max_frames = (uint8_t)KWS_MAX_FRAMES;
    /* ★ v0.14.2：把自动标定的门限一起存进去（reserved[0]）。
     *   否则重启回到宏里的 20，训练时辛苦标定的结果白丢。 */
    h->reserved[0] = (uint8_t)s_thresh;

    int off = KWS_STORE_HDR_BYTES;
    for (int a = 0; a < KWS_N_ACT; a++) {
        for (int t = 0; t < KWS_TMPL_PER_ACT; t++) {
            if (!s_valid[a][t]) {
                continue;
            }
            const int n = s_frames[a][t];
            kws_rec_hdr_t *r = (kws_rec_hdr_t *)(s_store + off);
            r->act = (uint8_t)a;
            r->slot = (uint8_t)t;
            r->valid = 1;
            r->frames = (uint8_t)n;
            off += KWS_REC_HDR_BYTES;
            memcpy(s_store + off, tmpl_ptr(a, t), (size_t)n * KWS_DIM);
            off += n * KWS_DIM;
        }
    }

    esp_err_t     err = esp_partition_erase_range(p, KWS_STORE_OFFSET, KWS_STORE_MAX_BYTES);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "擦除 model 分区失败：%s", esp_err_to_name(err));
        return err;
    }
    /* esp_partition_write 要求源在内部 RAM → 4KB bounce 分批写 */
    for (size_t off = 0; off < KWS_STORE_MAX_BYTES; off += sizeof(s_flash_bounce)) {
        const size_t n = (KWS_STORE_MAX_BYTES - off < sizeof(s_flash_bounce))
                         ? (KWS_STORE_MAX_BYTES - off) : sizeof(s_flash_bounce);
        memcpy(s_flash_bounce, s_store + off, n);
        err = esp_partition_write(p, KWS_STORE_OFFSET + off, s_flash_bounce, n);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "写 model 分区失败（偏移 %u）：%s", (unsigned)off, esp_err_to_name(err));
            return err;
        }
        vTaskDelay(1);                     /* 16 个 4KB 块约 120ms，顺手喂狗 */
    }
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "写 model 分区失败：%s", esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "模板已保存：%d 个 / %d 字节", tmpl_count(), off);
    return ESP_OK;
}

/* ───────── DTW ───────── */

/** @brief 两帧的归一化 L1 距离（0~255：26 维平均绝对差） */
static int32_t frame_dist(const int8_t *a, const int8_t *b)
{
    int32_t s = 0;
    for (int i = 0; i < KWS_DIM; i++) {
        const int32_t d = (int32_t)a[i] - (int32_t)b[i];
        s += (d < 0) ? -d : d;
    }
    return s / KWS_DIM;
}

/**
 * @brief 动态时间规整：对齐两段长度不同的特征序列
 * @param a/na 待测句
 * @param b/nb 模板
 * @return 归一化路径代价（每帧每维平均绝对差，0~255）
 * @note  用两条滚动行代替 na×nb 矩阵：na=nb=100 时省下 40KB 内存。
 *        DTW 的本质是允许「说得快/说得慢」沿对角线拉伸，这正是
 *        模板匹配比直接逐帧比对强的地方（语速差异可容忍 ±40%）。
 */
static int32_t dtw_calc(const int8_t *a, int na, const int8_t *b, int nb)
{
    int32_t *prev = s_row0;
    int32_t *cur  = s_row1;

    for (int j = 0; j < nb; j++) {
        prev[j] = KWS_DTW_INF;
    }
    prev[0] = 0;

    for (int i = 0; i < na; i++) {
        for (int j = 0; j < nb; j++) {
            const int32_t d = frame_dist(a + i * KWS_DIM, b + j * KWS_DIM);
            int32_t best = KWS_DTW_INF;
            if (i == 0 && j == 0) {
                best = 0;
            } else {
                if (i > 0 && prev[j] < best) {
                    best = prev[j];              /* 上：模板卡住，待测前进 */
                }
                if (j > 0 && cur[j - 1] < best) {
                    best = cur[j - 1];           /* 左：待测卡住，模板前进 */
                }
                if (i > 0 && j > 0 && prev[j - 1] < best) {
                    best = prev[j - 1];          /* 左上：同步前进 */
                }
            }
            cur[j] = best + d;
        }
        int32_t *tmp = prev;
        prev = cur;
        cur = tmp;
    }

    /* 归一化：消除句子长短带来的偏置（长句天然累加更多） */
    return prev[nb - 1] / (na + nb);
}

/* ───────── 音频 ───────── */

/**
 * @brief 读一个 hop（256 点）并给出这一帧的 13 维倒谱
 * @param ceps   [out] KWS_N_CEPS 维定点倒谱
 * @param energy [out] 帧对数能量（VAD 用）
 * @return ESP_OK 成功；其他为 I²S 读失败（超时/未初始化）
 * @note  滑动窗：旧数据左移一个 hop，新数据填右半 —— 帧长 2×hop，
 *        所以每来一个 hop 正好凑出一个完整 512 点窗，50% 重叠。
 */
static esp_err_t read_frame(int16_t *ceps, float *energy)
{
    int16_t chunk[KWS_READ_CHUNK];

    memmove(s_win, s_win + KWS_READ_CHUNK,
            (size_t)(KWS_FRAME_LEN - KWS_READ_CHUNK) * sizeof(int16_t));

    esp_err_t err = bsp_audio_mic_read(chunk, KWS_READ_CHUNK, AUDIO_MIC_READ_MS);
    if (err != ESP_OK) {
        return err;
    }
    memcpy(s_win + (KWS_FRAME_LEN - KWS_READ_CHUNK), chunk, sizeof(chunk));

    return kws_dsp_ceps(s_dsp, s_win, ceps, energy, NULL);
}

/**
 * @brief 倒谱 → 最终 26 维特征（CMN 归一化 + 一阶差分 + int8 量化）
 * @param ceps [in]  n 帧 × KWS_N_CEPS 的定点倒谱
 * @param n    帧数
 * @param out  [out] n × KWS_DIM 的 int8 特征
 *
 * @details CMN（倒谱均值归一化）是这一步的核心：
 *            每维减去本句的均值，把「音量大小 / 麦克风增益 / 通道频响」
 *            这些**整句平移的常量偏置**消掉，只留下"音怎么变"。
 *          不做 CMN 的后果（tools/kws_selftest.py 实测）：
 *            异词 DTW 距离只有 4，而门限要设到 55 才能容忍音量差异 ⇒ 全都接受，形同虚设。
 *
 * @note  差分用**原始倒谱**相邻帧相减：均值是常量，差分时会自动抵消，
 *        所以放在 CMN 前后算完全等价（这里选后者，省一次中间数组）。
 */
static void make_feature(const int16_t *ceps, int n, int8_t *out)
{
    if (ceps == NULL || out == NULL || n <= 0) {
        return;                       /* 防御除零：调用方本应保证 n>0，但别赌 */
    }

    int32_t mean[KWS_N_CEPS];
    for (int j = 0; j < KWS_N_CEPS; j++) {
        mean[j] = 0;
    }
    for (int i = 0; i < n; i++) {
        for (int j = 0; j < KWS_N_CEPS; j++) {
            mean[j] += ceps[(size_t)i * KWS_N_CEPS + j];
        }
    }
    for (int j = 0; j < KWS_N_CEPS; j++) {
        mean[j] /= n;
    }

    for (int i = 0; i < n; i++) {
        for (int j = 0; j < KWS_N_CEPS; j++) {
            const int16_t cur = ceps[(size_t)i * KWS_N_CEPS + j];
            const float v = (float)(cur - mean[j]) / KWS_CEPS_SCALE;
            out[(size_t)i * KWS_DIM + j] = q_i8(v * KWS_FEAT_SCALE);

            /* 首帧没有历史：差分置 0（若用虚构的 0 当历史会造出巨大假 delta） */
            float d = 0.0f;
            if (i > 0) {
                const int16_t prv = ceps[(size_t)(i - 1) * KWS_N_CEPS + j];
                d = (float)(cur - prv) / KWS_CEPS_SCALE;
            }
            out[(size_t)i * KWS_DIM + KWS_N_CEPS + j] = q_i8(d * KWS_FEAT_SCALE);
        }
    }
}

/**
 * @brief 采集一句话（VAD 自动切句），输出逐帧倒谱
 * @param dst        [out] 倒谱输出，n × KWS_N_CEPS 个 int16
 * @param max_frames 上限（KWS_MAX_FRAMES）
 * @param wait_ms    等说话开始的超时（0xFFFFFFFF 表示一直等，识别模式用）
 * @param on_db/off_db VAD 双门限（相对自适应噪声底）
 * @return 帧数；0 表示超时或太短
 * @note  噪声底只在「静音段」更新 —— 说话时更新会把门限顶上去，
 *        结果说到一半自己失聪（这是这类实现最常见的自毁方式）。
 */
static int capture_sentence(int16_t *dst, int max_frames, uint32_t wait_ms,
                            float on_db, float off_db)
{
    int n = 0;
    int silent = 0;
    bool active = false;
    uint32_t waited = 0;
    const uint32_t wait_frames = wait_ms / ((uint32_t)KWS_READ_CHUNK * 1000U /
                                            (uint32_t)KWS_SAMPLE_RATE);

    kws_dsp_reset(s_dsp);

    /* ★ v0.3.36 训练取消要「立刻」停：原来这里只认 s_run，
     *   用户按返回后 s_cancel 已置位，本函数仍要等满 KWS_TRAIN_WAIT_MS(3s)
     *   或等 VAD 判「说完」才退出 ⇒ 表现就是「返回了还在滴滴滴」。 */
    while (s_run && !s_cancel) {
        int16_t ceps[KWS_N_CEPS];
        float e = 0.0f;

        if (read_frame(ceps, &e) != ESP_OK) {
            return 0;
        }
        s_live_db = e;      /* 暴露给语音测试页的实时电平 */

        /* ★ v0.3.33 采音中途静默检查（治本）：
         *   v0.3.32 只在 recognize_once() 开头查一次冷却，一旦进入本循环，
         *   几十~几百 ms 的采音期间喇叭若响（关机/停车提示音），整句被污染，
         *   出来照样命中"停车" —— 这就是"关机跳停车"修不掉的根因。
         *   这里每帧查：只要喇叭在响或刚响完，立刻废弃整句重新开始。
         *   注意训练时也走本函数，但训练时 KWS 任务自己播音、同样要丢弃。 */
        if (bsp_audio_speaker_cooldown()) {
            kws_dsp_reset(s_dsp);
            n = 0;
            silent = 0;
            active = false;
            if (++waited > wait_frames) {
                return 0;              /* 静默太久也要超时，别把等说话卡死 */
            }
            continue;
        }

        /* ★ v0.13.5 修死锁：噪声底初值 0 ⇒ 首帧 e>0+2.6 恒成立 ⇒ 立刻判"在说话"
         * ⇒ 噪声底永远等不到静音段更新 ⇒ 永远卡 0 ⇒ 每帧都当语音、门限永不生效
         * （实测症状：语音测试页「底 0.0」常绿、随时"听到声音"）。
         * 解法：未标定（仍为 0）时用当前帧顶替，之后照常慢跟随。 */
        if (s_noise <= 0.0f) {
            s_noise = e;
        }

        if (!active) {
            if (e > s_noise + on_db) {
                active = true;
                n = 0;
                silent = 0;
            } else {
                /* 静音：噪声底缓慢跟随（alpha 小 → 不会被单帧尖峰带跑） */
                s_noise = s_noise * (1.0f - KWS_VAD_NOISE_ALPHA) + e * KWS_VAD_NOISE_ALPHA;
                if (++waited > wait_frames) {
                    return 0;
                }
                continue;
            }
        }

        if (n < max_frames) {
            memcpy(dst + (size_t)n * KWS_N_CEPS, ceps, sizeof(ceps));
            n++;
        } else {
            silent = 0;      /* 帧数到顶：最后一帧有声，不该被尾部裁剪误删 */
            break;
        }

        if (e < s_noise + off_db) {
            silent++;
        } else {
            silent = 0;
        }
        if (silent >= KWS_VAD_OFF_FRAMES) {
            break;
        }
    }

    /* ★ v0.3.36 取消后半句也不许再做成模板，直接丢弃 */
    if (s_cancel) {
        ESP_LOGW(TAG, "@@TRN 采集被取消 → 丢弃本句，立即返回");
        return 0;
    }
    if (n < KWS_VAD_MIN_FRAMES) {
        return 0;
    }

    /* 掐掉结尾的静音帧：它们会把模板「拉长」，让匹配偏向短词。
     * 注意 silent 是「连续静音计数」，只减到 0 为止，不会伤到有声帧。 */
    while (n > KWS_VAD_MIN_FRAMES && silent > 0) {
        n--;
        silent--;
    }
    return n;
}

/* ───────── 匹配 ───────── */

/**
 * @brief 在当前句与所有模板之间找最小距离
 * @param out_dist [out] 最小距离；未命中时也是这个值（用于调阈值）
 * @return 命中的动作；无模板或超过门限返回 CMD_ACT_NONE
 */
static cmd_act_t match_best(int *out_dist)
{
    int32_t best = KWS_DTW_INF;
    int best_a = -1;

    for (int a = 0; a < KWS_N_ACT; a++) {
        for (int t = 0; t < KWS_TMPL_PER_ACT; t++) {
            if (!s_valid[a][t]) {
                continue;
            }
            const int nf = s_frames[a][t];
            const int32_t d = dtw_calc(s_sent, s_sent_n, tmpl_ptr(a, t), nf);
            if (d < best) {
                best = d;
                best_a = a;
            }
        }
    }

    if (out_dist != NULL) {
        *out_dist = (best >= KWS_DTW_INF) ? -1 : (int)best;
    }
    if (best_a < 0 || best > s_thresh) {
        return CMD_ACT_NONE;
    }
    return k_acts[best_a].act;
}

/** @brief 识别一轮：采一句话 → CMN 归一 → 匹配 → 提交。无模板时只空转维持噪声底 */
static void recognize_once(void)
{
    /* ★ v0.3.26 播报冷却：喇叭刚说完（VOICE_ECHO_MUTE_MS）内不采不判。
     *   原来只靠"播放发生在同一任务里"隐式静默，挡不住 RX 里积压的喇叭声
     *   与尾音混响，于是会自己念一遍、再把自己念的当成命令（春哥反馈：
     *   「有时候突然自己跳出来说停车」）。冷却期内持续把 RX 抽干。 */
    if (voice_echo_cooldown()) {
        bsp_audio_rx_flush();
        vTaskDelay(pdMS_TO_TICKS(40));
        return;
    }

    if (tmpl_count() == 0) {
        /* 没模板也要保持采样：噪声底需要持续收敛，否则训练时门限是错的 */
        capture_sentence(s_ceps, KWS_MAX_FRAMES, 4000U, KWS_VAD_ON_DB, KWS_VAD_OFF_DB);
        return;
    }

    s_sent_n = capture_sentence(s_ceps, KWS_MAX_FRAMES, 0xFFFFFFFFU,
                                KWS_VAD_ON_DB, KWS_VAD_OFF_DB);
    if (s_sent_n <= 0) {
        return;
    }
    make_feature(s_ceps, s_sent_n, s_sent);

    int dist = -1;
    const cmd_act_t act = match_best(&dist);

    if (act != CMD_ACT_NONE) {
        /* ★ v0.3.33 提交前最后一道闸：采集尾帧可能被刚响的提示音污染 */
        if (bsp_audio_speaker_cooldown()) {
            ESP_LOGW(TAG, "@@ECHODROP 命中但喇叭刚响，丢弃（防自激）");
            bsp_audio_rx_flush();
            return;
        }
        /* ★ v0.3.26 同动作去抖：一句话被 VAD 切成两段时会连着命中两次，
         *   表现为"说一次、机器做两遍/念两遍"。KWS_HIT_DEBOUNCE_MS 内同动作只认一次。 */
        static cmd_act_t s_last_act = CMD_ACT_NONE;
        static int64_t   s_last_us  = 0;
        const int64_t now = esp_timer_get_time();
        if (act == s_last_act && (now - s_last_us) < (int64_t)KWS_HIT_DEBOUNCE_MS * 1000) {
            ESP_LOGW(TAG, "去抖：%dms 内重复命中同一动作，丢弃这一条", KWS_HIT_DEBOUNCE_MS);
            return;
        }
        s_last_act = act;
        s_last_us  = now;

        s_last_dist = dist;
        snprintf(s_last_name, sizeof(s_last_name), "-");
        for (int a = 0; a < KWS_N_ACT; a++) {
            if (k_acts[a].act == act) {
                snprintf(s_last_name, sizeof(s_last_name), "%s", k_acts[a].train_cn);
                s_last_idx = a;                 /* 语音测试页高亮哪个格子 */
                break;
            }
        }
        ESP_LOGI(TAG, "命中「%s」：距离 %d（门限 %d），%d 帧",
                 s_last_name, dist, s_thresh, s_sent_n);
        voice_post_act(act, s_last_name);
        return;
    }

    /* 未命中但距离接近门限 → 限频打日志，现场调阈值就靠它 */
    if (dist >= 0 && dist < s_thresh * KWS_NEAR_MISS_RATIO &&
        (++s_near_cnt % KWS_NEAR_MISS_EVERY) == 0) {
        ESP_LOGI(TAG, "差一点：距离 %d（门限 %d），%d 帧 —— 若常说同一个词却不中，"
                      "发 `KWS THR %d` 把门限调大试试",
                 dist, s_thresh, s_sent_n, dist + KWS_THRESH_STEP);
    }
}

/* ───────── 训练 ───────── */

/** @brief v0.3.36 可中断延时：训练取消时最多 50ms 就退出
 *  @return true = 期间（或进入时）已收到取消
 *  @note  原来整段 vTaskDelay(600ms) 不可打断，用户按返回后还要干等 600ms
 *         再进下一遍 beep —— 这就是「返回了还滴滴滴」的听感来源。
 */
static bool train_delay(uint32_t ms)
{
    const uint32_t step = 50;
    for (uint32_t t = 0; t < ms; t += step) {
        if (s_cancel) {
            return true;
        }
        const uint32_t d = (ms - t >= step) ? step : (ms - t);
        vTaskDelay(pdMS_TO_TICKS(d));
    }
    return s_cancel;
}

/** @brief 训一个动作的全部模板（阻塞，逐遍提示） */
static void train_action(int a)
{
    ESP_LOGW(TAG, "===== 训练 [%d/%d] 动作「%s」：请连续说 %d 遍 =====",
             a + 1, KWS_N_ACT, k_acts[a].train_cn, KWS_TMPL_PER_ACT);

    for (int t = 0; t < KWS_TMPL_PER_ACT; t++) {
        /* ★ v0.14.3 训练中途取消：K3 短按 → s_cancel，最多 3s（一遍超时）后停下 */
        if (s_cancel) {
            ESP_LOGW(TAG, "  训练已取消，跳过「%s」第 %d 遍", k_acts[a].train_cn, t + 1);
            break;
        }
        /* ★ v0.14.2 屏上引导：这三行状态由 ui.c 的 tick 轮询渲染成大字，
         *   因为本机没接喇叭，听不到 beep 就不知道什么时候该说话。 */
        s_ts.act = a;
        s_ts.slot = t;
        s_ts.phase = 0;                  /* 准备 */
        s_ts.frames = 0;
        /* ★ v0.3.42 训练语音引导（春哥「训练时提示人家说，请说运行」）：
         *   每个动作第一遍播「请说+词名」，用户不用盯屏也知道该说什么；
         *   后两遍用 beep 节拍（同一词已报过名，避免每遍啰嗦 + 省训练时间）。
         *   voice_say_prompt 播完打 600ms 回采静默，下面再等 GAP 600ms 才采集。 */
        if (t == 0) {
            ESP_LOGW(TAG, "第 %d 遍：语音提示「请说%s」", t + 1, k_acts[a].train_cn);
            voice_say_prompt(a);
        } else {
            ESP_LOGW(TAG, "第 %d 遍：听到「嘀」后说「%s」", t + 1, k_acts[a].train_cn);
            bsp_audio_beep(AUDIO_BEEP_FREQ_HZ, KWS_TRAIN_BEEP_MS);
        }
        if (train_delay(KWS_TRAIN_GAP_MS)) {
            ESP_LOGW(TAG, "  训练已取消（提示音后），不再采集");
            break;
        }

        s_ts.phase = 1;                  /* 正在录：屏上显示「请说话」 */
        ESP_LOGW(TAG, "@@TRN 阶段=2.1/采集第 %d 遍（说「%s」）", t + 1, k_acts[a].train_cn);
        const int n = capture_sentence(s_ceps, KWS_MAX_FRAMES, KWS_TRAIN_WAIT_MS,
                                       KWS_VAD_ON_DB - KWS_GATE_RELAX,
                                       KWS_VAD_OFF_DB - KWS_GATE_RELAX);
        ESP_LOGW(TAG, "@@TRN 阶段=2.2/采集完成 第 %d 遍 帧=%d", t + 1, n);
        s_ts.frames = n;
        s_ts.phase = (n > 0) ? 2 : 3;    /* 采到了 / 没采到 */
        if (n > 0) {
            make_feature(s_ceps, n, tmpl_ptr(a, t));
            s_frames[a][t] = (uint8_t)n;
            s_valid [a][t] = true;
            ESP_LOGI(TAG, "  ✓ 采到 %d 帧（%.2fs）", n, (double)n * KWS_FRAME_HOP / KWS_SAMPLE_RATE);
            /* ★ v0.3.38 训练回读（春哥「我说一句它应该跟着回一句，这样才有用」）：
             *   采到就立刻播这个词，用户马上知道设备听成什么、这句算不算数。
             *   k_acts[] 下标 == g_voice_clips[] 下标（0急停…10暂停），直接传 a。
             *   必须放在采集完成后：voice_say_clip() 会打 600ms 回采静默戳，
             *   capture_sentence() 每帧查 speaker_cooldown，故回读声不会污染下一遍。 */
            if (!s_cancel) {
                voice_say_clip(a);
            }
        } else {
            ESP_LOGW(TAG, "  ✗ 没听到（超时或太短），这一遍作废，稍后可用 `KWS TRAIN %d` 重训",
                     a + 1);
        }
        if (train_delay(KWS_TRAIN_GAP_MS)) {
            ESP_LOGW(TAG, "  训练已取消（采集后），不再进入下一遍");
            break;
        }
    }

    /* ★ v0.3.18 每训完一个动作立刻落盘（春哥 2026-11-26 训练只活下 1/33 的真因）
     *   原来只在 handle_train_request() 结尾整体存一次盘 ⇒ 训练一旦中途被打断
     *   （按 K3 取消、按返回、手滑断电、2 分钟太长人走开），已采到的模板全部丢。
     *   用户看到的「训了一轮还是未训练」就是这一条，不是算法问题。
     *   代价：每动作多擦一次 model 分区（≈160ms），11 个动作多 1.7s。
     *   仍然要求停车训练（擦写期间 cache 关闭，控制任务 160ms 不跑）。 */
    /* ★ v0.3.36 取消时不再擦写：160ms cache 关闭会让控制任务卡一下，
     *   用户已经按返回了，不该再有动作。已采模板留在内存，下次训练续用。 */
    if (!s_cancel && tmpl_count() > 0) {
        const esp_err_t e = store_save();
        ESP_LOGW(TAG, "  ✓ 本动作已落盘（累计 %d/%d）err=%s",
                 tmpl_count(), KWS_N_ACT * KWS_TMPL_PER_ACT, esp_err_to_name(e));
    }
}

/**
 * @brief 训练结束后就地标定门限（★ v0.14.2）
 *
 * @details 为什么必须自动标定：
 *          KWS_ACCEPT_THRESH=20 是拍脑袋的起点。真实人声「同词两遍」和
 *          「不同词之间」的距离因口音/语速/房间差异极大，靠人反复试门限
 *          非常低效（用户已经为此折腾了很多轮）。
 *          训练一结束，模板全在内存里，直接量一遍：
 *            同词最大距离  = 这个人的"说同一句话的抖动上限"
 *            异词最小距离  = 最容易混的两个词之间的距离
 *          取两者中点做门限，既不会误拒自己，也不会把两个词混为一谈。
 *          算完立刻落盘，重启不用重标。
 */
static void calibrate_thresh(void)
{
    int same_max = 0;          /* 同词模板之间的最大距离 */
    int diff_min = 0x7FFFFFFF; /* 不同词之间的最小距离 */
    int n_same = 0, n_diff = 0;

    for (int a = 0; a < KWS_N_ACT; a++) {
        for (int t1 = 0; t1 < KWS_TMPL_PER_ACT; t1++) {
            if (!s_valid[a][t1]) {
                continue;
            }
            for (int t2 = t1 + 1; t2 < KWS_TMPL_PER_ACT; t2++) {
                if (!s_valid[a][t2]) {
                    continue;
                }
                const int d = (int)dtw_calc(tmpl_ptr(a, t1), s_frames[a][t1],
                                            tmpl_ptr(a, t2), s_frames[a][t2]);
                if (d > same_max) {
                    same_max = d;
                }
                n_same++;
            }
        }
    }

    /* 异词只比每个动作的第 0 个模板：O(n²) 但 n=8，代价可忽略 */
    for (int a = 0; a < KWS_N_ACT; a++) {
        if (!s_valid[a][0]) {
            continue;
        }
        for (int b = a + 1; b < KWS_N_ACT; b++) {
            if (!s_valid[b][0]) {
                continue;
            }
            const int d = (int)dtw_calc(tmpl_ptr(a, 0), s_frames[a][0],
                                        tmpl_ptr(b, 0), s_frames[b][0]);
            if (d < diff_min) {
                diff_min = d;
            }
            n_diff++;
        }
    }

    if (n_same == 0 || n_diff == 0) {
        ESP_LOGW(TAG, "门限标定跳过：同词对 %d / 异词对 %d（模板不足，沿用 %d）",
                 n_same, n_diff, s_thresh);
        return;
    }

    int sug = (same_max + diff_min) / 2;
    if (sug < same_max + 2) {
        sug = same_max + 2;       /* 至少要能接受自己说的同一句话 */
    }
    if (same_max * 2 > diff_min) {
        ESP_LOGW(TAG, "⚠ 同词抖动(%d) 与异词间距(%d) 太接近 —— 这两个词可能容易混，"
                      "建议换更区分的词或说慢一点重训", same_max, diff_min);
    }
    if (sug < KWS_THRESH_MIN) { sug = KWS_THRESH_MIN; }
    if (sug > KWS_THRESH_MAX) { sug = KWS_THRESH_MAX; }

    s_thresh = sug;
    ESP_LOGW(TAG, "@@KWS 门限已自动标定 = %d（同词最大 %d / 异词最小 %d，%d+%d 对）",
             sug, same_max, diff_min, n_same, n_diff);
}

/** @brief 处理训练请求（返回 true 表示本次循环被训练占用） */
static bool handle_train_request(void)
{
    const int req = s_train_req;
    if (req == KWS_TRAIN_NONE) {
        return false;
    }
    s_train_req = KWS_TRAIN_NONE;

    /* ★ v0.3.36 取消请求可能在「排队 → 任务被调度」这个窗口里到达。
     *   原来 s_cancel 在训练前 beep 之后才清零，会把刚收到的取消抹掉 ⇒ 训练照跑。
     *   现在开头先判：取消已到就直接丢弃本次请求，一声不响、不擦写。 */
    if (s_cancel) {
        s_cancel = false;
        memset((void *)&s_ts, 0, sizeof(s_ts));
        s_ts.phase = 2;
        s_ts.training = false;
        s_training = false;
        ESP_LOGW(TAG, "@@TRN 训练在开始前已取消 → 丢弃（不发声/不擦写）");
        return true;
    }
    s_cancel = false;
    s_training = true;
    memset((void *)&s_ts, 0, sizeof(s_ts));
    s_ts.training = true;
    s_ts.act = 0;
    s_ts.slot = 0;

    /* 训练与保存期间会擦写 model 分区（约 160ms），此时 cache 被禁用、
     *   控制任务无法运行 —— 车必须在停着的状态训练，否则那 160ms 会失控。 */
    ESP_LOGW(TAG, "@@TRN 阶段=0/开始训练：**请确认车已停稳**（保存时会擦写 flash，约 160ms 控制暂停）");

    /* 训练前先把音频链路稳定一下，避免第一遍吃到复位尾巴的爆音。
     * ★ v0.3.36 这一声之后也要能被取消打断，不再无条件往下跑。 */
    ESP_LOGW(TAG, "@@TRN 阶段=1/beep 前");
    if (!s_cancel) {
        bsp_audio_beep(AUDIO_BEEP_FREQ_HZ, KWS_TRAIN_BEEP_MS);
        ESP_LOGW(TAG, "@@TRN 阶段=2/beep 完成");
        train_delay(KWS_TRAIN_GAP_MS);
    }

    if (!s_cancel) {
        if (req >= 0 && req < KWS_N_ACT) {
            train_action(req);
        } else if (req == KWS_TRAIN_ALL) {
            for (int a = 0; a < KWS_N_ACT && !s_cancel; a++) {
                train_action(a);
            }
        }
    }
    if (s_cancel) {
        /* ★ v0.3.36 取消 = 立刻安静：不标定、不存盘、不响结束双音。
         *   原来这三件事无条件执行，用户按返回后还能听到「滴滴」+ 160ms 卡顿。 */
        ESP_LOGW(TAG, "===== 训练被取消：已采 %d 个模板（留内存），跳过标定/存盘/结束音 =====",
                 tmpl_count());
    } else {
        ESP_LOGW(TAG, "@@TRN 阶段=3/开始标定门限");
        calibrate_thresh();          /* ★ 先标定门限，再存盘（门限也一起落盘） */

        ESP_LOGW(TAG, "@@TRN 阶段=4/开始存盘（擦写 flash 约 160ms）");
        const esp_err_t err = store_save();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "模板保存失败：%s（本次训练结果只留在内存，断电会丢）",
                     esp_err_to_name(err));
        }
        ESP_LOGW(TAG, "@@TRN 阶段=5/存盘完成 err=%d", (int)err);

        bsp_audio_beep(AUDIO_BEEP_FREQ_HZ, KWS_TRAIN_BEEP_MS * 2);
        ESP_LOGW(TAG, "===== 训练结束：%d/%d 个模板可用 =====",
                 tmpl_count(), KWS_N_ACT * KWS_TMPL_PER_ACT);
    }
    s_cancel = false;       /* 复位，避免把下一次「开始训练」误判成取消 */
    s_ts.phase = 2;
    s_ts.training = false;
    s_training = false;
    return true;
}

/* ───────── 任务 ───────── */

static void kws_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "识别任务启动：%d 动作 × %d 模板，门限 %d（可 `KWS THR <n>` 现场调）",
             KWS_N_ACT, KWS_TMPL_PER_ACT, s_thresh);
    if (tmpl_count() == 0) {
        ESP_LOGW(TAG, "模板为空 → 不产出动作。发 BLE `KWS TRAIN` 开始训练（约 2 分钟）");
    }

    while (s_run) {
        if (handle_train_request()) {
            continue;
        }
        recognize_once();
    }

    ESP_LOGI(TAG, "识别任务退出");
    s_task = NULL;
    vTaskDelete(NULL);
}

/* ───────── 对外接口 ───────── */

esp_err_t voice_kws_start(void)
{
    if (s_task != NULL) {
        return ESP_OK;
    }
    if (!bsp_audio_ready()) {
        ESP_LOGE(TAG, "音频通路未就绪（bsp_audio_init 失败）—— 没有 MIC 就没法识别");
        return ESP_ERR_INVALID_STATE;
    }

    s_dsp = kws_dsp_create();
    if (s_dsp == NULL) {
        return ESP_ERR_NO_MEM;
    }

    const size_t tmpl_bytes = (size_t)KWS_N_ACT * KWS_TMPL_PER_ACT * KWS_TMPL_BYTES;
    s_tmpl_buf = (int8_t *)alloc_big(tmpl_bytes);                 /* 可放 PSRAM */
    s_store    = (uint8_t *)alloc_big(KWS_STORE_MAX_BYTES);       /* 镜像放 PSRAM（读分区可直达 PSRAM） */
    if (s_tmpl_buf == NULL || s_store == NULL) {
        ESP_LOGE(TAG, "模板缓冲分配失败：%s（%u + %u 字节）",
                 (s_tmpl_buf == NULL) ? "模板区(PSRAM)" : "分区镜像(PSRAM)",
                 (unsigned)tmpl_bytes, (unsigned)KWS_STORE_MAX_BYTES);
        voice_kws_stop();
        return ESP_ERR_NO_MEM;
    }
    memset(s_tmpl_buf, 0, tmpl_bytes);

    memset(s_win, 0, sizeof(s_win));
    s_noise = KWS_VAD_SILENCE_INIT;
    s_sent_n = 0;
    s_last_name[0] = '\0';
    s_last_dist = -1;
    s_near_cnt = 0;

    store_load();

    /* 噪声底从 0 起算，任务头 1~2 秒会自动收敛到实际环境电平。
     * 这也是为什么训练前要求环境安静：起点越低，第一句话越容易被完整采到。 */

    s_run = true;
    const BaseType_t ok = xTaskCreatePinnedToCore(kws_task, "voice_kws", KWS_TASK_STACK,
                                                  NULL, VOICE_TASK_PRIO, &s_task, 0);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "识别任务创建失败（栈 %d）", KWS_TASK_STACK);
        s_run = false;
        voice_kws_stop();
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

void voice_kws_stop(void)
{
    s_run = false;
    for (int i = 0; i < VOICE_SR_STOP_WAIT_N && s_task != NULL; i++) {
        vTaskDelay(pdMS_TO_TICKS(VOICE_SR_STOP_STEP_MS));
    }

    if (s_dsp != NULL) {
        kws_dsp_destroy(s_dsp);
        s_dsp = NULL;
    }
    if (s_tmpl_buf != NULL) {
        heap_caps_free(s_tmpl_buf);
        s_tmpl_buf = NULL;
    }
    if (s_store != NULL) {
        heap_caps_free(s_store);
        s_store = NULL;
    }
}

bool voice_kws_ready(void)
{
    return s_task != NULL;
}

int voice_kws_action_count(void)
{
    return KWS_N_ACT;
}

int voice_kws_tmpl_of(int idx)
{
    if (idx < 0 || idx >= KWS_N_ACT) {
        return 0;
    }
    int n = 0;
    for (int t = 0; t < KWS_TMPL_PER_ACT; t++) {
        if (s_valid[idx][t]) {
            n++;
        }
    }
    return n;
}

const char *voice_kws_action_name(int idx)
{
    if (idx < 0 || idx >= KWS_N_ACT) {
        return "?";
    }
    return k_acts[idx].train_cn;
}

esp_err_t voice_kws_train(int act_idx)
{
    if (s_task == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (s_training || s_train_req != KWS_TRAIN_NONE) {
        return ESP_ERR_INVALID_STATE;
    }
    if (act_idx >= 0 && act_idx >= KWS_N_ACT) {
        return ESP_ERR_INVALID_ARG;
    }
    s_train_req = (act_idx < 0) ? KWS_TRAIN_ALL : act_idx;
    return ESP_OK;
}

bool voice_kws_training(void)
{
    return s_training;
}

bool voice_kws_train_pending(void)
{
    return s_train_req != KWS_TRAIN_NONE;
}

esp_err_t voice_kws_clear(void)
{
    if (s_tmpl_buf == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    memset(s_valid, 0, sizeof(s_valid));
    memset(s_frames, 0, sizeof(s_frames));
    memset(s_tmpl_buf, 0, (size_t)KWS_N_ACT * KWS_TMPL_PER_ACT * KWS_TMPL_BYTES);
    s_last_name[0] = '\0';
    s_last_dist = -1;
    ESP_LOGW(TAG, "模板已清空 —— 需要重新训练");
    return store_save();
}

int voice_kws_set_thresh(int thresh)
{
    if (s_tmpl_buf == NULL) {
        return -1;
    }
    if (thresh < KWS_THRESH_MIN) {
        thresh = KWS_THRESH_MIN;
    }
    if (thresh > KWS_THRESH_MAX) {
        thresh = KWS_THRESH_MAX;
    }
    s_thresh = thresh;
    ESP_LOGW(TAG, "门限改为 %d（不落盘，重启回到 %d；满意就把 KWS_ACCEPT_THRESH 写回 app_config.h）",
             s_thresh, KWS_ACCEPT_THRESH);
    return s_thresh;
}

int voice_kws_get_thresh(void)
{
    return (s_tmpl_buf == NULL) ? -1 : s_thresh;
}

void voice_kws_report(char *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }
    snprintf(buf, len, "KWS ready=%d act=%d tmpl=%d/%d thr=%d last=%s d=%d train=%d",
             s_run ? 1 : 0, KWS_N_ACT,
             tmpl_count(), KWS_N_ACT * KWS_TMPL_PER_ACT,
             s_thresh,
             (s_last_name[0] != '\0') ? s_last_name : "-",
             s_last_dist, s_training ? 1 : 0);
}

float voice_kws_live_db(void)
{
    return s_live_db;
}

int voice_kws_last_idx(void)
{
    return s_last_idx;
}

float voice_kws_noise_floor(void)
{
    return s_noise;
}

void voice_kws_train_state(kws_train_state_t *out)
{
    if (out == NULL) {
        return;
    }
    *out = s_ts;             /* 结构体小，整体拷贝；竞争只影响一帧显示，不影响训练本身 */
}

void voice_kws_train_cancel(void)
{
    /* ★ v0.3.36 原来只认 s_training，漏掉「请求已排队、任务还没调度」的窗口；
     *   另外非训练期误调不该污染状态，否则会把下一次「开始训练」误判成取消。 */
    if (s_training || s_train_req != KWS_TRAIN_NONE) {
        s_cancel = true;
        ESP_LOGW(TAG, "@@KWS 收到取消请求（training=%d req=%d）→ 立即中止",
                 (int)s_training, s_train_req);
    }
}
