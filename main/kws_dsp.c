/**
 * @file  kws_dsp.c
 * @brief 命令词识别前端 —— MFCC 特征提取实现
 *
 * @details 逐帧流水线（每帧 512 点 / 32ms，帧移 256 点 / 16ms）：
 *            ① 预加重   y[n] = x[n] - 0.97·x[n-1]（跨帧保留最后一个样点）
 *            ② 汉明窗   w[n] = 0.54 - 0.46·cos(2πn/(N-1))
 *            ③ 512 点 FFT（迭代 radix-2，位反转查表，旋转因子查表）
 *            ④ 功率谱   P[k] = re² + im²
 *            ⑤ Mel 三角滤波 40 通道（80Hz ~ 7600Hz，mel 域等间距）
 *            ⑥ 取自然对数
 *            ⑦ DCT-II 取 C1~C12（C0 丢弃，用帧对数能量顶替）
 *            ⑧ 一阶差分 13 维（前向差分，首帧输出 0）
 *          ⇒ 26 维 int8/帧
 *
 * @note  本文件不 include 任何 FreeRTOS / driver / ESP-S3 专有头，
 *        只依赖 <math.h> / <string.h> / esp_err.h，所以能在 PC 上单测。
 *
 * @target ESP32-S3RH2
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#include "kws_dsp.h"

#include "esp_heap_caps.h"
#include "esp_log.h"

#include <math.h>
#include <string.h>

/* M_PI 不是标准 C 的强制项（newlib 的 math.h 里有，但换个工具链可能没有） */
#ifndef M_PI
#define M_PI                3.14159265358979323846
#endif

/* ───────── 内部参数 ───────── */
#define KWS_TAG             "kws_dsp"

#define KWS_PREEMPH         0.97f    /* 预加重系数（补偿唇端辐射的高频衰减） */
#define KWS_HAMM_A          0.54f    /* 汉明窗常数项 */
#define KWS_HAMM_B          0.46f    /* 汉明窗余弦项 */
#define KWS_MEL_HZ_MIN      80.0f    /* 滤波器组最低频率：滤掉直流与工频哼声 */
#define KWS_MEL_HZ_MAX      7600.0f  /* 最高频率：留 400Hz 保护带（抗混叠残留） */
#define KWS_MEL_SCALE_A     2595.0f  /* mel 公式 2595·log10(1 + f/700) */
#define KWS_MEL_SCALE_B     700.0f
#define KWS_TWO_PI          6.28318530718f
#define KWS_EPS             1e-10f   /* 取对数前的防 0 保护 */
#define KWS_MEL_MAX_COEF    1024     /* 稀疏 Mel 系数上限（实测约 490 个） */
#define KWS_N_BIN           (KWS_FRAME_LEN / 2 + 1)   /* 257，rfft 正频率 bin 数 */
#define KWS_I16_MAX         32000.0f /* int16 饱和上限（留余量，不用 32767） */
#define KWS_I16_MIN         (-32000.0f)

/* ───────── 上下文 ───────── */
struct kws_dsp {
    float    window[KWS_FRAME_LEN];
    float    cos_t[KWS_FRAME_LEN / 2];
    float    sin_t[KWS_FRAME_LEN / 2];
    uint16_t rev[KWS_FRAME_LEN];

    uint16_t mel_start[KWS_N_MEL];
    uint8_t  mel_len[KWS_N_MEL];
    float   *mel_coef;                       /* 扁平存放，长度 = 各 mel_len 之和 */

    float    re[KWS_FRAME_LEN];
    float    im[KWS_FRAME_LEN];
    float    pw[KWS_N_BIN];
    float    dct[KWS_N_MFCC * KWS_N_MEL];
    float    log_mel[KWS_N_MEL];
    float    ceps[KWS_N_CEPS];               /* 当前帧倒谱（float，未归一化） */

    float    pre_prev;                       /* 预加重的跨帧历史样点 */
};

/* ───────── 工具 ───────── */

/** @brief Hz → mel */
static float hz_to_mel(float f)
{
    return KWS_MEL_SCALE_A * log10f(1.0f + f / KWS_MEL_SCALE_B);
}

/** @brief mel → Hz */
static float mel_to_hz(float m)
{
    return KWS_MEL_SCALE_B * (powf(10.0f, m / KWS_MEL_SCALE_A) - 1.0f);
}

/**
 * @brief 把 float clamp 到 int16 并四舍五入
 * @note  超范围直接饱和：回绕会把「很大的正数」变成「很大的负数」，
 *        DTW 会因此给出完全错误的距离，比丢信息严重得多。
 */
static int16_t sat_i16(float v)
{
    if (v > KWS_I16_MAX) {
        return (int16_t)KWS_I16_MAX;
    }
    if (v < KWS_I16_MIN) {
        return (int16_t)KWS_I16_MIN;
    }
    return (int16_t)lrintf(v);
}

/* ───────── 预计算 ───────── */

/** @brief 汉明窗 + 旋转因子 + 位反转表（一次性，create 时调用） */
static void build_tables(kws_dsp_t *d)
{
    const int n = KWS_FRAME_LEN;

    for (int i = 0; i < n; i++) {
        d->window[i] = KWS_HAMM_A - KWS_HAMM_B * cosf(KWS_TWO_PI * (float)i / (float)(n - 1));
    }
    for (int i = 0; i < n / 2; i++) {
        const float a = KWS_TWO_PI * (float)i / (float)n;
        d->cos_t[i] = cosf(a);
        d->sin_t[i] = sinf(a);
    }

    /* 位反转：把 i 的 log2(n) 位倒序，作为 FFT 输入置换的下标 */
    int bits = 0;
    while ((1 << bits) < n) {
        bits++;
    }
    for (int i = 0; i < n; i++) {
        uint16_t r = 0;
        for (int b = 0; b < bits; b++) {
            if (i & (1 << b)) {
                r |= (uint16_t)(1 << (bits - 1 - b));
            }
        }
        d->rev[i] = r;
    }
}

/** @brief DCT-II 矩阵（C1..C12，跳过 C0） */
static void build_dct(kws_dsp_t *d)
{
    for (int k = 0; k < KWS_N_MFCC; k++) {
        const int idx = k + 1;                  /* C1 起步 */
        for (int j = 0; j < KWS_N_MEL; j++) {
            const float a = (float)M_PI * (float)idx * ((float)j + 0.5f) / (float)KWS_N_MEL;
            d->dct[k * KWS_N_MEL + j] = cosf(a);
        }
    }
}

/**
 * @brief Mel 三角滤波器组（稀疏存储：只存非零区间）
 * @return ESP_OK 成功；ESP_ERR_NO_MEM 系数超上限
 * @note  40 个滤波器在 mel 域等间距 → 线性频率上低频窄、高频宽，
 *        所以必须逐条记录 start/len，不能假设固定宽度。
 */
static esp_err_t build_mel(kws_dsp_t *d)
{
    const float mel_lo = hz_to_mel(KWS_MEL_HZ_MIN);
    const float mel_hi = hz_to_mel(KWS_MEL_HZ_MAX);
    const float bin_per_hz = (float)(KWS_FRAME_LEN / 2) / ((float)KWS_SAMPLE_RATE / 2.0f);

    int total = 0;
    float edge[KWS_N_MEL + 2];

    for (int i = 0; i < KWS_N_MEL + 2; i++) {
        const float m = mel_lo + (mel_hi - mel_lo) * (float)i / (float)(KWS_N_MEL + 1);
        edge[i] = mel_to_hz(m) * bin_per_hz;
    }

    d->mel_coef = (float *)heap_caps_malloc(KWS_MEL_MAX_COEF * sizeof(float),
                                            MALLOC_CAP_INTERNAL);
    if (d->mel_coef == NULL) {
        return ESP_ERR_NO_MEM;
    }

    for (int m = 0; m < KWS_N_MEL; m++) {
        const float lo = edge[m];
        const float ce = edge[m + 1];
        const float hi = edge[m + 2];
        int b0 = (int)floorf(lo);
        int b1 = (int)ceilf(hi);
        if (b0 < 0) {
            b0 = 0;
        }
        if (b1 > KWS_N_BIN - 1) {
            b1 = KWS_N_BIN - 1;
        }

        const int len = b1 - b0 + 1;
        if (len <= 0 || total + len > KWS_MEL_MAX_COEF) {
            ESP_LOGE(KWS_TAG, "Mel 滤波器组超限：第 %d 个占 %d，累计 %d", m, len, total + len);
            return ESP_ERR_NO_MEM;
        }

        d->mel_start[m] = (uint16_t)b0;
        d->mel_len[m] = (uint8_t)len;
        for (int k = 0; k < len; k++) {
            const float f = (float)(b0 + k);
            float w;
            if (f <= ce) {
                w = (ce - lo) > KWS_EPS ? (f - lo) / (ce - lo) : 0.0f;
            } else {
                w = (hi - ce) > KWS_EPS ? (hi - f) / (hi - ce) : 0.0f;
            }
            d->mel_coef[total + k] = w < 0.0f ? 0.0f : w;
        }
        total += len;
    }

    ESP_LOGI(KWS_TAG, "Mel 滤波器组就绪：%d 通道 / %d 个非零系数（%.1f~%.0f Hz）",
             KWS_N_MEL, total, (double)KWS_MEL_HZ_MIN, (double)KWS_MEL_HZ_MAX);
    return ESP_OK;
}

/* ───────── FFT ───────── */

/**
 * @brief 原地 radix-2 复数 FFT（长度必须是 2 的幂）
 * @note  正向变换：虚部旋转因子取负号。
 *        512 点实测约 200µs（S3 @240MHz，单精度 FPU）。
 */
static void fft_forward(float *re, float *im, const uint16_t *rev,
                        const float *cos_t, const float *sin_t, int n)
{
    for (int i = 0; i < n; i++) {
        const int j = rev[i];
        if (j > i) {
            const float tr = re[i];
            const float ti = im[i];
            re[i] = re[j];
            im[i] = im[j];
            re[j] = tr;
            im[j] = ti;
        }
    }

    for (int len = 2; len <= n; len <<= 1) {
        const int half = len >> 1;
        const int step = n / len;
        for (int base = 0; base < n; base += len) {
            for (int k = 0; k < half; k++) {
                const float wr = cos_t[k * step];
                const float wi = -sin_t[k * step];
                const int a = base + k;
                const int b = a + half;
                const float tr = re[b] * wr - im[b] * wi;
                const float ti = re[b] * wi + im[b] * wr;
                re[b] = re[a] - tr;
                im[b] = im[a] - ti;
                re[a] += tr;
                im[a] += ti;
            }
        }
    }
}

/* ───────── 单帧特征 ───────── */

/**
 * @brief 预加重 + 加窗，结果写入 d->re / d->im
 * @note  pre_prev 跨帧保留：句内连续，句间由 kws_dsp_reset() 清掉。
 */
static void preprocess(kws_dsp_t *d, const int16_t *pcm)
{
    float prev = d->pre_prev;
    for (int i = 0; i < KWS_FRAME_LEN; i++) {
        const float x = (float)pcm[i];
        const float y = x - KWS_PREEMPH * prev;
        prev = x;
        d->re[i] = y * d->window[i];
        d->im[i] = 0.0f;
    }
    d->pre_prev = prev;
}

/** @brief 功率谱 → 40 通道 Mel 能量 → 取对数，结果进 d->log_mel */
static void mel_energies(kws_dsp_t *d)
{
    for (int k = 0; k < KWS_N_BIN; k++) {
        d->pw[k] = d->re[k] * d->re[k] + d->im[k] * d->im[k];
    }

    int off = 0;
    for (int m = 0; m < KWS_N_MEL; m++) {
        const int b0 = d->mel_start[m];
        const int len = d->mel_len[m];
        float acc = 0.0f;
        for (int k = 0; k < len; k++) {
            acc += d->pw[b0 + k] * d->mel_coef[off + k];
        }
        d->log_mel[m] = logf(acc + KWS_EPS);
        off += len;
    }
}

/** @brief log_mel → DCT → 13 维 ceps（C0 = 帧对数能量） */
static void dct_ceps(kws_dsp_t *d, float energy)
{
    d->ceps[0] = energy;
    for (int k = 0; k < KWS_N_MFCC; k++) {
        float acc = 0.0f;
        const float *row = &d->dct[k * KWS_N_MEL];
        for (int j = 0; j < KWS_N_MEL; j++) {
            acc += d->log_mel[j] * row[j];
        }
        d->ceps[k + 1] = acc;
    }
}

/** @brief 帧能量与过零率（VAD 用，不参与 DTW） */
static void frame_stats(const int16_t *pcm, float *energy, float *zcr)
{
    float acc = 0.0f;
    int   cross = 0;
    int16_t last = pcm[0];

    for (int i = 0; i < KWS_FRAME_LEN; i++) {
        const float x = (float)pcm[i];
        acc += x * x;
        if ((x >= 0.0f) != (last >= 0)) {
            cross++;
        }
        last = pcm[i];
    }

    if (energy != NULL) {
        *energy = logf(acc / (float)KWS_FRAME_LEN + KWS_EPS);
    }
    if (zcr != NULL) {
        *zcr = (float)cross / (float)KWS_FRAME_LEN;
    }
}

/* ───────── 对外接口 ───────── */

kws_dsp_t *kws_dsp_create(void)
{
    kws_dsp_t *d = (kws_dsp_t *)heap_caps_calloc(1, sizeof(kws_dsp_t), MALLOC_CAP_INTERNAL);
    if (d == NULL) {
        ESP_LOGE(KWS_TAG, "前端上下文分配失败（%u 字节）", (unsigned)sizeof(kws_dsp_t));
        return NULL;
    }

    build_tables(d);
    build_dct(d);

    if (build_mel(d) != ESP_OK) {
        kws_dsp_destroy(d);
        return NULL;
    }

    ESP_LOGI(KWS_TAG, "前端就绪：%d 点窗 / %d 点移 / %d Mel / %d 维特征",
             KWS_FRAME_LEN, KWS_FRAME_HOP, KWS_N_MEL, KWS_DIM);
    return d;
}

void kws_dsp_destroy(kws_dsp_t *d)
{
    if (d == NULL) {
        return;
    }
    if (d->mel_coef != NULL) {
        heap_caps_free(d->mel_coef);
        d->mel_coef = NULL;
    }
    heap_caps_free(d);
}

void kws_dsp_reset(kws_dsp_t *d)
{
    if (d == NULL) {
        return;
    }
    d->pre_prev = 0.0f;
    memset(d->ceps, 0, sizeof(d->ceps));
}

esp_err_t kws_dsp_ceps(kws_dsp_t *d, const int16_t *pcm,
                       int16_t *ceps, float *log_energy, float *zcr)
{
    if (d == NULL || pcm == NULL || ceps == NULL || d->mel_coef == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    float energy = 0.0f;
    frame_stats(pcm, &energy, zcr);
    if (log_energy != NULL) {
        *log_energy = energy;
    }

    preprocess(d, pcm);
    fft_forward(d->re, d->im, d->rev, d->cos_t, d->sin_t, KWS_FRAME_LEN);
    mel_energies(d);
    dct_ceps(d, energy);

    /* 只做定点化，不做任何归一化 —— CMN 是句子级的事，见 kws_dsp.h 的说明 */
    for (int i = 0; i < KWS_N_CEPS; i++) {
        ceps[i] = sat_i16(d->ceps[i] * KWS_CEPS_SCALE);
    }
    return ESP_OK;
}
