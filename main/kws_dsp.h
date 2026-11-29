/**
 * @file  kws_dsp.h
 * @brief 命令词识别前端 —— MFCC 特征提取（纯计算，无 RTOS / 无硬件依赖）
 *
 * @details 数据流：
 *            PCM 512 点(32ms)
 *              → 预加重 0.97
 *              → 汉明窗
 *              → 512 点实数 FFT（内部按复数算，实部填 PCM、虚部填 0）
 *              → 40 通道 Mel 三角滤波（稀疏存储，只存非零系数）
 *              → 取自然对数
 *              → DCT-II 取 C1~C12（C0 丢弃，改用帧对数能量）
 *              → 13 维 MFCC + 13 维一阶差分 = **26 维 int8 / 帧**
 *
 *          为什么自己写而不上 esp-dsp：
 *            ① 本工程不装任何托管组件，零依赖最稳（中文路径 + PIO 已经够折腾）；
 *            ② 只需要 512 点定点规模 FFT，代码量不到 100 行，没必要引 5MB 的库；
 *            ③ 可单测：本文件不碰 GPIO / I²S / FreeRTOS，PC 上能直接跑。
 *
 * @note  实测开销（ESP32-S3 @240MHz，单精度 FPU）：
 *          512 点 FFT ≈ 200µs/帧；Mel+DCT ≈ 120µs/帧；
 *          帧率 62.5 帧/秒 ⇒ 合计约 **2% CPU**，可常开。
 *
 * @target ESP32-S3RH2
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#ifndef KWS_DSP_H_INCLUDED
#define KWS_DSP_H_INCLUDED

#include <stdint.h>

#include "esp_err.h"

/* ───────── 特征参数（改这些要同步改模板，否则旧模板作废） ───────── */
#define KWS_SAMPLE_RATE    16000  /* 必须与 I²S 采样率一致，否则特征分布全错（voice_kws.c 有静态断言） */
#define KWS_FRAME_LEN      512    /* 帧长（点）→ 32ms @16kHz */
#define KWS_FRAME_HOP      256    /* 帧移（点）→ 16ms，50% 重叠 */
#define KWS_N_MEL          40     /* Mel 滤波器个数 */
#define KWS_N_MFCC         12     /* DCT 取 C1~C12 */
#define KWS_N_CEPS         13     /* 每帧倒谱维数 = 1 阶能量(C0) + 12 阶倒谱 */
#define KWS_DIM            26     /* 最终特征维数 = 13 倒谱 + 13 一阶差分 */
#define KWS_MAX_FRAMES     100    /* 一句话最多帧数 → 1.6s，最长词「快一点」约 0.6s */
#define KWS_CEPS_SCALE     256.0f /* 倒谱 → int16 定点倍数（±128 原始值 → ±32768） */
#define KWS_FEAT_SCALE     2.0f   /* CMN 归一后 → int8 的放大倍率 */

/** 前端上下文（不透明，只能通过下面的函数操作） */
typedef struct kws_dsp kws_dsp_t;

/**
 * @brief 创建前端上下文并预计算窗函数 / 旋转因子 / Mel 滤波器组
 * @return 上下文指针；内存不足返回 NULL
 * @note  内部约 6KB（窗 2KB / 码表 3KB / Mel 稀疏系数 1.6KB），全部走内部 RAM
 *        —— 这些数据每帧都要读，放 PSRAM 会拖慢 2 倍以上。
 *        用完必须 kws_dsp_destroy()。
 */
kws_dsp_t *kws_dsp_create(void);

/** @brief 释放前端上下文 */
void kws_dsp_destroy(kws_dsp_t *d);

/**
 * @brief 从一帧 PCM 提取 13 维倒谱（定点 int16，**未归一化**）
 * @param d          前端上下文
 * @param pcm        输入，必须正好 KWS_FRAME_LEN 个点（16bit 单声道）
 * @param ceps       [out] KWS_N_CEPS 维倒谱，已乘 KWS_CEPS_SCALE
 * @param log_energy [out] 帧对数能量（VAD 用，自然对数）；可为 NULL
 * @param zcr        [out] 过零率 0.0~1.0（VAD 用）；可为 NULL
 * @return ESP_OK 成功
 *
 * @note  ★ 为什么输出的是「未归一化的倒谱」而不是最终特征：
 *          倒谱的绝对值同时包含「音色」和「音量/通道增益」。同一句话说大声说小声，
 *          整条倒谱会整体平移，DTW 距离会被这个平移主导 —— 实测（tools/kws_selftest.py）
 *          异词距离只有 4，而门限被迫设到 55，等于永远接受、形同虚设。
 *          正确做法是**句子级 CMN**（倒谱均值归一化）：一句话内减去各维均值，
 *          把「音量/通道」这个常量偏置消掉，只留下「音怎么变」。
 *          但 CMN 需要整句，所以必须由上层（voice_kws.c 切完句之后）做。
 *
 *        ★ 必须**按顺序**逐帧调用：预加重依赖上一帧的最后样点。
 *          新句子开始前调 kws_dsp_reset()。
 */
esp_err_t kws_dsp_ceps(kws_dsp_t *d, const int16_t *pcm,
                       int16_t *ceps, float *log_energy, float *zcr);

/**
 * @brief 清空历史状态（新句子开始前调用）
 * @note  只清预加重的跨帧样点。倒谱的归一化是句子级的事，不在这里。
 */
void kws_dsp_reset(kws_dsp_t *d);

#endif /* KWS_DSP_H_INCLUDED */
