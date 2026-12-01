/**
 * @file  voice_kws.h
 * @brief 板上自研命令词识别 —— MFCC + DTW 后端（用板载 MIC，零外挂）
 *
 * @details 为什么有这个后端：
 *            本板的音频硬件是完整的 —— MIC1 → C66 → ES8311(0x18) → I²S → PCM，
 *            功放 NS4150B 与喇叭也在板上（bsp_audio.c 已实现采集与放音）。
 *            唯一缺的是"识别算法"这一层。ESP-SR 在本板被 2MB PSRAM 卡死
 *            （现役模型全超限），但**没有必要因此外挂一个自带麦克风的模块**，
 *            把板上器件闲置。所以这里自己实现经典路线：
 *
 *              PCM → MFCC 26 维/帧（kws_dsp.c）→ VAD 切句 → DTW 匹配模板
 *
 * @note  ★ 适用边界（诚实说明，别拿它跟云端 ASR 比）：
 *          ✅ 固定词表（8 个动作）、固定说话人、近距离（≤1.5m）、常规室内
 *          ⚠️ 电机满速噪声下识别率会掉，需实测；掉太多就加大 MIC 增益或改回 UART 后端
 *          ❌ 不支持换人即用、不支持自由说话、不支持远场
 *
 *        ★ 模板必须现场训练：开机若模板为空，本模块不启任务，**行车完全不受影响**。
 *          训练走 BLE：`KWS TRAIN`（全部）或 `KWS TRAIN <序号>`，8 个动作约 2 分钟。
 *
 *        ★ 识别时延：VAD 判句尾需要 10 帧（160ms）+ DTW 约 25ms ⇒ **约 200ms**。
 *          比 ESP-SR 的 300~600ms 更快（因为不依赖大模型）。
 *          但仍是**软停车**：0.3m/s 车速下还会走约 6cm。安全急停只能靠按键。
 *
 * @target ESP32-S3RH2
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#ifndef VOICE_KWS_H_INCLUDED
#define VOICE_KWS_H_INCLUDED

#include <stdbool.h>
#include <stddef.h>

#include "esp_err.h"

/**
 * @brief 启动识别（加载模板 → 起任务）
 * @return ESP_OK 已启动
 *         ESP_ERR_NOT_FOUND 模板为空（还没训练过）—— 调用方应降级，不要当错误
 *         ESP_ERR_INVALID_STATE 音频通路未就绪
 *         ESP_ERR_NO_MEM 任务/缓冲分配失败
 * @note  必须 bsp_audio_init() 成功之后才能调。
 *        调用前会先做一次采样率一致性静态断言（KWS 特征按 16kHz 算的死数）。
 */
esp_err_t voice_kws_start(void);

/** @brief 停任务并释放上下文（幂等） */
void voice_kws_stop(void);

/** @brief 任务是否在跑 */
bool voice_kws_ready(void);

/* ───────── 训练 ───────── */

/** @brief 可训练的动作个数（当前 8 个） */
int voice_kws_action_count(void);

/**
 * @brief 第 idx 个动作已训好的模板数（0 ~ KWS_TMPL_PER_ACT）
 * @param idx 0 起的动作下标
 * @return 模板数；下标非法返回 0
 */
int voice_kws_tmpl_of(int idx);

/**
 * @brief 第 idx 个动作的名字（训练提示/日志用）
 * @param idx 0 ~ voice_kws_action_count()-1
 * @return 中文名；下标非法返回 "?"
 */
const char *voice_kws_action_name(int idx);

/**
 * @brief 请求训练（**异步**：立即返回，由识别任务执行）
 * @param act_idx 动作下标；传负数表示「全部剩余动作」
 * @return ESP_OK 已排队；ESP_ERR_INVALID_STATE 任务没跑或正在训练
 * @note  训练期间识别暂停。每完成一遍会打印进度，结束时自动落盘到 model 分区。
 *        训练需要安静环境（别让车在跑），每遍：提示音 → 等 600ms → 录到静音为止。
 */
esp_err_t voice_kws_train(int act_idx);

/** @brief 是否正在训练 */
bool voice_kws_training(void);

/** @brief 训练是否已排队但任务还没调度（排队窗口 s_training 仍为 false）
 *         触摸去重要用：否则排队窗口内连点第二下会重复排队/误判取消。 */
bool voice_kws_train_pending(void);

/** @brief 清空全部模板（内存 + flash），清完需要重新训练 */
esp_err_t voice_kws_clear(void);

/**
 * @brief 运行时改判据门限（现场标定用，不用重新烧固件）
 * @param thresh 新门限（KWS_THRESH_MIN ~ KWS_THRESH_MAX）
 * @return 实际生效的值（会被夹到合法区间）；引擎未启动返回 -1
 * @note  怎么定：喊每个词 5 遍记下"命中距离"，再喊词表外的词记下"差一点距离"，
 *        取两者中点。满意后再把 KWS_ACCEPT_THRESH 写回 app_config.h 固化。
 */
int voice_kws_set_thresh(int thresh);

/** @brief 当前门限；引擎未启动返回 -1 */
int voice_kws_get_thresh(void);

/**
 * @brief 把模板状态写成人能读的一行（BLE `KWS` 命令返回用）
 * @param buf 输出缓冲
 * @param len 缓冲长度
 * @note  形如：`KWS ready=1 act=8 tmpl=19/24 thr=55 last=FORWARD d=31`
 */
void voice_kws_report(char *buf, size_t len);

/** @brief 最近一帧 ln 能量（语音测试页电平表）；任务未跑时维持上次值 */
float voice_kws_live_db(void);

/** @brief 当前自适应噪声底（ln 能量）；VAD 触发门限 = 此值 + KWS_VAD_ON_DB */
float voice_kws_noise_floor(void);

/** @brief 最近命中词在动作表的下标（0~7）；从未命中返回 -1 */
int voice_kws_last_idx(void);

/**
 * @brief 训练进度快照（★ v0.14.2 为「屏上引导」而加，不依赖喇叭提示音）
 *
 * @details 为什么必须走 UI 引导：
 *          本机**没接喇叭**，训练原本靠「嘀」一声提示"该说了"，用户根本听不到，
 *          于是每遍都超时作废 ⇒ 训练必然全失败。改成屏上大字提示：
 *          第几个词、第几遍、现在该说还是正在录、这一遍采到没采到。
 */
typedef struct {
    bool training;   /* 是否正在训练（UI tick 据此切到训练画面） */
    int  act;        /* 当前动作下标 0..N-1 */
    int  slot;       /* 当前第几遍 0..KWS_TMPL_PER_ACT-1 */
    int  phase;      /* 0=准备 1=正在录 2=采到了 3=没采到 */
    int  frames;     /* 最近一遍采到的帧数 */
} kws_train_state_t;

/** @brief 取训练进度（无锁快照，UI 每 150ms 轮询一次即可） */
void voice_kws_train_state(kws_train_state_t *out);

/** @brief 请求取消正在进行的训练（K3 短按）；最多 3s 后停下并保存已采模板 */
void voice_kws_train_cancel(void);

#endif /* VOICE_KWS_H_INCLUDED */
