/**
 * @file  voice.h
 * @brief 离线语音命令识别 —— 引擎抽象层（框架层，后端可替换）
 *
 * @details 本模块只定义"语音 → 意图"的契约，不绑定具体识别引擎。
 *          内置五种后端：NONE / STUB（文本注入）/ ESP-SR / 外挂 UART 模块 / 板上自研 KWS。
 *
 *          为什么要抽象：
 *            ① 识别引擎换型（板上 KWS / ESP-SR / 外挂模块 / 云端 ASR）时，
 *               上层控制逻辑一行不改；
 *            ② 没有麦克风硬件时也能用文本注入做端到端回归测试；
 *            ③ 引擎的内存与任务归属由本层统一决定，避免散落。
 *
 * ★ 默认后端 = 板上自研 KWS（VOICE_ENGINE_SEL=4）：
 *      本板 MIC1 + ES8311 + NS4150B + 喇叭全部在板上，音频采集与放音都已实现
 *      （见 bsp_audio.c）。缺的只是"识别算法"，没有理由为此外挂模块、
 *      把板上器件闲置。自研 MFCC+DTW 的代价：约 2% CPU + 12KB 内部 RAM + 62KB 模板，
 *      **零 PSRAM、零新增物料、零改板**。
 *      ESP-SR 在本板不可行：v1.5.0 起删了全部 MultiNet4，剩下 mn5q8/mn6/mn7
 *      需要 2310/4100/2920KB PSRAM，全超本板 2MB。
 *
 * ★ 硬件前提（D15 §9/§10，已核）：
 *      麦 MIC1 → C66 → U12.18(MINP)；ES8311(0x18) I²S：ASDO=GPIO15 /
 *      DSDI=GPIO16 / LRCK=GPIO47 / SCLK=GPIO48；功放 NS4150B CTRL=GPIO44。
 *   ★ 已知约束：U12.2(MCLK) 悬空，只能由 SCLK 派生主时钟 ⇒
 *      SCLK/Fs 必须是 32/64/128/256/384/512 之一（ES8311 手册 Rev5.02 §2）。
 *
 * ★ 识别时延（必须知道的物理事实）：
 *      板上 KWS：VAD 判句尾 160ms + DTW 约 25ms ⇒ **约 200ms**；
 *      外挂模块：约 200~500ms（模块端 FIR 与消抖更保守）；
 *      ESP-SR：300~600ms。
 *      巡线车速 0.3m/s 时对应 6~15cm 行程。
 *      所以"喊停"不是硬急停：真急停请用按键或硬件断路，本层只做软停车。
 *
 * @target ESP32-S3RH2 (2MB Quad PSRAM —— 跑不了 ESP-SR 现役模型，故用板上自研 KWS)
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#ifndef VOICE_H_INCLUDED
#define VOICE_H_INCLUDED

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "app_cmd.h"
#include "esp_err.h"

/* ── 引擎类型 ── */
typedef enum {
    VOICE_ENGINE_NONE = 0,   /* 关闭：不占资源，语音命令不可用 */
    VOICE_ENGINE_STUB,       /* 文本注入：BLE 发 `VOICE <词>` 模拟识别结果 */
    VOICE_ENGINE_ESPSR,      /* ESP-SR MultiNet（★ 本板 2MB PSRAM 跑不通，见 app_config.h） */
    VOICE_ENGINE_UART,       /* 外挂离线语音模块，串口单向接收（备选，需外部模块） */
    VOICE_ENGINE_KWS,        /* 板上自研 MFCC+DTW，用板载 MIC（★ 默认） */
    VOICE_ENGINE_MAX
} voice_engine_t;

/** 运行时统计（上报/自检用） */
typedef struct {
    voice_engine_t engine;     /* 当前引擎 */
    uint32_t  heard;           /* 收到识别结果的次数 */
    uint32_t  matched;         /* 命中命令词的次数 */
    uint32_t  rejected;        /* 识别到但不在词表里的次数 */
    cmd_act_t last_act;        /* 最近一次命中的动作 */
    char      last_text[32];   /* 最近一次识别原文（截断保存，便于排查） */
    bool      ready;           /* 引擎是否已就绪（麦克风通路可用） */
} voice_stats_t;

/**
 * @brief 初始化语音层（按 app_config.h 的 VOICE_ENGINE_SEL 选择后端）
 * @return ESP_OK 初始化完成；ESP_ERR_NOT_SUPPORTED 该引擎尚未实现（不影响其他功能）
 * @note  初始化失败**不得**阻断主流程：语音是增强功能，不是启动必需项。
 *        main.c 里要接收返回值并降级，而不是 ESP_ERROR_CHECK。
 */
esp_err_t voice_init(void);

/**
 * @brief 启动识别任务（若该引擎需要常驻任务）
 * @return ESP_OK 已启动或无任务可选；其他为创建失败
 * @note  STUB 引擎不建任务；ESPSR 引擎会建一个 8KB 栈、优先级低于控制的采集任务。
 */
esp_err_t voice_task_start(void);

/**
 * @brief 注入一段识别文本（STUB 引擎的主入口，也可用于回归测试）
 * @param text 识别结果原文，如 "停" / "前进" / "左转"
 * @return 命中的动作；未命中返回 CMD_ACT_NONE
 * @note  命中后会自动 app_cmd_submit()，调用方不需要再提交。
 *        本函数带互斥保护，可从任意任务调用。
 */
cmd_act_t voice_inject(const char *text);

/**
 * @brief 关键词匹配（纯函数，不提交命令，便于单元测试）
 * @param text 待匹配文本
 * @return 对应动作；未命中 CMD_ACT_NONE
 */
cmd_act_t voice_match(const char *text);

/** @brief 取运行时统计快照 */
void voice_stats(voice_stats_t *out);

/** @brief 引擎名（日志/上报用） */
const char *voice_engine_name(voice_engine_t e);

/* ───────── 供 ESP-SR 后端使用（词表单一来源，避免两处维护漂移） ─────────
 * 命令词表只在 voice.c 定义一份：中文写法 + 拼音串 + 动作。
 * ESP-SR 后端启动时遍历这张表去注册命令词，中文文本注入也用它，
 * 所以"识别引擎支持哪些词"和"文本注入支持哪些词"永远一致。
 */

/** @brief 命令词条数 */
size_t voice_word_count(void);

/**
 * @brief 取第 i 条命令词
 * @param i   下标，0 ~ voice_word_count()-1
 * @param py  [out] 无声调拼音串（ESP-SR 注册用），可为 NULL
 * @param act [out] 对应动作，可为 NULL
 * @return true 下标有效
 */
bool voice_word_at(size_t i, const char **py, cmd_act_t *act);

/**
 * @brief 取第 i 条命令词的无声调拼音串（可为 NULL）
 * @param i 下标
 * @return 拼音串指针；下标非法返回 NULL
 */
const char *voice_word_py(size_t i);

/**
 * @brief 取第 i 条命令词的中文写法（可为 NULL）
 * @param i 下标
 * @return 中文串指针；下标非法返回 NULL
 * @note  UART 后端的 ID 模式靠它打「ID ↔ 中文词」对照表，方便照着配模块。
 */
const char *voice_word_cn(size_t i);

/**
 * @brief 引擎已识别出明确动作后回传（走统一记账与提交，不经过文本匹配）
 * @param act  动作
 * @param text 识别原文（可为 NULL，仅用于日志与统计）
 * @return 原样返回 act
 * @note  ESP-SR / UART 后端用这个入口，避免"识别对了但拼音串匹配不上"这类双重失败。
 */
cmd_act_t voice_post_act(cmd_act_t act, const char *text);

/**
 * @brief 播一段离线语音片段（★ v0.3.36「让它说话」测试入口，见 voice_clips.h 下标）
 * @note  不动车、不依赖 KWS 模板、不需要对着麦克风说话。
 *        BLE `SAY [n|ALL]`、语音测试页 K2 长按、命令词回读都走这一个入口。
 */
void voice_say_clip(int ci);

/**
 * @brief 后台依次播完全部 11 个词（★ v0.3.48 一键试听，验证播报噪音）
 * @note  内部起一次性 FreeRTOS 任务播报，立即返回、不阻塞 UI/触摸任务。
 *        复用 voice_say_clip() 唯一入口（AMPEN 时序 + 清 RX + 回采静默）。
 *        重复调用会忽略（正在播时不重启），避免连点叠播。
 */
void voice_say_all_async(void);

/** @return 是否正在一键连播（供 UI 显示状态） */
bool voice_say_all_busy(void);

/**
 * @brief 训练引导播报「请说 + 命令词」（★ v0.3.42）
 * @param ci 命令词下标 0..VOICE_CLIP_COUNT-1
 * @note  共享一条「请说」前缀 + 现有词片段，只多占约 50KB。
 *        一次功放开关内连续播完，播后自动打回采静默；训练采集在其后才开始。
 */
void voice_say_prompt(int ci);

/**
 * @brief 音频检测页逐段播放统一入口（★ v0.3.43）
 * @param seg 段号 0~5：0~3 = 诊断音（见 audio_diag_seg_t），
 *            4 = 真实语音「停车」，5 = 真实语音「运行」
 * @note  段 0~3 转 bsp_audio_diag_seg()（纯音/静音，测硬件通路）；
 *        段 4/5 转 voice_say_clip()（真实素材，测素材与整条播报链路）。
 *        两段路径都各自 amp_on/off 完整闭合，播完即停，不阻塞 UI 导航。
 */
void voice_diag_play(int seg);

/* ───────── 语音测试页实时数据（v0.13.0）───────── */

/** @brief 最近一帧麦克风 ln 能量（静音约 5~8，说话约 12~16）；非 KWS 引擎返回 -99 */
float voice_live_db(void);

/** @brief 自适应噪声底（ln 能量）；「听到声音」= live > floor + VAD_ON */
float voice_noise_floor(void);

/** @brief 最近命中词在 8 动作表的下标（0~7，顺序同 voice_kws.c k_acts）；从未命中返回 -1 */
int voice_last_word_idx(void);

/* ───────── 播报冷却（v0.3.26）───────── */

/**
 * @brief 现在是否处于「喇叭刚说完、别听」的保护期
 * @return true = 还在冷却期，识别任务应丢弃这一轮
 *
 * @details 春哥反馈「有时候突然自己跳出来说停车」。排查下来播放路径与识别
 *          共用一路麦克风，存在三种自我触发途径：
 *            ① 播放时 RX 环形缓冲积压了喇叭自己的声音（~90ms），播放完第一口
 *               读到的就是它；
 *            ② 喇叭尾音 + 房间混响还在继续；
 *            ③ 同一句话被两帧 VAD 切成两段，各命中一次。
 *          对应三条防护：bsp_audio_rx_flush() 清积压、本冷却期屏蔽录音、
 *          识别侧同动作去抖。冷却时长见 VOICE_ECHO_MUTE_MS。
 */
bool voice_echo_cooldown(void);

#endif /* VOICE_H_INCLUDED */
