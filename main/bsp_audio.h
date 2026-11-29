/**
 * @file  bsp_audio.h
 * @brief 音频通路 BSP —— ES8311 编解码器 + I²S 全双工 + NS4150B 功放
 *
 * @details 本层只负责"把声音采进来 / 放出去"，不认识命令词、不认识控制逻辑。
 *          语音识别（voice.c / voice_sr.c）建立在本层之上。
 *
 *          数据通路（网表 b44 逐脚核实）：
 *            麦克风 MIC1(ZTS6117) → C66 1µF → U12.18 MINP
 *            U12.7  IASDO → GPIO15  → MCU I²S DIN      （ADC 数据，采进来）
 *            U12.9  IDSDI ← GPIO16  ← MCU I²S DOUT     （DAC 数据，放出去）
 *            U12.8  ILRCK ← GPIO47  ← MCU I²S WS
 *            U12.6  ISCLK ← GPIO48  ← MCU I²S BCLK
 *            U12.12/13 AOUTP/N → C69/C70 1µF → U13 NS4150B INP/INN → J16 喇叭
 *            U13.1  AMPEN ← GPIO44（R80 1k 下拉，默认关）
 *
 *          ★★ 关键约束：U12.2（MCLK）**悬空**（网表网络名 NCMCL）
 *             ES8311 必须从 BCLK 派生内部主时钟（REG01 bit7 = 1）。
 *             配合官方系数表：16kHz / 16bit slot 时 BCLK = 32×Fs = 512kHz，
 *             ES8311 内部再 ×8 得到 256×Fs = 4.096MHz，正好是标准工作点。
 *             （依据：esp_codec_dev/es8311.c 中 use_mclk=false 分支强制 pre_multi=8）
 *
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#ifndef BSP_AUDIO_H_INCLUDED
#define BSP_AUDIO_H_INCLUDED

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"

/**
 * @brief 初始化 I²S 全双工 + ES8311（16kHz / 16bit / 立体声帧）
 * @return ESP_OK 成功；ESP_ERR_NOT_FOUND ES8311 不在总线上（未贴片 / I²C 故障）；
 *         其他为 I²S 创建失败
 * @note  ★ 必须放在 bsp_i2c_init() 之后（编解码器走 I²C 配置）。
 *        失败不得阻断主流程：语音是增强功能，主控/巡线不依赖音频。
 */
esp_err_t bsp_audio_init(void);

/** @brief 关闭 I²S 通道并静音功放（不关 ES8311 的 I²C 配置） */
void bsp_audio_deinit(void);

/** @brief 音频通路是否可用（初始化成功且 ES8311 有应答） */
bool bsp_audio_ready(void);

/**
 * @brief 从麦克风读 PCM（单声道 16bit）
 * @param dst        目标缓冲
 * @param samples    期望采样点数（不是字节数）
 * @param timeout_ms 超时。0 = 一直等
 * @return ESP_OK 读满；ESP_ERR_TIMEOUT 超时；ESP_ERR_INVALID_STATE 未初始化
 * @note  内部按立体声帧读取后取左声道，调用方拿到的是连续单声道数据。
 */
esp_err_t bsp_audio_mic_read(int16_t *dst, size_t samples, uint32_t timeout_ms);

/**
 * @brief 取左右声道诊断统计并清零（自上次调用以来的累积）
 * @param l_db/r_db  两路 ln(均方) 能量；任指针可为 NULL
 * @param l_pk/r_pk  两路峰值（0~32768）；任指针可为 NULL
 * @note  用于验证「ES8311 数据在左 slot」这一假设：语音在哪路一目了然。
 */
void bsp_audio_mic_lr_stats(float *l_db, float *r_db, int32_t *l_pk, int32_t *r_pk);

/**
 * @brief 播放 PCM（单声道 16bit）
 * @param src     源数据
 * @param samples 采样点数
 * @return ESP_OK 已送出
 * @note  单声道源会复制到左右两个 slot。阻塞到写入完成。
 */
esp_err_t bsp_audio_play(const int16_t *src, size_t samples);

/**
 * @brief 丢弃接收（麦克风）通道里积压的数据
 *
 * @details ★ v0.3.26 新增。RX 与 TX 是两条独立 DMA 通道，**播放期间没人读 RX，
 *          环形缓冲里会积压最多 AUDIO_DMA_DESC_NUM×AUDIO_DMA_FRAME_NUM
 *          = 6×240 = 1440 帧 ≈ 90ms 的"喇叭自己的声音"**。播放一结束，
 *          识别任务第一口读到的就是这段录音 —— 轻则把噪声底抬高，重则被当成
 *          "有人说了刚才那个词"，于是自己念一遍、再识别、再念（自激）。
 *          播放结束后必须先清干净再重新听。
 * @note  非阻塞：读空就返回；最多尝试 32 块（≈半秒数据）防死循环。
 */
void bsp_audio_rx_flush(void);

/** @brief 开功放：先解 DAC 静音 → 用零填满建立期 → 最后开 AMPEN
 *  @note  ★ v0.3.17 顺序是铁律，三步不可打乱、不可省。
 *         原因见 bsp_audio.c 顶部「开机尖叫根因」注释。
 *         凡是自己要调 bsp_audio_play() 放音的模块，都必须先调它再调 bsp_audio_amp_off()。 */
void bsp_audio_amp_on(void);

/** @brief 关功放：先用零把 DMA 队列灌满（尾音自然播完）→ 关 AMPEN → 静音 DAC
 *  @note  必须成对使用 bsp_audio_amp_on()。
 *  ★ v0.3.32 这里同时清 RX 积压并打上 VOICE_ECHO_MUTE_MS 静默时间戳——
 *     chime / beep / 语音 clip / diag 所有发声路径都经过此出口，统一受保护。 */
void bsp_audio_amp_off(void);

/**
 * @brief 喇叭刚响完的静默期是否还没结束（v0.3.32）
 * @return true = KWS 必须丢弃这一轮，否则会把喇叭回声当成语音命令（自激说"停车"）
 * @note  与 voice.c 的 voice_echo_cooldown() 是两套独立打点，识别侧两者都要查。
 */
bool bsp_audio_speaker_cooldown(void);

/**
 * @brief 播放一声提示音（正弦波），用于最快验证喇叭通路
 * @param freq_hz 频率（建议 1000~3000）
 * @param ms      时长（建议 ≤200，长了会拖慢启动）
 * @return ESP_OK 已播放
 * @note  这是"喇叭到底响不响"的最小验证手段。上板第一件事就该听到这一声。
 */
esp_err_t bsp_audio_beep(uint16_t freq_hz, uint16_t ms);

/**
 * @brief 播放「单段」诊断音（★ v0.3.43，音频检测页逐段试听的底层）
 *
 * @param seg 段号，见枚举 audio_diag_seg_t：
 *            0 = 功放开 + DAC 硬静音 + 数字零（听功放/5VB 自身底噪）
 *            1 = DAC 开 + 数字零（听 ES8311 DAC 自噪）
 *            2 = 1kHz 小信号 −32dBFS（听模拟底噪是否被调制）
 *            3 = 1kHz 大信号 −12dBFS（听功放削顶/5VB 拉跌）
 * @return ESP_OK 播完；ESP_ERR_INVALID_STATE 音频未就绪；ESP_ERR_INVALID_ARG 段号越界
 * @note  ★ 每段独立 amp_on→播→amp_off，播完即停，不连播、不改音量数值。
 *        这样用户可以一段一段反复听、自己判断哪段有沙，不会像旧版连播那样
 *        阻塞 UI 4.6s 并把多次点击堆在一起（v0.3.41 卡死根因）。
 *        段 4/5 是真实语音片段，在 voice 层单独处理（本层不认识语音素材）。
 */
typedef enum {
    AUDIO_DIAG_SEG_SILENT = 0,  /* 功放开 + DAC 静音 + 零 */
    AUDIO_DIAG_SEG_DAC0,        /* DAC 开 + 零 */
    AUDIO_DIAG_SEG_TONE_LO,     /* 1kHz −32dBFS */
    AUDIO_DIAG_SEG_TONE_HI,     /* 1kHz −12dBFS */
    AUDIO_DIAG_SEG_MAX
} audio_diag_seg_t;

esp_err_t bsp_audio_diag_seg(int seg);

/**
 * @brief 喇叭底噪 4 段阶梯自检（★ v0.3.30，v0.3.43 改为逐段函数之上包装）
 *
 * @details 连播段 0→1→3→2（音频检测页已提供逐段试听，本函数保留给 BLE/兼容）。
 * @return ESP_OK 播完
 */
esp_err_t bsp_audio_diag_tone(void);

/**
 * @brief 设置 MIC 增益（就近取档）
 * @param db 目标增益，按 0/6/12/18/24/30/36/42dB 就近取整
 * @return ESP_OK
 */
esp_err_t bsp_audio_set_mic_gain_db(uint8_t db);

/**
 * @brief 提示音词表（喇叭的唯一"语言"：不同事件 = 不同节奏，人耳可分）
 *
 * @details 设计原则：
 *          ① 危险事件用高频急促连响（ESTOP），状态确认用单短音，
 *             接受/拒绝用上行/下行双音区分，告警用慢三连；
 *          ② 所有提示音 ≤500ms：提示音不能拖慢控制任务太久；
 *          ③ 功放照旧"播时开、播完关"，录音路径不受影响。
 */
typedef enum {
    AUDIO_CHIME_BOOT = 0,   /* 开机完成：上行两音（1500→2300Hz） */
    AUDIO_CHIME_OK,         /* 确认/命令收到：单短音 1800Hz */
    AUDIO_CHIME_NACK,       /* 没听懂/词表外：低音两短 700Hz */
    AUDIO_CHIME_ESTOP,      /* 急停锁存：2400Hz 急促三连（最刺耳） */
    AUDIO_CHIME_RESUME,     /* 起步/急停解除：上行两音（1000→1800Hz） */
    AUDIO_CHIME_STOP,       /* 停车：下行两音（1600→900Hz） */
    AUDIO_CHIME_LOWBAT,     /* 低电告警：900Hz 慢三连 */
    AUDIO_CHIME_POWOFF,     /* 关机：下行两音（1400→700Hz） */
    AUDIO_CHIME_MAX
} audio_chime_t;

/**
 * @brief 播放一条提示音（阻塞；音频未就绪返回 ESP_ERR_INVALID_STATE，调用方可忽略）
 * @note  内部自动开关功放。阻塞时长 = 各段之和（最长 ESTOP 约 460ms），
 *         只允许在非安全关键路径调用（急停本身是锁存标志，不靠提示音生效）。
 */
esp_err_t bsp_audio_chime(audio_chime_t id);

/**
 * @brief 设置喇叭音量
 * @param pct 0~100（映射到 -30dB ~ 0dB，0 = 静音）
 * @return ESP_OK
 */
esp_err_t bsp_audio_set_volume_pct(uint8_t pct);

/** @brief 当前音量 0~100（未初始化返回默认值）
 *  ★ v0.3.14：设置页「声音」行要显示数字并 +/-，需要一个读口 */
uint8_t bsp_audio_get_volume_pct(void);

/** @brief 把当前音量写入 NVS（下次上电恢复）
 *  @note  只在用户调完音量时调一次；set_volume 本身不碰 flash。 */
esp_err_t bsp_audio_save_volume(void);

/**
 * @brief 回读 ES8311 关键寄存器并打印
 *
 * @note  **上板必做**。音频出问题时唯一能定位的手段：静音类故障不报错，
 *        只能靠回读判断"到底写进去了没有"。打印项：
 *          0x00 状态机/主从、0x01 MCLK 来源（★ 必须 bit7=1）、
 *          0x02 预分频倍频、0x06 BCLK 分频、0x09/0x0A 字长格式、
 *          0x16 MIC 增益、0x32 DAC 音量、0xFD~0xFF 芯片 ID/版本
 */
void bsp_audio_dump_regs(void);

#endif /* BSP_AUDIO_H_INCLUDED */
