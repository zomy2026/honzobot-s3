/**
 * @file  voice_sr.h
 * @brief ESP-SR 离线命令词识别后端（MultiNet 中文）
 *
 * @details 本模块是 voice.c 的一个**可插拔后端**：
 *          voice.c 决定"谁来说"（引擎选择）、"说了算不算"（优先级与提交），
 *          本模块只负责"把麦克风数据变成一句命令词"。
 *
 *          ★ 内存现实（这是整个方案的天花板）：
 *            ESP32-S3RH2 封装内只有 **2MB Quad PSRAM**，
 *            各 MultiNet 中文模型的 PSRAM 占用（乐鑫官方 benchmark）：
 *               MultiNet4-Q8   1009 KB  ✅ 唯一装得下（模型文件 885KB）
 *               MultiNet5-Q8   2310 KB  ❌ 超 2MB
 *               MultiNet6      4100 KB  ❌
 *               MultiNet7      2920 KB  ❌
 *            因此本项目固定使用 **mn4q8_cn**，并且**不设唤醒词** ——
 *            WakeNet + MultiNet 双模型会让 PSRAM 翻倍，2MB 无解。
 *            命令词常开反而符合场景：车在跑时喊「停」不该先喊唤醒词。
 *
 *          ★ 编译期开关：装了 esp-sr 组件才有真识别，否则自动降级 STUB。
 *            检测方式 `__has_include("esp_mn_iface.h")`，
 *            所以本工程**没有 esp-sr 也能编过、能跑**（语音降级，车照常动）。
 *
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#ifndef VOICE_SR_H_INCLUDED
#define VOICE_SR_H_INCLUDED

#include <stdbool.h>

#include "esp_err.h"

/* ───────── 编译期能力探测 ───────── */
#if defined(__has_include)
#  if __has_include("esp_mn_iface.h")
#    define VOICE_SR_AVAILABLE 1
#  endif
#endif

#ifndef VOICE_SR_AVAILABLE
/* 未安装 espressif/esp-sr 组件：本模块退化为空实现，voice.c 会降级为 STUB。
 * 启用方法见 04_项目文档/设计文档/主机/主机_语音控制方案_v0.2：
 *   idf.py add-dependency "espressif/esp-sr^2.1.5"
 *   并在 partitions.csv 里保留 model 分区、把 mn4q8_cn 打进该分区。 */
#  define VOICE_SR_AVAILABLE 0
#endif

/**
 * @brief 启动识别：加载模型 → 注册命令词 → 建采集识别任务
 * @return ESP_OK 已启动；
 *         ESP_ERR_NOT_FOUND 模型分区/模型不存在（没打包模型，或分区表没 model）；
 *         ESP_ERR_NO_MEM PSRAM 不足（被别的功能吃掉了）；
 *         ESP_ERR_NOT_SUPPORTED 未编译 esp-sr 组件
 * @note  失败时 voice.c 会自动降级为 STUB，主流程不受影响。
 */
esp_err_t voice_sr_start(void);

/** @brief 停止识别任务并释放模型（低电关机前调用可缩短关机时间） */
void voice_sr_stop(void);

/** @brief 识别是否处于运行状态 */
bool voice_sr_ready(void);

#endif /* VOICE_SR_H_INCLUDED */
