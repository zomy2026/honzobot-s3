/**
 * @file  voice_uart.h
 * @brief 离线语音后端 —— 外挂语音模块（串口单向接收）
 *
 * @details 本后端不跑任何识别算法：模块自己带麦克风、自己识别、自己吐结果，
 *          本板只做「收串口 → 转成命令总线意图」这一件事。
 *
 *          为什么走这条路（2026-11-11 实测结论）：
 *            ESP-SR 的 MultiNet4 已在 v1.5.0 被整体删除，S3 上只剩
 *            mn5q8(2310KB) / mn6(4100KB) / mn7(2920KB)，全超本板 2MB PSRAM
 *            ⇒ 片上离线识别无解。外挂模块零 PSRAM、零改板、不占 CPU。
 *
 * ★ 接线（RJ11 6P6C，默认 J10；一口只用一根信号线）：
 *      Pin3 = 5V   → 模块 VCC
 *      Pin4 = GND  → 模块 GND
 *      Pin2 = SIG  → 模块 TX（主板只收不发）
 *   🔴 模块 IO 必须是 3.3V 电平。5V 推挽经 BAT54S 钳位后 MCU 侧仍有 ~4.7V，
 *      超过 ESP32-S3 绝对最大 3.6V —— 会烧脚。
 *
 * ★ 两种协议（app_config.h 的 VOICE_UART_PROTO）：
 *      0 = TEXT   模块吐 UTF-8 中文或拼音文本，按 `\r`/`\n` 或空闲 80ms 切句，
 *                 直接交给 voice_inject() 走现有词表（零维护，推荐）。
 *      1 = FRAME  `AA 55 ID CHK`，ID = 词表下标 + 1；启动日志打印对照表。
 *
 * ★ 起不来不致命：模块没插 / 线接反 / 波特率不对，voice.c 会自动降级 STUB，
 *    BLE `VOICE <词>` 仍然可用，行车不受影响。
 *
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#ifndef VOICE_UART_H_INCLUDED
#define VOICE_UART_H_INCLUDED

#include <stdbool.h>
#include <stdint.h>

#include "esp_err.h"

/** 运行时统计（自检 / BLE 上报用） */
typedef struct {
    uint32_t rx_bytes;     /* 累计收到的字节数（判有没有接线） */
    uint32_t sentences;    /* TEXT: 切出的句子数 / FRAME: 合法帧数 */
    uint32_t bad;          /* FRAME: 校验错或 ID 越界的帧数；TEXT: 恒 0 */
    uint32_t unknown;      /* 送到词表但没命中的句子数 */
} voice_uart_stats_t;

/**
 * @brief 启动 UART 语音后端
 * @return ESP_OK 串口已开、接收任务已建
 * @return ESP_ERR_INVALID_ARG 口序号非法
 * @return 其他 uart_driver_install 的错误码
 * @note  会先 port_manager_reserve(VOICE_UART_PORT)，把该口的 SIG 让给 UART，
 *        之后枚举 / 地址编码 / 烧录态请求都会跳过它。
 */
esp_err_t voice_uart_start(void);

/** @brief 停止接收任务并释放串口（保留口的释放交给 port_manager，不在此处撤销） */
void voice_uart_stop(void);

/** @brief 串口与任务是否就绪 */
bool voice_uart_ready(void);

/** @brief 取统计快照 */
void voice_uart_stats(voice_uart_stats_t *out);

#endif /* VOICE_UART_H_INCLUDED */
