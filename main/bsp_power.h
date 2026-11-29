/**
 * @file  bsp_power.h
 * @brief 电源链 / 电池 / 开关机（D45 自锁 + D51 §7 时序）
 */

#ifndef BSP_POWER_H_INCLUDED
#define BSP_POWER_H_INCLUDED

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/**
 * @brief 上电后**第一件事**：锁住 PWR_HOLD，再配其它外设。
 *        之后才允许开启 5V（GPIO13 高）。顺序错了会掉电重启。
 */
esp_err_t bsp_power_init(void);

/** 5V 轨总开关（U10 SY8113 EN）。true 后十口 Pin3、背光、舵机、音频、WS2812 才有电 */
void bsp_power_5v_enable(bool on);

/** 电池电压 mV（已按 22.1k/10k 还原），失败返回 -1 */
int bsp_power_vbat_mv(void);

/** 电池电量百分比 0~100（按 2S 线性估算，仅供 UI） */
int bsp_power_vbat_percent(void);

/** USB 是否插入（CDET ≈2.5V 为插入） */
bool bsp_power_usb_present(void);

/** 是否正在充电（CHGLD 低有效） */
bool bsp_power_charging(void);

/** 低电判定：连续 VBAT_LOW_CONFIRM_MS 低于 VBAT_CUTOFF_MV 才返回 true（1s 调一次） */
bool bsp_power_should_cutoff(void);

/** 主动关机：灭屏 → 关 5V → 释放 PWR_HOLD → 深睡兜底（移植自蓝牙语音输入器 power_off） */
void bsp_power_off(void);

/** 本次启动是否来自深睡唤醒（正常冷上电 = false） */
bool bsp_power_wake_from_sleep(void);

/** PWR_HOLD 是否已被释放（true = 正在关机，别再做耗时动作） */
bool bsp_power_hold_released(void);

/** 关机开始标志：锁存看门狗见此让路，不再驱回 PWR_HOLD（单元库防重入条） */
void bsp_power_off_begin(void);

/** 锁存看门狗：每 200ms 调一次，PWR_HOLD 意外变低立即驱回+报警 */
void bsp_power_latch_watchdog(void);

#endif /* BSP_POWER_H_INCLUDED */
