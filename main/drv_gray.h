/**
 * @file  drv_gray.h
 * @brief 5 路灰度传感器（PY32F002B，I²C 0x5D）驱动
 *
 * 协议见 04_项目文档/设计文档/灰度传感器/I2C通信协议_客户版_2026-10-14.md（v2.0）
 *   ★ 幻尔兼容段 0x05~0x25 无条件生效、整段只读
 *   ★ 该段是**小端**（低字节在前），扩展段/标定区才是大端 —— 混了会读到怪值
 *   ★ 模块刷新 WS2812 时会拉伸 SCL ≤0.5ms，I²C 超时不得小于 2ms（本工程 100ms）
 */

#ifndef DRV_GRAY_H_INCLUDED
#define DRV_GRAY_H_INCLUDED

#include "app_types.h"
#include "esp_err.h"
#include <stdint.h>

/** 5 路状态位掩码（state_bits 低 5 位，bit0=CH1 … bit4=CH5；1=压线） */
#define GRAY_STATE_MASK      0x1F
/** 探头路数（灰度模块固定 5 路，见协议 §2 寄存器 0x06~0x0E 布局） */
#define GRAY_CH_COUNT        5

/** 探测：读到 WHO_AM_I=0x5A 即在线，顺带取版本 */
esp_err_t gray_probe(uint8_t port, uint8_t *fw_ver, uint8_t *hw_ver);

/** 一次读回 5 路（state + analog + threshold + frame_cnt），失败时 out->valid=false */
esp_err_t gray_read(uint8_t port, gray_sample_t *out);

/** 标定：写 0x68 = 0x01 启动 → 0x02 学线 → 0x02 学底色（顺序见协议 §7，先线后底） */
esp_err_t gray_cal_begin(uint8_t port);
esp_err_t gray_cal_step(uint8_t port);
esp_err_t gray_cal_reset(uint8_t port);

/** 读标定状态机（0x77）与结果（0x79） */
esp_err_t gray_cal_status(uint8_t port, uint8_t *state, uint8_t *result);

/** 投光模式 0=白 1=红 2=绿 3=蓝 4=自动 */
esp_err_t gray_set_light_mode(uint8_t port, uint8_t mode);

#endif /* DRV_GRAY_H_INCLUDED */
