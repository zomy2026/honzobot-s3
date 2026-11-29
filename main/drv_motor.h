/**
 * @file  drv_motor.h
 * @brief 电机 / 码盘一体模块驱动（PY32F002B，I²C 0x60~0x69）
 *
 * 协议依据：
 *   D1_I2C电机模块_设计方案_v0.1_2026-10-27.md §2.4 寄存器映射（DRV8876 版）
 *   D55_码盘驱动一体板_设计_v3.2 §九（AT8833 版沿用同一套地址；角度由 0x60 一次取回）
 *
 * ★ 上电默认 MODE=0（滑行停止），下发顺序必须是「先 DUTY 再 MODE」，停止必须「先 MODE=0 再 DUTY=0」
 * ★ 换向要 ≥50ms 死区，模块内部也会强制；主机侧别贴着反向切换
 * ★ 码盘版的角度是**增量位置**（上电归零、可负），不是绝对码盘值
 */

#ifndef DRV_MOTOR_H_INCLUDED
#define DRV_MOTOR_H_INCLUDED

#include "app_types.h"
#include "esp_err.h"
#include <stdint.h>

typedef enum {
    MOTOR_MODE_COAST = 0,   /* 滑行停止 */
    MOTOR_MODE_FWD   = 1,   /* 正转 */
    MOTOR_MODE_REV   = 2,   /* 反转 */
    MOTOR_MODE_BRAKE = 3,   /* 刹车（短接绕组） */
} motor_mode_t;

/** 探测：0x00=0x5A 且 0x01=0x0A 视为电机/码盘模块 */
esp_err_t motor_probe(uint8_t port, uint8_t addr7);

/** 设方向 + 占空比（0~100）。内部遵守"先 DUTY 再 MODE" */
esp_err_t motor_set(uint8_t port, uint8_t addr7, motor_mode_t mode, uint8_t duty_pct);

/** 停止（滑行）：先 MODE=0，再 DUTY=0 */
esp_err_t motor_stop(uint8_t port, uint8_t addr7);

/** 一次读回反馈区 0x20~0x2A（电流 / 母线 / 转速 / 编码器 / 实际占空比） */
esp_err_t motor_read_feedback(uint8_t port, uint8_t addr7, motor_feedback_t *fb);

/** 读状态与故障 */
esp_err_t motor_read_status(uint8_t port, uint8_t addr7, uint8_t *status, uint8_t *fault);

/** 清故障 / 清计数 / 保存配置 */
esp_err_t motor_cmd(uint8_t port, uint8_t addr7, uint8_t cmd);

/** 电机有效电压上限 ×0.1V（默认 60 = 6.0V，保护碳刷） */
esp_err_t motor_set_vlimit(uint8_t port, uint8_t addr7, uint8_t tenth_v);

#endif /* DRV_MOTOR_H_INCLUDED */
