/**
 * @file  bsp_io.h
 * @brief 按键 / 状态灯(WS2812B) / 舵机 / 背光 / 功放使能
 */

#ifndef BSP_IO_H_INCLUDED
#define BSP_IO_H_INCLUDED

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

typedef enum {
    KEY_ID_1 = 0,   /* GPIO17  SW3 上翻页（R37 10k↑，低有效） */
    KEY_ID_2,       /* GPIO46  SW1 面板键（R18 10k↑，低有效；D56 由 GPIO21 迁来，strap 脚） */
    KEY_ID_3,       /* GPIO36  SW2 开关机读回（MCU_KEY，经 BAV70 读 KEY3；D56 由直连改隔离） */
    KEY_ID_MAX
} key_id_t;

typedef enum {
    KEY_EVT_NONE = 0,
    KEY_EVT_SHORT,
    KEY_EVT_LONG,
} key_event_t;

esp_err_t bsp_io_init(void);

/** 每 10ms 调一次，返回本次产生的按键事件（一次一个，按顺序） */
key_event_t keys_poll(key_id_t *id_out);

/** 按键是否按住（用于开机长按判断） */
bool key_is_down(key_id_t id);

/** RGB 状态灯（单颗 WS2812B，GPIO34，5VB 供电）。
 *  ★ D56 起 5VB 常供（U10 EN=R19→BAT_P），上电即可点亮。 */
void led_set_rgb(uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief 电量七色灯（2026-11-11 定案，与 NNC6521 电刺激项目逻辑一致）
 *
 * 一颗 WS2812 表达电量档位：红→橙→黄→绿→青→蓝→紫（低→高）。
 * 充电中的"快闪"由调用方（ctrl 任务 250ms tick）翻转 led_set_off() 实现。
 *
 * @param pct 电量百分比 0~100；读数异常(<0)按红色（最低档）处理
 */
void led_set_battery(int pct);

/** 常用状态色（静态色，不是呼吸渐变） */
void led_set_idle(void);      /* 蓝：待机 */
void led_set_running(void);   /* 绿：巡线中 */
void led_set_fault(void);     /* 红：故障 / 丢线停车 */
void led_set_off(void);
/** 软关机 LED 抑制锁：置位后所有非零颜色写被拒绝，只允许灭灯（修"屏灭灯不灭"） */
void led_suppress(bool on);

/** 舵机角度 0~180（GPIO38，50Hz） */
esp_err_t servo_set_angle(uint8_t deg);

/** 背光亮度 0~100（GPIO14 低边 MOS，PWM） */
void backlight_set(uint8_t percent);

/** 当前背光百分比（-1 = 从未设置过）。黑屏排查用：区分「背光被关」与「内容没刷出来」 */
int backlight_get(void);

/** 测试专用：停 PWM，GPIO14 强制恒高（100%）。用于区分 LEDC 无输出 vs 背光电路不亮 */
void backlight_force_on(void);

/** 功放使能（GPIO45，strap 脚上电禁高；默认必须为 0，避免开机"啪"） */
void amp_enable(bool on);

#endif /* BSP_IO_H_INCLUDED */
