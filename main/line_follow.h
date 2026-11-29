/**
 * @file  line_follow.h
 * @brief 巡线算法（纯计算，不碰硬件 —— 可以在 PC 上单独跑测试）
 *
 * 输入：一帧 5 路灰度；输出：左右两侧目标占空比（-100~100，负=反转）。
 * 由控制任务负责把左右速度分发给 4 个电机模块。
 */

#ifndef LINE_FOLLOW_H_INCLUDED
#define LINE_FOLLOW_H_INCLUDED

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float kp, ki, kd;
} lf_pid_t;

typedef struct {
    int16_t left_pct;    /* 左侧两个轮子的占空比，-100~100 */
    int16_t right_pct;   /* 右侧两个轮子的占空比 */
    float   error;       /* 归一化偏差 -1(最左) ~ +1(最右) */
    bool    lost;        /* 本帧没有检测到线 */
    bool    stop;        /* 丢线超时，应停车 */
} lf_output_t;

void line_follow_init(float kp, float ki, float kd, uint8_t base_speed, uint8_t max_turn);

/** 运行期调速（BLE / 按键） */
void line_follow_set_speed(uint8_t base_speed);

/** 当前基速 0~100（★ v0.3.15 运行参数页要显示/调整） */
uint8_t line_follow_get_speed(void);

/**
 * @brief 走一步
 * @param state_bits  0x05 位图，bit0~4 = CH1~CH5，1 = 压线
 * @param analog      0x06 起 5 路模拟值（黑线时变小）
 * @param thresh      0x16 起 5 路阈值（未标定时为 0）
 * @param dt_ms       距上一帧的时间
 */
void line_follow_step(uint8_t state_bits, const uint16_t analog[5], const uint16_t thresh[5],
                      uint32_t dt_ms, lf_output_t *out);

/** 急停（清积分、输出 0） */
void line_follow_reset(void);

#endif /* LINE_FOLLOW_H_INCLUDED */
