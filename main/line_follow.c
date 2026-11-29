/**
 * @file  line_follow.c
 * @brief 5 路加权偏差 + PID + 差速
 *
 * 传感器语义（灰度模块协议 §4.1）：
 *   analog = 投光值 − 本底值，**黑线吸收投光 → 读数变小**
 *   thresh = 每路黑白中点（标定后）；未标定时为 0，此时退回用 state_bits 位图
 *
 * 所以"线的强度"用 blackness = thresh − analog 更直观；未标定用 (最大值 − analog) 归一化。
 */
#include "line_follow.h"
#include "app_config.h"

#include <math.h>
#include <string.h>

/* CH1→CH5 的物理顺序：默认最左→最右。
 * 若模块装反了（CH1 在右），把下表的符号反过来即可，只改这一行 */
static const float s_pos[5] = { -2.0f, -1.0f, 0.0f, 1.0f, 2.0f };

static lf_pid_t s_pid;
static uint8_t  s_base_speed = 45;
static uint8_t  s_max_turn   = 35;
static float    s_integral;
static float    s_prev_error;
static float    s_last_error;     /* 丢线时保持 */
static uint32_t s_lost_ms;
static bool     s_have_line;

void line_follow_init(float kp, float ki, float kd, uint8_t base_speed, uint8_t max_turn)
{
    s_pid.kp = kp;
    s_pid.ki = ki;
    s_pid.kd = kd;
    s_base_speed = base_speed;
    s_max_turn = max_turn;
    line_follow_reset();
}

uint8_t line_follow_get_speed(void)
{
    return s_base_speed;
}

void line_follow_set_speed(uint8_t base_speed)
{
    if (base_speed > 100) {
        base_speed = 100;
    }
    s_base_speed = base_speed;
}

void line_follow_reset(void)
{
    s_integral = 0.0f;
    s_prev_error = 0.0f;
    s_last_error = 0.0f;
    s_lost_ms = 0;
    s_have_line = false;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

void line_follow_step(uint8_t state_bits, const uint16_t analog[5], const uint16_t thresh[5],
                      uint32_t dt_ms, lf_output_t *out)
{
    if (out == NULL) {
        return;
    }
    memset(out, 0, sizeof(*out));

    /* ── 1. 每路"线强度" ── */
    float w[5];
    float sum = 0.0f;
    uint16_t max_analog = 1;

    if (thresh != NULL && thresh[0] != 0) {
        for (int i = 0; i < 5; i++) {
            float b = (float)thresh[i] - (float)analog[i];
            w[i] = (b > 0.0f) ? b : 0.0f;
            sum += w[i];
        }
    } else {
        /* 未标定：用位图 + 模拟值相对平坦度兜底 */
        for (int i = 0; i < 5; i++) {
            if (analog[i] > max_analog) {
                max_analog = analog[i];
            }
        }
        for (int i = 0; i < 5; i++) {
            bool on = (state_bits >> i) & 0x01;
            float b = on ? (float)(max_analog - analog[i] + 1) : 0.0f;
            w[i] = b;
            sum += b;
        }
    }

    /* ── 2. 有没有线 ── */
    bool has_line = (sum > LF_LINE_MIN_SUM);
    if (!has_line) {
        out->lost = true;
        s_lost_ms += dt_ms;

        if (s_lost_ms >= LF_LOST_STOP_MS) {
            out->stop = true;
            out->left_pct = 0;
            out->right_pct = 0;
            s_integral = 0.0f;
            return;
        }
        if (!s_have_line) {
            /* 从来没找到过线 —— 直行找线 */
            out->left_pct = s_base_speed / 3;
            out->right_pct = s_base_speed / 3;
            out->error = 0.0f;
            return;
        }
        /* 刚丢线：保持上次偏差继续走（常见于虚线/断线），不立刻乱转 */
        out->error = s_last_error;
        float turn_keep = s_last_error * (float)s_max_turn;
        out->left_pct  = (int16_t)clampf((float)s_base_speed + turn_keep, -100.0f, 100.0f);
        out->right_pct = (int16_t)clampf((float)s_base_speed - turn_keep, -100.0f, 100.0f);
        return;
    }

    s_lost_ms = 0;
    s_have_line = true;

    /* ── 3. 加权偏差（-1 最左 … +1 最右） ── */
    float acc = 0.0f;
    for (int i = 0; i < 5; i++) {
        acc += s_pos[i] * w[i];
    }
    float error = acc / (sum * 2.0f);          /* 归一化到 -1~+1 */
    error = clampf(error, -1.0f, 1.0f);
    out->error = error;
    s_last_error = error;

    /* ── 4. PID ── */
    float dt_s = (dt_ms > 0) ? (float)dt_ms / 1000.0f : 0.01f;
    s_integral += error * dt_s;
    s_integral = clampf(s_integral, -0.5f, 0.5f);   /* 抗饱和 */
    float derivative = (error - s_prev_error) / dt_s;
    s_prev_error = error;

    float turn = s_pid.kp * error + s_pid.ki * s_integral + s_pid.kd * derivative;
    turn = clampf(turn, -1.0f, 1.0f);

    /* ── 5. 差速 ── */
    float base = (float)s_base_speed;
    float diff = turn * (float)s_max_turn;
    float left  = base + diff;
    float right = base - diff;

    out->left_pct  = (int16_t)clampf(left, -100.0f, 100.0f);
    out->right_pct = (int16_t)clampf(right, -100.0f, 100.0f);
    out->lost = false;
    out->stop = false;
}
