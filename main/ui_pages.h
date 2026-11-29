/**
 * @file  ui_pages.h
 * @brief v0.3.0 新增页面：遥控/运动、摄像头预览、AI对话占位
 *
 * 这些页面用 ui.c 的公开 fb 封装（ui_fb_*）绘制，与 ui_prog.c 同架构，
 * 不改 ui.c 内部复杂状态机。触摸/按键分发在 main.c，本文件只管绘制与状态。
 */

#ifndef UI_PAGES_H_INCLUDED
#define UI_PAGES_H_INCLUDED

#include <stdbool.h>
#include <stdint.h>

/* ── 遥控/运动页 ── */
void ui_remote_open(void);          /* 进入时整屏画一次 */
void ui_remote_show(uint8_t speed, bool moving, const char *status); /* 状态刷新（整页，仅进页/按键用） */
/** ★ v0.3.8 只刷底部一行（动作 + 速度），触摸反馈必须用它，≈82ms */
void ui_remote_footer(const char *act, bool moving, uint8_t speed);
/** 触摸：返回动作名（"前进"/"停止"/"减速"…，NULL=点空白）；speed_out 就地改速度。
 *  ★ v0.3.8 只有 TOUCH_EVT_DOWN 才返回动作，MOVE/UP 一律 NULL（防止按住时
 *    每 20ms 一个事件把 UI 刷死）。 */
const char *ui_remote_input(uint8_t evt, uint16_t x, uint16_t y, uint8_t *speed_out);

/* ★ v0.3.19 按键按下反馈：DOWN 时把该键画成「白外圈+实心+白字」，
 *   down=false（或 act=NULL）= 全部还原。原来按下毫无视觉变化，只改底部
 *   一行小字，用户以为键坏了（春哥 2026-11-27「这里就用不了」）。 */
void ui_remote_key_press(const char *act, bool down);

/* ── 摄像头预览页 ── */
void ui_cam_open(void);
void ui_cam_show(bool present, const char *info);
/* ★ v0.3.18 删除 ui_cam_input()：无调用者，摄像头页触摸分发在 main.c */

/* ── 语音助手页（原「AI 对话」，★ v0.3.13 重做） ──
 * 板上没有联网 ASR/LLM，这里跑的是板载 KWS（固定 11 个动作词，MFCC+DTW）。
 * 页面职责：显示引擎/模板状态 → 按住说话 → 显示识别到的词。 */
typedef enum {
    UI_AI_ACT_NONE  = 0,
    UI_AI_ACT_CAM   = 1,    /* 点了「相机」→ main 切摄像头页 */
    UI_AI_ACT_TRAIN = 2,    /* 未训练时点按钮 → main 切语音测试页看训练引导 */
} ui_ai_act_t;

void ui_ai_open(void);              /* 进入时整屏画一次（机器人脸+按钮） */
/** ★ 周期刷新（200ms）：只刷状态行与电平条两行。
 *  整页 16 行要 1.3s，比周期还长 ⇒ 触摸事件永远排队（「按钮按不了」的老病）。 */
void ui_ai_tick(void);
/** 触摸：按下=进入聆听，抬起=出结果。返回 ui_ai_act_t 决定是否切页。 */
int  ui_ai_input(uint8_t evt, uint16_t x, uint16_t y);

#endif /* UI_PAGES_H_INCLUDED */
