#ifndef UI_FONT_BIG_H_INCLUDED
#define UI_FONT_BIG_H_INCLUDED

/**
 * @brief 大字粗体字模（自动生成，勿手改）
 * 中文 24×24（每字 72B）、英文数字 18×24（每字 72B），微软雅黑 Bold。
 * 只给「开始巡线」主按钮和 Dock 的 AI 用；别处仍走 18px 常规字模。
 */

#define BIG_GLYPH_W    24
#define BIG_GLYPH_H    24
#define BIG_GLYPH_BPR  3   /* 中文每行字节数 */
#define BIG_ADVANCE    25   /* 中文字宽 + 间隙 */
#define BIG_ASCII_W    18   /* 英文/数字单格最大宽 */
#define BIG_ASCII_H    24
#define BIG_ASCII_BPR  3   /* 英文每行字节数 */

#include <stdint.h>

int ui_font_big_lookup(const char *s, const uint8_t **bits);
/* 返回推进量 px（0 = 未收录），bits 出点阵 */
int ui_font_big_ascii_lookup(unsigned char c, const uint8_t **bits);

#endif /* UI_FONT_BIG_H_INCLUDED */
