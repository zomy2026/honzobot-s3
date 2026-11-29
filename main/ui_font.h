/**
 * @file  ui_font.h
 * @brief 3×5 点阵字库（只为 UI 省 RAM，不做中文）
 *
 * 每个字符 3 列 × 5 行，每列 1 字节，bit0 = 顶行。
 * 放大 3 倍后 = 9×15 px，240 宽的屏一行可放 20 个字符。
 */

#ifndef UI_FONT_H_INCLUDED
#define UI_FONT_H_INCLUDED

#include <stdint.h>

#define UI_FONT_W   3
#define UI_FONT_H   5

/** 取字形（3 字节）；不支持的字符返回"空格"字形 */
const uint8_t *ui_font_glyph(char c);

#endif /* UI_FONT_H_INCLUDED */
