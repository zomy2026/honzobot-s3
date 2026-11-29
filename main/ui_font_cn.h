#ifndef UI_FONT_CN_H_INCLUDED
#define UI_FONT_CN_H_INCLUDED

/**
 * @brief UI 子集中文字模（自动生成，勿手改）
 * 18×18 微软雅黑（每字 54B），只嵌屏显提示语用到的字。
 * 用法：text() 里先 ui_font_cn_lookup()，命中画 18×18，未命中走 ASCII 8×16。
 */

#define CN_GLYPH_W   18
#define CN_GLYPH_H   18
#define CN_GLYPH_BPR 3   /* 每行字节数 = ceil(W/8) */
#define CN_ADVANCE   19   /* 18px 字宽 + 1px 间隙 */

#include <stdint.h>

int ui_font_cn_lookup(const char *s, const uint8_t **bits);

#endif /* UI_FONT_CN_H_INCLUDED */
