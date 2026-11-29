#ifndef UI_FONT_ASCII_H_INCLUDED
#define UI_FONT_ASCII_H_INCLUDED

/* ASCII 8×16 字模（自动生成，勿手改），与中文 16×16 等高 */

#define ASCII_GLYPH_W  8
#define ASCII_GLYPH_H  16
#define ASCII_ADVANCE  9   /* 8px 字宽 + 1px 间隙 */
#define ASCII_COUNT    95  /* 0x20~0x7E */

#include <stdint.h>

const uint8_t *ui_font_ascii_lookup(char c);

#endif /* UI_FONT_ASCII_H_INCLUDED */
