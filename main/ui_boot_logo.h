#ifndef UI_BOOT_LOGO_H_INCLUDED
#define UI_BOOT_LOGO_H_INCLUDED

/**
 * 开机 logo（v0.23.1）：Honzobot 白标黑底（v1 蓝底已废，春哥 2026-11-22 定稿）。
 * 来源：春哥 AI 素材（2026-11-22），tools/gen_boot_logo.py 生成，勿手改。
 */
#define LOGO_W  216
#define LOGO_H  35

#include <stdint.h>
extern const uint16_t ui_boot_logo[LOGO_W * LOGO_H];   /* RGB565 行主序 */

#endif /* UI_BOOT_LOGO_H_INCLUDED */
