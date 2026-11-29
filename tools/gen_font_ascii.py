# -*- coding: utf-8 -*-
"""生成 ASCII 半角字模（8×16，Consolas）→ ui_font_ascii.c/h
与中文 16×16 等高混排，替代原 3×5 点阵（放大 3 倍后块状锯齿、无法辨认）。
0x20~0x7E 共 95 字，每字 16 字节，全表 1520B flash。
"""
from PIL import Image, ImageFont, ImageDraw

FONT = "C:/Windows/Fonts/consola.ttf"

# 探测合适的 size：宽 ≤8、高 ≤16
chosen = None
for sz in range(16, 8, -1):
    f = ImageFont.truetype(FONT, sz)
    img = Image.new("L", (16, 20), 0)
    d = ImageDraw.Draw(img)
    ok = True
    for ch in "AgjyWM0%@":
        d.text((0, 0), ch, fill=255, font=f)
        bb = img.getbbox()
        if bb and (bb[2] > 8 or bb[3] > 16):
            ok = False
            break
    if ok:
        chosen = sz
        break
print("chosen size:", chosen)

font = ImageFont.truetype(FONT, chosen)
rows = []
for code in range(0x20, 0x7F):
    ch = chr(code)
    img = Image.new("L", (8, 32), 0)
    d = ImageDraw.Draw(img)
    d.text((0, 8), ch, fill=255, font=font)
    bb = img.getbbox()
    # 垂直居中：按实际墨迹 bbox 平移到 16 行画布
    img2 = Image.new("L", (8, 16), 0)
    if bb:
        ink_h = bb[3] - bb[1]
        top = (16 - ink_h) // 2
        if ink_h > 16:
            ink_h = 16
        crop = img.crop((0, bb[1], 8, bb[1] + ink_h))
        img2.paste(crop, (0, top))
    px = img2.load()
    lines = []
    for y in range(16):
        b = 0
        for x in range(8):
            if px[x, y] >= 128:
                b |= 0x80 >> x
        lines.append(b)
    rows.append((code, lines))

h = ["/*",
     " * ui_font_ascii —— ASCII 半角字模（自动生成，勿手改）",
     " * 来源：consola.ttf %dpx，8×16，每字 16 行 × 1 字节，MSB 在左" % chosen,
     " * 范围：0x20~0x7E（95 字），与中文 16×16 等高混排",
     " * 生成脚本：tools/gen_font_ascii.py",
     " */",
     '#include "ui_font_ascii.h"',
     "",
     "#include <string.h>",
     "",
     "static const uint8_t k_ascii[ASCII_COUNT][ASCII_GLYPH_H] = {"]

for code, lines in rows:
    h.append("    { " + ", ".join("0x%02X" % b for b in lines) + " },  /* %s */"
             % ("0x%02X %s" % (code, chr(code) if code != 0x20 else "SP")))
h += ["};", "",
      "const uint8_t *ui_font_ascii_lookup(char c)",
      "{",
      "    unsigned u = (unsigned char)c;",
      "    if (u < 0x20 || u > 0x7E) {",
      "        return NULL;",
      "    }",
      "    return k_ascii[u - 0x20];",
      "}"]

open("main/ui_font_ascii.c", "w", encoding="utf-8", newline="\n").write("\n".join(h) + "\n")

hdr = ["#ifndef UI_FONT_ASCII_H_INCLUDED",
       "#define UI_FONT_ASCII_H_INCLUDED",
       "",
       "/* ASCII 8×16 字模（自动生成，勿手改），与中文 16×16 等高 */",
       "",
       "#define ASCII_GLYPH_W  8",
       "#define ASCII_GLYPH_H  16",
       "#define ASCII_ADVANCE  9   /* 8px 字宽 + 1px 间隙 */",
       "#define ASCII_COUNT    95  /* 0x20~0x7E */",
       "",
       "#include <stdint.h>",
       "",
       "const uint8_t *ui_font_ascii_lookup(char c);",
       "",
       "#endif /* UI_FONT_ASCII_H_INCLUDED */"]
open("main/ui_font_ascii.h", "w", encoding="utf-8", newline="\n").write("\n".join(hdr) + "\n")

print("glyphs:", len(rows))
for code, lines in rows[:3] + rows[16:17]:
    print("0x%02X %s" % (code, chr(code)))
    for b in lines:
        print("".join("#" if b & (0x80 >> x) else "." for x in range(8)))
