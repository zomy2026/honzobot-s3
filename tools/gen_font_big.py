# -*- coding: utf-8 -*-
"""生成「大字粗体」字模 → main/ui_font_big.c / ui_font_big.h

★ v0.3.25 新增（春哥 2026-11-27）：
  「主页的 AI 两个字有点小，要把它改大一点；开始巡线那几个字改大一点，
    而且做成粗体的吧」

  为什么单独做一套字模，而不是把 18px 字模按 2 倍整数放大：
    · 2 倍最近邻放大 = 每个笔画变成 2×2 方块，斜笔/圆角全是台阶，
      正是春哥最烦的「毛刺」；而且没有新的细节，只是变大变糙。
    · 按目标尺寸重新排版 + 微软雅黑 Bold 光栅化，笔画边缘是真实轮廓，
      24px 下横笔 3px、竖笔 3px，粗得干净。
  为什么只收这几个字：大字只用在「开始巡线/停止巡线/故障 停车」按钮
    与 Dock 的「AI」上，没必要把 376 字都做 24px（体积 ×1.8，Flash 白烧）。

编码：每字 BIG_GLYPH_H 行 × BIG_GLYPH_BPR 字节，MSB 在左。
      中文 24 宽 → BPR 3；ASCII 18 宽 → BPR 3。
"""
from PIL import Image, ImageFont, ImageDraw

# 中文：只收大字按钮上会出现的字
CHARS_CN = "开始巡线停止故障车"
# ASCII：大写 + 数字（Dock「AI」、以及将来大字数量都够用）
CHARS_ASCII = "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789"

FONT = "C:/Windows/Fonts/msyhbd.ttc"   # 微软雅黑 Bold
SZ = 24                # 目标字身
SS = 4                 # 超采样倍数
THRESH = 128           # 覆盖率阈值

CN_W = CN_H = SZ
CN_BPR = (CN_W + 7) // 8
CN_GAP = 1
CN_ADV = CN_W + CN_GAP

AS_W, AS_H = 18, SZ    # ASCII 单格宽 18（比 8×16 宽一倍多，AI 才不显瘦）
AS_BPR = (AS_W + 7) // 8
AS_GAP = 1
AS_ADV = AS_W + AS_GAP

font = ImageFont.truetype(FONT, SZ * SS, index=0)


def raster(ch, W, H, left=False):
    """把单字按 ink 放进 W×H 格，超采样光栅化后 LANCZOS 下采样 + 阈值。

    left=False：水平居中（中文，等宽，格子正好等于字身）
    left=True ：靠左对齐（英文/数字，窄字如 I 不留满格空白，返回真实笔宽）
    返回 (点阵行, 笔宽 px)
    """
    pad = SZ * SS
    big = Image.new("L", (W * SS + pad * 2, H * SS + pad * 2), 0)
    ImageDraw.Draw(big).text((pad, pad), ch, font=font, fill=255)
    bb = big.getbbox()
    bpr = (W + 7) // 8
    if bb is None:
        return [(0,) * bpr for _ in range(H)], 0
    ink = big.crop(bb)
    cell = Image.new("L", (W * SS, H * SS), 0)
    # ink 比格子大就裁掉多余部分（24px 雅黑中文 ink ≈ 22px，正常不会溢出）
    ox = 0 if left else (W * SS - ink.width) // 2
    cell.paste(ink, (max(0, ox), (H * SS - ink.height) // 2))
    g = cell.convert("L")
    px = g.resize((W, H), Image.LANCZOS).load()
    out, ink_w = [], 0
    for y in range(H):
        bs = [0] * bpr
        for x in range(W):
            if px[x, y] >= THRESH:
                bs[x // 8] |= 0x80 >> (x % 8)
                if x + 1 > ink_w:
                    ink_w = x + 1
        out.append(tuple(bs))
    return out, ink_w


def dump(lines, W, BPR):
    v = 0
    for i, b in enumerate(lines):
        v |= b << (8 * (BPR - 1 - i))
    return "".join("#" if v & (0x800000 >> x) else "." for x in range(W))


cn_rows = [(ch, raster(ch, CN_W, CN_H)[0]) for ch in dict.fromkeys(CHARS_CN)]
as_rows = []
for ch in dict.fromkeys(CHARS_ASCII):
    bits, iw = raster(ch, AS_W, AS_H, left=True)
    as_rows.append((ch, bits, max(4, iw + 2)))      # 笔宽 + 2px 字间距

h = ["/*",
     " * ui_font_big —— 大字粗体字模（自动生成，勿手改）",
     " * 字体：微软雅黑 Bold %dpx，中文 %d×%d / 英文数字 %d×%d，MSB 在左" % (SZ, CN_W, CN_H, AS_W, AS_H),
     " * 中文：%s" % CHARS_CN,
     " * 英文：%s" % CHARS_ASCII,
     " * 生成脚本：tools/gen_font_big.py",
     " */",
     '#include "ui_font_big.h"',
     "",
     "#include <string.h>",
     "",
     "static const struct {",
     "    const char    utf8[4];",
     "    const uint8_t bits[BIG_GLYPH_H][BIG_GLYPH_BPR];",
     "} k_cn[] = {"]
for ch, lines in cn_rows:
    h.append('    { "%s", {' % ch)
    for bs in lines:
        h.append("        { %s }," % ", ".join("0x%02X" % b for b in bs))
    h.append("    }},")
h += ["};", "",
      "static const struct {",
      "    unsigned char ch;",
      "    unsigned char adv;                         /* 实际笔宽 + 2px，窄字不留空白 */",
      "    const uint8_t bits[BIG_ASCII_H][BIG_ASCII_BPR];",
      "} k_as[] = {"]
for ch, lines, adv in as_rows:
    h.append("    { '%s', %2d, {" % (ch, adv))
    for bs in lines:
        h.append("        { %s }," % ", ".join("0x%02X" % b for b in bs))
    h.append("    }},")
h += ["};", "",
      "#define CN_N  (sizeof(k_cn) / sizeof(k_cn[0]))",
      "#define AS_N  (sizeof(k_as) / sizeof(k_as[0]))", "",
      "/** 查一个 UTF-8 中文字的大字模（命中返回 3，未命中返回 0） */",
      "int ui_font_big_lookup(const char *s, const uint8_t **bits)",
      "{",
      "    if (s == NULL || (unsigned char)s[0] < 0x80) {",
      "        return 0;",
      "    }",
      "    for (unsigned i = 0; i < CN_N; i++) {",
      "        if (memcmp(s, k_cn[i].utf8, 3) == 0) {",
      "            *bits = &k_cn[i].bits[0][0];",
      "            return 3;",
      "        }",
      "    }",
      "    return 0;",
      "}", "",
      "/** 查一个大写字母/数字的大字模：返回推进量（0 = 未收录），bits 出点阵 */",
      "int ui_font_big_ascii_lookup(unsigned char c, const uint8_t **bits)",
      "{",
      "    for (unsigned i = 0; i < AS_N; i++) {",
      "        if ((unsigned char)k_as[i].ch == c) {",
      "            *bits = &k_as[i].bits[0][0];",
      "            return (int)k_as[i].adv;",
      "        }",
      "    }",
      "    return 0;",
      "}"]
open("main/ui_font_big.c", "w", encoding="utf-8", newline="\n").write("\n".join(h) + "\n")

hdr = ["#ifndef UI_FONT_BIG_H_INCLUDED",
       "#define UI_FONT_BIG_H_INCLUDED",
       "",
       "/**",
       " * @brief 大字粗体字模（自动生成，勿手改）",
       " * 中文 %d×%d（每字 %dB）、英文数字 %d×%d（每字 %dB），微软雅黑 Bold。"
       % (CN_W, CN_H, CN_H * CN_BPR, AS_W, AS_H, AS_H * AS_BPR),
       " * 只给「开始巡线」主按钮和 Dock 的 AI 用；别处仍走 18px 常规字模。",
       " */",
       "",
       "#define BIG_GLYPH_W    %d" % CN_W,
       "#define BIG_GLYPH_H    %d" % CN_H,
       "#define BIG_GLYPH_BPR  %d   /* 中文每行字节数 */" % CN_BPR,
       "#define BIG_ADVANCE    %d   /* 中文字宽 + 间隙 */" % CN_ADV,
       "#define BIG_ASCII_W    %d   /* 英文/数字单格最大宽 */" % AS_W,
       "#define BIG_ASCII_H    %d" % AS_H,
       "#define BIG_ASCII_BPR  %d   /* 英文每行字节数 */" % AS_BPR,
       "",
       "#include <stdint.h>",
       "",
       "int ui_font_big_lookup(const char *s, const uint8_t **bits);",
       "/* 返回推进量 px（0 = 未收录），bits 出点阵 */",
       "int ui_font_big_ascii_lookup(unsigned char c, const uint8_t **bits);",
       "",
       "#endif /* UI_FONT_BIG_H_INCLUDED */"]
open("main/ui_font_big.h", "w", encoding="utf-8", newline="\n").write("\n".join(hdr) + "\n")

print("CN %d 字 × %dB + ASCII %d 字 × %dB = %.1f KB"
      % (len(cn_rows), CN_H * CN_BPR, len(as_rows), AS_H * AS_BPR,
         (len(cn_rows) * CN_H * CN_BPR + len(as_rows) * AS_H * AS_BPR) / 1024.0))

# 点阵抽检 + 预览图（白字深底，放大 5 倍，和屏上观感一致）
def tile(ch, W, H, left=False):
    lines, _ = raster(ch, W, H, left)
    im = Image.new("L", (W, H), 0)
    p = im.load()
    for y, bs in enumerate(lines):
        for x in range(W):
            if bs[x // 8] & (0x80 >> (x % 8)):
                p[x, y] = 255
    return im

SC = 5
sample_cn = "开始巡线停止故障车"
sample_as = "AI"
tiles = [tile(c, CN_W, CN_H) for c in sample_cn]
tiles += [tile(c, AS_W, AS_H, True) for c in sample_as]
tiles = [(t.crop(t.getbbox()) if t.getbbox() else t) for t in tiles]   # 预览裁掉空白边
Wp = sum((t.width + 3) for t in tiles) * SC + 20
sh = Image.new("RGB", (Wp, CN_H * SC + 20), (16, 24, 32))
x = 10
for t in tiles:
    bg = Image.new("RGB", t.size, (16, 24, 32))
    bp = bg.load()
    for yy in range(t.height):
        for xx in range(t.width):
            if t.getpixel((xx, yy)):
                bp[xx, yy] = (255, 176, 32)
    sh.paste(bg.resize((t.width * SC, t.height * SC), Image.NEAREST), (x, 10))
    x += (t.width + 3) * SC
sh.save("D:/_hzb_build/font_big_preview.png")
print("preview: D:/_hzb_build/font_big_preview.png")

for ch, lines in cn_rows:
    if ch in "巡线":
        print(ch)
        for bs in lines:
            print(dump(bs, CN_W, CN_BPR))
