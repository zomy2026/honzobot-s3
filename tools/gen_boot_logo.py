# -*- coding: utf-8 -*-
"""开机 logo 资产生成：未标题-1.ai（Honzobot 白标）→ RGB565 C 数组
输出 main/ui_boot_logo.c/h。2026-11-22 春哥提供 AI 素材（800×800）。
★v0.23.1 春哥定稿：黑底白字——白像素→纯白，其余（蓝底）→纯黑，无背景框。
实际生成逻辑：整版渲染 → 白像素行扫描定位字标带（y 1436~1896 @300dpi）
→ 带外扩 30px 裁剪 → 216 宽等比缩放 → 阈值二值化 → RGB565。
"""
import fitz  # pymupdf

SRC = r"C:/Users/18390/Documents/xwechat_files/hongchunzhang_290a/temp/RWTemp/2026-11/4ddc51e0a9b71523e704b93c80fc2076/未标题-1.ai"
OUT_C = r"D:/ESP32巡线小车/软件/主机_固件_v0.2.0_D56/main/ui_boot_logo.c"
OUT_H = r"D:/ESP32巡线小车/软件/主机_固件_v0.2.0_D56/main/ui_boot_logo.h"
TARGET_W = 216

doc = fitz.open(SRC)
pix = doc[0].get_pixmap(dpi=300)
W, H = pix.width, pix.height
px = pix.samples

def rgb(x, y):
    i = (y * W + x) * 3
    return px[i], px[i + 1], px[i + 2]

# ① 找白字标带（每行白像素 > 3）
rows = []
for y in range(0, H, 2):
    cnt = sum(1 for x in range(0, W, 4)
              if rgb(x, y)[0] > 180 and rgb(x, y)[1] > 180 and rgb(x, y)[2] > 180)
    rows.append((y, cnt))
ys = [y for y, c in rows if c > 3]
y0, y1 = min(ys), max(ys)

# ② 带内找 x 范围
xs = [x for x in range(0, W) for y in range(y0, y1, 4)
      if rgb(x, y)[0] > 180 and rgb(x, y)[1] > 180 and rgb(x, y)[2] > 180]
x0, x1 = min(xs), max(xs)

# ③ 裁剪 + 缩放
from PIL import Image
img = Image.frombytes("RGB", (W, H), px)
m = 30
crop = img.crop((max(0, x0 - m), max(0, y0 - m), min(W, x1 + m), min(H, y1 + m)))
h = round(crop.height * TARGET_W / crop.width)
crop = crop.resize((TARGET_W, h), Image.LANCZOS)
print("logo:", TARGET_W, "x", h)

# ④ RGB565 C 数组
hdr = ["#ifndef UI_BOOT_LOGO_H_INCLUDED", "#define UI_BOOT_LOGO_H_INCLUDED", "",
       "/**",
       " * 开机 logo（v0.23.1）：Honzobot 白标黑底（v1 蓝底已废，春哥 2026-11-22 定稿）。",
       " * 来源：春哥 AI 素材（2026-11-22），tools/gen_boot_logo.py 生成，勿手改。",
       " */",
       "#define LOGO_W  %d" % TARGET_W, "#define LOGO_H  %d" % h, "",
       "#include <stdint.h>",
       "extern const uint16_t ui_boot_logo[LOGO_W * LOGO_H];   /* RGB565 行主序 */", "",
       "#endif /* UI_BOOT_LOGO_H_INCLUDED */"]
open(OUT_H, "w", encoding="utf-8", newline="\n").write("\n".join(hdr) + "\n")

c = ["/*", " * ui_boot_logo —— 开机画面 Honzobot 白标黑底 RGB565（自动生成，勿手改）",
     " * 来源：未标题-1.ai（春哥 2026-11-22）；阈值二值化：白字→0xFFFF，其余→0x0000",
     " */", '#include "ui_boot_logo.h"', "",
     "const uint16_t ui_boot_logo[LOGO_W * LOGO_H] = {"]
for y in range(h):
    row = []
    for x in range(TARGET_W):
        r, g, b = crop.getpixel((x, y))
        # 阈值二值化：三通道都 >140 视为白字，其余全黑（蓝底/灰边全部吃掉）
        if r > 140 and g > 140 and b > 140:
            row.append("0xFFFF")
        else:
            row.append("0x0000")
    c.append("    " + ", ".join(row) + ",")
c += ["};", ""]
open(OUT_C, "w", encoding="utf-8", newline="\n").write("\n".join(c))
print("written", OUT_C, OUT_H)
