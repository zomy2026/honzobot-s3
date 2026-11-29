# -*- coding: utf-8 -*-
"""生成状态栏客户 logo 位图 ui_logo_small.h（102×18 8bit 覆盖率）。

★ 为什么不再从 216×35 原图缩？
  原图"Honzobot"是 35px 高的粗斜体，字母 o/n/z 的内孔只有约 5px。
  缩到 18px 后孔只剩 1.5px，落在像素网格上必然被灰阶吃掉（孔糊死），
  斜边还会碎成一排半灰像素 —— 这就是春哥看到的"毛刺"。
  实测：从原图缩（灰阶/二值/先膨胀再缩/不压扁/加高到 26px）全部失败，
  膨胀后更糊成一团。

  唯一干净的做法是**在目标尺寸直接排版**：用相近的粗黑字体（Arial Black）
  按 18px 高渲染、加 11° 倾斜模拟原字形的斜体感，再超采样降下来。
  这样每个笔画都落在整数像素上，边缘是均匀抗锯齿，不是碎灰点。

用法：python tools/gen_logo_small.py   （改字体/倾斜/留白改顶部常量）
输出：main/ui_logo_small.h
"""
import os
from PIL import Image, ImageDraw, ImageFont, ImageFilter

OUT_W, OUT_H = 124, 18
FONT = r"C:/Windows/Fonts/ariblk.ttf"
TEXT = "Honzobot"
SHEAR = 0.20          # 约 11°，贴近原 logo 的斜体感
TRACK = 0.045         # 字距（×字高）：原 logo 宽高比 6.17:1，加一点字距把宽度铺满 100px、字高顶到 16px
                      # 加字距把宽度铺到 ~100px，顶栏中间才不至于缩成一小坨
BIG = 240             # 先在大画布上渲染（等效矢量），再缩小
PAD_X, PAD_Y = 2, 1   # 目标画布四周留白
BIN_THRESH = 96       # 二值阈值：≥96 判白。96 保住笔画粗细又没灰边（见 main() 注释）


def render_big():
    """大画布逐字符排版（带字距）+ 倾斜，返回裁到内容边的灰度图"""
    f = ImageFont.truetype(FONT, BIG)
    gap = int(BIG * TRACK)
    d0 = ImageDraw.Draw(Image.new("L", (8, 8)))
    widths = [d0.textlength(c, font=f) for c in TEXT]
    total = int(sum(widths) + gap * (len(TEXT) - 1))
    asc, desc = f.getmetrics()
    # 画布尺寸必须容纳：整串宽度 + 倾斜外扩 + 上下各 20px 余量（少一个像素就会切掉底部）
    W = total + int(BIG * SHEAR) + 80
    H = asc + desc + 40
    im = Image.new("L", (W, H), 0)
    d = ImageDraw.Draw(im)
    x, y = 20, 20
    for c, w in zip(TEXT, widths):
        d.text((x, y), c, font=f, fill=255)
        x += w + gap
    im = im.transform((W, H), Image.AFFINE, (1, SHEAR, 0, 0, 1, 0),
                      resample=Image.BICUBIC)
    return im.crop(im.getbbox())


def main():
    big = render_big()
    tw, th = OUT_W - PAD_X * 2, OUT_H - PAD_Y * 2
    scale = min(tw / big.width, th / big.height)
    nw, nh = max(1, round(big.width * scale)), max(1, round(big.height * scale))
    small = big.resize((nw, nh), Image.LANCZOS)

    canvas = Image.new("L", (OUT_W, OUT_H), 0)
    canvas.paste(small, (PAD_X + (tw - nw) // 2, PAD_Y + (th - nh) // 2))
    # ★ v0.3.19：改成**纯二值**（阈值 96），不再留灰阶。
    #   春哥「毛刺好了一些但依然存在」—— 剩下的就是 LANCZOS 缩下来的半灰像素：
    #   在深底上 1px 的 30%~70% 灰会显示成一排脏点，斜边尤其明显。
    #   实测六种后处理（锐化 70/150、gamma、中值、二值 96/140）：
    #   二值 96 唯一做到「笔画纯白、内孔清楚、零灰点」；二值 140 笔画变细断角，
    #   中值+二值把 o 的孔糊死，锐化 150 出白边光晕。
    canvas = canvas.point(lambda p: 255 if p >= BIN_THRESH else 0)

    rows = [[canvas.getpixel((x, y)) for x in range(OUT_W)] for y in range(OUT_H)]
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "main", "ui_logo_small.h")
    with open(out, "w", encoding="utf-8") as f:
        f.write("/* 自动生成：客户 logo 状态栏小图 %dx%d，8bit 覆盖率（0=透明，255=纯白）\n"
                % (OUT_W, OUT_H))
        f.write(" * ★ 在目标尺寸直接排版（Arial Black + %.0f° 倾斜），不是从 216×35 原图缩 ——\n"
                % (SHEAR * 57.3))
        f.write(" *   原图缩到 18px 后 o/n/z 内孔只剩 1.5px 必糊，斜边碎成半灰点（春哥说的毛刺）。\n")
        f.write(" * 来源脚本：tools/gen_logo_small.py（可重跑；换字体/倾斜/留白改顶部常量） */\n")
        f.write("#pragma once\n#include <stdint.h>\n\n")
        f.write("#define LOGO_SM_W %d\n#define LOGO_SM_H %d\n\n" % (OUT_W, OUT_H))
        f.write("static const uint8_t ui_logo_small[LOGO_SM_H][LOGO_SM_W] = {\n")
        for r in rows:
            f.write("    {" + ",".join(str(v) for v in r) + "},\n")
        f.write("};\n")
    canvas.save(r"D:/_hzb_build/logo_small_new.png")
    print("ink", (nw, nh), "->", out)


if __name__ == "__main__":
    main()
