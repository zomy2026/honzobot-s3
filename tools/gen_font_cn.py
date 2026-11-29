# -*- coding: utf-8 -*-
"""生成 UI 子集中文字模 → main/ui_font_cn.c / ui_font_cn.h

★ v0.3.24 改字体：黑体 16×16 → **微软雅黑 Bold 18×18**
  · 春哥：「字体跟产品风格接近一点，看上去不好看，而且有点偏小」
  · 为什么是雅黑 Bold：笔画粗细均匀、转折圆润、现代感强，儿童/青少年产品常用；
    黑体（simhei）笔画方正、显理工，16px 点阵化后横笔常只剩 1px 显小显细。
  · 为什么 18 而不是更大：行高 UI_LINE_H=20，18px 字身 + 上下各 1px 呼吸正好；
    再大就得改 UI_ROWS(16) 与全站坐标，是改版级。
  · 为什么超采样：4 倍渲染再 LANCZOS 下采样后阈值，比"直接 18px 光栅化"笔画更匀、
    少掉笔画（小字号 hinting 会把 2px 横笔压成 1px 甚至断掉）。实测见
    _hzb_build/font_candidates.png。

编码：每字 CN_GLYPH_H 行 × CN_GLYPH_BPR 字节，高位在左（MSB first）。
      18 宽 → BPR = ceil(18/8) = 3，每行有效位是最高 18 位（0x800000 >> col）。
"""
from PIL import Image, ImageFont, ImageDraw

CHARS = "程序应用内置测试修改数据系统设运行选择下载音频最新当前光电触碰彩灯马达量编码器超声波颜色号值保存增减语蓝牙重磁盘屏校正版本关于项返回确认上下左右停车无灰度模块检查急喊进解除就绪按键起步待机巡线遥控手动标定故障护文件端口参连接满电后退转加麦克风词识别中请说听门限模板分贝速到有命令峰路训练第遍长秒取消"
CHARS += "编块添积木删移控制点底部开始前直向话"   # v0.23.0 板载编程页（2026-11-22）
CHARS += "固升级未配网已地址状态幕操作在稍候完成失败络密扫功"  # v0.29.0 固件升级页（2026-11-25）
CHARS += "热弹出页方浏览打二维青钮或输入家里名称局域找"  # v0.29.2 配网页重做：补22缺字（2026-11-25）
CHARS += "相微信面用系统相机"  # v0.29.3 扫码直连：补字（2026-11-25）
CHARS += "止摄像头预拍照对言压"  # v0.3.0 新页面（2026-11-26）：遥控/摄像头/AI对话/设置补全
CHARS += "暂"                      # v0.3.13：动作表「暂停」缺字（屏上只显示「停」）
CHARS += "广播手机译松"              # v0.3.15：设置页蓝牙/版本/触碰信息页补字
CHARS += "两主义了事交产以任会低住余使供倍倒允具册再写冲则初务化区及发受可同否启和唤嘀垫塌备复外大实寄层属工布帧常平床建异弃式引录往征必志快慢才执把拉拒换掉探描插搜收放效散整断日智更欠次池没注深清烧片特狗由白目看睡知短硬禁离等红约组继续绿者背能芯被装要议许证该读调跳软过逐通都醒采钉链错镜闭零需静非须驶驾"  # v0.3.22 全量缺字补齐
CHARS += "一不自"                    # v0.3.23 check_font --fix 补齐（原来写在文件末尾，从未真正生效）

FONT = "C:/Windows/Fonts/msyh.ttc"     # 微软雅黑 Regular（Bold 在 18px 复杂字会糊成一坨）
FONT_IDX = 0
SZ = 18                # 目标字身
SS = 4                 # 超采样倍数
THRESH = 128           # 覆盖率阈值（0~255）
GAP = 1                # 字间距

W = H = SZ
BPR = (W + 7) // 8     # 每行字节数
ADVANCE = W + GAP

font = ImageFont.truetype(FONT, SZ * SS, index=FONT_IDX)

rows = []
max_w = max_h = 0
for ch in dict.fromkeys(CHARS):          # 去重保序
    img = Image.new("L", (W * SS, H * SS), 0)
    d = ImageDraw.Draw(img)
    bb = d.textbbox((0, 0), ch, font=font)
    gw, gh = bb[2] - bb[0], bb[3] - bb[1]
    max_w = max(max_w, gw)
    max_h = max(max_h, gh)
    # 居中放进画布（上下取整后可能各多 1px，缩回整数像素网格）
    ox = (W * SS - gw) // 2 - bb[0]
    oy = (H * SS - gh) // 2 - bb[1]
    d.text((ox, oy), ch, font=font, fill=255)
    small = img.resize((W, H), Image.LANCZOS)
    px = small.load()
    lines = []
    for y in range(H):
        bs = [0] * BPR
        for x in range(W):
            if px[x, y] >= THRESH:
                bs[x // 8] |= 0x80 >> (x % 8)
        lines.append(tuple(bs))
    rows.append((ch, lines))

print("chars: %d  轮廓最大: %dx%d (画布 %dx%d, 超采样后 %.1fx%.1f)"
      % (len(rows), max_w, max_h, W, H, max_w / SS, max_h / SS))

h = ["/*",
     " * ui_font_cn —— UI 子集中文字模（自动生成，勿手改）",
     " * 字体：微软雅黑 %dpx 超采样(%dx)点阵化，每字 %d 行 × %d 字节，MSB 在左" % (SZ, SS, H, BPR),
     " * 覆盖字集：%s" % CHARS,
     " * 生成脚本：tools/gen_font_cn.py（改提示语后重跑）",
     " */",
     '#include "ui_font_cn.h"',
     "",
     "#include <string.h>",
     "",
     "static const struct {",
     "    const char    utf8[4];",
     "    const uint8_t bits[CN_GLYPH_H][CN_GLYPH_BPR];",
     "} k_cn[] = {"]

for ch, lines in rows:
    h.append('    { "%s", {' % ch)
    for bs in lines:
        h.append("        { %s }," % ", ".join("0x%02X" % b for b in bs))
    h.append("    }},")
h += ["};", "",
      "#define CN_COUNT  (sizeof(k_cn) / sizeof(k_cn[0]))", "",
      "/**",
      " * @brief 查一个 UTF-8 中文字符的字模",
      " * @param s    字符串当前位置（UTF-8）",
      " * @param bits [out] CN_GLYPH_H 行 × CN_GLYPH_BPR 字节点阵",
      " * @return 命中的字节数（3 = 是中文且在表内）；0 = 不在表内（走 ASCII）",
      " */",
      "int ui_font_cn_lookup(const char *s, const uint8_t **bits)",
      "{",
      "    if (s == NULL || (unsigned char)s[0] < 0x80) {",
      "        return 0;",
      "    }",
      "    for (unsigned i = 0; i < CN_COUNT; i++) {",
      "        if (memcmp(s, k_cn[i].utf8, 3) == 0) {",
      "            *bits = &k_cn[i].bits[0][0];",
      "            return 3;",
      "        }",
      "    }",
      "    return 0;",
      "}"]

open("main/ui_font_cn.c", "w", encoding="utf-8", newline="\n").write("\n".join(h) + "\n")

hdr = ["#ifndef UI_FONT_CN_H_INCLUDED",
       "#define UI_FONT_CN_H_INCLUDED",
       "",
       "/**",
       " * @brief UI 子集中文字模（自动生成，勿手改）",
       " * 18×18 微软雅黑（每字 %dB），只嵌屏显提示语用到的字。" % (H * BPR),
       " * 用法：text() 里先 ui_font_cn_lookup()，命中画 18×18，未命中走 ASCII 8×16。",
       " */",
       "",
       "#define CN_GLYPH_W   %d" % W,
       "#define CN_GLYPH_H   %d" % H,
       "#define CN_GLYPH_BPR %d   /* 每行字节数 = ceil(W/8) */" % BPR,
       "#define CN_ADVANCE   %d   /* %dpx 字宽 + %dpx 间隙 */" % (ADVANCE, W, GAP),
       "",
       "#include <stdint.h>",
       "",
       "int ui_font_cn_lookup(const char *s, const uint8_t **bits);",
       "",
       "#endif /* UI_FONT_CN_H_INCLUDED */"]
open("main/ui_font_cn.h", "w", encoding="utf-8", newline="\n").write("\n".join(hdr) + "\n")

print("flash: %d 字 × %dB = %.1f KB" % (len(rows), H * BPR, len(rows) * H * BPR / 1024))

# 抽检点阵（复杂字最容易糊）
for ch, lines in rows:
    if ch in "蟹疆慧摄像蓝":
        print(ch)
        for bs in lines:
            v = 0
            for i, b in enumerate(bs):
                v |= b << (8 * (BPR - 1 - i))
            print("".join("#" if v & (0x800000 >> x) else "." for x in range(W)))

# 预览图
from PIL import Image as I2, ImageDraw as D2
sample = "程序设置语音识别巡线驾驶关于本机"
SC = 5
tiles = []
for ch in sample:
    for c, lines in rows:
        if c == ch:
            im = I2.new("L", (W, H), 0)
            p = im.load()
            for y, bs in enumerate(lines):
                for x in range(W):
                    if bs[x // 8] & (0x80 >> (x % 8)):
                        p[x, y] = 255
            tiles.append(im)
            break
Wp = len(tiles) * (W + 3) * SC + 20
sh = I2.new("RGB", (Wp, H * SC + 20), (16, 24, 32))
x = 10
for t in tiles:
    bg = I2.new("RGB", t.size, (16, 24, 32))
    bp = bg.load()
    for yy in range(H):
        for xx in range(W):
            if t.getpixel((xx, yy)):
                bp[xx, yy] = (255, 255, 255)
    sh.paste(bg.resize((W * SC, H * SC), I2.NEAREST), (x, 10))
    x += (W + 3) * SC
sh.save("D:/_hzb_build/font_new_preview.png")
print("preview saved")
