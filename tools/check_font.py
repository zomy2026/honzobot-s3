# -*- coding: utf-8 -*-
"""上屏文字字模自检 —— 改任何界面文案后必须跑一次。

背景（2026-11-27 春哥实测）：
  「设备自检」在屏上显示成怪字，因为字库 CHARS 里没有「备」。
  ui_font_cn_lookup() 查不到就返回 0，绘制层当 ASCII 处理 → 乱码。
  这类问题肉眼只能靠看屏发现，因此固化成脚本。

用法：
  python tools/check_font.py          # 只报告
  python tools/check_font.py --fix    # 把缺字追加进 gen_font_cn.py 并重新生成字模
"""
import glob
import os
import re
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
GEN = os.path.join(HERE, "gen_font_cn.py")

# 绘制/文案入口：这些调用里的字符串一定会显示在屏上
DRAW_FN = (
    "fb_text", "ui_fb_text", "page_header", "page_head", "page_hint",
    "ui_page_hint", "text_center", "ui_message", "ui_info_open",
    "param_row", "page_keys", "ui_fb_round", "fb_tile", "ui_status_bar",
)
# 文案数组：static const char *const items[] = { "..." }
ARRAY_RE = re.compile(r"const\s+char\s*\*\s*const\s+\w+\s*\[[^\]]*\]\s*=\s*\{(.*?)\};", re.S)
CALL_RE = re.compile(r"\b(%s)\s*\(([^;]*?)\)\s*;" % "|".join(DRAW_FN), re.S)
STR_RE = re.compile(r'"((?:[^"\\]|\\.)*)"')
CJK_RE = re.compile(r"[\u4e00-\u9fff]")


def strip_comments(txt):
    txt = re.sub(r"/\*.*?\*/", "", txt, flags=re.S)
    return re.sub(r"//[^\n]*", "", txt)


def collect_display_chars():
    chars = set()
    where = {}
    for f in sorted(glob.glob(os.path.join(ROOT, "main", "*.c"))):
        code = strip_comments(open(f, encoding="utf-8", errors="ignore").read())
        name = os.path.basename(f)
        # ① 绘制函数实参里的字符串
        for m in CALL_RE.finditer(code):
            for s in STR_RE.findall(m.group(2)):
                for c in CJK_RE.findall(s):
                    chars.add(c)
                    where.setdefault(c, set()).add("%s:%s" % (name, m.group(1)))
        # ② 文案数组里的字符串
        for m in ARRAY_RE.finditer(code):
            for s in STR_RE.findall(m.group(1)):
                for c in CJK_RE.findall(s):
                    chars.add(c)
                    where.setdefault(c, set()).add("%s:数组" % name)
    return chars, where


def font_chars():
    """只认 CHARS 赋值行拼出来的字符串 —— 不要把注释里的汉字算进字库。

    踩坑（2026-11-27）：第一版用全文正则，注释里恰好出现「一」「自」，
    于是脚本报"没有缺字"，而屏上「自检」「点一下」全是乱码。
    """
    chars = set()
    for ln in open(GEN, encoding="utf-8").read().split("\n"):
        if not ln.startswith("CHARS"):
            continue
        m = re.search(r'"(.*?)"', ln)
        if m:
            chars |= set(CJK_RE.findall(m.group(1)))
    return chars


def main():
    used, where = collect_display_chars()
    have = font_chars()
    missing = sorted(used - have)
    print("上屏用字 %d 个，字库 %d 个" % (len(used), len(have)))
    if not missing:
        print("✓ 没有缺字")
        return 0
    print("✗ 缺 %d 字：" % len(missing))
    for c in missing:
        print("  %s  ← %s" % (c, "，".join(sorted(where.get(c, []))[:3])))
    if "--fix" not in sys.argv:
        print("\n加 --fix 可自动补进字库并重新生成字模")
        return 1
    add = "".join(missing)
    src = open(GEN, encoding="utf-8").read()
    src += '\nCHARS += "%s"  # check_font.py --fix 自动补齐\n' % add
    open(GEN, "w", encoding="utf-8").write(src)
    subprocess.check_call([sys.executable, GEN], cwd=ROOT)
    print("✓ 已补 %d 字并重新生成 ui_font_cn.c" % len(missing))
    return 0


if __name__ == "__main__":
    sys.exit(main())
