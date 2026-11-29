# -*- coding: utf-8 -*-
"""体检语音素材（main/voice_clips.c）：时长 / 峰值 / 有效语音段 / 带宽 / 削顶。

为什么要有这个脚本：春哥反馈「语音播报的噪音一直都在」。听感上的"噪音"
有三种完全不同的来源，靠耳朵分不清，但看数字一眼就分开：

  ① 素材电平太低（peak ≪ 满量程 32767）→ 想把声音听清就得把 codec 音量拧大
     → 功放与 DAC 底噪一起放大 → 沙沙的"噪音"。
     判据：peak < 12000（约 -9dBFS）就该归一化。
  ② 素材带宽超过采样率一半（>8kHz @16k）→ 混叠，听起来发毛。
     判据：>4.2kHz 能量占比过高且 99% 带宽顶到 7.5kHz 附近 = 正常 TTS，不算问题。
  ③ 削顶（样本贴到 ±32767）→ 爆音。
     判据：削顶样本数 > 0 即有问题。

用法：python tools/analyze_voice_clips.py
"""
import re
import sys

import numpy as np

SRC = "main/voice_clips.c"
RATE = 16000


def load_clips(path):
    src = open(path, encoding="utf-8").read()
    out = []
    for m in re.finditer(r"static const int16_t clip_(\d+)\[\d+\] = \{(.*?)\};", src, re.S):
        idx = int(m.group(1))
        samples = np.array([int(x) for x in re.findall(r"-?\d+", m.group(2))],
                           dtype=np.int16)
        name = None
        mm = re.search(r"/\* (\S+) \*/", src[m.end():m.end() + 40])
        if mm:
            name = mm.group(1)
        out.append((idx, name or "?", samples))
    return out


def report(idx, name, a):
    x = a.astype(np.float32)
    peak = int(np.abs(x).max())
    rms = float(np.sqrt((x ** 2).mean()))
    nz = np.nonzero(np.abs(x) > peak * 0.02)[0]
    dur = len(x) / RATE
    sp = np.abs(np.fft.rfft(x * np.hanning(len(x))))
    fr = np.fft.rfftfreq(len(x), 1 / RATE)
    tot = sp.sum()
    bw = fr[np.searchsorted(np.cumsum(sp), tot * 0.99)]
    hi = sp[fr >= 4200].sum() / tot
    clipped = int(np.sum(np.abs(a) >= 32760))
    db = 20 * np.log10(max(peak, 1) / 32767.0)
    flag = ""
    if db < -9:
        flag += "  ← 电平偏低（拧音量换响度，底噪跟着放大）"
    if clipped:
        flag += "  ← 有削顶"
    print("%-4s clip_%d  %5.2fs  峰值%6d(%+.1fdBFS)  RMS%5.0f  有声 %.2f~%.2fs"
          "  99%%带宽%4.0fHz  >4.2k %4.1f%%  削顶%d%s"
          % (name, idx, dur, peak, db, rms, nz[0] / RATE, nz[-1] / RATE, bw,
             hi * 100, clipped, flag))


if __name__ == "__main__":
    clips = load_clips(SRC)
    if not clips:
        sys.exit("没找到 clip_* 数组，确认在固件源码目录下运行")
    print("采样率假设 %d Hz，共 %d 条" % (RATE, len(clips)))
    for idx, name, a in clips:
        report(idx, name, a)
