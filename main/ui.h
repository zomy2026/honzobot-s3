/**
 * @file  ui.h
 * @brief 屏（ST7789V 240×320）+ 极简界面
 *
 * 硬件要点（D26 §7.1 / D51）：
 *   SPI：SCLK=GPIO41 MOSI=GPIO42 DC=GPIO37，**CS 硬件接 GND（无 GPIO）**
 *   复位：R38 10k + C76 1µF 的 RC 自动复位，**固件不要用 GPIO 复位，延时 ≥120ms 再发初始化序列**
 *   背光：GPIO14 → Q20 低边，PWM 调光
 *   触摸：GT911 在主 I²C（0x14，需实测），TINT 未接 MCU → 只能轮询
 */

#ifndef UI_H_INCLUDED
#define UI_H_INCLUDED

#include "app_types.h"
#include "esp_err.h"
#include "ui_font_cn.h"   /* CN_GLYPH_H：文本行高唯一来源 */
#include "ui_font_big.h"  /* ★ v0.3.25 24px 大字粗体：主页主按钮 / Dock「AI」 */
#include <stdbool.h>
#include <stdint.h>

/* ★ v0.3.24 文本行高 = 中文字模高度（18）。原来各处硬编码 16（黑体 16×16 时代），
 *   字模换 18×18 后所有「(h - 16) / 2」的居中都会上浮 1px、贴边，统一用这个宏。 */
#define UI_TEXT_H   CN_GLYPH_H

/* RGB565 */
/* ★ v0.3.15 统一调色板（原来只在 ui.c 内部 #define，main.c 用不到，
 *   导致 main 里想给信息页配色只能写死 RGB565）。数值与 ui.c 内定义逐字相同。
 *   ★ v0.3.17 暖色化：UI_C_TL 青→琥珀金 0xFD84（全站主强调色），与 ui.c 同步。 */
#define UI_C_BG   0x1082
#define UI_C_PN   0x2945
#define UI_C_PU   0x9B5F
#define UI_C_TL   0xFD84
#define UI_C_GR   0x5DA6
#define UI_C_BL   0x2C9F
#define UI_C_YE   0xFE60
#define UI_C_RD   0xE1C8
#define UI_C_OR   0xFC00

#define UI_BLACK   0x0000
#define UI_WHITE   0xFFFF
#define UI_GREEN   0x07E0
#define UI_YELLOW  0xFFE0
#define UI_BLUE    0x033F
#define UI_RED     0xF800
#define UI_GRAY    0x8410
#define UI_DGRAY   0x2104
#define UI_CYAN    0x07FF
#define UI_MAGENTA 0xF81F

esp_err_t ui_init(void);

/** bit-bang 兜底探针：绕开 SPI 外设，只发 INVON/INVOFF 判定命令是否进得去。
 *  @note 必须在 spi_bus_initialize() 之前调用（要用裸 GPIO 控制三根脚）。 */
/** ★ v0.5.1：忠实复刻 v0.2.1d 成功路径的常驻显示任务（bit-bang + 最小序列） */
void ui_bb_display_task(void *arg);

/** 三色条：红|绿|蓝 各占 1/3 屏宽、全屏高，停留 hold_ms（0=不停留）。
 *  开机自检画面；三条分得开且颜色对 = SPI/DC/复位/色序全通。 */
void ui_color_bars(int hold_ms);

/** 全白屏（判反色 INVON 是否正确），停留 hold_ms。 */
void ui_white_screen(int hold_ms);

/** 开机自检（三色条 + 全白，各停留宏定义时长） */
void ui_selftest(void);

/** SPI 参数扫描：依次用 (mode0/3 × 10/20MHz) 各画一屏纯色并停留。
 *  屏不亮时用来区分「参数问题」还是「接线/面板问题」—— 看到哪种颜色就是哪组参数。 */
void ui_lcd_sweep(void);

/** 清屏（只清一次，之后用整行刷新） */
void ui_clear(uint16_t color);

/** 第 row 行（0~15，行高 20px）显示字符串 */
void ui_text_line(int row, const char *text, uint16_t fg, uint16_t bg);

/** 顶部状态条：电池 + 模式 + 在线模块数 */
void ui_status_bar(int vbat_pct, bool charging, car_mode_t mode, uint8_t gray_cnt, uint8_t motor_cnt);

/** 十口格子：颜色=类型，格内显示口号；没有模块为深灰 */
void ui_port_grid(const port_state_t *ports);

/* ★ v0.3.18 主页「开始/停止巡线」主按钮（春哥 2026-11-27：UI 全检）
 *   巡线是这个产品唯一的主动作，但 v0.3.6 把首页 Dock 改成
 *   编程/遥控/AI/设置 之后，「运行程序」那一页失去了所有入口
 *   ⇒ 想跑车只能进遥控页点前进，或者靠语音。现在做成卡片里的主按钮。 */
#define UI_HOME_RUN_X   28
#define UI_HOME_RUN_Y   160
#define UI_HOME_RUN_W   184
#define UI_HOME_RUN_H   46

void ui_home(int sel);                        /* 兼容旧调用（等价 mode=IDLE） */
void ui_home_show(int sel, car_mode_t mode);  /* 主页整屏：按钮文字/配色随模式 */
/** 只重画主按钮 + 在线数（行 8..11 ≈330ms）。模式变化时调，别整页重画。 */
void ui_home_run_btn(car_mode_t mode);

/** 子页：全部编号见 main.c 的 UI_PAGE_*。0 程序应用（已无一级入口） */
void ui_subpage(int page, int sel);

/* ★ v0.3.4 底部按键条：屏幕最下方三等分，三个格子正对左/中/右三个物理键，
 * 各写一个功能词（传 NULL 或 "" 则该格不画）。 */
void ui_key_hint(const char *l, const char *m, const char *r);
void ui_page_hint(const char *s);              /* 底部一行灰字提示（触摸页） */
void ui_voice_test_open(void);  /* v0.13.0 语音测试页：进入时整屏画一次 */
void ui_voice_test_tick(void);  /* 语音测试页 150ms 局部刷新（电平/高亮/统计） */

/** ★ v0.3.43 音频检测页：6 段声音逐段试听，点哪行播哪行、可反复听。
 *  sel = 当前选中段 0~5（-1 = 无）；进入时整屏画一次。 */
void ui_audiodiag_open(int sel);
/** 只重画「当前段」高亮那一行（点/切段时调，别整页重画） */
void ui_audiodiag_line(int sel);

/** ★ v0.27.0 固件升级页（系统设置→固件升级 进入）
 *  显示 WiFi 状态 / OTA 地址 / 操作提示；由 main 传状态字符串刷新。 */
void ui_ota_open(void);                       /* 进入时整屏画一次 */
void ui_ota_show(const char *wifi_stat, const char *ota_stat,
                 int percent, bool confirm);  /* 状态刷新（1s） */
void ui_prov_show(void);                      /* ★ v0.29.0 扫码配网二维码页（整屏画一次） */

/** ★ v0.3.14 只重画设置页「声音」行（含音量百分比），约 164ms。
 *  调音量时用它，别用 ui_subpage 整页重画（1.3s，连点会卡）。 */
void ui_settings_vol_line(int is_sel);

/** ★ v0.3.15 运行参数页：只重画第 i 行（0速度 1门限 2音量 3固件 4电池 5蓝牙） */
void ui_param_line(int i, int sel);

/** ★ v0.3.15 通用信息页（蓝牙/版本/自检读数）：lines 最多 6 行，NULL 跳过 */
void ui_info_open(const char *title, uint16_t color, const char *const *lines, int n);


/** 居中提示（标定引导 / 故障） */
void ui_message(const char *l1, const char *l2, uint16_t fg);

/** 屏诊断：整屏刷 6 色循环（LCD_DIAG_ON_BOOT=1 时由 main 调用，不返回） */
void ui_lcd_diag(void);

/** 裸 SPI 屏诊断：绕开 esp_lcd、手动控 DC、1MHz，扫 4 组合×4 色（不返回） */
void ui_lcd_raw_diag(void);

/** ★ v0.2.23j：硬件 SPI 彩条诊断——只用 ui_clear() 走 esp_lcd 官方驱动，
 *  不接管引脚/不释放总线/不发复位与初始化命令。白红绿蓝四色循环（不返回）。*/
void ui_lcd_hw_diag(void);

/** 屏诊断接管标志：true = LCD 引脚已被诊断代码接管，ui_task 必须停止刷屏 */
extern volatile bool g_lcd_diag_active;

/** ★ 生死判定：直接对面板发 DISPOFF(0x28)/DISPON(0x29)。
 *  关显示时液晶不加电、背光直接透过来 → 屏应变浅变白；
 *  开显示后液晶加电显示 GRAM 内容 → 回到深蓝。
 *  有变化=命令通路通；无变化=面板根本没收到命令。 */
void ui_disp(bool on);

/** 简单进度条（0~100） */
void ui_progress(int row, uint8_t percent, uint16_t fg, uint16_t bg);

/* ── ★ v0.22.0 公开绘制封装（板载编程页 ui_prog.c 用）── */
void ui_fb_begin(void);
void ui_fb_clear(uint16_t color);
void ui_fb_box(int x, int y, int w, int h, uint16_t color);
void ui_fb_frame(int x, int y, int w, int h, int th, uint16_t color);
/** ★ v0.3.7 圆角实心块（编程机器人风格：卡片/按钮统一用这个） */
void ui_fb_round(int x, int y, int w, int h, int r, uint16_t color);
void ui_fb_text(int x, int y, const char *s, uint16_t fg);

/** 文字实测宽（中文 18px/字，ASCII 9px/字）——v0.23.0 编程页布局用 */
int ui_text_w(const char *s);

/** 开机画面：蓝底 + Honzobot 白标（v0.23.0，背光点亮前调用） */
void ui_boot_logo_show(void);
void ui_fb_flush(int r0, int r1);

/** 黑屏取证：打印 ready/bb/spi/fb/err/背光 六项（v0.3.11） */
void ui_dbg_dump(const char *tag);

/** 黑屏取证：帧缓冲非背景像素统计 + 四点和采样（v0.3.11） */
void ui_dbg_fb_stat(const char *tag);

/** 面板唤醒：重发 SLPOUT + DISPON（v0.3.11） */
void ui_dbg_rewake(void);

#define UI_FB_W     240
#define UI_FB_H     320
#define UI_FB_ROWS  16          /* 20px/行 */

#endif /* UI_H_INCLUDED */
