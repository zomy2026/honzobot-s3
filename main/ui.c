/**
 * @file  ui.c
 * @brief ST7789 行块渲染（不占大块 framebuffer，不依赖 PSRAM）
 */
#include "ui.h"
#include "ui_font.h"
#include "ui_font_cn.h"
#include "ui_font_ascii.h"   /* ASCII 8×16（与中文等高，替代 3×5 放大） */
#include "ui_boot_logo.h"    /* v0.23.0 开机画面 Honzobot 白标 */
#include "ui_logo_small.h"   /* ★ v0.3.17 状态栏 102×18 客户 logo（离线覆盖率位图） */
#include "board_pins.h"
#include "bsp_io.h"
#include "bsp_power.h"       /* v0.2.23d：背光爬升时打 VBAT 心跳 */
#include "app_config.h"
#include "ble_link.h"        /* 状态栏蓝牙连接图标（MC902 主界面第一项） */
#include "port_manager.h"     /* ui_home 里取十口快照 */
#include "voice.h"            /* v0.13.0 语音测试页：voice_stats/voice_live_db */
#include "line_follow.h"      /* ★ v0.3.15 运行参数页：基速读写 */
#include "voice_kws.h"        /* 门限显示 voice_kws_get_thresh */
#include "bsp_audio.h"        /* v0.13.6 左右声道诊断 bsp_audio_mic_lr_stats */
#include "wifi_sta.h"         /* ★ v0.27.0 固件升级页：WiFi/OTA 状态显示 */
#include "prov_qr.h"          /* ★ v0.29.0 扫码配网二维码点阵 */
#include "wifi_ota.h"
#include "ota_config.h"

#include "driver/spi_master.h"
#include "esp_rom_sys.h"      /* IDF6：spi_device 接口已并入 spi_master.h */
#include "driver/gpio.h"
#include "esp_lcd_panel_io.h"
#include "esp_lcd_panel_vendor.h"
#include "esp_lcd_panel_ops.h"
#include "esp_lcd_panel_commands.h"
#include "soc/gpio_struct.h"   /* GPIO.func_out_sel_cfg：审计引脚被哪个外设接管 */
#include "hal/gpio_ll.h"       /* v0.6.5：寄存器级 set_level，bit-bang 提速用 */
#include "esp_timer.h"
#include "esp_heap_caps.h"      /* 帧缓冲放 PSRAM */         /* v0.6.5：保活刷屏耗时测量 */
#include "soc/gpio_reg.h"      /* GPIO_ENABLE_REG */
#include "soc/gpio_sig_map.h"  /* FSPICLK_OUT_IDX / FSPID_OUT_IDX */
#include "soc/io_mux_reg.h"    /* IO_MUX_GPIOx_REG：MCU_SEL 必须为 1 才走 GPIO 矩阵 */
#include "esp_rom_gpio.h"      /* esp_rom_gpio_pad_select_gpio：把 IO_MUX 钉到 GPIO 功能 */
#include "esp_system.h"       /* esp_restart：复位循环 */
#include "esp_sleep.h"        /* RTC_DATA_ATTR：轮次计数跨复位保留 */
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>         /* atoi：命令台参数 */
#include <fcntl.h>          /* fcntl：stdin 非阻塞 */
#include <unistd.h>         /* read：命令台 */

static const char *TAG = "ui";

#define UI_W        240
#define UI_H        320
#define UI_LINE_H   20
#define UI_ROWS     (UI_H / UI_LINE_H)             /* 16 */
#define UI_SCALE    3
#define UI_CHAR_W   ASCII_ADVANCE                  /* 9px：ASCII 8×16 字宽+1 */
#define UI_CHAR_H   UI_TEXT_H                      /* ★ v0.3.24 18px：与中文等高（原 ASCII 16px） */
#define UI_MAX_COLS (UI_W / UI_CHAR_W)             /* 20 */

#define BOX_W       64
#define BOX_H       24

/* ★ 2026-11-12 22:20 彻底改写：不再用 esp_lcd_panel_io_spi。
 *
 * 决定性证据：v0.3.4 在真板上连续发 3 轮 DISPOFF(0x28)/DISPON(0x29)，
 * 面板**一次都没有任何变化**（用户确认"连闪烁都没有"）。DISPOFF 是最
 * 低级的命令，它都没反应 ⇒ 命令字节根本没被面板当成命令接收。
 *
 * 唯一能解释"寄存器全对、SPI 确实发了 1.28s 数据、面板却零响应"的软件
 * 原因是 DC：IDF 6.0.1 的 lcd_spi_post_trans_color_cb() 每次事务结束都会
 * gpio_ll_output_disable(dc) 关掉 DC 的输出使能，下一次 pre_trans_cb 再打开。
 * 只要这一步没生效，DC 就停在高阻，面板把**每一个字节都当像素数据**吞掉：
 * 不初始化、不 DISPON、不 DISPOFF，画面永远不动，换屏换线全无区别。
 *
 * 所以这里改成量产固件最标准的写法：SPI 用 spi_master，DC 用普通 GPIO，
 * 由 lcd_wr() 自己切电平。DC 的输出使能只打开一次，此后没有任何代码能关它。 */
static spi_device_handle_t s_lcd_spi;
static bool                s_ready;
static SemaphoreHandle_t         s_trans_done;   /* 保留：老的完成信号量，原生路径不再用 */

/* ★ v0.3.12 SPI 总线互斥（黑屏真根因的修复）
 *   屏是唯一出口，但调用者不止一个任务：
 *     ① ui_task        —— 每秒刷状态栏、换页时整屏重绘
 *     ② 命令任务        —— cmd_apply() → ui_message()（停车/运行/急停提示）
 *   两边同时对同一个 spi_device 调 spi_device_polling_transmit，第二个会报
 *     "Cannot send polling transaction while the previous polling transaction
 *      is not terminated."
 *   而这个错误**不会自愈**：那一次 start 没有对应 end，此后所有 transmit 全部
 *   失败，像素一个字节都发不出去 —— 屏停在最后一帧或黑掉，程序却照常跑。
 *   用户看到的就是「开机显示 logo、显示主页，一点操作就黑」。
 *   注意必须用递归锁：draw_block 内部还要调 lcd_wr(cmd)+lcd_spi_send(像素)。 */
static SemaphoreHandle_t s_lcd_mtx;

static void lcd_bus_lock(void)
{
    if (s_lcd_mtx == NULL) {
        s_lcd_mtx = xSemaphoreCreateRecursiveMutex();
    }
    if (s_lcd_mtx != NULL) {
        xSemaphoreTakeRecursive(s_lcd_mtx, portMAX_DELAY);
    }
}

static void lcd_bus_unlock(void)
{
    if (s_lcd_mtx != NULL) {
        xSemaphoreGiveRecursive(s_lcd_mtx);
    }
}

/* 绘制失败计数：SPI 出错时不要无脑刷日志，按 LCD_DRAW_ERR_EVERY 汇总 */
static uint32_t s_draw_err;

static uint16_t s_line_buf[UI_W * UI_LINE_H];      /* 9600B */
static uint16_t s_box_buf[BOX_W * BOX_H];          /* 3072B */
/* 像素发送缓冲：RGB565 用 2 字节/像素，最大一块 240×20 像素。
 * ★ 必须 4 字节对齐：DMA 直接读这块内存。 */
static uint8_t  s_tx_buf[UI_W * UI_LINE_H * 3] __attribute__((aligned(4)));
static uint8_t  s_cmd_buf[16] __attribute__((aligned(4)));

/* ── 底层发送：DC 自己切，SPI 自己发 ──
 * is_data=0 → DC 拉低，面板按「命令」解析
 * is_data=1 → DC 拉高，面板按「参数/像素」解析
 * DC 的输出使能在 lcd_open() 里打开一次，此后没有任何代码关它。 */
static void lcd_spi_send(const uint8_t *buf, size_t len, bool is_data)
{
    if (s_lcd_spi == NULL || len == 0) {
        return;
    }
    gpio_set_level((gpio_num_t)PIN_LCD_DC, is_data ? 1 : 0);
    while (len > 0) {
        /* 单次事务限制在 4000 字节内（SPI_LL 的 4092 上限内留余量） */
        size_t n = (len > 4000u) ? 4000u : len;
        spi_transaction_t t = {
            .length    = n * 8,
            .tx_buffer = buf,
        };
        /* ★ v0.3.12 必须看返回值：原来这里丢弃返回值，
         *   "previous polling transaction is not terminated" 这类致命错误
         *   在日志里一条不记、s_draw_err 也不加，黑屏时完全无从下手。 */
        esp_err_t e = spi_device_polling_transmit(s_lcd_spi, &t);
        if (e != ESP_OK) {
            s_draw_err++;
            if ((s_draw_err & 0x1F) == 1) {
                ESP_LOGE(TAG, "SPI 发送失败 %s（累计 %u 次，屏可能停更）",
                         esp_err_to_name(e), (unsigned)s_draw_err);
            }
        }
        buf += n;
        len -= n;
    }
}

static void lcd_wr(uint8_t cmd, const uint8_t *param, size_t nparam)
{
    /* ★ v0.3.12 一条命令 + 参数必须原子：中间被别的任务插进来，
     *   面板会把参数当命令解析（花屏）或把命令当像素（错位）。 */
    lcd_bus_lock();
    s_cmd_buf[0] = cmd;
    lcd_spi_send(s_cmd_buf, 1, false);
    if (nparam > 0 && param != NULL) {
        lcd_spi_send(param, nparam, true);
    }
    lcd_bus_unlock();
}

static inline uint16_t sw(uint16_t c)
{
    return (uint16_t)((c >> 8) | (c << 8));        /* 面板是大端 RGB565 */
}

/* 2026-11-13 14:25 v0.7.1：显示通道可切换
   false = esp_lcd 硬件 SPI（快，但此前从未点亮过）
   true  = bit-bang（已验证能出三色条，走厂家 RGB666 3 字节/像素）
   整套 UI 渲染（状态栏/中文/十口宫格）都只经 draw_block 一个出口，
   所以切换通道不用改任何绘制代码。 */
static volatile bool s_bb_mode = false;
static void bb_send_block(int x0, int y0, int x1, int y1, const uint8_t *rgb, int npx);
static void hw_send_block(int x0, int y0, int x1, int y1, const uint8_t *rgb, int npx);

/**
 * @brief 统一绘制出口：只在这里碰 draw_bitmap，失败统一记账
 */
static void draw_block_raw(int x0, int y0, int x1, int y1, const void *buf)
{
    int w = x1 - x0;
    int h = y1 - y0;
    int n = w * h;
    if (n <= 0 || (size_t)n * 3 > sizeof(s_tx_buf)) {
        s_draw_err++;                        /* ★ v0.3.11 原来这里静默 return，计数从不增加 */
        return;
    }
    if (!s_ready) {
        s_draw_err++;
        return;
    }

    const uint16_t *src = (const uint16_t *)buf;

    /* ── 通道 A：bit-bang（厂家 RGB666，每像素 3 字节）── */
    if (s_bb_mode) {
        for (int i = 0; i < n; i++) {
            uint16_t c = sw(src[i]);
            uint8_t r5 = (uint8_t)((c >> 11) & 0x1F);
            uint8_t g6 = (uint8_t)((c >> 5) & 0x3F);
            uint8_t b5 = (uint8_t)(c & 0x1F);
            /* 5/6bit 左对齐到 8bit（ST7789 COLMOD=0x06 时 R/G/B 各取高 6 位） */
            s_tx_buf[i * 3 + 0] = (uint8_t)((r5 << 3) | (r5 >> 2));
            s_tx_buf[i * 3 + 1] = (uint8_t)((g6 << 2) | (g6 >> 4));
            s_tx_buf[i * 3 + 2] = (uint8_t)((b5 << 3) | (b5 >> 2));
        }
        /* ★v0.23.5 数据发送切硬件 SPI 40MHz（打包仍 3 字节/像素 RGB666），
         * 整屏 1450ms → 约 50ms；bit-bang 保留为句柄异常时的兜底 */
        if (s_lcd_spi != NULL) {
            hw_send_block(x0, y0, x1 - 1, y1 - 1, s_tx_buf, n);
        } else {
            bb_send_block(x0, y0, x1 - 1, y1 - 1, s_tx_buf, n);
        }
        return;
    }

    /* ── 通道 B：esp_lcd 硬件 SPI ── */
    if (s_lcd_spi == NULL) {
        s_draw_err++;
        return;
    }

    /* RGB565 直发（COLMOD=0x05，2 字节/像素，高字节在前） */
    for (int i = 0; i < n; i++) {
        uint16_t c = sw(src[i]);                 /* 还原为逻辑 RGB565 */
        s_tx_buf[i * 2 + 0] = (uint8_t)(c >> 8); /* 高字节先发 */
        s_tx_buf[i * 2 + 1] = (uint8_t)(c & 0xFF);
    }

    uint8_t caset[4] = { (uint8_t)(x0 >> 8), (uint8_t)x0,
                         (uint8_t)((x1 - 1) >> 8), (uint8_t)(x1 - 1) };
    uint8_t raset[4] = { (uint8_t)(y0 >> 8), (uint8_t)y0,
                         (uint8_t)((y1 - 1) >> 8), (uint8_t)(y1 - 1) };

    lcd_wr(0x2A, caset, 4);                 /* CASET 列地址 */
    lcd_wr(0x2B, raset, 4);                 /* RASET 行地址 */
    lcd_wr(0x2C, NULL, 0);                  /* RAMWR 开始写像素 */
    lcd_spi_send(s_tx_buf, (size_t)n * 2, true);

    /* polling 发送：返回时最后一个字节已移出，不需要再等信号量 */
}

/* ★ v0.3.12 统一出口加锁：CASET+RASET+RAMWR+像素 必须是一笔完整事务。
 *   只在 lcd_wr 里加锁不够——RAMWR 之后紧接着的像素数据是单独一次
 *   lcd_spi_send，中间被另一个任务插入就会写进别人的窗口（花屏）。
 *   递归锁，内部对 lcd_wr 的加锁可以重入，不会自锁。 */
static void draw_block(int x0, int y0, int x1, int y1, const void *buf)
{
    lcd_bus_lock();
    draw_block_raw(x0, y0, x1, y1, buf);
    lcd_bus_unlock();
}

static void fill(uint16_t *buf, int n, uint16_t color)
{
    uint16_t c = sw(color);
    for (int i = 0; i < n; i++) {
        buf[i] = c;
    }
}

static void rect(uint16_t *buf, int stride, int bw, int bh,
                 int x, int y, int w, int h, uint16_t color)
{
    uint16_t c = sw(color);
    for (int yy = y; yy < y + h; yy++) {
        if (yy < 0 || yy >= bh) continue;
        for (int xx = x; xx < x + w; xx++) {
            if (xx < 0 || xx >= bw) continue;
            buf[yy * stride + xx] = c;
        }
    }
}

static void glyph(uint16_t *buf, int stride, int bw, int bh,
                  int x, int y, char ch, uint16_t fg)
{
    const uint8_t *g = ui_font_glyph(ch);
    for (int col = 0; col < UI_FONT_W; col++) {
        uint8_t bits = g[col];
        for (int row = 0; row < UI_FONT_H; row++) {
            if (bits & (1u << row)) {
                rect(buf, stride, bw, bh, x + col * UI_SCALE, y + row * UI_SCALE,
                     UI_SCALE, UI_SCALE, fg);
            }
        }
    }
}

static void text(uint16_t *buf, int stride, int bw, int bh,
                 int x, int y, const char *s, uint16_t fg)
{
    /* ★ UTF-8 感知：先查中文字模表（★ v0.3.24 起 18×18 / 每行 3 字节），
     *   未命中按单字节走 ASCII 8×16。混排行（如「检查J5J6」）两种字模交替推进。
     *
     *   v0.3.24 字模加宽到 18px 后，一行不再是一个 uint16，必须按 CN_GLYPH_BPR
     *   拼成 uint32 再取最高 CN_GLYPH_W 位（0x800000 >> col）。别再改回 16 位，
     *   否则 col ≥ 16 的像素全丢，「口」字右竖、左右结构字的右半会被切掉。 */
    int px = x;
    for (const char *p = s; *p != '\0';) {
        const uint8_t *cn;
        const int used = ui_font_cn_lookup(p, &cn);
        if (used == 3) {
            if (px + CN_GLYPH_W > bw) {
                break;
            }
            for (int row = 0; row < CN_GLYPH_H; row++) {
                uint32_t bits = 0;
                for (int b = 0; b < CN_GLYPH_BPR; b++) {
                    bits = (bits << 8) | cn[row * CN_GLYPH_BPR + b];
                }
                bits <<= (32 - CN_GLYPH_BPR * 8);      /* 有效位对齐到最高位 */
                for (int col = 0; col < CN_GLYPH_W; col++) {
                    if (bits & (0x80000000u >> col)) {
                        rect(buf, stride, bw, bh, px + col, y + row, 1, 1, fg);
                    }
                }
            }
            px += CN_ADVANCE;
            p += 3;
        } else {
            if (px + ASCII_GLYPH_W > bw) {
                break;
            }
            const uint8_t *g = ui_font_ascii_lookup(*p);
            if (g != NULL) {
                /* ASCII 8×16（Consolas 点阵化）比中文矮 2px：底边对齐，
                 * 否则混排（「第1遍」）数字会浮在中文上沿、看着像上标。 */
                for (int row = 0; row < ASCII_GLYPH_H; row++) {
                    const uint8_t bits = g[row];
                    for (int col = 0; col < ASCII_GLYPH_W; col++) {
                        if (bits & (0x80u >> col)) {
                            rect(buf, stride, bw, bh, px + col,
                                 y + row + (CN_GLYPH_H - ASCII_GLYPH_H), 1, 1, fg);
                        }
                    }
                }
            }
            px += ASCII_ADVANCE;
            p++;
        }
    }
}

static void flush_line(int row)
{
    if (!s_ready) {
        return;
    }
    int y = row * UI_LINE_H;
    draw_block(0, y, UI_W, y + UI_LINE_H, s_line_buf);
}

/* ═══════════════════════════════════════════════════════════════════
 * v0.9.0 ★全屏帧缓冲（PSRAM 150 KB）
 *
 * 为什么必须加：逐行缓冲只能画「行边界对齐」的东西——一行 20px 高，
 * 卡片、色块、圆角框全都跨行，用逐行缓冲画出来必然是断的。之前
 * ui_home 用「清屏 16 行 + 逐行画」拼界面，全屏 1312ms，而 ui_task
 * 每 1 秒就整屏重画一次 ⇒ 永远画不完 ⇒ 屏幕一直在从上往下滚，
 * 这就是「界面乱了」的真正原因（不是屏、不是复位）。
 *
 * 现在：整屏先画进 PSRAM 帧缓冲（坐标完全自由），画完只 flush 一次；
 * 之后的数据更新只重画受影响的那几行。全屏只在上电/换页时做一次。
 * ═══════════════════════════════════════════════════════════════════ */
static uint16_t *s_fb;

static void rect_outline(uint16_t *buf, int stride, int bw, int bh,
                         int x, int y, int w, int h, int th, uint16_t color);

/* 配色：Scratch / 图形编程那套（上位机同源），亮底黑字，远看就分得清
 * ★ v0.3.17 暖色化（春哥 2026-11-27：「产品是年轻人和小孩子在用，颜色做好看一点、
 *   丰满一点，加些橙色黄色进去」「电池要白的，不要蓝的」）：
 *   - UI_C_TL 从青 #5CD2D2 换成琥珀金 #FFB020 —— 它原本是"主强调色"（机器人眼睛/
 *     笑嘴、各页标题、进度条、高亮值），一改全站从冷蓝调转成暖金调，不用逐处动。
 *   - 四个 dock 入口／卡片主题条去掉蓝色：黄(编程) · 橙(遥控) · 绿(AI) · 紫(设置)。
 *   - 电池改纯白（手机式）：只有 <20% 才红、充电才绿，其余一律白色。 */
#define UI_C_YE  0xFE60   /* 黄  #FFCC00 事件/程序 */
#define UI_C_OR  0xFC00   /* 橙  #FF8000 控制/电机 */
#define UI_C_BL  0x2C9F   /* 蓝  #2860FF 运动（v0.3.17 起基本不用，只留通信状态） */
#define UI_C_TL  0xFD84   /* 琥珀金 #FFB020 主强调（机器人脸/标题/高亮） */
#define UI_C_GR  0x5DA6   /* 绿  #5DC05C 运算/运行 */
#define UI_C_PU  0x9B5F   /* 紫  #9966FF 外观/设置 */
#define UI_C_RD  0xE1C8   /* 红  #E04040 故障 */
#define UI_C_BG  0x1082   /* 深底  #101820 */
#define UI_C_PN  0x2945   /* 面板  #263238 */

static void fb_init_once(void)
{
    if (s_fb != NULL) {
        return;
    }
    s_fb = (uint16_t *)heap_caps_malloc((size_t)UI_W * UI_H * sizeof(uint16_t),
                                        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (s_fb == NULL) {
        ESP_LOGE(TAG, "帧缓冲分配失败（PSRAM 不足 150KB）");
    }
}

static void fb_clear(uint16_t color)
{
    if (s_fb != NULL) {
        fill(s_fb, UI_W * UI_H, color);
    }
}

/** 把帧缓冲的 [r0, r1) 行刷到面板 */
static void fb_flush_rows(int r0, int r1)
{
    if (s_fb == NULL) {
        return;
    }
    if (r0 < 0) { r0 = 0; }
    if (r1 > UI_ROWS) { r1 = UI_ROWS; }
    for (int r = r0; r < r1; r++) {
        memcpy(s_line_buf, s_fb + (size_t)r * UI_W * UI_LINE_H,
               (size_t)UI_W * UI_LINE_H * sizeof(uint16_t));
        flush_line(r);
    }
}

/* ★ v0.3.17 双色文字：同一串字按 x 分割线换色（只支持 ASCII，电池百分比专用）
 *  电池里的百分比必然横跨"填充区 / 未填充区"，若整串统一一个颜色，
 *  跨界的那些笔画总有一半跟背景同色 ⇒ 变成缺口（55% 时「5」几乎消失）。
 *  这里逐像素判列：落在填充区内用 in_fill 色（深），区外用 out_fill 色（白），
 *  于是每个笔画在自己的底色上都是高对比 —— 和手机电池内百分比同一个观感。 */
static void fb_text_duo(int x, int y, const char *s, int split,
                        uint16_t in_fill, uint16_t out_fill)
{
    if (s_fb == NULL) {
        return;
    }
    int px = x;
    for (const char *p = s; *p != '\0'; p++) {
        const uint8_t *g = ui_font_ascii_lookup(*p);
        if (g != NULL) {
            for (int row = 0; row < ASCII_GLYPH_H; row++) {
                const uint8_t bits = g[row];
                for (int col = 0; col < ASCII_GLYPH_W; col++) {
                    if (bits & (0x80u >> col)) {
                        const int cx = px + col;
                        rect(s_fb, UI_W, UI_W, UI_H, cx,
                             y + row + (CN_GLYPH_H - ASCII_GLYPH_H), 1, 1,
                             (cx < split) ? in_fill : out_fill);
                    }
                }
            }
        }
        px += ASCII_ADVANCE;
    }
}

/* 帧缓冲上的文字（stride/bw/bh 固定为整屏，坐标任意） */
static void fb_text(int x, int y, const char *s, uint16_t fg)
{
    if (s_fb != NULL) {
        text(s_fb, UI_W, UI_W, UI_H, x, y, s, fg);
    }
}

/* ══════════════════════════════════════════════════════════════════
 * ★ v0.3.25 大字粗体（24px 雅黑 Bold）
 *
 *   春哥：「主页的 AI 两个字有点小，要把它改大一点；开始巡线那几个字
 *   改大一点，而且做成粗体的吧」。
 *
 *   为什么不把 18px 字模整数放大 2 倍：2 倍最近邻放大 = 每个笔画变 2×2
 *   方块、斜笔圆角全是台阶，就是春哥最烦的那种「毛刺」，而且一点新细节
 *   都没有。这里另存一套按 24px 重排版的字模（tools/gen_font_big.py 生成，
 *   中文 9 字 + 大写/数字 36 字，共 3.2KB Flash），笔画边缘是真实轮廓。
 *
 *   字模没收录的字不丢：退回 18px 常规字模底对齐画出来（宁可小也不缺字）。
 * ══════════════════════════════════════════════════════════════════ */

/** 把 MSB 在左的点阵逐像素画进帧缓冲（bpr = 每行字节数） */
static void blit_msb(int x, int y, const uint8_t *bits, int w, int h, int bpr,
                     uint16_t fg)
{
    for (int row = 0; row < h; row++) {
        uint32_t v = 0;
        for (int b = 0; b < bpr; b++) {
            v = (v << 8) | bits[row * bpr + b];
        }
        v <<= (32 - bpr * 8);                       /* 有效位对齐到最高位 */
        for (int col = 0; col < w; col++) {
            if (v & (0x80000000u >> col)) {
                rect(s_fb, UI_W, UI_W, UI_H, x + col, y + row, 1, 1, fg);
            }
        }
    }
}

/** 大字串宽度（中文 BIG_ADVANCE/字，英文按实际笔宽 +2，空格 8px） */
static int big_text_w(const char *s)
{
    int w = 0;
    for (const char *p = s; *p != '\0';) {
        const uint8_t *g;
        if (ui_font_big_lookup(p, &g) == 3) {
            w += BIG_ADVANCE;
            p += 3;
        } else if (*p == ' ') {
            w += 8;
            p++;
        } else {
            const int adv = ui_font_big_ascii_lookup((unsigned char)*p, &g);
            w += (adv > 0) ? adv : ASCII_ADVANCE;
            p++;
        }
    }
    return w;
}

/** 帧缓冲上的大字（y 为大字格顶部；中文格高 BIG_GLYPH_H=24） */
static void fb_text_big(int x, int y, const char *s, uint16_t fg)
{
    if (s_fb == NULL) {
        return;
    }
    int px = x;
    int adv = 0;
    for (const char *p = s; *p != '\0';) {
        const uint8_t *g;
        if (ui_font_big_lookup(p, &g) == 3) {
            blit_msb(px, y, g, BIG_GLYPH_W, BIG_GLYPH_H, BIG_GLYPH_BPR, fg);
            px += BIG_ADVANCE;
            p += 3;
        } else if (*p == ' ') {
            px += 8;
            p++;
        } else if ((adv = ui_font_big_ascii_lookup((unsigned char)*p, &g)) > 0) {
            blit_msb(px, y, g, BIG_ASCII_W, BIG_ASCII_H, BIG_ASCII_BPR, fg);
            px += adv;
            p++;
        } else {
            /* 未收录：退回 18px 常规字模（底对齐），保证不出现空白 */
            const uint8_t *cs = NULL;
            if (ui_font_cn_lookup(p, &cs) == 3) {
                blit_msb(px, y + (BIG_GLYPH_H - CN_GLYPH_H), cs,
                         CN_GLYPH_W, CN_GLYPH_H, CN_GLYPH_BPR, fg);
                px += CN_ADVANCE;
                p += 3;
            } else {
                const uint8_t *ga = ui_font_ascii_lookup(*p);
                if (ga != NULL) {
                    blit_msb(px, y + (BIG_GLYPH_H - ASCII_GLYPH_H), ga,
                             ASCII_GLYPH_W, ASCII_GLYPH_H, 1, fg);
                }
                px += ASCII_ADVANCE;
                p++;
            }
        }
    }
}

static void fb_box(int x, int y, int w, int h, uint16_t color)
{
    if (s_fb != NULL) {
        rect(s_fb, UI_W, UI_W, UI_H, x, y, w, h, color);
    }
}

static void fb_frame(int x, int y, int w, int h, int th, uint16_t color)
{
    if (s_fb != NULL) {
        rect_outline(s_fb, UI_W, UI_W, UI_H, x, y, w, h, th, color);
    }
}

/* ★ v0.3.17 状态栏客户 logo：**离线算好覆盖率，运行时只做底色混合**
 *
 *  春哥两次反馈：「这么模糊像什么呀」「它有很多毛刺」。
 *  前一版是运行时做覆盖率采样 —— 每个目标像素去源图 216×35 里统计白像素占比，
 *  再二值化。问题是：
 *    ① 二进制二值化（阈值 96/255）把抗锯齿的灰全丢了，1px 宽的斜笔画必成台阶；
 *    ② 216→102 是 2.12 倍的缩小，运行时那点采样等于最近邻，边缘只能靠运气；
 *    ③ 每帧都要算 102×16×(2×2) 次比较，纯浪费 CPU。
 *  现在改成：离线用 PIL 把 216×35 原图 **LANCZOS 缩到 102×18**（垂直方向用满
 *  18px 而不是 16px，多 12.5% 行数），再做 UnsharpMask 锐化 + gamma 提亮 +
 *  3×3 中值去孤立噪点，把 8bit 覆盖率固化成 ui_logo_small[][]（1.8KB Flash）。
 *  运行时只是查表 + 线性混合，边缘天然是平滑灰阶，没有任何实时采样毛刺。
 *  生成脚本：tools/gen_logo_small.py（改图/改尺寸重跑即可）。
 */
static void fb_logo_blit(int x, int y)
{
    if (s_fb == NULL || x < 0 || y < 0 ||
        x + LOGO_SM_W > UI_W || y + LOGO_SM_H > UI_H) {
        return;
    }
    const int br = (UI_C_BG >> 11) & 0x1F;
    const int bg = (UI_C_BG >> 5) & 0x3F;
    const int bb = UI_C_BG & 0x1F;

    for (int r = 0; r < LOGO_SM_H; r++) {
        const uint8_t *src = ui_logo_small[r];
        uint16_t *dst = &s_fb[(y + r) * UI_W + x];
        for (int c = 0; c < LOGO_SM_W; c++) {
            const int cov = src[c];
            if (cov == 0) {
                continue;                    /* 透明：保留状态栏底色 */
            }
            const int r5 = br + (31 - br) * cov / 255;
            const int g6 = bg + (63 - bg) * cov / 255;
            const int b5 = bb + (31 - bb) * cov / 255;
            dst[c] = (uint16_t)((r5 << 11) | (g6 << 5) | b5);
        }
    }
}

/** 文字宽度（中文 18px/字，ASCII 9px/字），用于居中 */
static int text_w(const char *s)
{
    int w = 0;
    for (const char *p = s; *p != '\0';) {
        const uint8_t *cn;
        if (ui_font_cn_lookup(p, &cn) == 3) { w += CN_ADVANCE; p += 3; }
        else { w += ASCII_ADVANCE; p++; }
    }
    return w;
}


/* ───────── 屏初始化（可重复开关，供参数扫描用） ───────── */

/* 老的 esp_lcd 事务完成回调：原生 SPI 路径不再使用，留着避免其它编译单元引用 */
static bool __attribute__((unused)) on_color_trans_done(esp_lcd_panel_io_handle_t io,
                                esp_lcd_panel_io_event_data_t *edata, void *ctx)
{
    (void)io; (void)edata; (void)ctx;
    BaseType_t woken = pdFALSE;
    if (s_trans_done != NULL) {
        xSemaphoreGiveFromISR(s_trans_done, &woken);
    }
    return woken == pdTRUE;
}

/* ═══════════════════════════════════════════════════════════════════
 * 屏初始化 —— 严格按厂家 ZHJ280V-18C-A12（ST7789P3）规格实现
 *
 * 依据：
 *   ① 供应商《ZHJ280-A12初始化代码》：18 条命令、顺序、参数、延时逐条对齐
 *   ② ST7789P3 SPEC V1.0：SWRESET 后 ≥5ms（睡眠态复位需 120ms 才可 SLPOUT）；
 *      SLPOUT 后 ≥120ms 才可发后续命令
 *   ③ 本板硬件：CSX 常接地（J15A.5）、LRST 纯 RC（R38 10k + C76 1µF）
 *      无 MCU 复位脚 ⇒ 厂家 HW_Reset() 用 SWRESET(0x01) 等效替代
 *
 * 厂家代码原文顺序：HW_Reset → Delay120 → 0x11 → Delay120 → 0x36/0x3A
 *   → 0xB2/0xB7/0xBB/0xC0/0xC2/0xC3/0xC4/0xC6/0xD0/0xD6/0xE0/0xE1
 *   → 0x21(INVON) → 0x29(DISPON) → 0x2C(RAMWR)
 * ═══════════════════════════════════════════════════════════════════ */
static const struct {
    uint8_t cmd;
    uint8_t len;
    uint8_t val[14];
} kVendorSeq[] = {
    { 0x36,  1, { 0xC0 } },                                     /* MADCTL 旋转180°（2026-11-22）*/
    { 0x3A,  1, { 0x05 } },                                     /* COLMOD RGB565 16bit（按模块规格书）*/
    { 0xB2,  5, { 0x0C, 0x0C, 0x00, 0x33, 0x33 } },             /* PORCTRL    */
    { 0xB7,  1, { 0x46 } },                                     /* GCTRL  VGH=13.65V VGL=-11.38V */
    { 0xBB,  1, { 0x1B } },                                     /* VCOMS      */
    { 0xC0,  1, { 0x2C } },                                     /* LCMCTRL    */
    { 0xC2,  1, { 0x01 } },                                     /* VDVVRHEN   */
    { 0xC3,  1, { 0x0F } },                                     /* VRHS       */
    { 0xC4,  1, { 0x20 } },                                     /* VDVS       */
    { 0xC6,  1, { 0x0F } },                                     /* FRCTRL2    */
    { 0xD0,  2, { 0xA4, 0xA1 } },                               /* PWCTRL1    */
    { 0xD6,  1, { 0xA1 } },                                     /* ST7789P3 专用 */
    { 0xE0, 14, { 0xF0, 0x00, 0x06, 0x04, 0x05, 0x05, 0x31, 0x44,
                  0x48, 0x36, 0x12, 0x12, 0x2B, 0x34 } },       /* PVGAMCTRL  */
    { 0xE1, 14, { 0xF0, 0x0B, 0x0F, 0x0F, 0x0D, 0x26, 0x31, 0x43,
                  0x47, 0x38, 0x14, 0x14, 0x2C, 0x32 } },       /* NVGAMCTRL  */
};

void ui_disp(bool on)
{
    if (s_lcd_spi == NULL) {
        return;
    }
    /* 0x28 DISPOFF：液晶不加电 → 背光直接透过来，屏应明显变浅变白
     * 0x29 DISPON ：液晶加电显示 GRAM 内容 → 回深蓝
     * 这是唯一不依赖 GRAM 内容的面板生死判定 */
    lcd_wr(on ? 0x29 : 0x28, NULL, 0);
    ESP_LOGW(TAG, "@@DISP %s 已发送（原生SPI+手动DC，DC=%d）",
             on ? "开显示" : "关显示", gpio_get_level((gpio_num_t)PIN_LCD_DC));
}


/* ═══════════════════════════════════════════════════════════════════
 * 引脚路由审计（硬证据，只读寄存器、不改任何状态）
 *
 * 目的：排除「引脚没被 SPI 外设接管」这一整类看不见的软件错误。
 * ESP32-S3 每根脚都有 GPIO.func_out_sel_cfg[pin]：
 *     func_sel = 谁在驱动这根脚
 *       101 = FSPICLK_OUT_IDX  → SPI2 时钟已接管
 *       103 = FSPID_OUT_IDX    → SPI2 MOSI 已接管
 *       256 (SIG_GPIO_OUT_IDX) = 普通 GPIO 输出，SPI **没**接管
 *     oen_sel = 1 表示输出使能由 GPIO_ENABLE 寄存器控制
 * 判定：SCLK 读到 101、MOSI 读到 103、DC 读到 256 才算正常。
 * 若 SCLK/MOSI 读到 256，说明 SPI 没接管该脚（被别的驱动抢配置/引脚冲突），
 * 此时上层怎么发数据都是空转 —— 面板必然全黑，且这种现象**万用表量电压
 * 和示波器看"有没有波形"都查不出来**（脚上确实有电平在动，只是不是 SPI）。
 * ═══════════════════════════════════════════════════════════════════ */
static unsigned ui_oe_bit(int p)
{
    if (p < 32) {
        return (GPIO.enable >> p) & 1u;
    }
    return (GPIO.enable1.data >> (p - 32)) & 1u;
}

/* 读 IO_MUX 的 MCU_SEL：只有 =1 时引脚才由 GPIO 矩阵驱动。
 *   ★ 2026-11-12 加这一段的原因：GPIO.func_out_sel_cfg 只说明"矩阵选了谁"，
 *     不说明"IO_MUX 是否把矩阵接到脚上"。这两个条件必须同时成立脚上才有信号，
 *     只查前者会漏掉一类完全看不见的失效（寄存器全对、脚上一动不动）。 */
static uint32_t ui_iomux_reg(int p)
{
    switch (p) {
    case 37: return REG_READ(IO_MUX_GPIO37_REG);
    case 41: return REG_READ(IO_MUX_GPIO41_REG);
    case 42: return REG_READ(IO_MUX_GPIO42_REG);
    default: return 0;
    }
}

static void ui_pin_audit(const char *when)
{
    const int      pins[3]   = { PIN_LCD_SCLK, PIN_LCD_MOSI, PIN_LCD_DC };
    const char    *nm[3]     = { "SCLK", "MOSI", "DC" };
    /* DC 由 esp_lcd 用普通 GPIO 拉，S3 的"常量输出"索引是 256（不是 ESP32 的 128）*/
    const unsigned expect[3] = { FSPICLK_OUT_IDX, FSPID_OUT_IDX, SIG_GPIO_OUT_IDX };

    for (int i = 0; i < 3; i++) {
        int p = pins[i];
        unsigned sel = GPIO.func_out_sel_cfg[p].func_sel;
        unsigned oen = GPIO.func_out_sel_cfg[p].oen_sel;
        unsigned oe  = ui_oe_bit(p);
        uint32_t mux = ui_iomux_reg(p);
        unsigned mcu_sel = (mux >> 12) & 0x7;      /* IO_MUX.MCU_SEL，1 = GPIO 矩阵 */
        int lvl = gpio_get_level((gpio_num_t)p);
        /* ★ DC 的 OE 在"事务间隙"必然是 0 —— 这是 IDF 6.0 的正常行为，不是故障：
         *   esp_lcd_panel_io_spi.c 的 lcd_spi_post_trans_color_cb() 每次事务结束都会
         *   `gpio_ll_output_disable(dc)`（省电），下一次 lcd_spi_pre_trans_cb() 再
         *   `gpio_ll_output_enable(dc)`。所以 DC 只看 func_sel / MCU_SEL 两项，
         *   OE 不参与判定，否则会反复误判成"DC 没被驱动"而白追一轮。 */
        bool ok = (sel == expect[i]) && (mcu_sel == 1);
        if (p != PIN_LCD_DC) {
            ok = ok && (oe == 1);
        }
        ESP_LOGW(TAG, "@@PIN[%s] %-4s GPIO%-2d func_sel=%u(应 %u) oen_sel=%u OE=%u%s "
                      "MCU_SEL=%u(应 1) 电平=%d %s",
                 when, nm[i], p, sel, expect[i], oen, oe,
                 (p == PIN_LCD_DC) ? "(事务间隙=0属正常)" : "",
                 mcu_sel, lvl, ok ? "OK" : "★不符");
    }
    /* 原始寄存器直读：绕开任何结构体/位运算歧义，用来判定"OE 到底设没设上" */
    ESP_LOGW(TAG, "@@PIN[%s] ENABLE=0x%08X ENABLE1=0x%08X (bit37 应在 ENABLE1 的 bit5)",
             when, (unsigned)REG_READ(GPIO_ENABLE_REG),
             (unsigned)REG_READ(GPIO_ENABLE1_REG));
}

static esp_err_t lcd_open(int spi_mode, int pclk_hz)
{
    if (s_trans_done == NULL) {
        s_trans_done = xSemaphoreCreateBinary();
    }

    /* ① DC 引脚：一次性配成推挽输出。
     *    这里是全工程唯一配置 DC 的地方，之后没有任何代码会关它的输出使能。
     *    （原来用 esp_lcd 时，它每个事务结束都会 gpio_ll_output_disable(dc)，
     *      只要下一次 pre_trans 没把 OE 打开，DC 就停在高阻，面板全盘当数据吞。） */
    gpio_config_t dccfg = {
        .pin_bit_mask = 1ULL << PIN_LCD_DC,
        .mode         = GPIO_MODE_OUTPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&dccfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "DC(GPIO%d) 配置失败: %s", PIN_LCD_DC, esp_err_to_name(err));
        return err;
    }
    gpio_set_level((gpio_num_t)PIN_LCD_DC, 0);           /* DC=0：下一条是命令 */

    /* ② 挂 SPI 设备：D56 起 LCS=GPIO33 是真片选，由 SPI 外设自动驱动
     *    （旧板 CS 硬件接地，spics_io_num=-1；历史实现见 git/旧版存档） */
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = pclk_hz,
        .mode           = spi_mode,
        .spics_io_num   = PIN_LCD_CS,
        .queue_size     = 4,
    };
    err = spi_bus_add_device(SPI2_HOST, &devcfg, &s_lcd_spi);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "SPI 设备挂载失败(mode%d/%dHz): %s",
                 spi_mode, pclk_hz, esp_err_to_name(err));
        s_lcd_spi = NULL;
        return err;
    }

    /* ③ 复位（D56：RST=GPIO44 真硬件复位已由 drv_touch 共用序列完成，
     *    此处 SWRESET 只对面板内寄存器兜底清零） */
    lcd_wr(LCD_CMD_SWRESET, NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(120));                       /* 厂家 Delay(120) */

    /* ④ 退出睡眠 */
    lcd_wr(LCD_CMD_SLPOUT, NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(120));                       /* 厂家 Delay(120) */

    /* ⑤ 厂家参数 14 组，顺序、数值与厂家初始化代码逐字节一致 */
    for (size_t i = 0; i < sizeof(kVendorSeq) / sizeof(kVendorSeq[0]); i++) {
        lcd_wr(kVendorSeq[i].cmd, kVendorSeq[i].val, kVendorSeq[i].len);
    }

    /* ⑥ 厂家序列末尾：INVON(0x21) → DISPON(0x29) */
    lcd_wr(0x21, NULL, 0);
    lcd_wr(0x29, NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(120));

    s_ready = true;
    /* 打印 DC 收尾状态：发送结束后必须仍是「输出、可拉高」，用来确认 OE 没被关 */
    ESP_LOGI(TAG, "屏初始化完成：厂家18条序列（COLMOD=0x05 RGB565）"
                  " VCOMS=0x1B GCTRL=0x46 D6=0xA1 | DC GPIO%d OE=%u",
             PIN_LCD_DC, ui_oe_bit(PIN_LCD_DC));
    return ESP_OK;
}

static void lcd_close(void)
{
    s_ready = false;
    if (s_lcd_spi != NULL) {
        spi_bus_remove_device(s_lcd_spi);
        s_lcd_spi = NULL;
    }
}

/* ═══════════════════════════════════════════════════════════════════
 * 忠实复刻 v0.2.1d（2026-11-12 08:36 唯一一次点亮屏的路径）
 *
 * 铁证链：
 *   ① 08:36 白屏成功 = bit-bang + 最小序列（SWRESET/SLPOUT/COLMOD/MADCTL/
 *      INV/NORON/DISPON）+ 白填充。当时**没有**厂家 18 条参数。
 *   ② 之后换成 esp_lcd + 厂家 18 条（VCOMS/GCTRL/VRHS/0xD6/Gamma...）→ 全黑。
 *   ③ 换屏换线真断电冷启动反复验证，均黑。
 *   ⇒ 嫌疑收敛到「厂家参数里某条不适合本面板」，故本路径一条厂家参数都不发。
 *
 * 08:36 成功组合未留下日志记录，故两种 SPI 极性各扫一段，白填充做判据
 * （白填充是有效判据：像素真进了 GRAM 才会显白，比 INVON 可靠）。
 * ═══════════════════════════════════════════════════════════════════ */

static int bb_sck, bb_sda, bb_dc;      /* 当前组合的三根脚 */
static int bb_mode_cur;                /* 0: SCL空闲低  1: SCL空闲高 */

/* ═══════════════════════════════════════════════════════════════════
 * bit-bang 4 线 SPI —— 2026-11-13 14:25 按厂家文件重写
 *
 * 规格依据（两份厂家文件）：
 *   · ZHJ280V 规格书 p3：接口类型 = 4 线 SPI 串口
 *   · ZHJ280V 规格书 p6 备注2：「显示数据传输顺序高位在前」⇒ MSB first
 *   · ST7789 标准 4 线 SPI：SCK 空闲高、上升沿采样、下降沿换数据（mode3）
 * 实测标定：SCK 高/低电平不足 66ns（ST7789 写周期下限）时面板采不到，
 *   整屏变成雪花 ⇒ 每个边沿插 24 nop（@240MHz ≈ 100ns，余量 1.5 倍）。
 *
 * 三个脚 41/42/37 全部 ≥32，走 out1 的 W1TS/W1TC 单条寄存器写，
 * 避开 gpio_ll 的 pin-mask 计算和函数调用，比 0.6.x 快约 3 倍。
 * ═══════════════════════════════════════════════════════════════════ */
#define BB_BIT(p)   (1u << ((p) - 32))
#define BB_SCK      BB_BIT(PIN_LCD_SCLK)     /* GPIO41 → out1 bit9  */
#define BB_SDA      BB_BIT(PIN_LCD_MOSI)     /* GPIO42 → out1 bit10 */
#define BB_DC       BB_BIT(PIN_LCD_DC)       /* GPIO37 → out1 bit5  */
#define BB_CS       BB_BIT(PIN_LCD_CS)       /* GPIO33 → out1 bit1（D56 新增） */

static inline __attribute__((always_inline)) void bb_hold(void)
{
    __asm__ __volatile__("nop;nop;nop;nop;nop;nop;nop;nop;"
                         "nop;nop;nop;nop;nop;nop;nop;nop;"
                         "nop;nop;nop;nop;nop;nop;nop;nop;");
}

/* ── 片选（D56 新增：LCS=GPIO33 由软件控制；旧板 CS 硬件接地无需此步） ──
 * CS 低电平有效。每个独立命令包一次 CS（下拉→发→上拉）；
 * 连续事务（CASET/RASET/RAMWR+像素流）由 bb_send_block 整体包，中间不松。 */
static inline __attribute__((always_inline)) void bb_cs_lo(void)
{
    GPIO.out1_w1tc.val = BB_CS;
}
static inline __attribute__((always_inline)) void bb_cs_hi(void)
{
    GPIO.out1_w1ts.val = BB_CS;
}

static inline __attribute__((always_inline)) void bb_bit(int b)
{
    if (b) { GPIO.out1_w1ts.val = BB_SDA; } else { GPIO.out1_w1tc.val = BB_SDA; }
    bb_hold();                                  /* SDA 建立 */
    GPIO.out1_w1tc.val = BB_SCK;                /* 下降沿：换数据 */
    bb_hold();
    GPIO.out1_w1ts.val = BB_SCK;                /* 上升沿：面板采样 */
    bb_hold();
}

static inline __attribute__((always_inline)) void bb_byte(uint8_t v)
{
    for (int i = 7; i >= 0; i--) {              /* MSB first（规格书 p6 备注2） */
        bb_bit((v >> i) & 1);
    }
}

/* 命令体（不带 CS 包裹）：DC=0 发命令字节，DC=1 发参数 */
static inline __attribute__((always_inline)) void bb_payload(uint8_t cmd, const uint8_t *d, int n)
{
    gpio_set_level(bb_dc, 0);          /* DC=0 指令 */
    bb_byte(cmd);
    if (n > 0) {
        gpio_set_level(bb_dc, 1);      /* DC=1 参数 */
        for (int i = 0; i < n; i++) {
            bb_byte(d[i]);
        }
    }
}

/* 独立命令：完整 CS 包裹 */
static void bb_cmd(uint8_t cmd, const uint8_t *d, int n)
{
    bb_cs_lo();
    bb_payload(cmd, d, n);
    bb_cs_hi();
}

/* ═══════════════════════════════════════════════════════════════════
 * 2026-11-13 14:12 v0.7.0 —— 按厂家《ZHJ280-A12初始化代码》逐条落实
 *
 * 拿到厂家原始初始化代码后，根因一眼看死：
 *   厂家：Write(0x3A, 0x06)   ⇒ COLMOD = RGB666，**每像素 3 字节**
 *   我们：0x3A 0x05 (RGB565)  ⇒ 每像素只送 2 字节
 * ST7789 复位默认 COLMOD = 0x06（18bit）。一旦 0x05 没写进去，
 * 2 字节/像素会让整条数据流欠 1/3 ⇒ GRAM 全错位：
 *   第一帧 ⇒ 乱码（就是春哥看到的"上电雪花划过一帧"）
 *   之后   ⇒ 行指针跑飞，写到显示窗口外 ⇒ 全黑只剩背光
 * 而"白能出来"是假象：纯白 0xFFFFFF 每个字节都是 0xFF，
 * 按 2 字节错位切分后每一位仍是 1 ⇒ 怎么切都显白。
 * ⇒ 这半个月所有"相位 / 速度 / 要不要重 init"的实验，全被这 1/3 的
 *   数据量差掩盖成了伪信号。
 *
 * 本版一字不改照厂家：完整 18 条序列 + 0x3A 0x06 + 每像素 3 字节。
 * ═══════════════════════════════════════════════════════════════════ */
static const uint8_t k_gamma_p[14] = {
    0xF0, 0x00, 0x06, 0x04, 0x05, 0x05, 0x31, 0x44,
    0x48, 0x36, 0x12, 0x12, 0x2B, 0x34,
};
static const uint8_t k_gamma_n[14] = {
    0xF0, 0x0B, 0x0F, 0x0F, 0x0D, 0x26, 0x31, 0x43,
    0x47, 0x38, 0x14, 0x14, 0x2C, 0x32,
};

/* 厂家 ZHJ280-A12 初始化序列（顺序与参数与 txt 逐条一致）
 * 复位（D56 更新）：RST=GPIO44 由 drv_touch 的共用复位序列驱动（屏+触摸同一线，
 * GT911 的 T5 时序为主约束），本函数里保留 SWRESET 兜底——面板内寄存器再清一遍。 */
static void bb_init(bool inv)
{
    gpio_set_level(bb_sck, bb_mode_cur ? 1 : 0);       /* mode1：SCK 空闲高 */

    /* ★ 2026-11-13 15:20 复位加强（春哥问"烧录完就黑屏，是不是没复位"）
     * 旧板硬件事实：LRST 只有 R38 10k + C76 1µF 的 RC，没接 MCU —— 只有 3V3 掉电
     *   才会真正复位；USB 复位/烧录/软重启时 3V3 不掉，面板保持上一次的状态。
     * ★ D56 已修复：RST=GPIO44 进 MCU（屏+触摸共用），drv_touch_start() 的
     *   复位序列会先做一次真硬件复位；本函数里的 SWRESET 双发保留为兜底
     *   （面板内寄存器等效清零，与硬件复位叠加无害）。 */
    bb_cmd(0x28, NULL, 0);                            /* DISPOFF */
    vTaskDelay(pdMS_TO_TICKS(20));
    bb_cmd(0x01, NULL, 0);                            /* SWRESET #1 */
    vTaskDelay(pdMS_TO_TICKS(150));
    bb_cmd(0x01, NULL, 0);                            /* SWRESET #2 */
    vTaskDelay(pdMS_TO_TICKS(150));
    bb_cmd(0x11, NULL, 0);                            /* SLPOUT */
    vTaskDelay(pdMS_TO_TICKS(150));
    /* MADCTL = 0xC0（MY|MX）：春哥 2026-11-22 令整机显示旋转 180°
     * （屏装向与原设计相反）。只改扫描方向，COLMOD/时序不动。 */
    bb_cmd(0x36, (const uint8_t[]){0xC0}, 1);         /* MADCTL 旋转180° */
    bb_cmd(0x3A, (const uint8_t[]){0x06}, 1);         /* ★COLMOD = RGB666 */
    bb_cmd(0xB2, (const uint8_t[]){0x0C,0x0C,0x00,0x33,0x33}, 5);  /* PORCTRL */
    bb_cmd(0xB7, (const uint8_t[]){0x46}, 1);         /* GCTRL  VGH=13.65 VGL=-11.38 */
    bb_cmd(0xBB, (const uint8_t[]){0x1B}, 1);         /* VCOMS */
    bb_cmd(0xC0, (const uint8_t[]){0x2C}, 1);         /* LCMCTRL */
    bb_cmd(0xC2, (const uint8_t[]){0x01}, 1);         /* VDVVRHEN */
    bb_cmd(0xC3, (const uint8_t[]){0x0F}, 1);         /* VRHS */
    bb_cmd(0xC4, (const uint8_t[]){0x20}, 1);         /* VDVS */
    bb_cmd(0xC6, (const uint8_t[]){0x0F}, 1);         /* FRCTRL2 */
    bb_cmd(0xD0, (const uint8_t[]){0xA4,0xA1}, 2);    /* PWCTRL1 */
    bb_cmd(0xD6, (const uint8_t[]){0xA1}, 1);         /* 源极驱动电压 */
    bb_cmd(0xE0, k_gamma_p, 14);                      /* 正极性 gamma */
    bb_cmd(0xE1, k_gamma_n, 14);                      /* 负极性 gamma */
    bb_cmd(inv ? 0x20 : 0x21, NULL, 0);               /* 厂家原样 0x21 INVON */
    bb_cmd(0x28, NULL, 0);                            /* DISPOFF：强制显示开关走一遍 */
    vTaskDelay(pdMS_TO_TICKS(20));
    bb_cmd(0x29, NULL, 0);                            /* DISPON */
    vTaskDelay(pdMS_TO_TICKS(120));
}

/* 通用块发送（bit-bang）：CASET/RASET/RAMWR + npx 个 RGB666 像素。
 * 这是 UI 渲染层（draw_block）在 s_bb_mode 下唯一的数据出口。
 * D56：CASET/RASET/RAMWR/像素是一个连续事务，CS 全程保持低，结束后才拉高。 */
/* ★v0.23.5 硬件 SPI 发送块（与 bb_send_block 同窗口协议，40MHz 分块 polling）
 * 前提：display task 已把四脚交回 SPI（bb_init 之后执行） */
static void hw_send_block(int x0, int y0, int x1, int y1, const uint8_t *rgb, int npx)
{
    uint8_t ca[4] = { (uint8_t)(x0 >> 8), (uint8_t)x0,
                      (uint8_t)(x1 >> 8), (uint8_t)x1 };
    uint8_t ra[4] = { (uint8_t)(y0 >> 8), (uint8_t)y0,
                      (uint8_t)(y1 >> 8), (uint8_t)y1 };
    lcd_wr(0x2A, ca, 4);                 /* CASET */
    lcd_wr(0x2B, ra, 4);                 /* RASET */
    lcd_wr(0x2C, NULL, 0);               /* RAMWR */
    lcd_spi_send(rgb, (size_t)npx * 3, true);
}

static void bb_send_block(int x0, int y0, int x1, int y1, const uint8_t *rgb, int npx)
{
    uint8_t ca[4] = { (uint8_t)(x0 >> 8), (uint8_t)x0,
                      (uint8_t)(x1 >> 8), (uint8_t)x1 };
    uint8_t ra[4] = { (uint8_t)(y0 >> 8), (uint8_t)y0,
                      (uint8_t)(y1 >> 8), (uint8_t)y1 };
    bb_cs_lo();                          /* D56：整个写块事务 CS 保持有效 */
    bb_payload(0x2A, ca, 4);             /* CASET */
    bb_payload(0x2B, ra, 4);             /* RASET */
    bb_payload(0x2C, NULL, 0);           /* RAMWR */
    gpio_set_level(bb_dc, 1);            /* 像素 = 数据 */
    for (int i = 0; i < npx; i++) {
        bb_byte(rgb[i * 3 + 0]);
        bb_byte(rgb[i * 3 + 1]);
        bb_byte(rgb[i * 3 + 2]);
        if ((i & 511) == 0) {
            vTaskDelay(1);               /* 喂 IDLE0，不喂必触发 TWDT */
        }
    }
    bb_cs_hi();
}

/* ═══════════════════════════════════════════════════════════════════
 * 显示通道任务（2026-11-13 14:25 v0.7.1）
 *
 * 顺序是刻意安排的，用来消灭"上电雪花"：
 *   ① 背光保持灭（backlight_set(0)）
 *   ② 发厂家 ZHJ280-A12 完整 18 条序列（COLMOD = 0x06 RGB666）
 *   ③ 全屏刷黑，把面板上电随机 GRAM 内容整屏覆盖掉
 *   ④ ★到这一步才点背光 —— 用户从第一眼看到的就是干净画面
 *   ⑤ 画正式 UI 首屏（状态栏 + 中文提示）
 *   ⑥ 交回 ui_task 按 1s 周期刷新（走同一条 bit-bang 通道）
 *
 * 之前雪花可见，就是因为旧代码在任务第一行就 backlight_set(60)，
 * 而那时厂家序列还在 120+120ms 的延时里没发完。
 * ═══════════════════════════════════════════════════════════════════ */
void ui_bb_display_task(void *arg)
{
    (void)arg;
    /* ★ v0.3.12 在这里先把屏访问互斥锁建好：此刻只有本任务在跑，
     *   不存在两个任务同时首次创建、各拿一把锁的情况（那样等于没锁）。 */
    lcd_bus_lock();
    lcd_bus_unlock();

    backlight_set(0);                 /* ① 先灭背光：雪花绝不能被人看见 */
    g_lcd_diag_active = true;         /* 挡住 ui_task 的常规刷屏，直到首屏画完 */
    bb_sck = PIN_LCD_SCLK;            /* 标准排列：网表/规格书/固件三方一致 */
    bb_sda = PIN_LCD_MOSI;
    bb_dc  = PIN_LCD_DC;

    /* 四脚交回普通 GPIO（D56：新增 CS=GPIO33，硬件 SPI 未启用时同属普通 IO） */
    esp_rom_gpio_pad_select_gpio(bb_sck);
    esp_rom_gpio_pad_select_gpio(bb_sda);
    esp_rom_gpio_pad_select_gpio(bb_dc);
    esp_rom_gpio_pad_select_gpio(PIN_LCD_CS);
    gpio_set_direction(bb_sck, GPIO_MODE_OUTPUT);
    gpio_set_direction(bb_sda, GPIO_MODE_OUTPUT);
    gpio_set_direction(bb_dc,  GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_LCD_CS, GPIO_MODE_OUTPUT);
    gpio_set_level(bb_dc, 1);
    gpio_set_level((gpio_num_t)PIN_LCD_CS, 1);   /* CS 空闲高（bb_cs_lo/hi 用 out1 直写） */

    /* ② 厂家序列（★v0.23.7 必须纯 bit-bang 先行）：
     * 🔴 黑屏真根因（v0.23.5/0.23.6）：总线+设备创建放在 bb_init 之前，
     * spi_bus_add_device 会立刻把 MOSI/SCLK/CS 三脚接到 SPI 输出信号上
     * （GPIO matrix 被劫持成空闲恒定电平），bit-bang 发的厂家初始化序列
     * 一个字节都到不了屏，面板停在未初始化态 → 背光亮、全黑。
     * 修正：bb_init 发完厂家序列之后再建总线，add_device 自动接管三脚。 */
    bb_mode_cur = 1;
    ESP_LOGW(TAG, "@@BB 屏：厂家 ZHJ280-A12 序列（COLMOD=0x06 RGB666 / 4线SPI MSB first）");
    bb_init(false);

    /* ★v0.23.7 硬件 SPI 总线建设：ui_init() 从未被调用（v0.5.1 起 bb 直连），
     * SPI2_HOST 总线不存在，s_lcd_spi 恒 NULL。bb_init 之后建总线+设备，
     * add_device 自动把三脚切到 SPI 信号（下方 connect_out_signal 保留作
     * 显式兜底，重复设置无害）。 */
    if (s_lcd_spi == NULL) {
        spi_bus_config_t buscfg = {
            .mosi_io_num     = PIN_LCD_MOSI,
            .miso_io_num     = -1,
            .sclk_io_num     = PIN_LCD_SCLK,
            .quadwp_io_num   = -1,
            .quadhd_io_num   = -1,
            .max_transfer_sz = UI_W * UI_LINE_H * 3,
        };
        ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

        spi_device_interface_config_t devcfg = {
            .clock_speed_hz = LCD_SPI_PCLK_HZ,
            .mode           = LCD_SPI_MODE_DEFAULT,
            .spics_io_num   = PIN_LCD_CS,
            .queue_size     = 4,
        };
        ESP_ERROR_CHECK(spi_bus_add_device(SPI2_HOST, &devcfg, &s_lcd_spi));
        ESP_LOGW(TAG, "@@BB 硬件 SPI 总线已建（%dMHz DMA，设备挂载完成）",
                 LCD_SPI_PCLK_HZ / 1000000);
    }

    /* ③ RGB666 打包通道 + ★v0.23.5 数据切硬件 SPI：
     * 初始化序列走 bit-bang（已验证）。序列发完后把 SCLK/MOSI/CS 的 GPIO matrix
     * 切回 SPI 信号（pad_select_gpio 的对称操作，句柄用上方新建的设备）。
     * 之后所有像素数据 40MHz 发送；bit-bang 仅作 s_lcd_spi 为空的兜底。 */
    s_bb_mode = true;
    esp_rom_gpio_connect_out_signal(PIN_LCD_SCLK, FSPICLK_OUT_IDX, false, false);
    esp_rom_gpio_connect_out_signal(PIN_LCD_MOSI, FSPID_OUT_IDX,  false, false);
    esp_rom_gpio_connect_out_signal(PIN_LCD_CS,   FSPICS0_OUT_IDX, false, false);
    if (s_lcd_spi != NULL) {
        ESP_LOGW(TAG, "@@BB 数据通道已切硬件 SPI %dMHz（初始化序列仍 bit-bang）",
                 LCD_SPI_PCLK_HZ / 1000000);
    }
    s_ready   = true;
    int64_t t0 = esp_timer_get_time();
    /* 连刷 3 帧全黑：面板若停在异常窗口/指针位置，单帧很可能只写进一部分，
     * 三帧能把 GRAM 指针与窗口彻底拉回全屏起点（实测单帧偶发只为部分屏） */
    for (int i = 0; i < 2; i++) {
        ui_clear(UI_BLACK);
    }
    ESP_LOGW(TAG, "@@BB 全屏清黑完成：%d ms ×2（背光未开，雪花已抹掉）",
             (int)((esp_timer_get_time() - t0) / 2000));

    /* ③' 开机 logo（v0.23.0，春哥 2026-11-22）：蓝底 + Honzobot 白标。
     *    背光没开前先把 logo 画进 fb，点亮背光直接显 logo——
     *    取消 0.9.x 的纯红验尸帧（春哥：不要红色横幅跳出来）。 */
    ui_boot_logo_show();

    /* ④ 点背光：logo 直接可见 */
    backlight_set(60);
    ESP_LOGW(TAG, "@@BB 背光已开 60%%（GPIO14 / LEDC），logo 画面");
    vTaskDelay(pdMS_TO_TICKS(900));                       /* logo 停留 */

    /* ⑤ 正式 UI 首屏：★ v0.3.2 起开机进主界面（原 v0.13.1 直进语音测试页是
     *    触摸/按键都不可用时期的临时首屏，导致用户一上电看到测试页、
     *    按 K1/K2 只有门限±5 没有导航，误判"按键没搞好"）。 */
    t0 = esp_timer_get_time();
    ui_home(0);
    ESP_LOGW(TAG, "@@BB 主界面绘制完成：%d ms", (int)((esp_timer_get_time() - t0) / 1000));

    /* ⑥ 交回 ui_task：它每 1s 调 ui_status_bar / ui_port_grid，走同一通道 */
    g_lcd_diag_active = false;
    vTaskDelete(NULL);
}

esp_err_t ui_init(void)
{
    backlight_set(0);          /* 先关背光，避免上电白闪 */

    spi_bus_config_t buscfg = {
        .mosi_io_num     = PIN_LCD_MOSI,
        .miso_io_num     = -1,
        .sclk_io_num     = PIN_LCD_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        /* 🔴 必须按 RGB666 的 3 字节/像素算：厂家 COLMOD=0x06，一行
         * 240×20 像素 = 14400 B。原来按 RGB565 的 2 字节给 9600，
         * esp_lcd_panel_io_tx_color 会因超过 max_transfer_sz 直接返回
         * ESP_ERR_INVALID_ARG —— 数据一个字节都发不出去。 */
        .max_transfer_sz = UI_W * UI_LINE_H * 3,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));

    ESP_ERROR_CHECK(lcd_open(LCD_SPI_MODE_DEFAULT, LCD_SPI_PCLK_HZ));
    ui_pin_audit("初始化后");     /* ★ 审计三根脚是否真被 SPI2 接管 */
    ui_clear(UI_BLACK);
    backlight_set(60);         /* 正式值：实测本板背光 >72% 时 5VB 塌电，
                                * 取 60% 留余量；D56 换电源方案后可提到 100% */

    ESP_LOGI(TAG, "屏就绪 240x320（CS 接地 / RC+SWRESET / SPI mode%d %dMHz）",
             LCD_SPI_MODE_DEFAULT, LCD_SPI_PCLK_HZ / 1000000);
    return ESP_OK;
}

/* ───────── 屏自检 ───────── */

void ui_color_bars(int hold_ms)
{
    if (!s_ready) {
        ESP_LOGW(TAG, "屏未就绪，跳过三色条");
        return;
    }
    /* 三色条：红 | 绿 | 蓝，各占 1/3 屏宽、全屏高。
     * 判定：三条能分开且颜色对 = SPI/DC/复位/色序（RGB666）全通；
     *       三条位置互换了 = MADCTL 的 RGB/BGR 或扫描方向要改；
     *       全黑 = 像素数据没进面板。 */
    static const uint16_t bars[3] = { UI_RED, UI_GREEN, UI_BLUE };
    static const char    *names[3] = { "红", "绿", "蓝" };
    const int col_w = UI_W / 3;

    for (int y = 0; y < UI_H; y += UI_LINE_H) {
        for (int i = 0; i < UI_W * UI_LINE_H; i++) {
            int idx = (i % UI_W) / col_w;
            if (idx > 2) {
                idx = 2;
            }
            s_line_buf[i] = sw(bars[idx]);
        }
        draw_block(0, y, UI_W, y + UI_LINE_H, s_line_buf);
    }
    ESP_LOGW(TAG, "@@BARS 三色条已刷：左%s 中%s 右%s（各 1/3 屏宽），停留 %dms",
             names[0], names[1], names[2], hold_ms);

    if (hold_ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(hold_ms));
    }
}

void ui_white_screen(int hold_ms)
{
    if (!s_ready) {
        return;
    }
    for (int r = 0; r < UI_ROWS; r++) {
        fill(s_line_buf, UI_W * UI_LINE_H, UI_WHITE);
        flush_line(r);
    }
    if (hold_ms > 0) {
        vTaskDelay(pdMS_TO_TICKS(hold_ms));
    }
}

void ui_selftest(void)
{
    if (!s_ready) {
        ESP_LOGW(TAG, "屏未就绪，跳过自检");
        return;
    }
    ESP_LOGI(TAG, "屏自检①：三色条 红|绿|蓝（各 1/3 屏宽）");
    ui_color_bars(LCD_SELFTEST_MS);
    ESP_LOGI(TAG, "屏自检②：全白（若显示黑=反色 INVON 设反了）");
    ui_white_screen(LCD_SELFTEST_WHITE_MS);
    ESP_LOGI(TAG, "屏自检结束：三色条正确=SPI/DC/复位/色序全通");
}

/* ───────── SPI 参数扫描（屏不亮时定位是「参数」还是「接线」） ─────────
 *
 * 思路：把面板驱动**完整关掉再按另一组参数重开**，每组参数画一屏纯色并停留。
 * 看到哪种颜色，就说明那组参数有效 —— 一次烧录就能定位，不用来回改代码。
 * 四档颜色互不相同，避免和「反色导致颜色互换」混淆。 */
typedef struct {
    int      spi_mode;
    int      mhz;
    uint16_t color;
    const char *name;
} lcd_try_t;

static const lcd_try_t k_lcd_try[] = {
    { 0, 10, UI_WHITE, "白" },
    { 3, 10, UI_RED,   "红" },
    { 0, 20, UI_GREEN, "绿" },
    { 3, 20, UI_BLUE,  "蓝" },
};
#define LCD_TRY_N (int)(sizeof(k_lcd_try) / sizeof(k_lcd_try[0]))

void ui_lcd_sweep(void)
{
    for (int i = 0; i < LCD_TRY_N; i++) {
        lcd_close();
        if (lcd_open(k_lcd_try[i].spi_mode, k_lcd_try[i].mhz * 1000000) != ESP_OK) {
            continue;
        }
        ui_clear(k_lcd_try[i].color);
        ESP_LOGW(TAG, "扫描 %d/%d：mode%d %dMHz → 整屏【%s】停留 %dms",
                 i + 1, LCD_TRY_N, k_lcd_try[i].spi_mode, k_lcd_try[i].mhz,
                 k_lcd_try[i].name, LCD_SWEEP_HOLD_MS);
        vTaskDelay(pdMS_TO_TICKS(LCD_SWEEP_HOLD_MS));
    }

    /* 扫完回到默认档，供正常使用 */
    lcd_close();
    esp_err_t err = lcd_open(LCD_SPI_MODE_DEFAULT, LCD_SPI_PCLK_HZ);
    ESP_LOGW(TAG, "扫描结束，恢复默认 mode%d %dMHz：%s",
             LCD_SPI_MODE_DEFAULT, LCD_SPI_PCLK_HZ / 1000000, esp_err_to_name(err));
}

void ui_clear(uint16_t color)
{
    if (!s_ready) {
        return;
    }
    fill(s_line_buf, UI_W * UI_LINE_H, color);
    for (int r = 0; r < UI_ROWS; r++) {
        flush_line(r);
    }
}

void ui_text_line(int row, const char *text_str, uint16_t fg, uint16_t bg)
{
    if (!s_ready || row < 0 || row >= UI_ROWS || text_str == NULL) {
        return;
    }
    fill(s_line_buf, UI_W * UI_LINE_H, bg);
    text(s_line_buf, UI_W, UI_W, UI_LINE_H, 2, (UI_LINE_H - UI_CHAR_H) / 2, text_str, fg);
    flush_line(row);
}

void ui_status_bar(int vbat_pct, bool charging, car_mode_t mode, uint8_t gray_cnt, uint8_t motor_cnt)
{
    /* ★ 用指定初始化器 + MODE_MAX 定长：以后往 car_mode_t 里加模式，
     *   这里漏写会编译期报错，而不是运行期越界读出乱码。（曾经就是靠数组顺序对齐，
     *   加 MODE_MANUAL 时 silently 越界一位，屏上模式名全部错位。） */
    static const char *const mode_name[MODE_MAX] = {
        [MODE_IDLE]   = "待机",
        [MODE_LINE]   = "巡线",
        [MODE_REMOTE] = "遥控",
        [MODE_MANUAL] = "手动",
        [MODE_CALIB]  = "标定",
        [MODE_FAULT]  = "故障",
    };
    if (!s_ready) {
        return;
    }
    fb_init_once();
    if (s_fb == NULL) {
        return;
    }

    int m = (mode < MODE_MAX) ? (int)mode : MODE_IDLE;
    int pct = (vbat_pct < 0) ? 0 : vbat_pct;
    if (pct > 100) {
        pct = 100;
    }
    char buf[24];

    /* ① 状态栏底（深色，与内容区一起构成 MacOS 式上下分带） */
    fb_box(0, 0, UI_W, UI_LINE_H, UI_C_BG);

    /* ② 电量：★ v0.3.17 手机式 —— 百分比数字画在电池框**里面**（春哥 2026-11-27
     *   「跟手机一样，那个百分比的数字在那个电池框里面」）。原来的做法是
     *   40×14 小框 + 框外右侧另起一列白字「85%」，两截分开看着不像电量。
     *
     *   尺寸账（都在状态栏 20px 内）：
     *     - 框 44×18，y=1..18，框线 1px ⇒ 内部 42×16 行；
     *     - 数字用现成 8×16 ASCII 字模，y=by+1 起笔，16 行严丝合缝落在内部，
     *       一个像素都不用裁；「100%」宽 36px，居中后左右各留 3px 呼吸。
     *     - 右侧凸点 2×6 居中（by+6）。
     *   数字颜色逐像素反色（fb_text_duo）：列落在填充里画深色 UI_C_BG，
     *   落在未填充的深底上画白色。这样中等电量数字横跨填充边界时，
     *   每一笔在自己的底色上都是高对比，不会出现「一半笔画消失」。
     *
     *   颜色（春哥：「电池是白色的，不要用蓝色」）：
     *     常态 = 纯白框 + 纯白填充（手机 iOS 那种白电池）
     *     ≤20% = 红色填充（低电告警，和手机一致）
     *     充电 = 绿色填充
     *   满了是"白底深字"、亏电是"暗底白字 + 一小段红"，任何电量都不糊。 */
    const int bx = 6, by = 1, bw = 44, bh = 18;
    const uint16_t bc = UI_WHITE;
    /* ★ v0.3.22 按电量分色（春哥：「充电指示灯可以不要，只要根据电量显示不同的颜色」）：
     *   >60% 绿 ｜ 25~60% 黄 ｜ ≤25% 红。不再用"充电=绿"覆盖电量色，
     *   否则 89% 和 100% 一个颜色，看不出还剩多少。 */
    const uint16_t fill = (pct > 60) ? UI_C_GR : (pct > 25) ? UI_C_YE : UI_C_RD;
    fb_frame(bx, by, bw, bh, 1, bc);
    fb_box(bx + bw, by + 6, 2, 6, bc);
    const int fw = (bw - 2) * pct / 100;
    if (fw > 0) {
        fb_box(bx + 1, by + 1, fw, bh - 2, fill);
    }
    snprintf(buf, sizeof(buf), "%d%%", pct);
    {
        const int tw = text_w(buf);
        const int tx = bx + (bw - tw) / 2;
        /* 分割线 = 填充右边界（不含），列 < 它就在填充里 ⇒ 用深色字。
         * ★ v0.3.24 字模换 18px 后 ASCII 在 duo 内部 +2 做底对齐，这里必须传 by-1，
         *   16 行数字才正好落在框内 2..17（原来传 by+1 会顶穿框底 2px）。 */
        fb_text_duo(tx, by - 1, buf, bx + 1 + fw, UI_C_BG, UI_WHITE);
    }

    /* ③ ★ v0.3.16 状态栏中间 = 客户 logo（春哥 2026-11-27：「把 logo 放在电量显示的
     *   后面、显示屏顶部的中间位置，不要那个 8.2 伏」）
     *   - 电压直读（原 x=96）删掉：那是现场拿万用表对电池的调试数字，客户机不该常显。
     *   - 蓝牙状态一并撤掉：设置→蓝牙 信息页里有。
     *   - 布局（★ v0.3.19 春哥：「logo 靠右对齐，不要靠左挤到电量显示这里」）：
     *     **电池 6..52 ｜ 模式名（右对齐到 100）｜ logo 右对齐 110..234**
     *     原来 logo 居中在 58..182，左边贴着电池框只有 6px，视觉上像被电量挤着；
     *     现在贴右，与状态栏右边距 6px 对齐，左右两头对称留白。
     *   - 状态栏 20px 高，logo 占 y=1..18（上下各留 1px 呼吸），
     *     覆盖率位图离线固化，运行时零计算 —— 见 fb_logo_blit()。 */
    const int logo_x = UI_W - 6 - LOGO_SM_W;          /* = 110 */
    fb_logo_blit(logo_x, 1);

    /* ④ 模式名：右对齐到 logo 左边界再让 8px（=100）。★ v0.3.17 待机时不写
     *   （春哥：「一屏三个待机，要那么多干什么」）——主页中央已有「待机中」大字，
     *   子页标题条自己说明页面，右上角再挂一个「待机」纯属占位。只有真正切到
     *   巡线/遥控/手动/标定/故障这类"有状态的模式"才占这个位置。 */
    if (m != MODE_IDLE) {
        fb_text(logo_x - 8 - text_w(mode_name[m]), 1, mode_name[m],
                (m == MODE_FAULT) ? UI_C_RD : UI_WHITE);
    }

    /* v0.3.20 取证：把「实际画上去的值」打出来。
     * 春哥报屏上 87%、而 @@KEYDBG 同时报 PCT=100% —— 两者必有一处错，
     * 只有打出绘制入参才能分清是「算错」还是「没重画」。只在变化时打印，不刷屏。 */
    static int  s_dbg_pct = -1;
    static bool s_dbg_chg = false;
    if (pct != s_dbg_pct || charging != s_dbg_chg) {
        ESP_LOGI(TAG, "@@SBAR draw pct=%d%% chg=%d raw=%d mode=%d", pct, (int)charging, vbat_pct, m);
        s_dbg_pct = pct;
        s_dbg_chg = charging;
    }

    /* 只刷第 0 行（82ms），不做全屏重画 —— 这是「不撕裂」的关键 */
    fb_flush_rows(0, 1);
}

void ui_port_grid(const port_state_t *ports)
{
    if (!s_ready || ports == NULL) {
        return;
    }
    const int cell = 44, gap = 4, x0 = 4, y0 = 48;   /* MC902 端口页：菜单条下方直接排十口 */
    static uint16_t sq[44 * 44];

    for (int i = 0; i < PORT_COUNT; i++) {
        int col = i % 5;
        int row = i / 5;
        int x = x0 + col * (cell + gap);
        int y = y0 + row * (cell + gap);

        uint16_t c = UI_DGRAY;
        switch (ports[i].online ? ports[i].type : MOD_NONE) {
        case MOD_GRAY:  c = UI_GREEN;  break;
        case MOD_MOTOR: c = UI_YELLOW; break;
        case MOD_CAM:   c = UI_BLUE;   break;
        case MOD_UNKNOWN: c = UI_GRAY; break;
        default:        c = UI_DGRAY;  break;
        }

        fill(sq, cell * cell, c);
        draw_block(x, y, x + cell, y + cell, sq);

        /* 格内左上角标口号（1~10），白字黑底小块 */
        char label[4];
        snprintf(label, sizeof(label), "%d", i + 1);
        fill(s_box_buf, BOX_W * BOX_H, UI_BLACK);
        text(s_box_buf, BOX_W, BOX_W, BOX_H, 2, 3, label, UI_WHITE);
        int lw = (int)strlen(label) * UI_CHAR_W + 4;
        draw_block(x + 2, y + 2, x + 2 + lw, y + 2 + UI_CHAR_H + 4, s_box_buf);
    }
}

/* ───────── 主界面（结构照客户 MC902 控制器说明书 §1.2）─────────
 *
 * MC902 是我们这台车的直接对标产品，界面定义见
 * `02_客户要求/原始资料/MC902控制器及软件使用说明书.pdf` 第 3~9 页：
 *   ① 顶部状态栏：蓝牙图标、数据线图标（未连接不显示）、电量（充电中/充满）
 *   ② 主菜单五项：运行 文件 端口 电机 设置，左右键切换，虚线框选中
 *   ③ 端口页：P1~P10 每口显示探测值，选中后按键进入二级看多值
 *
 * 我们只有 3 个键，导航定为：KEY1=左 / KEY2=右 / KEY3 短按=确认，
 * KEY3 长按仍是关机（安全动作，不动它）。
 * ───────────────────────────────────────────────────────────────── */

/* 描边框（选中项） */
static void rect_outline(uint16_t *buf, int stride, int bw, int bh,
                         int x, int y, int w, int h, int th, uint16_t color)
{
    rect(buf, stride, bw, bh, x, y, w, th, color);
    rect(buf, stride, bw, bh, x, y + h - th, w, th, color);
    rect(buf, stride, bw, bh, x, y, th, h, color);
    rect(buf, stride, bw, bh, x + w - th, y, th, h, color);
}

/* ═══════════════════════════════════════════════════════════════════
 * v0.9.0 ★全新主界面（彩色 / 图形编程入口 / 带语音条）
 *
 * 和之前 MC902 黑白菜单版的根本区别：
 *   · 四张实心彩色大卡（Scratch 调色板），一眼分辨功能，不靠读字
 *   · 状态栏带真·电量条 + 充电指示框（春哥指定的那个框）
 *   · 底部常驻语音条，显示最近识别到的词 —— 语音是本产品的主操作方式
 *   · 十口状态格用颜色编码（灰=没插 / 绿=灰度 / 黄=电机 / 蓝=摄像）
 *
 * 性能：整屏画进 PSRAM 帧缓冲，最后一次性 flush 16 行（约 1.3s），
 * 只有换页才做。日常刷新只走 ui_status_bar() 刷第 0 行（82ms）。
 * ═══════════════════════════════════════════════════════════════════ */

typedef struct {
    const char *name;
    const char *sub;
    uint16_t    color;
    bool        light_text;      /* 深色卡用白字，亮色卡用黑字 */
} home_card_t;

static void fb_tile(int x, int y, int w, int h, uint16_t color,
                    const char *label, uint16_t fg, bool sel)
{
    /* ★ v0.3.7 圆角卡片（编程机器人风格）；选中用白色描边代替直角外框 */
    ui_fb_round(x, y, w, h, 10, color);
    const int tw = text_w(label);
    fb_text(x + (w - tw) / 2, y + (h - UI_TEXT_H) / 2, label, fg);
    if (sel) {
        ui_fb_round(x - 2, y - 2, w + 4, h + 4, 12, UI_WHITE);
        ui_fb_round(x, y, w, h, 10, color);
        fb_text(x + (w - tw) / 2, y + (h - UI_TEXT_H) / 2, label, fg);
    }
}

/* 子页通用抬头（★ v0.3.7 与 ui_pages 的 page_head 完全同一套）：
 *   2..238 圆角彩色条 + 左侧页名 + 右侧「<返回」胶囊。
 *   之前右上是纯文字，跟背景同色系，看着不像按钮；page_head 那套又画在
 *   y=0..22，两套页头结构不同，返回热区也对不上。现在全站一张尺。 */
static void page_header(const char *title, uint16_t color)
{
    ui_fb_round(2, UI_LINE_H, UI_W - 4, UI_LINE_H, 6, color);
    fb_text(10, UI_LINE_H + 1, title, UI_C_BG);   /* 18px 字身，条内上下各留 1px */
    /* ★ v0.3.23 返回胶囊改白底深字（春哥：「返回的有一个背景是黑色的，不好看」）。
     *   原来填 UI_C_PN(#263238) 深灰，压在彩条上就是一块黑疤；现在白胶囊 + 标题色深字，
     *   跟页面里其它选中态（白外圈）同一套语言。 */
    ui_fb_round(180, UI_LINE_H + 1, 54, UI_LINE_H - 2, 9, UI_WHITE);
    /* 18px「<返回」宽 9+19+19=47，胶囊 180..234 内宽 54 ⇒ x=183 起，左右各留 3/4px */
    fb_text(183, UI_LINE_H + 1, "<返回", color);
}

/* ───────── 底部按键条（★ v0.3.4，春哥 2026-11-26 定）─────────
 * 面板三个物理键就贴在屏幕下方，左/中/右正对屏幕上三个位置。
 * 所以底部不做"1上一 2下一 3进入"这类编号说明（用户看了对不上），
 * 直接在最下方三等分，每个格子里写一个"这一格下面那个键现在干什么"。
 *   左格 = SW3(KEY1)   中格 = SW2(KEY3，电源键)   右格 = SW1(KEY2)
 * 中格用青色反白，因为它是"确认/进入"的主操作键。
 * 各页文字不同（主页=上移/进入/下移，语音页=门限-/返回/门限+ …）。 */
static void page_keys(const char *l, const char *m, const char *r)
{
    const int y = 298, h = 22, w = 78;
    const int xs[3] = { 1, 81, 161 };
    const char *lab[3] = { l, m, r };
    for (int i = 0; i < 3; i++) {
        if (lab[i] == NULL || lab[i][0] == '\0') {
            continue;
        }
        const bool mid = (i == 1);
        fb_box(xs[i], y, w, h, mid ? UI_C_TL : UI_C_PN);        fb_text(xs[i] + (w - text_w(lab[i])) / 2, y + 3,
                lab[i], mid ? UI_C_BG : UI_WHITE);
    }
}

/* ★ v0.3.5 子页底部「一行提示」：触摸屏不做按键示意图，
 *   只在最底部居中给一条操作提示（灰字），把 298~320 那 20px 还给内容。 */
static void page_hint(const char *s)
{
    if (s == NULL || s[0] == '\0') {
        return;
    }
    fb_box(0, 300, UI_W, 20, UI_C_BG);
    fb_text((UI_W - text_w(s)) / 2, 302, s, UI_GRAY);
}

/* 给 ui_pages.c（遥控/摄像头/AI 页）用的公开版 */
void ui_key_hint(const char *l, const char *m, const char *r)
{
    page_keys(l, m, r);
}

/* ★ v0.3.5 导出版一行提示（摄像头 / AI 页用） */
void ui_page_hint(const char *s)
{
    page_hint(s);
}

/* ═══════════════════════════════════════════════════════════════════
 * ★ v0.3.5 主界面重做（春哥 2026-11-26）
 *   「四个小方块太难看」+「这是触摸屏，根本不需要上移下移」
 *
 * 参考同类成品（桌面机器人 / 儿童编程小车 / 智能音箱）的首页结构：
 *   ① 顶部状态栏：电量 / CHG / BT / 模式
 *   ② 中间「角色卡」：机器人脸（眼睛+笑嘴）+ 当前状态大字 —— 整屏视觉重心
 *   ③ 底部 Dock：4 个图标入口（图标 + 两字标签），触摸点哪进哪
 * 底部不再画「上移 / 进入 / 下移」的按键示意图。物理三键仍可用
 * （左=上一格 右=下一格 中=进入），只是屏上不写。
 * ═══════════════════════════════════════════════════════════════════ */

/* ★ v0.3.6 Dock 四入口重定（春哥 2026-11-26）
 *   原「编程/测试/数据/设置」是照 E6-RCU 原厂说明书抄的栏目：
 *   · 测试 = 产线/售后自检菜单（光电触碰彩灯马达…），商品机不该外露；
 *   · 数据 = 原厂 E001~E012 电机参数表，对用户没意义。
 *   而真正给用户用的遥控、摄像头、AI 对话反倒藏在「测试」第 3/6/7 格后面。
 *   → 一级入口只留真功能；自检/参数降级到「设置 → 设备自检 / 电机参数」。 */
/* ★ v0.3.18 第二格「遥控」→「驾驶」（春哥：「应该是别人遥控他，不是他去遥控别人」）：
 *   这一页就是本机的驾驶台（屏幕方向键 / K1K2 / 手机 BLE 三个来源往同一套命令走），
 *   叫「遥控」会让人以为是去遥控别的车；手机遥控那侧不占菜单，连上即生效。 */
static const char *const k_dock_label[4] = { "编程", "驾驶", "AI", "设置" };
static const uint16_t    k_dock_color[4] = { UI_C_YE, UI_C_OR, UI_C_GR, UI_C_PU };

/* Dock 图标（40x40 内用方块拼，240x320 小屏上比位图更利索） */
static void dock_icon(int kind, int x, int y, uint16_t c)
{
    switch (kind) {
    case 0:                                   /* 播放三角 = 编程/运行 */
        for (int r = 0; r < 28; r++) {
            const int hw = (r < 14) ? (r + 1) : (28 - r);
            fb_box(x + 8, y + 6 + r, hw, 1, c);
        }
        break;
    case 1:                                   /* 十字方向键 = 驾驶 */
        fb_box(x + 17, y + 5,  6, 9, c);
        fb_box(x + 17, y + 26, 6, 9, c);
        fb_box(x + 5,  y + 16, 9, 6, c);
        fb_box(x + 26, y + 16, 9, 6, c);
        fb_box(x + 16, y + 15, 8, 8, c);
        break;
    case 2:                                   /* 对话气泡 = AI 对话 */
        fb_box(x + 4,  y + 7,  32, 3, c);
        fb_box(x + 4,  y + 7,  3, 22, c);
        fb_box(x + 33, y + 7,  3, 22, c);
        fb_box(x + 4,  y + 26, 32, 3, c);
        fb_box(x + 9,  y + 29, 8, 5, c);      /* 尾巴 */
        fb_box(x + 11, y + 15, 4, 4, c);
        fb_box(x + 19, y + 15, 4, 4, c);
        fb_box(x + 27, y + 15, 4, 4, c);
        break;
    default:                                  /* 三条滑条 = 系统设置 */
        for (int i = 0; i < 3; i++) {
            fb_box(x + 5, y + 9 + i * 10, 30, 3, c);
        }
        fb_box(x + 12, y + 6,  7, 9, c);
        fb_box(x + 25, y + 16, 7, 9, c);
        fb_box(x + 9,  y + 26, 7, 9, c);
        break;
    }
}

/* ★ v0.3.18 主页巡线主按钮 + 十口在线数（整屏与局部刷新共用）
 *   160..206 主按钮，210..226 在线数 ⇒ 落在第 8~11 行。
 *   为什么要有这个按钮：v0.3.6 把首页 Dock 换成 编程/遥控/AI/设置 后，
 *   原来唯一带「运行程序」的「程序应用」页失去了所有入口（死页），
 *   巡线这个主动作在面板上再也点不到 —— 只能进遥控页点前进或喊语音。
 *   按钮文字/配色跟着模式走：待机=琥珀金「开始巡线」，
 *   巡线中=红底「停止巡线」，故障=红底「故障 停车」（点一下就是急停后停车）。 */
static void home_run_btn(car_mode_t mode)
{
    const bool active = (mode == MODE_LINE || mode == MODE_FAULT);
    const uint16_t bg = active ? UI_C_RD : UI_C_TL;
    const uint16_t fg = active ? UI_WHITE : UI_C_BG;
    const char *lab = (mode == MODE_FAULT) ? "故障 停车"
                    : active            ? "停止巡线"
                                        : "开始巡线";

    /* 先填回卡片底色：在线数字数会变（"1 口"→"10 口"），不清会留残影。
     * ⚠️ 只能填卡片内部（卡片 x 6..234 / y 24..232，圆角 16），
     *    上一版填的是整行 0..240 × 156..236，把卡片外框和底部圆角全抹成方块了。 */
    fb_box(22, UI_HOME_RUN_Y - 4, 196, UI_HOME_RUN_H + 8, UI_C_PN);
    fb_box(24, 208, 192, 22, UI_C_PN);
    ui_fb_round(UI_HOME_RUN_X, UI_HOME_RUN_Y, UI_HOME_RUN_W, UI_HOME_RUN_H, 14, bg);
    /* ★ v0.3.25 主按钮文字改 24px 粗体（原 18px 常规，春哥：「改大一点、
     *   做成粗体」）。按钮 46px 高，24px 字身上下各留 11px，不挤。
     *   「停止巡线」「故障 停车」同走大字，三种状态字号一致不跳动。 */
    fb_text_big((UI_W - big_text_w(lab)) / 2,
                UI_HOME_RUN_Y + (UI_HOME_RUN_H - BIG_GLYPH_H) / 2, lab, fg);

    static port_state_t snap[PORT_COUNT];
    port_manager_snapshot(snap);
    int online = 0;
    for (int i = 0; i < PORT_COUNT; i++) {
        if (snap[i].online) {
            online++;
        }
    }
    char buf[32];
    snprintf(buf, sizeof(buf), "P1-P10 · %d 口在线", online);
    fb_text((UI_W - text_w(buf)) / 2, 210, buf, UI_C_TL);
}

/** 只重画主按钮 + 在线数（行 8..11 ≈330ms）。模式切换时调，禁止整页重画。 */
void ui_home_run_btn(car_mode_t mode)
{
    if (!s_ready || s_fb == NULL) {
        return;
    }
    home_run_btn(mode);
    fb_flush_rows(8, 12);
}

void ui_home(int sel)
{
    ui_home_show(sel, MODE_IDLE);
}

void ui_home_show(int sel, car_mode_t mode)
{
    if (!s_ready) {
        return;
    }
    fb_init_once();
    if (s_fb == NULL) {
        return;
    }
    if (sel < 0) {
        sel = 0;
    }
    if (sel > 3) {
        sel = 3;
    }

    fb_clear(UI_C_BG);

    /* ① 状态栏（内部自己刷第 0 行）——★ v0.3.18 传真实模式，
     *   原来固定传 MODE_IDLE，首帧永远显示「待机」，要等 1s 后被
     *   main 的周期刷新纠正。 */
    ui_status_bar(bsp_power_vbat_percent(), bsp_power_charging(),
                  mode, 0, 0);

    const uint16_t accent = k_dock_color[sel];

    /* ② 角色卡：圆角卡片（编程机器人风格：深底 + 圆角彩边卡片） */
    const int cx0 = 6, cy0 = 24, cw0 = UI_W - 12, ch0 = 208;
    ui_fb_round(cx0, cy0, cw0, ch0, 16, UI_C_PN);
    ui_fb_round(cx0 + 2, cy0, cw0 - 4, 6, 3, accent);   /* 顶部主题条（随选中格变色） */

    /* ★ v0.3.17 卡片内「待机」小字删掉（春哥：「一个右上角待机、中间又待机、
     *   下面又待机中，要那么多干什么」）。状态栏右上角已经常显模式名。 */

    /* 眼睛：青框 + 深瞳 + 白高光，两眼左右对称留 58px 边距 */
    for (int e = 0; e < 2; e++) {
        const int ex = cx0 + 58 + e * 68;
        const int ey = cy0 + 52;
        fb_box(ex,      ey,      44, 44, UI_C_TL);
        fb_box(ex + 6,  ey + 6,  32, 32, UI_C_BG);
        fb_box(ex + 11, ey + 12, 11, 11, UI_WHITE);
    }

    /* 笑嘴：五段拼弧（中间低、两边翘） */
    {
        const int mx = UI_W / 2, my = cy0 + 112;
        fb_box(mx - 20, my,      40, 5, UI_C_TL);
        fb_box(mx - 28, my - 5,   8, 5, UI_C_TL);
        fb_box(mx + 20, my - 5,   8, 5, UI_C_TL);
        fb_box(mx - 34, my - 9,   6, 5, UI_C_TL);
        fb_box(mx + 28, my - 9,   6, 5, UI_C_TL);
    }

    /* ★ v0.3.18 主按钮 + 在线数（原「待机中」大字位置） */
    home_run_btn(mode);

    /* ③ 底部 Dock：4 格，格宽 52 / 间距 6 / 左右各留 7（7+4*52+3*6=233）*/
    for (int i = 0; i < 4; i++) {
        const int x = 7 + i * 58, y = 240;
        const bool on = (i == sel);
        const uint16_t lc = on ? UI_C_BG : UI_WHITE;
        const char *dl = k_dock_label[i];
        ui_fb_round(x, y, 52, 76, 12, on ? k_dock_color[i] : UI_C_PN);
        dock_icon(i, x + 6, y + 8, on ? UI_C_BG : k_dock_color[i]);
        /* ★ v0.3.25 「AI」只有两个 ASCII，8×16 字模比旁边的中文矮、窄一半，
         *   显小（春哥点名）。i==2 改走 24px 大字粗体，字形高度与中文接近。
         *   格内可用高度 26px（y+48..y+74），24px 大字放 y+48 不压圆角。 */
        if (i == 2) {
            fb_text_big(x + (52 - big_text_w(dl)) / 2, y + 49, dl, lc);
        } else {
            fb_text(x + (52 - text_w(dl)) / 2, y + 52, dl, lc);
        }
    }

    fb_flush_rows(1, UI_ROWS);
}

/* ═══════════════════════════════════════════════════════════════════
 * 四个子页
 *   ★ v0.3.6：page 1「设备自检」/ page 2「电机参数」已从首页一级入口
 *   降级为「系统设置」里的两项（原来占着 Dock，是原厂产线菜单）。
 *   page 0 程序应用：运行程序 / 选择程序 / 下载音频 / 下载程序
 *   page 1 设备自检：光电 触碰 彩灯 马达 / 语音 编码 超声 颜色
 *   page 2 电机参数：E001~E012 图标，选中项显示当前值
 *   page 3 系统设置：固件升级 蓝牙 声音 设备自检 电机参数 版本
 * ═══════════════════════════════════════════════════════════════════ */
/* 设置页「声音」行右侧：- [35%] +（★ v0.3.14）
 * 画在行内而不是二级页 —— 一屏就能改，改完立刻听到效果。 */
static void set_vol_row(int y, bool sel, uint16_t box_c)
{
    const uint16_t btn = sel ? UI_C_BG : UI_DGRAY;
    const uint16_t bfg = sel ? UI_C_PU : UI_WHITE;
    char buf[8];
    ui_fb_round(112, y + 5, 26, 24, 8, btn);
    fb_text(120, y + 9, "-", bfg);
    snprintf(buf, sizeof(buf), "%d%%", bsp_audio_get_volume_pct());
    fb_text(146, y + 9, buf, sel ? UI_C_BG : UI_C_TL);
    ui_fb_round(186, y + 5, 26, 24, 8, btn);
    fb_text(194, y + 9, "+", bfg);
    (void)box_c;
}

/* 只重画「声音」那一行（第 3 项 y=120..154 → 第 6/7 行）。
 * 整页重画要 1.3s，连点 +/- 会卡成幻灯片，所以单独给一条局部刷新。 */
void ui_settings_vol_line(int is_sel)
{
    if (!s_ready || s_fb == NULL) {
        return;
    }
    const int y = 44 + 2 * (34 + 4);
    const uint16_t box_c = is_sel ? UI_C_PU : UI_C_PN;
    ui_fb_round(10, y, UI_W - 20, 34, 10, box_c);
    fb_text(22, y + 9, "声音", is_sel ? UI_C_BG : UI_WHITE);
    set_vol_row(y, is_sel, box_c);
    fb_flush_rows(6, 8);
}

/* ═══════════ 运行参数页：6 行（★ v0.3.15）═══════════
 * 行高 34 / 间距 6 / y0=48 → 48,88,128,168,208,248（末行底 282）
 * 可调行右侧 - [值] +；只读行只显示值。坐标系与 main.c 触摸分发严格对齐。 */
#define PARAM_Y0   48
#define PARAM_STEP 40
#define PARAM_BTN_MINUS_X  170
#define PARAM_BTN_PLUS_X   198
#define PARAM_BTN_W        26

static void param_row(int i, const char *name, const char *val, bool ro,
                      bool sel, uint16_t box_c)
{
    const int y = PARAM_Y0 + i * PARAM_STEP;
    ui_fb_round(10, y, UI_W - 20, 34, 10, box_c);
    fb_text(16, y + 9, name, sel ? UI_C_BG : UI_WHITE);
    const int vw = text_w(val);
    const int vx = (ro ? 150 : 96) + ((ro ? 74 : 72) - vw) / 2;
    fb_text(vx, y + 9, val, sel ? UI_C_BG : UI_C_TL);
    if (!ro) {
        const uint16_t btn = sel ? UI_C_BG : UI_DGRAY;
        const uint16_t bfg = sel ? UI_C_PU : UI_WHITE;
        ui_fb_round(PARAM_BTN_MINUS_X, y + 5, PARAM_BTN_W, 24, 8, btn);
        fb_text(PARAM_BTN_MINUS_X + 8, y + 9, "-", bfg);
        ui_fb_round(PARAM_BTN_PLUS_X, y + 5, PARAM_BTN_W, 24, 8, btn);
        fb_text(PARAM_BTN_PLUS_X + 8, y + 9, "+", bfg);
    }
}

static void param_draw_all(int sel)
{
    char b[24];
    snprintf(b, sizeof(b), "%d%%", line_follow_get_speed());
    param_row(0, "速度", b, false, sel == 0, (sel == 0) ? UI_C_GR : UI_C_PN);

    const int th = voice_kws_get_thresh();
    if (th < 0) {
        snprintf(b, sizeof(b), "--");
    } else {
        snprintf(b, sizeof(b), "%d", th);
    }
    param_row(1, "语音门限", b, false, sel == 1, (sel == 1) ? UI_C_GR : UI_C_PN);

    snprintf(b, sizeof(b), "%d%%", bsp_audio_get_volume_pct());
    param_row(2, "音量", b, false, sel == 2, (sel == 2) ? UI_C_GR : UI_C_PN);

    param_row(3, "固件", FW_VERSION, true, sel == 3, (sel == 3) ? UI_C_GR : UI_C_PN);

    const int mv = bsp_power_vbat_mv();
    snprintf(b, sizeof(b), "%d.%02dV", mv / 1000, (mv % 1000) / 10);
    param_row(4, "电池", b, true, sel == 4, (sel == 4) ? UI_C_GR : UI_C_PN);

    param_row(5, "蓝牙", ble_link_connected() ? "已连接" : "未连接", true,
              sel == 5, (sel == 5) ? UI_C_GR : UI_C_PN);
}

/* 只重画第 i 行（调参数用，避免整页 1.3s 重画把连点吞掉） */
void ui_param_line(int i, int sel)
{
    if (!s_ready || s_fb == NULL || i < 0 || i > 5) {
        return;
    }
    const int y = PARAM_Y0 + i * PARAM_STEP;
    const uint16_t box_c = (i == sel) ? UI_C_GR : UI_C_PN;
    ui_fb_round(10, y, UI_W - 20, 34, 10, box_c);
    /* 整行重画 = 调 param_draw_all 的单行版 */
    char b[24];
    const char *nm = "?";
    const char *vl = b;
    bool ro = false;
    switch (i) {
    case 0: nm = "速度";     snprintf(b, sizeof(b), "%d%%", line_follow_get_speed()); break;
    case 1: nm = "语音门限"; { int t = voice_kws_get_thresh();
              snprintf(b, sizeof(b), "%d", t < 0 ? 0 : t); } break;
    case 2: nm = "音量";     snprintf(b, sizeof(b), "%d%%", bsp_audio_get_volume_pct()); break;
    case 3: nm = "固件";     vl = FW_VERSION; ro = true; break;
    case 4: nm = "电池";     { int mv = bsp_power_vbat_mv();
              snprintf(b, sizeof(b), "%d.%02dV", mv / 1000, (mv % 1000) / 10); } ro = true; break;
    default: nm = "蓝牙";    vl = ble_link_connected() ? "已连接" : "未连接"; ro = true; break;
    }
    fb_text(16, y + 9, nm, (i == sel) ? UI_C_BG : UI_WHITE);
    const int vw = text_w(vl);
    const int vx = (ro ? 150 : 96) + ((ro ? 74 : 72) - vw) / 2;
    fb_text(vx, y + 9, vl, (i == sel) ? UI_C_BG : UI_C_TL);
    if (!ro) {
        const uint16_t btn = (i == sel) ? UI_C_BG : UI_DGRAY;
        const uint16_t bfg = (i == sel) ? UI_C_PU : UI_WHITE;
        ui_fb_round(PARAM_BTN_MINUS_X, y + 5, PARAM_BTN_W, 24, 8, btn);
        fb_text(PARAM_BTN_MINUS_X + 8, y + 9, "-", bfg);
        ui_fb_round(PARAM_BTN_PLUS_X, y + 5, PARAM_BTN_W, 24, 8, btn);
        fb_text(PARAM_BTN_PLUS_X + 8, y + 9, "+", bfg);
    }
    fb_flush_rows((y / UI_LINE_H), (y + 34 + UI_LINE_H - 1) / UI_LINE_H);
}

/* ═══════════ 通用信息页（蓝牙 / 版本 / 自检读数共用）═══════════
 * ★ v0.3.15：原来「蓝牙」「版本」两项按下去只有一声 beep、什么都没有，
 * 春哥：「好多都是不对的」。现在统一用这一页把真实信息摆出来。 */
void ui_info_open(const char *title, uint16_t color, const char *const *lines, int n)
{
    if (!s_ready || s_fb == NULL) {
        return;
    }
    fb_clear(UI_C_BG);
    ui_status_bar(bsp_power_vbat_percent(), bsp_power_charging(), MODE_IDLE, 0, 0);
    page_header(title, color);
    int y = 52;
    for (int i = 0; i < n && i < 6; i++) {
        if (lines[i] == NULL) {
            continue;
        }
        ui_fb_round(8, y, UI_W - 16, 34, 8, UI_C_PN);
        fb_text(16, y + 9, lines[i], UI_WHITE);
        y += 38;
    }
    page_hint("点上方返回");
    fb_flush_rows(0, UI_ROWS);
}

void ui_subpage(int page, int sel)
{
    if (!s_ready) {
        return;
    }
    fb_init_once();
    if (s_fb == NULL) {
        return;
    }
    if (page < 0) {
        page = 0;
    }
    if (page > 3) {
        /* ★ v0.3.18：原来这里是 page=3 强行钳位 ⇒ UI_PAGE_INFO(11) 一进来
         *   就被画成「系统设置」，而 s_ui_page 还是 11，之后按键全乱
         *   （信息页按左键会莫名变成设置页）。新页面各有专用绘制函数，
         *   走到这里说明调用方漏了分支，直接返回保持原画面。 */
        ESP_LOGW(TAG, "ui_subpage 非法页号 %d（信息页等新页面应走专用入口）", page);
        return;
    }

    fb_clear(UI_C_BG);
    ui_status_bar(bsp_power_vbat_percent(), bsp_power_charging(),
                  MODE_IDLE, 0, 0);

    if (page == 0) {
        /* ── 程序应用 ──
         * ★ v0.3.18 去假项（春哥：UI 全检）：
         *   原来 4 项里有「下载音频」「下载程序」——本板没有 USB MSC、
         *   也没有上位机下载通道，两项都是按下去只响一声的假按钮。
         *   「运行程序」搬到主页主按钮（这才是它该在的位置）。
         *   本页已无一级入口，保留只为将来积木程序列表落地时复用。 */
        page_header("程序应用", UI_C_YE);
        static const char *const items[2] = { "开始巡线", "选择程序" };
        const int y0 = 48, ih = 54, gap = 6;
        for (int i = 0; i < 2; i++) {
            const int y = y0 + i * (ih + gap);
            ui_fb_round(10, y, UI_W - 20, ih, 10,
                        (i == sel) ? UI_C_YE : UI_C_PN);
            const uint16_t fg = (i == sel) ? UI_C_BG : UI_WHITE;
            fb_text(24, y + 8, items[i], fg);
            const char *sub = (i == 0) ? "进入巡线"
                                      : "积木程序";
            fb_text(24, y + 30, sub, (i == sel) ? UI_C_BG : UI_GRAY);
        }
        page_hint("点一下进入");
        fb_flush_rows(1, UI_ROWS);
        return;
    }

    if (page == 1) {
        /* ── 设备自检：6 格（★ v0.3.15）
         * 原来 8 格，其中「编码」「颜色」在本板上没有对应硬件
         * （无编码器、无色标传感器），点进去只能硬凑成别的页面 ——
         * 春哥：「好多都是不对的」。删掉假项，只留真有东西的 6 个。 */
        page_header("功能测试", UI_C_TL);
        static const char *const items[6] = { "光电", "触碰", "彩灯",
                                              "马达", "语音", "摄像头" };
        static const uint16_t cols[6] = { UI_C_GR, UI_C_YE, UI_C_RD,
                                          UI_C_OR, UI_C_BL, UI_C_TL };
        const int tw = 72, th = 62, gx = 6, gy = 52, sx = 76, sy = 72;
        for (int i = 0; i < 6; i++) {
            const int x = gx + (i % 3) * sx;
            const int y = gy + (i / 3) * sy;
            fb_tile(x, y, tw, th, (i == sel) ? cols[i] : UI_C_PN,
                    items[i], (i == sel) ? UI_C_BG : UI_WHITE, false);
            if (i == sel) {
                fb_frame(x - 2, y - 2, tw + 4, th + 4, 2, UI_WHITE);
            }
        }
        page_hint("点一下进入");
        fb_flush_rows(1, UI_ROWS);
        return;
    }

    if (page == 2) {
        /* ── 运行参数：6 行真实可调/可看项（★ v0.3.15）
         * 原来是 E001~E012 十二个编号格：只有 E001/E002 偷偷改「语音门限」，
         * 其余 10 格按下去全无反应 —— 纯空壳。现在每行都有值、能调。 */
        page_header("运行参数", UI_C_GR);
        param_draw_all(sel);
        page_hint("点 - / + 调整");
        fb_flush_rows(1, UI_ROWS);
        return;
    }

    /* ── 系统设置：6 项（★ v0.3.6 重排）──
     * 原 8 项里的「语言/磁盘/校正/MP3」是按原厂说明书抄的栏目，四项都没实现
     * （按下去只有一声 beep），商品机上等于假按钮，已删除。
     * 新增「设备自检」「电机参数」——把原来占着首页一级入口的产线自检菜单
     * 和 E001 参数表降级到这里，售后要用时仍能进。 */
    page_header("系统设置", UI_C_PU);
    /* ★ v0.3.23 文案改通俗（春哥：「蓝牙声音射检是个什么东西？设检是什么意思」）：
     *   根因其实是**字模缺「备」字**，「设备自检」渲染成怪字；顺带把六个名字
     *   换成小孩子/家长一眼能懂的说法，不装专业术语。 */
    static const char *const items[6] = { "系统升级", "蓝牙连接", "音量",
                                          "功能测试", "运行参数", "关于本机" };
    const int y0 = 44, ih = 34, gap = 4;
    for (int i = 0; i < 6; i++) {
        const int y = y0 + i * (ih + gap);
        /* ★ 固件升级项（第1项）用青色高亮，与其它设置项区分 */
        /* 选中一律琥珀金，未选中深面板 —— 原来第 1 项单独用青色，
         * 永远像个"已选中"的项，六项看着不在一个体系里。 */
        const uint16_t box_c = (i == sel) ? UI_C_TL : UI_C_PN;
        ui_fb_round(10, y, UI_W - 20, ih, 10, box_c);
        fb_text(22, y + 9, items[i], (i == sel) ? UI_C_BG : UI_WHITE);
        if (i == 2) {
            /* ★ v0.3.14 声音行内调速（春哥：「音量要有个调节的地方，太大了好吵」）：
             *   行右侧直接 - [35%] +，点一下改 10% 并立即试听，不用进二级页。 */
            set_vol_row(y, i == sel, box_c);
        } else {
            fb_text(UI_W - 4 * ASCII_ADVANCE - 16, y + 9, ">", UI_GRAY);
        }
    }
    page_hint("点一下进入");
    fb_flush_rows(1, UI_ROWS);
}

/* ═══════════════════════════════════════════════════════════════════
 * ★ v0.27.0 固件升级页（系统设置 →「固件升级」→ K3 进入）
 *   一屏说明清楚：WiFi 状态 / OTA 地址 / 升级状态 / 按键操作
 *   升级动作由 main 在 K3 确认后调用 wifi_ota_start()，本页只负责显示。
 *   配网不在面板做（触摸不可用+仅3物理键）：手机 BLE 发 `WIFI <ssid> <pass>`。
 * ═══════════════════════════════════════════════════════════════════ */
void ui_ota_open(void)
{
    if (!s_ready) {
        return;
    }
    fb_init_once();
    if (s_fb == NULL) {
        return;
    }
    ui_ota_show(NULL, NULL, 0, false);
}

/* ★ v0.29.3 扫码直连重做（2026-11-25）：
 *   二维码改成「标准 WiFi 分享格式」WIFI:T:WPA;S:HONZO-SETUP;P:12345678;;
 *   → 手机「系统相机/扫码器」一扫直接弹「连接此WiFi」，点一下就连上热点，
 *     captive portal 自动弹配网页。微信「扫一扫」不认 WIFI: 格式（只显示文本），
 *     故下面仍大字印热点名+密码作手动兜底——双保险。
 *   注意：必须用手机系统相机扫，不要用微信扫。 */
void ui_prov_show(void)
{
    if (!s_ready || s_fb == NULL) {
        return;
    }
    fb_clear(UI_C_BG);
    page_header("扫码配网", UI_C_TL);

    /* ① 大二维码：33x33，scale=3 → 99px，居中；一扫直连热点 */
    const int scale = 3;
    const int qrpx = PROV_QR_SIZE * scale;
    const int x0 = (UI_W - qrpx) / 2, y0 = 46;
    fb_box(x0 - 5, y0 - 5, qrpx + 10, qrpx + 10, 0xFFFF);   /* 白底+静区 */
    for (int r = 0; r < PROV_QR_SIZE; r++) {
        for (int c = 0; c < PROV_QR_SIZE; c++) {
            if (prov_qr_bits[r][c]) {
                fb_box(x0 + c * scale, y0 + r * scale, scale, scale, 0x0000);
            }
        }
    }
    /* ② 提示：用手机相机扫，一扫直连 */
    fb_text((UI_W - text_w("相机扫一扫直连热点")) / 2, 152, "相机扫一扫直连热点", UI_C_TL);

    /* ③ 手动兜底：热点名+密码大字（微信扫不出时用） */
    fb_text(10, 174, "2. 热点名", UI_WHITE);
    fb_box(10, 190, UI_W - 20, 24, UI_C_PN);
    fb_text((UI_W - text_w("HONZO-SETUP")) / 2, 194, "HONZO-SETUP", UI_C_TL);
    fb_text(10, 218, "3. 密码", UI_WHITE);
    fb_box(10, 234, UI_W - 20, 24, UI_C_PN);
    fb_text((UI_W - text_w("12345678")) / 2, 238, "12345678", UI_WHITE);
    fb_text(8, 264, "连上自动弹网页", UI_C_TL);
    fb_text(8, 286, "微信扫不出 手动连热点", UI_GRAY);
    fb_flush_rows(1, UI_ROWS);
}

/* v0.3.10 删除 ota_big_button()：WiFi 升级通道关闭后升级页不再有按钮，
 *   BLE OTA 由客户端发起，屏只显示状态。留着就是死代码。 */

void ui_ota_show(const char *wifi_stat, const char *ota_stat,
                 int percent, bool confirm)
{
    if (!s_ready || s_fb == NULL) {
        return;
    }
    (void)confirm;                     /* v0.3.10：不再有二次确认按钮，参数保留兼容 */
    fb_clear(UI_C_BG);
    page_header("系统升级", UI_C_TL);

    /* ① 链路状态（这个参数现在装的是蓝牙状态） */
    fb_text(10, 46, "蓝牙", UI_C_TL);
    fb_text(52, 46, wifi_stat ? wifi_stat : "未连接", UI_WHITE);

    /* ② 说明卡：BLE OTA 由客户端发起，屏上不需要按钮。
     *   ★ v0.3.10：原来这里是「开始升级」大按钮 + 「扫码配网」按钮，
     *     WiFi 通道关掉后两个都没意义了，改成三行说明，占同样高度不留空洞。
     *   ★ 文案只能用字库实有的字（可/发/送/即/勿/断/时/要 都没有）——
     *     逐字核过 ui_font_cn.c 的字集。 */
    ui_fb_round(12, 74, UI_W - 24, 104, 10, UI_C_PN);
    fb_text(24, 88,  "蓝牙升级", UI_C_TL);
    fb_text(24, 114, "手机 App 连上后", UI_WHITE);
    fb_text(24, 140, "选择固件 点升级", UI_WHITE);

    /* ③ 状态 + 进度条（BLE 通道目前不报进度，percent<0 时不画） */
    fb_text(10, 192, ota_stat ? ota_stat : "待机", UI_WHITE);
    if (percent >= 0) {
        ui_progress(9, (uint8_t)percent, UI_C_TL, UI_C_PN);
    }

    /* ④ 底部按键条：只剩返回（中键给个提示音，见 main.c） */
    page_keys("返回", NULL, NULL);
    fb_flush_rows(1, UI_ROWS);
}

/* ═══════════════════════════════════════════════════════════════════
 * v0.3.43 音频检测页：6 段声音逐段试听（诊断播放杂音来源）
 *
 * 入口：语音测试页长按 K2（原「试听停车」移到这里当段 4）。
 * 操作：点某一行 = 播该段一次，可反复点；K1/K2 上下切段；K3/抬头返回。
 * 文案：中文字全部逐字核对过 ui_font_cn.c（"低/噪/沙/弦/段"等缺字已规避），
 *       技术含义用 ASCII 副标签表达，工程师一眼能对上底层段号。
 * 布局：页头 20~40，6 行 y=48+i*40（每行 36 高，底 284），底部 hint 300。
 * ═══════════════════════════════════════════════════════════════════ */

/* 段顺序与 voice_diag_play(seg) 一致：0~3 纯音/静音，4/5 真实语音 */
static const char *const k_ad_cn[6] = {
    "静零", "零", "低音", "大音", "停车", "运行"
};
static const char *const k_ad_en[6] = {
    "AMP MUTE", "DAC ZERO", "1k -32dB", "1k -12dB", "VOICE STOP", "VOICE RUN"
};
static int s_ad_sel = -1;                   /* 当前高亮段（-1 无） */

static void ad_draw_row(int i, bool hi)
{
    const int y = 48 + i * 40;
    fb_box(6, y, 228, 36, hi ? UI_C_TL : UI_C_PN);
    fb_text(14, y + 3, k_ad_cn[i], hi ? UI_C_BG : UI_WHITE);
    fb_text(96, y + 5, k_ad_en[i], hi ? UI_C_BG : UI_GRAY);
    if (hi) {
        fb_frame(4, y - 2, 232, 40, 2, UI_WHITE);
    }
}

void ui_audiodiag_open(int sel)
{
    if (!s_ready || s_fb == NULL) {
        return;
    }
    if (sel < 0 || sel > 5) {
        sel = 0;
    }
    s_ad_sel = sel;
    fb_clear(UI_C_BG);
    page_header("音频检测", UI_C_TL);
    for (int i = 0; i < 6; i++) {
        ad_draw_row(i, (i == sel));
    }
    page_hint("点行播放 再听");
    fb_flush_rows(0, UI_ROWS);
}

void ui_audiodiag_line(int sel)
{
    if (sel < 0 || sel > 5 || s_fb == NULL) {
        return;
    }
    if (s_ad_sel == sel) {
        return;
    }
    if (s_ad_sel >= 0) {
        ad_draw_row(s_ad_sel, false);       /* 旧行恢复常态 */
    }
    ad_draw_row(sel, true);
    s_ad_sel = sel;
    fb_flush_rows(2, 15);                   /* y=48..300 → row 2~14 */
}

/* ═══════════════════════════════════════════════════════════════════
 * v0.13.0 语音测试页（内置测试 →「语音」→ KEY3 进入）
 *
 * 一页验三条链路：麦克风（电平条实时跳）→ 识别（8 词格高亮+大词框）
 * → 功放喇叭（命中后回读命令词，voice.c VOICE_ECHO_CLIP）。
 *
 * 刷新策略（遵守 v0.9.0 教训：绝不整屏重画）：
 *   open 整屏画一次（1.3s）；tick 每 150ms 只刷三带：
 *     rows 2~3  电平数值+电平条（每 tick 必刷）
 *     rows 4~12 大词框+8 词格（命中/高亮过期才刷）
 *     row  13   统计行（计数变化才刷）
 * ═══════════════════════════════════════════════════════════════════ */

/* 词表与 voice_kws.c k_acts[] 顺序一一对应（下标即 voice_last_word_idx()） */
static const char *const k_vt_words[8] = { "急停", "停车", "前进", "后退",
                                           "左转", "右转", "加速", "减速" };
static const uint16_t k_vt_cols[8] = { UI_C_RD, UI_C_OR, UI_C_GR, UI_C_BL,
                                       UI_C_TL, UI_C_TL, UI_C_YE, UI_C_YE };

#define VT_GX   6
#define VT_GY   150
#define VT_SX   58
#define VT_SY   62
#define VT_TW   54
#define VT_TH   54

static int      s_vt_hl = -1;                    /* 当前高亮格子（-1 无） */
static uint32_t s_vt_hl_until;                   /* 高亮截止时刻 */
static uint32_t s_vt_seen_heard;                 /* 上次见到的 heard 计数 */
static uint32_t s_vt_seen_matched;
static int      s_vt_seen_thr;                   /* 上次见到的门限 */
static int      s_vt_seen_tmpl;                  /* 上次见到的模板总数 */
static int      s_vt_seen_k1 = -1;               /* 上次见到的 K1 原始电平 */
static int      s_vt_seen_k2 = -1;               /* 上次见到的 K2 原始电平 */
static int      s_vt_seen_k3 = -1;               /* 上次见到的 K3 原始电平 */
static int      s_vt_seen_tmpl = -1;             /* 上次见到的模板总数 */
static int      s_vt_seen_idx = -2;              /* -2 = 强制首刷 */
static float    s_vt_db;                         /* 最近一帧 ln 能量（tick 间传递） */
static float    s_vt_floor;                      /* 最近一帧噪声底（ln 能量） */
static float    s_vt_l, s_vt_r;                  /* v0.13.6 最近窗口左右声道 ln 能量 */
static uint8_t  s_vt_log;                        /* 串口日志节拍 */
static uint32_t s_vt_loud_until;                 /* 「听到声音」显示截止时刻 */
static bool     s_vt_loud;                       /* 上一 tick 的响亮状态（变化才重画） */
static int      s_tp_act = -1, s_tp_slot = -1, s_tp_phase = -1;   /* 训练画面上次渲染的状态 */
static bool     s_vt_was_training;               /* 上一 tick 是否在训练（用于训练结束整页重画） */

/* ★ v0.3.48 一键试听按钮：画在网格下方 y268~298，点一下播 11 词。
 *   播报中显示"播放中…"防连点误以为没反应。 */
static void vt_draw_sayall_btn(void)
{
    const bool busy = voice_say_all_busy();
    fb_box(6, 268, 228, 30, UI_C_BG);          /* 先清旧框 */
    fb_tile(6, 268, 228, 30, busy ? UI_C_RD : UI_C_GR,
            busy ? "播放中" : "点下方 听11词",
            UI_C_BG, false);
}

static void vt_draw_big(void)
{
    fb_box(26, 82, 188, 52, UI_C_BG);            /* 先清掉旧框线残影 */
    const bool loud = (int32_t)(xTaskGetTickCount() - s_vt_loud_until) < 0;
    const char *w;
    uint16_t c, fg, fr;
    if (s_vt_hl >= 0) {                          /* ① 识别命中：显示命令词 */
        w = k_vt_words[s_vt_hl];  c = k_vt_cols[s_vt_hl];  fg = UI_C_BG;  fr = UI_WHITE;
    } else if (loud) {                           /* ② 没模板也给反馈：麦克风听到声音 */
        w = "听到声音";         c = UI_C_GR;              fg = UI_C_BG;  fr = UI_C_GR;
    } else {                                     /* ③ 安静待机 */
        w = "请说命令词";       c = UI_C_PN;              fg = UI_WHITE; fr = UI_GRAY;
    }
    fb_box(30, 86, 180, 44, c);
    fb_frame(28, 84, 184, 48, 2, fr);
    fb_text(30 + (180 - text_w(w)) / 2, 86 + (44 - UI_TEXT_H) / 2, w, fg);
}

static void vt_draw_grid(void)
{
    fb_box(0, VT_GY - 4, UI_W, 2 * VT_SY + 8, UI_C_BG);   /* 清格子带（含旧高亮框） */
    for (int i = 0; i < 8; i++) {
        const int x = VT_GX + (i % 4) * VT_SX;
        const int y = VT_GY + (i / 4) * VT_SY;
        const bool hl = (i == s_vt_hl);
        fb_tile(x, y, VT_TW, VT_TH, hl ? k_vt_cols[i] : UI_C_PN,
                k_vt_words[i], hl ? UI_C_BG : UI_WHITE, false);
        if (hl) {
            fb_frame(x - 2, y - 2, VT_TW + 4, VT_TH + 4, 2, UI_WHITE);
        }
    }
}

static void vt_draw_mic(void)
{
    const float db    = voice_live_db();
    const float floor = voice_noise_floor();
    s_vt_db    = db;                             /* 留给 tick 判「听到声音」 */
    s_vt_floor = floor;
    fb_box(0, 44, UI_W, 32, UI_C_BG);            /* 清 rows 2~3 内容区 */
    /* ★ v0.14.1：不再分左右（已实测确认麦克风在左 slot：安静 rms15/说话 rms262，
     *   右路是空的），改成「左能量 + 窗口峰值」。峰值是纯数字铁证：
     *   安静约 30~60，对着说话 300~900，敲外壳 2000+ —— 不用接喇叭也能一眼判定麦克风活没活。
     *   旧版只显示左/右两个 ln 值，用户根本分不清"数值小"是麦克风哑了还是增益低。 */
    float l_db = 0.0f, r_db = 0.0f;
    int32_t l_pk = 0, r_pk = 0;
    bsp_audio_mic_lr_stats(&l_db, &r_db, &l_pk, &r_pk);
    s_vt_l = l_db;  s_vt_r = r_db;               /* 留给 tick 打日志 */
    /* KWS 没跑（底与实时值全 0）= 采集任务没起来，此时任何"绿条"都没有意义，必须标示出来 */
    const bool kws_on = (db > 0.001f) || (floor > 0.001f);
    char t[32];
    if (kws_on) {
        snprintf(t, sizeof(t), "左%.1f 峰%ld 底%.1f",
                 (double)l_db, (long)l_pk, (double)floor);
    } else {
        snprintf(t, sizeof(t), "左%.1f 峰%ld 底--",
                 (double)l_db, (long)l_pk);
    }
    fb_text(6, 46, t, UI_WHITE);
    /* ★ v0.13.4 相对刻度：条显示「高出噪声底多少」（0~6ln 映射 0~100%），
     * 绿 = 超过 VAD 触发门限（底 + KWS_VAD_ON_DB），与识别引擎完全一致。
     * 旧版用绝对刻度（4→18），本板麦克风信号弱、说话只有 9，永远不够 12 ⇒
     * 明明 VAD 能触发，条上却看不出——误判成"没听到"。 */
    const float rel = kws_on ? (db - floor) : (l_db - 5.0f);
    int pct = (int)(rel * 100.0f / 6.0f);
    if (pct < 0) { pct = 0; }
    if (pct > 100) { pct = 100; }
    fb_frame(6, 62, UI_W - 12, 12, 1, UI_GRAY);
    if (pct > 0) {
        fb_box(7, 63, (UI_W - 14) * pct / 100, 10,
               (kws_on && rel > KWS_VAD_ON_DB) ? UI_C_GR : UI_C_TL);
    }
}

void ui_voice_test_open(void)
{
    if (!s_ready) {
        return;
    }
    fb_init_once();
    if (s_fb == NULL) {
        return;
    }
    s_vt_hl = -1;
    s_vt_seen_idx = -2;
    s_vt_seen_heard = 0xFFFFFFFFUL;              /* 强制 tick 首刷统计 */
    s_vt_seen_matched = 0xFFFFFFFFUL;
    s_vt_seen_thr = -1;
    s_tp_act = s_tp_slot = s_tp_phase = -1;      /* 强制训练画面首次也重画 */
    s_vt_was_training = false;

    fb_clear(UI_C_BG);
    page_header("语音测试", UI_C_TL);
    vt_draw_big();
    vt_draw_grid();
    /* ★ v0.3.4 原来放在 136，正压在大词框(82~134)与网格清带(146 起)之间的 12px 缝里，
     *   16px 字被吃掉下半截。挪到网格下方 280（网格底 266 < 280 < 按键条 298）。 */
    /* ★ v0.3.48 一键试听按钮（y268~298）：点一下后台依次播 11 词，验证播报噪音。
     *   与上方"开始训练"区彻底分开，春哥不用进三层菜单/不用物理键。 */
    vt_draw_sayall_btn();
    page_hint("点上方训练 · 点下方听11词 · 右上返回");
    fb_flush_rows(0, UI_ROWS);
}

/**
 * @brief 训练过程引导画面（★ v0.14.2）
 *
 * @details 为什么必须上屏：本机**没接喇叭**，训练原本靠 beep 提示"该说了"，
 *          用户在屏幕前根本听不到 ⇒ 每一遍都 3s 超时作废 ⇒ 24 遍全废，
 *          最后"训练完了却一个词都认不出"，看起来像识别算法不行，其实是没采到样本。
 *          这里把「第几个词 / 第几遍 / 现在请说 / 采到几帧」全画在屏上，
 *          完全不需要声音提示。
 */
static int vt_draw_train(void)
{
    kws_train_state_t ts;
    voice_kws_train_state(&ts);
    if (!ts.training) {
        return 0;
    }
    /* 只在状态变化时重画，避免 150ms 一遍整块刷屏（SPI 也累）。
     * 状态量放文件作用域，ui_voice_test_open() 里能重置。 */
    if (ts.act == s_tp_act && ts.slot == s_tp_slot && ts.phase == s_tp_phase) {
        return 1;
    }
    s_tp_act = ts.act;  s_tp_slot = ts.slot;  s_tp_phase = ts.phase;

    char buf[40];
    fb_box(0, 42, UI_W, 226, UI_C_BG);

    snprintf(buf, sizeof(buf), "训练 %d/%d", ts.act + 1, voice_kws_action_count());
    fb_text(6, 44, buf, UI_C_TL);

    fb_tile(20, 70, 200, 56, UI_C_PN, voice_kws_action_name(ts.act), UI_WHITE, false);

    snprintf(buf, sizeof(buf), "第 %d 遍 / %d", ts.slot + 1, KWS_TMPL_PER_ACT);
    fb_text(6, 136, buf, UI_WHITE);

    const char    *st;
    uint16_t       c;
    if (ts.phase == 0) {
        st = "就绪";      c = UI_GRAY;
    } else if (ts.phase == 1) {
        st = "请说";      c = UI_C_GR;
    } else if (ts.phase == 2) {
        st = "听到";      c = UI_C_GR;
    } else {
        st = "无语音";    c = UI_C_RD;
    }
    fb_tile(40, 164, 160, 44, c, st, UI_C_BG, false);

    if (ts.phase == 2) {
        snprintf(buf, sizeof(buf), "%d 帧", ts.frames);
        fb_text(6, 216, buf, UI_GRAY);
    }
    /* ★ v0.3.18 总进度：模板是每训完一个动作就落盘的（见 voice_kws.c），
     *   所以这里显示的是「已经安全存进 flash 的模板数」——
     *   中途按 K3 取消也不会归零，用户能自己判断还差几个词。 */
    {
        int done = 0;
        const int acts = voice_kws_action_count();
        for (int i = 0; i < acts; i++) {
            done += voice_kws_tmpl_of(i);
        }
        snprintf(buf, sizeof(buf), "已存 %d/%d", done, acts * KWS_TMPL_PER_ACT);
        fb_text(150, 216, buf, UI_C_TL);
    }
    /* ★ v0.3.46 触摸也能取消（春哥全程用触摸屏）：点大框=取消训练。 */
    fb_text(6, 240, "点上方=取消", UI_GRAY);
    fb_flush_rows(2, 13);
    return 1;
}

void ui_voice_test_tick(void)
{
    /* ★ v0.13.2：开机首屏绘制期间（g_lcd_diag_active=true）绝不允许 tick 插手！
     * v0.13.1 病根：语音测试页作首屏后，ui_task 150ms tick 与开机任务的
     * 整屏绘制（1.3s+）并发位拆同一组 SPI 引脚 ⇒ 字节流交错 ⇒ 面板收到
     * 乱码命令（花屏），若混入 DISPOFF/SLPIN 类命令则永久黑屏（只能断电）。
     * 旧首屏 ui_home 没事是因为 ui_task 的 1s 状态条段有 g_lcd_diag_active 守卫，
     * 而语音分支是新加的，把这条守卫漏了。 */
    if (g_lcd_diag_active || !s_ready || s_fb == NULL) {
        return;
    }

    /* ★ v0.14.2 训练期间接管整屏：不刷电平/命中，避免和训练引导抢同一帧。
     *   训练结束的那一拍整页重画一次，把「训练 3/8」之类残留清掉。 */
    if (vt_draw_train()) {
        s_vt_was_training = true;
        return;
    }
    if (s_vt_was_training) {
        s_vt_was_training = false;
        ui_voice_test_open();
        return;
    }

    /* ★ v0.3.48 一键试听按钮状态：busy 变化时重画（播放中→播放完自动还原） */
    {
        static bool s_last_sayall_busy = false;
        const bool now_busy = voice_say_all_busy();
        if (now_busy != s_last_sayall_busy) {
            s_last_sayall_busy = now_busy;
            vt_draw_sayall_btn();
            fb_flush_rows(13, UI_ROWS);   /* y268~298 = row 13~14 */
        }
    }

    /* ① 电平（每 tick 必刷，150ms 一格足够跟手） */
    vt_draw_mic();
    fb_flush_rows(2, 4);

    /* ①b 串口同步输出左右声道（约 2s 一行）：我不在屏前也能判读 */
    if (++s_vt_log >= 13) {
        s_vt_log = 0;
        ESP_LOGW(TAG, "@@VT 左%.1f 右%.1f 底%.1f 帧%.1f",
                 (double)s_vt_l, (double)s_vt_r, (double)s_vt_floor, (double)s_vt_db);
    }

    /* ② 「听到声音」反馈：说话区间（>12，见 KWS_VAD 注释）续命 600ms，
     *    状态翻转才重画大词框——没训练模板时用户也能立刻看到麦克风活着 */
    bool mid = false;
    if (s_vt_db > s_vt_floor + KWS_VAD_ON_DB) {
        s_vt_loud_until = xTaskGetTickCount() + pdMS_TO_TICKS(600);
    }
    const bool loud_now = (int32_t)(xTaskGetTickCount() - s_vt_loud_until) < 0;
    if (loud_now != s_vt_loud) {
        s_vt_loud = loud_now;
        mid = true;
    }

    /* ③ 命中高亮（heard 计数变 = 新命中，含同词连喊） */
    voice_stats_t st;
    voice_stats(&st);
    const int idx = voice_last_word_idx();
    if (st.heard != s_vt_seen_heard || idx != s_vt_seen_idx) {
        s_vt_seen_heard = st.heard;
        s_vt_seen_idx = idx;
        if (idx >= 0 && idx < 8) {
            s_vt_hl = idx;
            s_vt_hl_until = xTaskGetTickCount() + pdMS_TO_TICKS(2500);
            mid = true;
        }
    }
    if (s_vt_hl >= 0 && (int32_t)(xTaskGetTickCount() - s_vt_hl_until) > 0) {
        s_vt_hl = -1;
        mid = true;
    }
    if (mid) {
        vt_draw_big();
        vt_draw_grid();
        fb_flush_rows(4, 13);
    }

    /* ④ 统计行（计数/门限/模板数/按键电平变化才刷；KEY1 长按训完后立刻能看到 24/24） */
    const int thr = voice_kws_get_thresh();
    int tm = 0;
    for (int i = 0; i < voice_kws_action_count(); i++) {
        tm += voice_kws_tmpl_of(i);
    }
    /* ★ v0.14.4 按键原始电平上屏：K1/K2 疑似硬件问题，直接把 gpio 电平画出来，
     * 按下=0 松开=1，用户自己按键自己看，不再依赖串口抓取窗口同步。 */
    const int k1 = gpio_get_level((gpio_num_t)PIN_KEY_1);
    const int k2 = gpio_get_level((gpio_num_t)PIN_KEY_2);
    const int k3 = gpio_get_level((gpio_num_t)PIN_KEY_PWR);   /* 电源键读回（D56：MCU_KEY 经 BAV70 隔离） */
    if (st.matched != s_vt_seen_matched || thr != s_vt_seen_thr || tm != s_vt_seen_tmpl ||
        k1 != s_vt_seen_k1 || k2 != s_vt_seen_k2 || k3 != s_vt_seen_k3) {
        s_vt_seen_matched = st.matched;
        s_vt_seen_thr = thr;
        s_vt_seen_tmpl = tm;
        s_vt_seen_k1 = k1;
        s_vt_seen_k2 = k2;
        s_vt_seen_k3 = k3;
        char t[56];
        snprintf(t, sizeof(t), "听%lu 中%lu 模%d 门限%d K%d%d%d",
                 (unsigned long)st.heard, (unsigned long)st.matched, tm, thr, k1, k2, k3);
        fb_box(0, 262, UI_W, 18, UI_C_BG);
        fb_text(6, 264, t, UI_GRAY);
        fb_flush_rows(13, 14);
    }
}

void ui_message(const char *l1, const char *l2, uint16_t fg)
{
    /* ★ 不再 %-20s 补空格：中文 UTF-8 一字 3 字节，按字符数补齐会算错宽度，
     *   而且背景是整行填充，不补也不会露出上一行的残影。 */
    char buf[32];
    ui_text_line(7, "", fg, UI_BLACK);
    snprintf(buf, sizeof(buf), "%s", l1 ? l1 : "");
    ui_text_line(8, buf, fg, UI_BLACK);
    snprintf(buf, sizeof(buf), "%s", l2 ? l2 : "");
    ui_text_line(9, buf, fg, UI_BLACK);
}

void ui_progress(int row, uint8_t percent, uint16_t fg, uint16_t bg)
{
    if (!s_ready || row < 0 || row >= UI_ROWS) {
        return;
    }
    if (percent > 100) {
        percent = 100;
    }
    fill(s_line_buf, UI_W * UI_LINE_H, bg);
    rect(s_line_buf, UI_W, UI_W, UI_LINE_H, 4, 6, (UI_W - 8) * percent / 100, UI_LINE_H - 12, fg);
    flush_line(row);
}

/* ★ 屏诊断接管标志：true = 诊断代码已接管 LCD（释放了 esp_lcd 对象），
 * ui_task 必须停止刷屏，否则与诊断抢总线必崩。
 * 🔴 必须定义在 #if LCD_DIAG_ON_BOOT 之外：main.c 的 ui_task 无条件引用它，
 *    诊断被关掉（量产）时若定义跟着一起消失 → 链接期 undefined reference。 */
volatile bool g_lcd_diag_active = false;

/* ───────── 屏诊断模式（只在 LCD_DIAG_ON_BOOT=1 时编进去） ───────── */

#if LCD_DIAG_ON_BOOT
/**
 * @brief 屏点亮的最小闭环验证：整屏刷 6 种纯色循环，每屏打一行日志
 *
 * 用途：把"软件到底有没有把像素送出去"和"屏有没有接收到"彻底分开。
 *   · 日志每屏一行，说明 draw_bitmap 确实被调用且返回 OK
 *   · 屏上若能看到颜色变化 → SPI/DC/初始化全通，问题只在 UI 逻辑
 *   · 屏上始终全黑 / 灰白 → 硬件：屏逻辑电(3V3@J15A.9)、FPC、或 SPI 走线
 *
 * @note 不返回。诊断完把 app_config.h 的 LCD_DIAG_ON_BOOT 改回 0 重烧。
 */
void ui_lcd_diag(void)
{
    typedef struct { uint16_t c; const char *n; } diag_t;
    static const diag_t seq[] = {
        { UI_WHITE,  "WHITE"  },   /* 全白最容易看见，先排除"背光有了但液晶没动" */
        { UI_RED,    "RED"    },
        { UI_GREEN,  "GREEN"  },
        { UI_BLUE,   "BLUE"   },
        { UI_BLACK,  "BLACK"  },
        { UI_YELLOW, "YELLOW" },
    };
    const int n = (int)(sizeof(seq) / sizeof(seq[0]));
    uint32_t round = 0;

    ESP_LOGW(TAG, "==== 屏诊断模式：%d 色循环，每色 %d ms ====", n, LCD_DIAG_HOLD_MS);
    ESP_LOGW(TAG, "若屏上能看到颜色变化 = 屏通；始终黑/灰白 = 硬件问题");

    while (1) {
        round++;
        for (int i = 0; i < n; i++) {
            uint32_t before = s_draw_err;
            ui_clear(seq[i].c);
            ESP_LOGW(TAG, "DIAG 第%u轮 %d/%d = %s（绘制失败累计 %u）",
                     (unsigned)round, i + 1, n, seq[i].n, (unsigned)s_draw_err);
            if (s_draw_err != before) {
                ESP_LOGE(TAG, "  ↑ 本屏有 %u 次 SPI 传输失败", (unsigned)(s_draw_err - before));
            }
            vTaskDelay(pdMS_TO_TICKS(LCD_DIAG_HOLD_MS));
        }
    }
}

/* ───────── 裸 SPI 屏诊断（绕开 esp_lcd，手动控 DC，1MHz 慢速） ─────────
 *
 * 背景：esp_lcd 全链路报 OK（0 失败）但屏全黑。
 * 本函数用最接近厂商例程的写法重发一遍初始化，排除 esp_lcd 封装层问题：
 *   - 手动拉 DC（命令=0 / 数据=1），不复用任何 esp_lcd 对象
 *   - 1MHz 慢速，任何时序都满足
 *   - SWRESET → SLPOUT 全延时拉满（200/150ms）
 * 自动扫描 4 种组合：mode0/mode3 × INVON/INVOFF，每种刷 白→红→绿→蓝 各 2.5s。
 * 屏上出现哪种颜色 = 对应组合有效；始终黑 = 硬件（供电/排线/屏）问题。 */
#define RAW_CMD_SWRESET 0x01
#define RAW_CMD_SLPOUT  0x11
#define RAW_CMD_NORON   0x13
#define RAW_CMD_INVOFF  0x20
#define RAW_CMD_INVON   0x21
#define RAW_CMD_MADCTL  0x36
#define RAW_CMD_COLMOD  0x3A
#define RAW_CMD_CASET   0x2A
#define RAW_CMD_RASET   0x2B
#define RAW_CMD_RAMWR   0x2C
#define RAW_CMD_DISPON  0x29

static spi_device_handle_t s_raw_spi;

static esp_err_t raw_bus_add(int mode)
{
    if (s_raw_spi != NULL) {
        spi_bus_remove_device(s_raw_spi);
        s_raw_spi = NULL;
    }
    spi_device_interface_config_t devcfg = {
        .clock_speed_hz = 1000000,      /* 1MHz：慢速排除时序余量问题 */
        .mode           = mode,
        .spics_io_num   = -1,           /* 屏 CS 硬件接 GND */
        .queue_size     = 4,
    };
    return spi_bus_add_device(SPI2_HOST, &devcfg, &s_raw_spi);
}

static void raw_write(uint8_t cmd, const uint8_t *data, int len)
{
    static uint8_t cmd_byte;            /* static：保证 DMA 可访问 */
    static uint8_t param[8];
    spi_transaction_t t = { 0 };

    cmd_byte = cmd;
    t.length = 8;
    t.tx_buffer = &cmd_byte;
    gpio_set_level(PIN_LCD_DC, 0);      /* DC=0 → 命令 */
    spi_device_polling_transmit(s_raw_spi, &t);

    if (len > 0 && data != NULL) {
        memcpy(param, data, len);
        t.length = len * 8;
        t.tx_buffer = param;
        gpio_set_level(PIN_LCD_DC, 1);  /* DC=1 → 数据 */
        spi_device_polling_transmit(s_raw_spi, &t);
    }
}

static void __attribute__((unused)) raw_fill_screen(uint16_t color)
{
    static const uint8_t caset[4] = { 0, 0, 0, 239 };         /* 0~239 */
    static const uint8_t raset[4] = { 0, 0, 0x01, 0x3F };     /* 0~319 */
    raw_write(RAW_CMD_CASET, caset, 4);
    raw_write(RAW_CMD_RASET, raset, 4);
    raw_write(RAW_CMD_RAMWR, NULL, 0);
    for (int row = 0; row < UI_H; row += UI_LINE_H) {
        fill(s_line_buf, UI_W * UI_LINE_H, color);
        spi_transaction_t t = {
            .length = sizeof(s_line_buf) * 8,
            .tx_buffer = s_line_buf,    /* 静态数组，天然 4 字节对齐 */
        };
        gpio_set_level(PIN_LCD_DC, 1);
        spi_device_polling_transmit(s_raw_spi, &t);
    }
}


/* ═══════════════════════════════════════════════════════════════════
 * ★ v0.2.23j：硬件 SPI 彩条诊断（不接管引脚、不释放总线、不发任何
 *   复位/初始化命令）
 *
 * 为什么单独做这一版：前面所有诊断都用 BB 位拆（GPIO 逐位模拟 SPI），
 * 时序靠软件延时，存在"波形不标准"的隐含风险。而 08:36 唯一一次白屏
 * 用的是 esp_lcd 官方硬件 SPI 驱动——本函数就是完全回到那条路径：
 * 只调 ui_clear()（内部 esp_lcd_panel_draw_bitmap），一个字节都不自己拼。
 *
 * 附带好处：硬件 SPI 全屏填充仅 ~0.03s（BB 慢速要 6s），负载脉冲时间
 * 缩短 200 倍，对电源冲击最小，最不容易触发塌电复位。
 *
 * 四色循环：白 → 红 → 绿 → 蓝，每色 3s，无限循环（不返回）。
 * ═══════════════════════════════════════════════════════════════════ */
void ui_lcd_hw_diag(void)
{
    if (!s_ready) {
        ESP_LOGE(TAG, "@@HW 屏未就绪 s_ready=false，无法诊断");
        return;
    }
    g_lcd_diag_active = true;      /* 只停 ui_task 刷屏，不动总线/引脚 */
    backlight_set(30);
    ESP_LOGW(TAG, "@@HW 硬件SPI彩条循环启动 背光30%%");

    static const uint16_t hw_c[4] = { UI_WHITE, UI_RED, UI_GREEN, UI_BLUE };
    static const char *hw_n[4]    = { "白", "红", "绿", "蓝" };
    int i = 0;
    while (1) {
        ui_clear(hw_c[i]);
        ESP_LOGW(TAG, "@@HW %s 全屏完成 VBAT=%u mV", hw_n[i],
                 (unsigned)bsp_power_vbat_mv());
        i = (i + 1) & 3;
        vTaskDelay(pdMS_TO_TICKS(3000));
    }
}

void ui_lcd_raw_diag(void)
{
    g_lcd_diag_active = true;           /* 先挂标志，ui_task 立即停刷 */
    lcd_close();                        /* 先释放 esp_lcd 对象，让出总线与 DC */
    spi_bus_free(SPI2_HOST);            /* 释放 SPI 总线，41/42 交还普通 GPIO */

    /* 硬件 SPI3（从未用过的外设实例）1MHz mode0 —— 慢速保证时序余量 */
    spi_bus_config_t buscfg = {
        .mosi_io_num     = PIN_LCD_MOSI,
        .miso_io_num     = -1,
        .sclk_io_num     = PIN_LCD_SCLK,
        .quadwp_io_num   = -1,
        .quadhd_io_num   = -1,
        /* 🔴 必须按 RGB666 的 3 字节/像素算：厂家 COLMOD=0x06，一行
         * 240×20 像素 = 14400 B。原来按 RGB565 的 2 字节给 9600，
         * esp_lcd_panel_io_tx_color 会因超过 max_transfer_sz 直接返回
         * ESP_ERR_INVALID_ARG —— 数据一个字节都发不出去。 */
        .max_transfer_sz = UI_W * UI_LINE_H * 3,
    };
    ESP_ERROR_CHECK(spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO));
    gpio_config_t io_dc = {
        .pin_bit_mask = 1ULL << PIN_LCD_DC,
        .mode = GPIO_MODE_INPUT_OUTPUT,
    };
    gpio_config(&io_dc);
    esp_err_t rba = raw_bus_add(0);
    ESP_ERROR_CHECK(rba);

    const uint8_t colmod = 0x55;

    /* ── v0.2.23f：ui_init 已在开机跑过（LCD_DIAG_ONLY=0），背光已设 70%
     *（实测 76% 都能存活，70% 安全），此处不再动背光。═══ */

    /* ═══════════════════════════════════════════════════════════
     * 判定循环 v3（2026-11-12）——DISPON × 极性 × 填充值 三因素全覆盖
     *
     * 🔴 之前所有诊断版本的致命遗漏：SWRESET 之后【从未发过 DISPON(0x29)】，
     * 屏一直停在 display-off 态——填充全部写进了 RAM 但屏根本不在显示！
     * 这也解释了"背光亮+全黑"的自洽假象。
     *
     * 实测事实（2026-11-12 用户目视确认）：背光亮 + 面板原始态（从未写过
     * 任何东西）= 黑色 → 屏是【常黑型】（规格书写 TN 常白，实物不符）。
     *
     * 本循环每档 10s 无限重复，每档都做完整重新初始化（含 DISPON）：
     *   S1 背光关 + INVOFF + 填白(0xFFFF)   → 无光参照系
     *   S2 背光开 + INVOFF + 填白(0xFFFF)   → TN常白屏=白 / 常黑屏=黑
     *   S3 背光开 + INVOFF + 填黑(0x0000)   → TN常白屏=黑 / 常黑屏=白
     *   S4 背光开 + INVON  + 填白(0xFFFF)   → TN常白屏=黑 / 常黑屏=白
     *   S5 背光开 + INVON  + 填黑(0x0000)   → TN常白屏=白 / 常黑屏=黑
     * S2~S5 四档互补：只要命令通路+像素通路+光路任意组合能工作，
     * 必有一档显示白色。四档全黑 = 命令/像素没到面板（光路已由用户排除）。
     * ═══════════════════════════════════════════════════════════ */
    void mini_init(bool inv)
    {
        raw_write(RAW_CMD_SWRESET, NULL, 0);
        vTaskDelay(pdMS_TO_TICKS(200));
        raw_write(RAW_CMD_SLPOUT, NULL, 0);
        vTaskDelay(pdMS_TO_TICKS(255));
        raw_write(RAW_CMD_COLMOD, &colmod, 1);
        raw_write(inv ? RAW_CMD_INVON : RAW_CMD_INVOFF, NULL, 0);
        raw_write(RAW_CMD_NORON, NULL, 0);
        vTaskDelay(pdMS_TO_TICKS(15));
        raw_write(RAW_CMD_DISPON, NULL, 0);   /* ★★ 之前从未发过！ */
        vTaskDelay(pdMS_TO_TICKS(120));
    }
    (void)mini_init;   /* v0.2.9d 起垫位扫描走 BB 路径，保留 HW 实现备查 */

    /* ═══════════════════════════════════════════════════════════
     * 引脚排列穷举（2026-11-12 v4）——最后一层软件侧假设
     *
     * 已排除：MCU 输出级（读回自检 ✓）/ 网表↔手册映射 ✓ / 板内走线（通断 ✓）
     *         FPC 脚位=2014 规格书 ✓ / LRST=3.3V（万用表实测 ✓）
     *         背光正常 ⇒ 排线 10~14 脚接触良好、插入到位
     * 剩余假设：实物屏排线的脚位顺序与规格书不一致（批次/版本差异）。
     *
     * 穷举 SCL/SDA/DC 三根信号在 41/42/37 三脚上的全部 6 种排列
     * × SPI mode0/mode3 = 12 组合。每组：完整初始化（含 DISPON）
     * → 白填充 3s → 黑填充 3s（白/黑填充互补，两种屏型必有一个显白）。
     * 12 组全黑 ⇒ 排线脚位假设也排除，故障域收敛到面板本体或排线接触。
     * ═══════════════════════════════════════════════════════════ */
    spi_bus_remove_device(s_raw_spi);
    s_raw_spi = NULL;
    spi_bus_free(SPI2_HOST);
    {
        const int pins[3] = { PIN_LCD_SCLK, PIN_LCD_MOSI, PIN_LCD_DC };
        int bb_sck = pins[0], bb_sda = pins[1], bb_dc = pins[2];
        int bb_mode = 0;                          /* 0: mode0(空闲低) 1: mode3(空闲高) */

        void bb_bit(int b)
        {
            gpio_set_level(bb_sda, b);
            esp_rom_delay_us(1);
            if (bb_mode == 0) {                   /* mode0：上升沿采样 */
                gpio_set_level(bb_sck, 1);
                esp_rom_delay_us(1);
                gpio_set_level(bb_sck, 0);
                esp_rom_delay_us(1);
            } else {                              /* mode3：下降沿变化，上升沿采样 */
                gpio_set_level(bb_sck, 0);
                esp_rom_delay_us(1);
                gpio_set_level(bb_sck, 1);
                esp_rom_delay_us(1);
            }
        }
        void bb_byte(uint8_t v)
        {
            for (int i = 7; i >= 0; i--) bb_bit((v >> i) & 1);
        }
        void bb_cmd(uint8_t cmd, const uint8_t *d, int n)
        {
            gpio_set_level(bb_dc, 0);             /* DC=0 指令 */
            bb_byte(cmd);
            if (n > 0) {
                gpio_set_level(bb_dc, 1);         /* DC=1 参数/数据 */
                for (int i = 0; i < n; i++) bb_byte(d[i]);
            }
        }
        void bb_init(bool inv)
        {
            if (bb_mode == 0) gpio_set_level(bb_sck, 0);
            else              gpio_set_level(bb_sck, 1);
            bb_cmd(0x01, NULL, 0);                /* SWRESET */
            vTaskDelay(pdMS_TO_TICKS(200));
            bb_cmd(0x11, NULL, 0);                /* SLPOUT */
            vTaskDelay(pdMS_TO_TICKS(255));
            bb_cmd(0x3A, &colmod, 1);             /* COLMOD RGB565 */
            bb_cmd(0x36, (const uint8_t[]){0x00}, 1);   /* MADCTL */
            bb_cmd(inv ? 0x21 : 0x20, NULL, 0);   /* INVON/INVOFF */
            bb_cmd(0x13, NULL, 0);                /* NORON */
            vTaskDelay(pdMS_TO_TICKS(15));
            bb_cmd(0x29, NULL, 0);                /* DISPON ★必须有 */
            vTaskDelay(pdMS_TO_TICKS(120));
        }

        /* 三脚全部交回普通 GPIO（BB 用） */
        gpio_config_t bb_io = {
            .pin_bit_mask = (1ULL << PIN_LCD_SCLK) | (1ULL << PIN_LCD_MOSI)
                          | (1ULL << PIN_LCD_DC),
            .mode = GPIO_MODE_OUTPUT,
        };
        gpio_config(&bb_io);

        bb_sck = PIN_LCD_SCLK; bb_sda = PIN_LCD_MOSI; bb_dc = PIN_LCD_DC;
        bb_mode = 0;
        gpio_set_level(bb_sck, 0);                /* mode0 空闲低 */

        /* ═══ v0.2.23f：单一正确路径 + 串口命令台 ═══
         * 开机 ui_init（esp_lcd 硬件 SPI：SLPOUT/MADCTL/COLMOD 0x55/RAMCTRL
         * + INVON + DISPON）已跑过。这里不复位、不再 init、无垫位无扫描。
         * 唯一前置动作：INVOFF 归正极性（ui_init 发过 INVON，反极性下
         * 0xFFFF 显黑——归正后 W 命令 0xFFFF 真显白，所见即所得）。
         * 命令（串口发单个字母回车，不区分大小写）：
         *   W白 K黑 R红 G绿 B蓝 Y黄 C青 M紫  → 全屏填充（RGB565）
         *   I   → SWRESET+SLPOUT+COLMOD+DISPON 重初始化
         *   b<n> → 背光设为 n%（0~100）
         *   V   → VBAT / 复位原因
         *   H   → 帮助 ═══ */
        bb_cmd(0x20, NULL, 0);                    /* INVOFF：归正极性 */

        /* ── v0.2.23h：低负载彩条填充 ───────────────────────────────
         * 🔴 2026-11-12 19:10 实测（v0.2.23g）：40s 内 5 次 rst:0x15，
         * 第1轮死在「白填充完成后」、第2轮死在「白填充中途且更早」
         * ⇒ 死亡点漂移 + 越来越早 = 负载型塌电，不是软件死点。
         * 负载两个大头：① 背光 70%（5VB，主电流）② 全屏白=面板全开。
         * 本版把负载压到 1/4：背光 25% + 只填顶部 80 行彩条
         * （240×80=19200 像素，填充仅 ~1s，死亡窗口大幅缩小）。
         * 若能稳住并显彩条 ⇒ 屏活着，根因=供电能力（USB 口/Hub 限流
         * + 电池充电电流挤同一路 5V），换大电流供电即根治。*/
        backlight_set(15);
        ESP_LOGW(TAG, "@@LOWLOAD 背光15%% 灯全关 顶部80行彩条");

        void bb_band565(uint16_t c, int rows)
        {
            bb_cmd(0x2A, (const uint8_t[]){0, 0, 0, 239}, 4);        /* CASET 0~239 */
            bb_cmd(0x2B, (const uint8_t[]){0, 0, 0x00,
                                           (uint8_t)(rows - 1)}, 4); /* RASET */
            bb_cmd(0x2C, NULL, 0);                                   /* RAMWR */
            gpio_set_level(bb_dc, 1);                 /* ★像素是数据，DC=1 */
            const uint8_t hi = (uint8_t)(c >> 8), lo = (uint8_t)(c & 0xFF);
            for (int p = 0; p < UI_W * rows; p++) {
                bb_byte(hi); bb_byte(lo);
                if ((p % 512) == 0) vTaskDelay(1);    /* 喂 IDLE0/TWDT */
            }
        }

        void fill_and_log(const char *name, uint16_t c)
        {
            bb_band565(c, 80);
            ESP_LOGW(TAG, "@@FILL %s 条完成 VBAT=%u mV", name,
                     (unsigned)bsp_power_vbat_mv());
        }

        /* 顶部 80 行彩条循环：白→红→绿→蓝，各 4s，无限 */
        static const uint16_t cyc_c[4] = {0xFFFF, 0xF800, 0x07E0, 0x001F};
        static const char *cyc_n[4]    = {"白", "红", "绿", "蓝"};
        int ci = 0;
        while (1) {
            fill_and_log(cyc_n[ci], cyc_c[ci]);
            ci = (ci + 1) & 3;
            vTaskDelay(pdMS_TO_TICKS(4000));
        }
    }
}
#endif /* LCD_DIAG_ON_BOOT */

/* ═══════════════════════════════════════════════════════════════════════
 * ★ v0.22.0 公开绘制封装：给 ui_prog.c（板载编程页）用。
 * fb_* 系列是 ui.c 私有的 framebuffer 原语，这里包一层公开接口，
 * 绘制模型不变：先画进 fb，最后一次 fb_flush_rows 刷屏（不撕裂）。
 * ═══════════════════════════════════════════════════════════════════════ */
void ui_fb_begin(void)
{
    if (!s_ready) {
        return;
    }
    fb_init_once();
}

void ui_fb_clear(uint16_t color)
{
    if (!s_ready) {
        return;
    }
    fb_init_once();
    fb_clear(color);
}

void ui_fb_box(int x, int y, int w, int h, uint16_t color)
{
    fb_box(x, y, w, h, color);
}

void ui_fb_frame(int x, int y, int w, int h, int th, uint16_t color)
{
    fb_frame(x, y, w, h, th, color);
}

/* ★ v0.3.7 圆角卡片（编程机器人风格的基础图元）
 *   同类产品（Scratch / mBot / 童心制物 / LEGO Boost）的界面语言就是
 *   「深底 + 圆角彩色卡片 + 大图标」；直角方块看着像工业 HMI，不像玩具。
 *   整数实现：不用 sqrtf，四角逐行按 d²≤r² 求内缩量，r 只有 4~6，开销可忽略。 */
void ui_fb_round(int x, int y, int w, int h, int r, uint16_t color)
{
    if (w <= 0 || h <= 0) {
        return;
    }
    if (r < 1) {
        fb_box(x, y, w, h, color);
        return;
    }
    if (r > w / 2) { r = w / 2; }
    if (r > h / 2) { r = h / 2; }

    fb_box(x + r, y, w - 2 * r, h, color);          /* 中间竖条 */
    fb_box(x, y + r, r, h - 2 * r, color);          /* 左条 */
    fb_box(x + w - r, y + r, r, h - 2 * r, color);  /* 右条 */

    for (int i = 0; i < r; i++) {
        const int dy   = r - 1 - i;
        int inset = r;
        for (int d = 0; d <= r; d++) {
            const int dx = r - d;
            if (dx * dx + dy * dy <= r * r) {
                inset = d;
                break;
            }
        }
        fb_box(x + inset, y + i, w - 2 * inset, 1, color);
        fb_box(x + inset, y + h - 1 - i, w - 2 * inset, 1, color);
    }
}

void ui_fb_text(int x, int y, const char *s, uint16_t fg)
{
    fb_text(x, y, s, fg);
}

void ui_fb_flush(int r0, int r1)
{
    fb_flush_rows(r0, r1);
}

/* ★ v0.3.11 黑屏取证：一次打印出「屏到底还能不能画」的全部前提条件。
 *   之前只能靠猜——s_ready 掉了、SPI 设备没了、背光被关了，三种都表现为全黑，
 *   但修法完全不同。有了这行日志，看一眼就知道卡在哪一环。 */
void ui_dbg_dump(const char *tag)
{
    ESP_LOGW(TAG, "@@LCDDBG[%s] ready=%d bb=%d spi=%d fb=%d err=%u bl=%d%%",
             tag ? tag : "-", (int)s_ready, (int)s_bb_mode,
             (s_lcd_spi != NULL), (s_fb != NULL), (unsigned)s_draw_err,
             backlight_get());
}

/* ★ v0.3.11 帧缓冲取证：数据「发出去了」和「画对了」是两件事。
 *   flush 成功(err=0)只证明 SPI 通了，不证明缓冲里有内容——
 *   fb_clear(#101820) 之后如果绘制全丢，屏上就是一整片近黑，和黑屏一模一样。
 *   这里统计非背景像素数，并采样四个关键位置，一眼分辨是哪一种。 */
void ui_dbg_fb_stat(const char *tag)
{
    if (s_fb == NULL) {
        ESP_LOGE(TAG, "@@FB[%s] 帧缓冲为空", tag ? tag : "-");
        return;
    }
    int nonbg = 0;
    const int total = UI_W * UI_H;
    for (int i = 0; i < total; i++) {
        if (s_fb[i] != UI_C_BG) {
            nonbg++;
        }
    }
    ESP_LOGW(TAG, "@@FB[%s] 非背景像素 %d/%d (%d%%) | y40=%04X y100=%04X y200=%04X y280=%04X",
             tag ? tag : "-", nonbg, total, nonbg * 100 / total,
             s_fb[40 * UI_W + 120], s_fb[100 * UI_W + 72],
             s_fb[200 * UI_W + 120], s_fb[280 * UI_W + 33]);
}

/* ★ v0.3.11 面板唤醒：ST7789 若被 DISPOFF/SLPIN，数据照收但不显示。
 *   重发 SLPOUT + DISPON 是唯一软件侧救法（与开机序列同源）。 */
void ui_dbg_rewake(void)
{
    if (s_lcd_spi == NULL) {
        return;
    }
    lcd_wr(LCD_CMD_SLPOUT, NULL, 0);
    vTaskDelay(pdMS_TO_TICKS(120));
    lcd_wr(0x29, NULL, 0);                 /* DISPON */
    vTaskDelay(pdMS_TO_TICKS(20));
    ESP_LOGW(TAG, "@@LCDDBG 已重发 SLPOUT + DISPON（面板唤醒）");
}

/* ───────── 文字宽度（公开给 ui_prog 等外部绘制用） ─────────
 * 中文 18px/字（CN_ADVANCE），ASCII 9px/字（ASCII_ADVANCE）。
 * v0.22.0 编程页按 13px/字节估算导致图标/参数框错位，改用本函数实测宽。 */
int ui_text_w(const char *s)
{
    return text_w(s);
}

/* ───────── 开机 logo（v0.23.0）─────────
 * 蓝底铺满 + Honzobot 白标居中。素材：春哥 AI 文件（tools/gen_boot_logo.py 生成）。
 * 调用时机：开机任务里、背光点亮前——点亮瞬间直接看到 logo。 */
void ui_boot_logo_show(void)
{
    if (s_fb == NULL) {
        fb_init_once();
    }
    if (s_fb == NULL) {
        return;
    }
    /* ★v0.23.1 春哥定稿：黑底 + 白字，不要蓝底框 */
    fb_clear(0x0000);
    const int x0 = (UI_W - LOGO_W) / 2;
    const int y0 = (UI_H - LOGO_H) / 2;
    for (int r = 0; r < LOGO_H; r++) {
        memcpy(&s_fb[(y0 + r) * UI_W + x0], &ui_boot_logo[r * LOGO_W],
               LOGO_W * sizeof(uint16_t));
    }
    fb_flush_rows(0, UI_ROWS);    /* 行单位 = 20px 带，16 带整屏 */
    ESP_LOGI(TAG, "@@LOGO 开机画面已刷（%dx%d @%d,%d）", LOGO_W, LOGO_H, x0, y0);
}
