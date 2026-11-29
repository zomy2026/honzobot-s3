/**
 * @file  ui_prog.c
 * @brief 板载编程页（v0.22.0）——模型 + 积木渲染 + 输入 + NVS + 执行
 *
 * 渲染规矩（照 ui_mockup_v6_板载编程_积木互扣.html，春哥定稿）：
 *   1. 积木 = 切角六边形感（四角 45° 切 4px，用三层阶梯矩形拼）+ 顶部半圆缺口
 *      + 底部半圆凸起，堆叠时凸起嵌进下一块缺口
 *   2. 参数框 = 白色微圆角矩形（rx≈3，不是胶囊）+ 右侧倒三角 ▼（可点换值）
 *   3. 文案禁用位号：帽块写「开始」不写 K3（春哥 2026-11-22 明令）
 *   4. 块高 39px（26 的 1.5 倍）；动作图标画在标签与参数框之间
 */

#include "ui_prog.h"
#include "ui.h"
#include "app_config.h"
#include "app_cmd.h"
#include "bsp_audio.h"
#include "bsp_io.h"             /* key_id_t / key_event_t */
#include "drv_touch.h"          /* touch_evt_t（TAP=4） */
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

static const char *TAG = "ui_prog";

/* ── 调色板（RGB565）──
 * ★v0.25.1 春哥令：按功能分类配色，每类一色、红紫粉绿全用上，美观大方。
 *   归类逻辑（照 Scratch/Blockly 积木配色惯例）：
 *     事件=金黄  运动=蓝(前进)/靛紫(后退)/青(转向)  感知=绿(巡线)
 *     控制=橙(速度)  停止=红  交互=粉(喊话)  */
#define C_BG      0x1082     /* 深底 #101418 近似 */
#define C_BAR     0x0000     /* 状态栏/底栏黑 */
#define C_TXT_DIM 0x6B4D     /* 灰字 */
#define C_START   0xFFE0     /* 事件·金黄 #FFC000 */
#define C_FWD     0x4CBF     /* 运动·蓝 #4C97FF（前进） */
#define C_BACK    0x6A18     /* 运动·靛紫 #6F42C1（后退） */
#define C_TURN    0x1517     /* 运动·青 #17A2B8（转向） */
#define C_LINE    0x2E6E     /* 感知·绿 #2ECC71（巡线） */
#define C_SPEED   0xFD43     /* 控制·橙 #FFAB19（速度） */
#define C_STOP    0xE267     /* 停止·红 #E74C3C（停车） */
#define C_VOICE   0xE9F1     /* 交互·粉 #E83E8C（喊话） */
#define C_RUN     0x2EA4     /* 绿按钮 #2EA44F≈ */
#define C_BTN     0x2A30     /* 灰按钮 */
#define C_WHITE   0xFFFF
#define C_SEL     0xFFFC     /* 选中金框 #FFFFCC≈（v0.25.1 已不用于块选中框） */

/* 几何常量（与 mockup 一致）
 * v0.23.0：BLK_W 176→204——「巡线直行到路口」参数框 110px，
 * 176 放不下会和动作图标打架（10:39 实机照片错位的根因之一） */
#define BLK_H     58         /* ★v0.23.6 块高 39×1.5（春哥令加大） */
#define BLK_W     204
#define BLK_X     ((UI_FB_W - BLK_W) / 2)   /* 18 */
#define BLK_GAP   2          /* ★v0.23.6 块间缝隙：同色块相邻时能看到边边（春哥令） */
#define STRIDE    (BLK_H + BLK_GAP)        /* 60：块步距 */
#define TAB_W0    34         /* ★v0.25.6 梯形榫头/榫槽根部宽（春哥令：圆头改梯形，34→22 逐行收窄） */
#define TAB_H     12         /* 榫槽深（行） */
#define TAB_T     TAB_W0     /* 兼容旧名：缺口/凸起宽度 */
#define TAB_X     ((BLK_W - TAB_T) / 2)   /* ★v0.23.2 缺口/凸台水平居中：春哥令做在中间错开文字（原靠左 36） */
#define PAL_H     39         /* 浮层仓库块高（屏放不下 7 块 58 高，仓库保持紧凑） */
#define BLK_Y0    44         /* 第一块 y（状态栏 0~39 之下） */
#define BAR_Y     284        /* 底栏 y */
#define BAR_H     34
#define MAX_VIEW  4          /* 一屏可见块数（不含添加块）：58+2 步距 ×4=240px */
/* ★v0.25.1 底栏三按钮：对准屏幕下方物理三键（左/中K3/右）横向均布。
 *   原 5 键（删除/上移/添加/运行/下移）挤成一排、又加"左中右"字，春哥令砍掉
 *   上移下移（直接拖动即可）、去文字，只留 删除 / 运行 / 添加 三个大按钮。 */
#define BAR_BTN_W     72
#define BAR_BTN_GAP   6
#define BAR_BTN_X0    4
#define BAR_BTN_CX(i) (BAR_BTN_X0 + (i) * (BAR_BTN_W + BAR_BTN_GAP) + BAR_BTN_W / 2)

/* ── 程序模型 ── */
typedef struct {
    uint8_t type;           /* prog_type_t */
    uint8_t param;          /* 按类型解释；PROG_TURN bit7=方向 */
} prog_step_t;

static prog_step_t s_steps[PROG_MAX_STEPS];
static int      s_count      = 0;
static int      s_sel        = 0;      /* 选中块下标 */
static int      s_voff       = 0;      /* 滚动偏移（可见窗口首块下标） */
static bool     s_overlay    = false;  /* 添加积木浮层 */
static bool     s_running    = false;
static TaskHandle_t s_run_task = NULL;

static const char *RUN_TAG = "ui_prog";

/* ── 各类型显示名（PROG_TURN 由调用方按 param 区分左右） ── */
static const char *type_name(uint8_t t)
{
    switch (t) {
    case PROG_START: return "开始";
    case PROG_FWD:   return "前进";
    case PROG_TURN:  return "转向";
    case PROG_LINE:  return "巡线";
    case PROG_STOP:  return "停车";
    case PROG_SPEED: return "速度";
    case PROG_VOICE: return "喊话";
    case PROG_BACK:  return "后退";
    default:         return "?";
    }
}

/* 左/右转名字单独看 param */
static const char *turn_name(uint8_t param)
{
    return (param & PROG_TURN_DIR_R) ? "右转" : "左转";
}

/* ── 参数文本 ── */
static void param_text(uint8_t type, uint8_t param, char *buf, int n)
{
    switch (type) {
    case PROG_FWD:
        snprintf(buf, n, "%d 秒", param);
        break;
    case PROG_BACK:
        snprintf(buf, n, "%d 秒", param);
        break;
    case PROG_TURN: {
        static const char *const deg[4] = { "45度", "90度", "135度", "180度" };
        snprintf(buf, n, "%s", deg[param & 0x03]);
        break;
    }
    case PROG_LINE:
        snprintf(buf, n, "直行到路口");
        break;
    case PROG_SPEED:
        snprintf(buf, n, "%d%%", param);
        break;
    case PROG_VOICE: {
        /* 喊 ▢ 回应 ▢：v1 命令词固定五选一轮换 */
        static const char *const w[5] = { "前进", "后退", "左转", "右转", "停车" };
        snprintf(buf, n, "喊%s", w[param % 5]);
        break;
    }
    default:
        buf[0] = '\0';
        break;
    }
}

/* 点参数框 → 换值（轮换） */
static void param_cycle(prog_step_t *st)
{
    switch (st->type) {
    case PROG_FWD:
        st->param = (st->param >= 5) ? 1 : st->param + 1;
        break;
    case PROG_BACK:
        st->param = (st->param >= 5) ? 1 : st->param + 1;
        break;
    case PROG_TURN:
        st->param = (st->param + 1) & 0x83;      /* 低 2 位轮换角度，bit7 方向保位 */
        break;
    case PROG_SPEED:
        st->param = (st->param >= 80) ? 20 : st->param + 20;
        break;
    case PROG_VOICE:
        st->param = (st->param + 1) % 5;
        break;
    case PROG_LINE:
    case PROG_STOP:
    case PROG_START:
    default:
        break;
    }
}

/* ═══════════════════ 存储（NVS） ═══════════════════ */

static const char *NVS_NS = "prog";
static const char *NVS_KEY = "steps1";

static void prog_save(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGW(RUN_TAG, "NVS open 失败，程序未保存");
        return;
    }
    nvs_set_blob(h, NVS_KEY, s_steps, sizeof(prog_step_t) * s_count);
    nvs_commit(h);
    nvs_close(h);
}

static void prog_load(void)
{
    /* 默认程序 = mockup 演示程序 */
    const prog_step_t def[] = {
        { PROG_START, 0 },
        { PROG_FWD,   2 },
        { PROG_TURN,  1 },          /* 左转 90° */
        { PROG_LINE,  0 },
        { PROG_STOP,  0 },
    };
    s_count = sizeof(def) / sizeof(def[0]);
    memcpy(s_steps, def, sizeof(def));

    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) == ESP_OK) {
        size_t len = sizeof(s_steps);
        if (nvs_get_blob(h, NVS_KEY, s_steps, &len) == ESP_OK && len >= sizeof(prog_step_t)) {
            s_count = len / sizeof(prog_step_t);
            if (s_count > PROG_MAX_STEPS) {
                s_count = PROG_MAX_STEPS;
            }
        }
        nvs_close(h);
    }
    if (s_count == 0 || s_steps[0].type != PROG_START) {
        /* 存储损坏兜底：恢复默认 */
        s_count = sizeof(def) / sizeof(def[0]);
        memcpy(s_steps, def, sizeof(def));
    }
    ESP_LOGI(RUN_TAG, "程序载入 %d 块", s_count);
}

/* ── 拖动换位状态（v0.24.0 重写：Scratch/Blockly 式"按住—跟手—插入"）──
 * 按住积木 → 块浮起跟手指移动 → 目标缝隙画插入指示线 → 松手插入到该缝隙。
 * 四个量：dragging=是否在拖 / drag_idx=被拖块 / drag_y=手指当前 y /
 *        drop_slot=插入槽位(0..s_count，表示"插到第 slot 块之前")。 */
static int  s_drag_idx  = -1;    /* 按住的块下标；-1 = 没按在块上 */
static int  s_drag_y0   = 0;     /* 按下时手指 y（判阈值） */
static int  s_drag_y    = 0;     /* ★v0.24.0 手指当前 y（浮块跟手） */
static int  s_drop_slot = -1;    /* ★v0.24.0 插入槽位：第 slot 块之前，1..s_count */
static bool s_dragging  = false;

/* 手指 y → 插入槽位。槽位 = 手指中心落在第几块的"上半/下半"，
 * 表示松手后把块插到该槽位之前。范围 1..s_count（不能插到开始帽块之前）。 */
static int calc_drop_slot(int finger_y)
{
    /* 用"手指中心 - 块顶"算相对块序；+0.5 块 = 越过块中心才插到它后面 */
    const int rel = (int)finger_y - BLK_Y0 + STRIDE / 2;
    int slot = s_voff + rel / STRIDE;
    if (slot < 1)      { slot = 1; }
    if (slot > s_count) { slot = s_count; }
    return slot;
}

static void prog_move(int from, int to)
{
    if (from == to || from < 0 || to < 1 || from >= s_count || to >= s_count) {
        return;
    }
    const prog_step_t t = s_steps[from];
    if (to < from) {
        memmove(&s_steps[to + 1], &s_steps[to],
                sizeof(prog_step_t) * (from - to));
    } else {
        memmove(&s_steps[from], &s_steps[from + 1],
                sizeof(prog_step_t) * (to - from));
    }
    s_steps[to] = t;
    s_sel = to;
}

/* 把 from 块插到"第 slot 块之前"。
 * 关键：移除 from 后，slot 之后的块下标会 -1，必须换算成最终下标。
 *   slot > from  → 最终落在 slot-1（因为前面少了一块）
 *   slot <= from → 最终落在 slot
 * slot==from 或 slot==from+1 → 原地不动（拖到自己身上 / 紧邻自己后面）。 */
static void prog_insert(int from, int slot)
{
    if (from < 1 || from >= s_count) { return; }   /* 开始帽块不可动 */
    if (slot < 1)      { slot = 1; }
    if (slot > s_count) { slot = s_count; }
    const int to = (slot > from) ? (slot - 1) : slot;
    if (to == from) { return; }
    prog_move(from, to);
}

/* ═══════════════════ 渲染 ═══════════════════ */

/* ★v0.25.1 按功能分类逐块配色（每类一色，不再一片蓝） */
static uint16_t block_color(uint8_t type)
{
    switch (type) {
    case PROG_START: return C_START;   /* 金黄·事件 */
    case PROG_FWD:   return C_FWD;     /* 蓝·前进 */
    case PROG_BACK:  return C_BACK;    /* 靛紫·后退 */
    case PROG_TURN:  return C_TURN;    /* 青·转向 */
    case PROG_LINE:  return C_LINE;    /* 绿·巡线 */
    case PROG_STOP:  return C_STOP;    /* 红·停车 */
    case PROG_SPEED: return C_SPEED;   /* 橙·速度 */
    case PROG_VOICE: return C_VOICE;   /* 粉·喊话 */
    default:         return C_FWD;
    }
}

/* ★v0.25.2 立体块：RGB565 明暗调整。
 *   percent>0 往白提亮（受光面），<0 往黑压暗（背光/厚度面），范围 -100..100。
 *   分开处理 R5/G6/B5 三通道，避免整体加法造成色偏。 */
static uint16_t rgb_shade(uint16_t c, int percent)
{
    int r = (c >> 11) & 0x1F;
    int g = (c >> 5)  & 0x3F;
    int b =  c        & 0x1F;
    if (percent >= 0) {
        r += (31 - r) * percent / 100;
        g += (63 - g) * percent / 100;
        b += (31 - b) * percent / 100;
    } else {
        int p = -percent;
        r -= r * p / 100;
        g -= g * p / 100;
        b -= b * p / 100;
    }
    return (uint16_t)((r << 11) | (g << 5) | b);
}

/* 块体（v0.25.4 加纵向体面渐变：上亮下暗，单靠 2px 斜面看不出体积，整块渐变最直观） */
static void draw_block_body(int x, int y, int w, int h, uint16_t color)
{
    for (int i = 0; i < h; i++) {
        const int shade = 18 - (i * 44) / (h > 1 ? (h - 1) : 1);   /* +18 → -26 */
        const int inset = (i == 0 || i == h - 1) ? 1 : 0;          /* 首末行缩 1px，原切角轮廓不变 */
        ui_fb_box(x + inset, y + i, w - 2 * inset, 1, rgb_shade(color, shade));
    }
}

/* ★v0.25.5 四角 45° 斜切 + 斜边描边（春哥令：凹/凸沿边走线，切掉的角上也得有线）。
 * 先用背景色把角削掉，再在保留下来的第一个像素上沿斜边压 1px 暗线，
 * 这条斜线与顶/左/右/底四条外描边首尾相接，整块就是一圈封闭轮廓。 */
/* ★v0.25.8 斜切面也要有"斜面"本身：削口内侧第一像素压深色描边（跟四条边一样），
 *   第二像素给斜面明暗（受光面亮、背光面暗）——否则斜边贴着黑背景，只剩一条几乎看不见的暗线。 */
#define CHAMFER 6
static void draw_corner_cut(int corner_x, int corner_y, int dirx, int diry,
                            uint16_t bg, uint16_t edge, uint16_t face)
{
    for (int i = 0; i < CHAMFER; i++) {
        const int len = CHAMFER - i;                 /* 本行削掉的长度，6→1 */
        const int px = (dirx > 0) ? corner_x : corner_x - len + 1;
        const int py = (diry > 0) ? corner_y + i : corner_y - i;
        ui_fb_box(px, py, len, 1, bg);               /* 削掉 */
        const int ex = (dirx > 0) ? corner_x + len : corner_x - len;
        ui_fb_box(ex, py, 1, 1, edge);               /* 斜边描边（削口内侧第一像素） */
        ui_fb_box(ex + ((dirx > 0) ? 1 : -1), py, 1, 1, face);  /* 斜面明暗（第二像素） */
    }
}

static void draw_chamfers(int x, int y, int w, int h, uint16_t bg,
                          uint16_t edge, uint16_t base)
{
    /* 左上最亮、右上次亮；下面两个角背光（光从左上来） */
    draw_corner_cut(x,         y,         +1, +1, bg, edge, rgb_shade(base,  55));
    draw_corner_cut(x + w - 1, y,         -1, +1, bg, edge, rgb_shade(base,  20));
    draw_corner_cut(x,         y + h - 1, +1, -1, bg, edge, rgb_shade(base, -30));
    draw_corner_cut(x + w - 1, y + h - 1, -1, -1, bg, edge, rgb_shade(base, -50));
}

/* ★v0.25.5 立体刻度（春哥令：边缘沿轮廓走一圈线，凹凸处也沿线，这样才"凸起来"）：
 *   最外 1px = 深色轮廓线（整块闭合成一圈，含 4 个斜切角、含凹槽内弧、含凸起外弧）；
 *   紧里 1px = 高光/阴影，形成"亮棱在暗线里面"的凸边。
 *   有缺口时，顶/底两条轮廓线在缺口段断开（缺口本身由半圆描边走线）。 */
static void draw_3d_bevel(int x, int y, int w, int h, uint16_t color, bool has_notch)
{
    const uint16_t c_edge  = rgb_shade(color, -74);  /* 轮廓线：整块一圈 */
    const uint16_t c_top1  = rgb_shade(color,  92);  /* 棱顶：近白 */
    const uint16_t c_top2  = rgb_shade(color,  52);
    const uint16_t c_slot  = rgb_shade(color, -34);  /* 棱下暗槽 */
    const uint16_t c_lft1  = rgb_shade(color,  70);
    const uint16_t c_lft2  = rgb_shade(color,  32);
    const uint16_t c_rgt1  = rgb_shade(color, -34);
    const uint16_t c_rgt2  = rgb_shade(color, -62);
    const uint16_t c_bot1  = rgb_shade(color, -28);
    const uint16_t c_bot2  = rgb_shade(color, -52);

    const int x0 = x + CHAMFER;      /* 避开左切角 */
    const int x1 = x + w - CHAMFER;  /* 避开右切角 */
    const int tx0 = BLK_X + TAB_X;              /* 榫槽最宽行左端 */
    const int tx1 = tx0 + TAB_W0 - 1;           /* 榫槽最宽行右端 */

    /* ── 顶轮廓线（y 行）+ 棱（y+1 最亮 / y+2 次亮 / y+3 暗槽），榫槽段断开 ── */
    for (int r = 0; r < 4; r++) {
        const uint16_t c = (r == 0) ? c_edge : (r == 1 ? c_top1 :
                           (r == 2 ? c_top2 : c_slot));
        const int yy = y + r;
        if (has_notch) {
            ui_fb_box(x0, yy, tx0 - x0, 1, c);              /* 榫槽左 */
            ui_fb_box(tx1 + 1, yy, x1 - (tx1 + 1), 1, c);   /* 榫槽右 */
        } else {
            ui_fb_box(x0, yy, x1 - x0, 1, c);
        }
    }

    /* ── 左轮廓线 x 列 + 内侧两列高光 ── */
    ui_fb_box(x,     y + CHAMFER, 1, h - 2 * CHAMFER, c_edge);
    ui_fb_box(x + 1, y + CHAMFER, 1, h - 2 * CHAMFER, c_lft1);
    ui_fb_box(x + 2, y + CHAMFER, 1, h - 2 * CHAMFER, c_lft2);

    /* ── 右轮廓线 x+w-1 列 + 内侧两列阴影 ── */
    ui_fb_box(x + w - 1, y + CHAMFER, 1, h - 2 * CHAMFER, c_edge);
    ui_fb_box(x + w - 2, y + CHAMFER, 1, h - 2 * CHAMFER, c_rgt1);
    ui_fb_box(x + w - 3, y + CHAMFER, 1, h - 2 * CHAMFER, c_rgt2);

    /* ── 底轮廓线 + 上方两层厚度阴影：榫头口(tx0..tx1)整段断开，
     *    让榫头与块体同色连通（春哥令：交接处不能有凹槽/横穿暗带） ── */
    for (int r = 0; r < 3; r++) {
        const uint16_t c = (r == 0) ? c_bot2 : (r == 1 ? c_bot1 : c_edge);
        const int yy = y + h - 3 + r;
        ui_fb_box(x0, yy, tx0 - x0, 1, c);                        /* 榫头口左段 */
        ui_fb_box(tx1 + 1, yy, x1 - (tx1 + 1), 1, c);             /* 榫头口右段 */
    }
}

/* ★v0.25.7 榫头/榫槽按 Scratch/Blockly 实物重做（春哥令：交接处必须"平"，
 *   凹槽只在轮廓上走线，不能单个图形内部出现凹陷）：
 *   ① 榫头 = 块体的直接延续：颜色承接块底渐变（-22 起继续微暗），不再另配一套亮面高光
 *      ⇒ 交接处同一平面、同一色，不会看成"嵌在凹槽里"。
 *   ② 榫头与榫槽同宽同形（缝隙两行也不收窄）⇒ 严丝合缝，交接处不留 1px 凹缝。
 *   ③ 描边只沿外轮廓走：榫头左斜边 + 底边各 1px 深色线，与块体边线首尾相接；
 *      顶边不描（那里是与块体连通的平面，不该有线）。
 *   ④ 榫槽：块顶挖进去的行，槽内压暗一档（只在榫头被拖走时看得见），沿槽口走一圈线。 */
static void draw_notch(int top_y, uint16_t base_color)
{
    const int tx0 = BLK_X + TAB_X;
    for (int r = 0; r < TAB_H; r++) {
        const int li = r / 2, ri = (r + 1) / 2;   /* 左右交替内缩 → 对称斜边 */
        const int x0 = tx0 + li;
        const int w  = TAB_W0 - li - ri;
        for (int k = 0; k < w; k++) {
            const bool rim = (k == 0 || k == w - 1 || r == TAB_H - 1);
            ui_fb_box(x0 + k, top_y + r, 1, 1,
                      rgb_shade(base_color, rim ? -74 : -34));
        }
    }
}

/* 榫头：等下一块画完（挖完榫槽）再调，region_y = 下一块顶 y。
 * 行数 = 块缝 2 + 槽深 12；前两行与槽口同宽（34）严丝合缝，第 3 行起与槽同形收窄。 */
static void draw_tab(int region_y, uint16_t color)
{
    const int tx0 = BLK_X + TAB_X;
    const int rows = BLK_GAP + TAB_H;
    for (int r = 0; r < rows; r++) {
        const int dy = (r > BLK_GAP) ? (r - BLK_GAP) : 0;   /* 落在槽里的行号 */
        const int li = dy / 2, ri = (dy + 1) / 2;
        const int x0 = tx0 + li;
        const int w  = TAB_W0 - li - ri;
        const int shade = -26 - r * 2;                      /* 与块底最后一行(-26)完全同色 → 交接处无线 */
        for (int k = 0; k < w; k++) {
            int sh = shade;
            if (k == 0 || k == w - 1 || r == rows - 1) sh = -74;      /* 外轮廓描边 */
            else if (k == 1) sh = shade + 34;                         /* 左斜边内侧受光 */
            else if (k == w - 2) sh = shade - 22;                     /* 右斜边内侧背光 */
            ui_fb_box(x0 + k, region_y - BLK_GAP + r, 1, 1,
                      rgb_shade(color, sh));
        }
    }
}

/* 动作图标（14px 方块拼，白 92% 用纯白近似） */
static void draw_icon(uint8_t type, uint8_t param, int cx, int cy)
{
    switch (type) {
    case PROG_START: {                       /* ▶ 播放：右指三角，列阶梯 */
        for (int c = 0; c < 7; c++) {
            ui_fb_box(cx - 5 + c, cy - (6 - c), 1, 2 * (6 - c) + 1, C_WHITE);
        }
        break;
    }
    case PROG_FWD: {                         /* ↑ 实心三角尖朝上 + 竖杆（v0.23.5 春哥：原来是"杆+横杠"不像箭头且看反） */
        ui_fb_box(cx - 1, cy - 7, 3, 2, C_WHITE);   /* 尖行 宽3 */
        ui_fb_box(cx - 3, cy - 5, 7, 2, C_WHITE);   /* 中行 宽7 */
        ui_fb_box(cx - 5, cy - 3, 11, 2, C_WHITE);  /* 底行 宽11 */
        ui_fb_box(cx - 1, cy - 1, 3, 9, C_WHITE);   /* 竖杆 宽3 */
        break;
    }
    case PROG_BACK: {                        /* ↓ 实心三角尖朝下 + 竖杆（与前进镜像） */
        ui_fb_box(cx - 1, cy - 7, 3, 9, C_WHITE);   /* 竖杆 */
        ui_fb_box(cx - 5, cy + 2, 11, 2, C_WHITE);  /* 宽行 */
        ui_fb_box(cx - 3, cy + 4, 7, 2, C_WHITE);
        ui_fb_box(cx - 1, cy + 6, 3, 2, C_WHITE);   /* 尖行 */
        break;
    }
    case PROG_TURN:
        /* ★v0.23.8：转弯箭头 = L 形路径 + 末端实心三角（原只有线条，看不出箭头方向） */
        /* ★v0.24.2：横杆与三角中轴统一到 cy-3（原横杆中心 cy-3.5、三角尖 cy-2
         * ⇒ 三角偏下、看着没对准线）。竖杆从横杆下沿 cy-2 起，无缝衔接。 */
        if (param & PROG_TURN_DIR_R) {       /* ↱ 右转：左竖杆 → 右横杆 → 三角尖朝右 */
            ui_fb_box(cx - 4, cy - 2, 2, 10, C_WHITE);   /* 竖杆 */
            ui_fb_box(cx - 4, cy - 4, 9,  3, C_WHITE);   /* 横杆 y=-4..-2 中心 -3 */
            ui_fb_box(cx + 5, cy - 6, 1,  7, C_WHITE);   /* 三角底 y=-6..0 */
            ui_fb_box(cx + 6, cy - 5, 1,  5, C_WHITE);   /* y=-5..-1 */
            ui_fb_box(cx + 7, cy - 4, 1,  3, C_WHITE);   /* y=-4..-2 */
            ui_fb_box(cx + 8, cy - 3, 1,  1, C_WHITE);   /* 尖 = 中轴 -3 */
        } else {                             /* ↰ 左转：右竖杆 → 左横杆 → 三角尖朝左 */
            ui_fb_box(cx + 3, cy - 2, 2, 10, C_WHITE);   /* 竖杆 */
            ui_fb_box(cx - 4, cy - 4, 9,  3, C_WHITE);   /* 横杆中心 -3 */
            ui_fb_box(cx - 5, cy - 6, 1,  7, C_WHITE);   /* 三角底 */
            ui_fb_box(cx - 6, cy - 5, 1,  5, C_WHITE);
            ui_fb_box(cx - 7, cy - 4, 1,  3, C_WHITE);
            ui_fb_box(cx - 8, cy - 3, 1,  1, C_WHITE);   /* 尖 = 中轴 -3 */
        }
        break;
    case PROG_LINE:                          /* ★v0.23.8 巡线 = 双轨 + 中间朝上箭头（原来是乱线） */
        ui_fb_box(cx - 7, cy,     2, 8, C_WHITE);       /* 左轨 */
        ui_fb_box(cx + 5, cy,     2, 8, C_WHITE);       /* 右轨 */
        ui_fb_box(cx - 1, cy - 8, 3, 2, C_WHITE);       /* 箭头尖 */
        ui_fb_box(cx - 3, cy - 6, 7, 2, C_WHITE);
        ui_fb_box(cx - 5, cy - 4, 11, 2, C_WHITE);      /* 箭头底 */
        ui_fb_box(cx - 1, cy - 2, 3, 8, C_WHITE);       /* 箭头杆 */
        break;
    case PROG_STOP: {                        /* 八角停止牌：方牌 + 四角露底 */
        ui_fb_box(cx - 6, cy - 6, 12, 12, C_WHITE);
        uint16_t bc = block_color(PROG_STOP);
        ui_fb_box(cx - 6, cy - 6, 2, 2, bc);
        ui_fb_box(cx + 4, cy - 6, 2, 2, bc);
        ui_fb_box(cx - 6, cy + 4, 2, 2, bc);
        ui_fb_box(cx + 4, cy + 4, 2, 2, bc);
        break;
    }
    case PROG_SPEED:                         /* » 双箭头 */
        ui_fb_box(cx - 7, cy - 5, 3, 4, C_WHITE);
        ui_fb_box(cx - 4, cy - 1, 3, 4, C_WHITE);
        ui_fb_box(cx - 7, cy + 3, 3, 4, C_WHITE);
        ui_fb_box(cx - 1, cy - 5, 3, 4, C_WHITE);
        ui_fb_box(cx + 2, cy - 1, 3, 4, C_WHITE);
        ui_fb_box(cx - 1, cy + 3, 3, 4, C_WHITE);
        break;
    case PROG_VOICE:                         /* 喇叭 + 声波 */
        ui_fb_box(cx - 7, cy - 3, 3, 6, C_WHITE);
        for (int c = 0; c < 4; c++) {
            ui_fb_box(cx - 4 + c, cy - 3 - c, 1, 6 + 2 * c, C_WHITE);
        }
        ui_fb_box(cx + 4, cy - 2, 1, 4, C_WHITE);
        ui_fb_box(cx + 6, cy - 4, 1, 8, C_WHITE);
        break;
    default:
        break;
    }
}

/* ★v0.24.1 参数框几何：绘制与点击热区共用同一套坐标，杜绝"看到框点不中"。
 * 无参数的块（开始/停车/巡线）返回 bw=0。框高 19→28，点击容差在调用处 +4px。 */
#define PARAM_BOX_H  28
static void param_box_geom(int step_y, int blk_h, uint8_t type, uint8_t param,
                           int *bx, int *by, int *bw, int *bh)
{
    char pbuf[16];
    param_text(type, param, pbuf, sizeof(pbuf));
    if (pbuf[0] == '\0') { *bw = 0; *bh = 0; *bx = 0; *by = 0; return; }
    *bw = ui_text_w(pbuf) + 30;                 /* 左右留白 20→30，字不挤 */
    *bh = PARAM_BOX_H;
    *bx = BLK_X + BLK_W - 10 - *bw;
    *by = step_y + (blk_h - PARAM_BOX_H) / 2;
}

/* 画一块积木（含切角/缺口凸起互扣/图标/参数框/倒三角/选中框）
 * step_y = 块顶 y（屏幕坐标）；selected 高亮 */
static void draw_block(int step_y, int blk_h, uint8_t type, uint8_t param,
                       bool selected, bool add_dash)
{
    const uint16_t color = block_color(type);
    const int x = BLK_X;

    if (add_dash) {
        /* 虚线添加块：灰框空体 + 中字（用细框四边近似虚线，v1 实线） */
        ui_fb_box(x + 1, step_y + 1, BLK_W - 2, blk_h - 2, 0x0000);
        ui_fb_frame(x, step_y, BLK_W, blk_h, 1, 0x5145);
        const char *add = "添加积木";        /* v0.23.0：「＋」全角字库没有，去掉 */
        ui_fb_text(x + (BLK_W - ui_text_w(add)) / 2, step_y + blk_h / 2 - 8, add, 0x6B4D);
        return;
    }

    draw_block_body(x, step_y, BLK_W, blk_h, color);

    /* 顶部梯形榫槽——除帽块外每块顶部都挖。
     * ★v0.25.7：槽内压暗一档 + 沿槽口一圈轮廓线（不挖黑，避免看成洞）。 */
    if (type != PROG_START) {
        draw_notch(step_y, color);
    }

    /* 切角：四角 6px 45° 斜切露底色（★v0.24.3 加大 3 倍） */
    draw_chamfers(x, step_y, BLK_W, blk_h, C_BAR, rgb_shade(color, -74), color);

    /* ★v0.25.2 立体斜面：顶/左高光、底/右厚度阴影（Blockly 3D 风格） */
    draw_3d_bevel(x, step_y, BLK_W, blk_h, color, type != PROG_START);

    /* 标签（v0.23.0：宽度用 ui_text_w 实测，中文 18px/字）
     * v0.22.0 按 13px/字节估算 ⇒ 图标整体右飘、和参数框打架 */
    const char *name = (type == PROG_TURN) ? turn_name(param) : type_name(type);
    int tx = x + 12;
    ui_fb_text(tx, step_y + blk_h / 2 - 8, name, C_WHITE);
    tx += ui_text_w(name) + 6;

    /* 动作图标（开始帽块也画播放三角） */
    draw_icon(type, param, tx + 9, step_y + blk_h / 2);

    /* 参数框：微圆角矩形 + 右侧倒三角 ▼（★v0.24.1 高 19→28、几何统一） */
    int pbx, pby, pbw, pbh;
    param_box_geom(step_y, blk_h, type, param, &pbx, &pby, &pbw, &pbh);
    if (pbw > 0) {
        char pbuf[16];
        param_text(type, param, pbuf, sizeof(pbuf));
        ui_fb_box(pbx + 1, pby, pbw - 2, pbh, C_WHITE);
        ui_fb_box(pbx, pby + 1, pbw, pbh - 2, C_WHITE);
        ui_fb_text(pbx + 8, pby + (pbh - 18) / 2, pbuf, 0x3333);
        /* 可点换值提示三角：尖朝上、宽边在下 */
        const int ax = pbx + pbw - 12;
        const int ay = pby + (pbh - 11) / 2;
        ui_fb_box(ax + 2, ay + 4, 4, 2, 0x3333);
        ui_fb_box(ax + 1, ay + 6, 6, 2, 0x3333);
        ui_fb_box(ax,     ay + 8, 8, 2, 0x3333);
    }

    /* ★v0.25.1：去掉选中白框（春哥令「缺口那里不要那个白色的框」）。
     *   选中态改由底栏「删除/运行」直接作用，块体不再加 C_SEL 描边——
     *   原白框正好压在半圆缺口接缝处，视觉很乱。selected 参数保留供接口兼容。 */
    (void)selected;
}

/* 编程主页整页重绘 */
static void render_page(void)
{
    ui_fb_clear(C_BAR);
    ui_fb_box(0, 0, UI_FB_W, 40, C_BAR);
    ui_fb_text(6, 2, "返回", C_TXT_DIM);
    char mid[24];
    snprintf(mid, sizeof(mid), "程序1 %d块", s_count);
    ui_fb_text(84, 2, mid, C_TXT_DIM);
    ui_fb_text(196, 2, "100%", C_TXT_DIM);

    /* 可见窗口；每画完一块，补画上一块的凸台（凸台后画正好填满本块缺口）。
     * ★v0.24.0 拖动视觉：被拖块原位画暗色空槽，其凸台不补；插入点画亮色指示线。 */
    for (int i = s_voff; i < s_count && i < s_voff + MAX_VIEW; i++) {
        const int y = BLK_Y0 + (i - s_voff) * STRIDE;
        if (s_dragging && i == s_drag_idx) {
            /* 原位空槽：暗底虚框，表示"这块被拿起来了" */
            ui_fb_box(BLK_X, y, BLK_W, BLK_H, C_BG);
            ui_fb_frame(BLK_X, y, BLK_W, BLK_H, 1, C_TXT_DIM);
        } else {
            draw_block(y, BLK_H, s_steps[i].type, s_steps[i].param,
                       (i == s_sel), false);
        }
        /* 插入指示线：画在"第 drop_slot 块之前"的缝隙；==s_count 表示末尾。
         * 被拖块自身位置不画（那里是空槽）。 */
        if (s_dragging && i == s_drop_slot && i != s_drag_idx) {
            const int ly = y - BLK_GAP / 2 - 1;
            ui_fb_box(BLK_X - 4, ly, BLK_W + 8, 3, UI_CYAN);   /* 青色亮线 */
            ui_fb_box(BLK_X - 4, ly - 2, 4, 7, UI_CYAN);        /* 左端标记 */
        }
        /* ★v0.24.5：开始块也要有向下凸起（春哥令）——去掉原 PROG_START 排除条件；
         * 凸起画在第 i 块顶部、填第 i 块的缺口，颜色取上一块（含开始块）。 */
        if (i > 0 && i - 1 != s_drag_idx) {
            draw_tab(y, block_color(s_steps[i - 1].type));
        }
    }
    /* 插入点在末尾（空槽之后 / 列表尾）：缝隙画在最后一块下方 */
    if (s_dragging && s_drop_slot >= s_count) {
        const int ly = BLK_Y0 + (s_count - s_voff) * STRIDE - BLK_GAP / 2 - 1;
        if (ly < BAR_Y - 6) {
            ui_fb_box(BLK_X - 4, ly, BLK_W + 8, 3, UI_CYAN);
            ui_fb_box(BLK_X - 4, ly - 2, 4, 7, UI_CYAN);
        }
    }
    /* 添加块（列表末尾；列表满 12 块时不显示）——虚线块前不画凸台 */
    if (s_count < PROG_MAX_STEPS) {
        const int last = s_count - s_voff;
        if (last < MAX_VIEW) {            /* ★v0.23.6 步距加大后满屏放不下添加块，入口移到底栏按钮 */
            const int y = BLK_Y0 + last * STRIDE;
            draw_block(y, BLK_H, 0, 0, false, true);
        }
    }

    /* ★v0.24.0 跟手浮块：画在手指当前位置（块顶 = 手指y - 半块高），
     * 用整块实体 + 金色粗框表示"浮起"，最上层绘制。夹在块区内不越界。
     * ★v0.24.7：浮块必须带上自己的底部凸起才算完整整体——
     *   静态时凸起靠"下一块位置"补画(draw_tab)，拖动时那条被 i-1==drag_idx 跳过，
     *   若这里不补，浮块就成了平底、凸起凭空消失（春哥 11-23 反馈）。 */
    if (s_dragging && s_drag_idx >= 0 && s_drag_idx < s_count) {
        const int tab_depth = BLK_GAP + 12;          /* 连接颈 2px + 半圆深 12px */
        int fy = s_drag_y - BLK_H / 2;
        if (fy < 42)            { fy = 42; }          /* 不盖顶栏 */
        if (fy + BLK_H + tab_depth > BAR_Y - 4) {     /* ★留凸起空间，别扎进底栏 */
            fy = BAR_Y - 4 - BLK_H - tab_depth;
        }
        draw_block(fy, BLK_H, s_steps[s_drag_idx].type,
                   s_steps[s_drag_idx].param, false, false);
        /* 浮块的凸起：region_y = 浮块底 + 缝，颈正好从浮块底伸出，与块连成一体 */
        draw_tab(fy + BLK_H + BLK_GAP,
                 block_color(s_steps[s_drag_idx].type));
        ui_fb_frame(BLK_X - 2, fy - 2, BLK_W + 4, BLK_H + 4, 2, C_SEL);
    }

    /* ★v0.25.1 底栏 3 大按钮：删除 / 运行 / 添加（对准屏幕下方物理左中右三键）。
     *   按春哥令砍掉上移下移（顺序靠拖动）、去「左中右」文字——3 按钮横向均布，
     *   每个 72px 大，位置 = 物理三键位置，中间 K3=运行（绿）。
     *   索引：0=删除(左键) 1=运行(中键K3) 2=添加(右键) */
    ui_fb_box(0, BAR_Y - 4, UI_FB_W, 40, C_BAR);
    for (int i = 0; i < 3; i++) {
        const int bx = BAR_BTN_X0 + i * (BAR_BTN_W + BAR_BTN_GAP);
        uint16_t bc = C_BTN;
        const char *label;
        if (i == 1) {
            bc = C_RUN;
            label = s_running ? "停止" : "运行";   /* 运行中变停止 */
        } else {
            label = (i == 0) ? "删除" : "添加";
        }
        ui_fb_box(bx, BAR_Y, BAR_BTN_W, BAR_H, bc);
        /* 文字居中（无「左中右」标注，按钮位置本身就对准物理键） */
        ui_fb_text(bx + (BAR_BTN_W - ui_text_w(label)) / 2,
                   BAR_Y + (BAR_H - 18) / 2, label, C_WHITE);
    }
    ui_fb_flush(0, UI_FB_ROWS);   /* ★v0.23.0 从带0起：带=20px，原来从带2起顶栏40px不上屏 */
}

/* 添加积木浮层整页重绘 */
static void render_overlay(void)
{
    ui_fb_clear(C_BAR);
    ui_fb_box(0, 0, UI_FB_W, 40, C_BAR);
    /* 页签：运动/巡线/语音/控制（v1 单页全展示，页签为视觉分组） */
    static const char *const tabs[4] = { "运动", "巡线", "语音", "控制" };
    for (int i = 0; i < 4; i++) {
        ui_fb_text(8 + i * 58, 4, tabs[i], (i == 0) ? C_WHITE : C_TXT_DIM);
    }
    ui_fb_box(0, 24, 58, 2, C_FWD);          /* 运动页签下划线（蓝） */

    /* 积木仓库 7 块（v0.23.5：+后退；原底部提示条让位给第 7 块）——同样后画凸台 */
    static const prog_step_t pal[7] = {
        { PROG_FWD,   2 }, { PROG_BACK, 2 }, { PROG_TURN, 1 },
        { PROG_LINE,  0 }, { PROG_STOP, 0 }, { PROG_SPEED, 60 },
        { PROG_VOICE, 0 },
    };
    const int y0 = 44;
    for (int i = 0; i < 7; i++) {
        const int y = y0 + i * PAL_H;       /* ★v0.23.6 仓库用紧凑高：7×39=273 刚好放屏内 */
        draw_block(y, PAL_H, pal[i].type, pal[i].param, false, false);
        if (i > 0) {
            draw_tab(y, block_color(pal[i - 1].type));
        }
    }
    ui_fb_flush(0, UI_FB_ROWS);   /* ★v0.23.0 从带0起：带=20px，原来从带2起顶栏40px不上屏 */
}

static void render(void)
{
    if (s_overlay) {
        render_overlay();
    } else {
        render_page();
    }
}

/* 选中滚出视野时跟随 */
static void ensure_visible(void)
{
    if (s_sel < s_voff) {
        s_voff = s_sel;
    }
    if (s_sel >= s_voff + MAX_VIEW) {
        s_voff = s_sel - MAX_VIEW + 1;
    }
}

/* ═══════════════════ 执行（复用 app_cmd 命令总线） ═══════════════════ */

static void prog_run_task(void *arg)
{
    ESP_LOGI(RUN_TAG, "程序开始执行，共 %d 块", s_count);
    for (int i = 0; i < s_count && s_running; i++) {
        const prog_step_t *st = &s_steps[i];
        switch (st->type) {
        case PROG_START:
            break;
        case PROG_FWD:                          /* 起步巡线 n 秒 */
            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_FORWARD, 0);
            for (int s = 0; s < st->param && s_running; s++) {
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_STOP, 0);
            break;
        case PROG_BACK:                         /* 后退 n 秒（v0.23.5） */
            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_BACKWARD, 0);
            for (int s = 0; s < st->param && s_running; s++) {
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_STOP, 0);
            break;
        case PROG_TURN:                         /* 原地转（电机动作 900ms 自动停） */
            app_cmd_submit(CMD_SRC_KEY,
                           (st->param & PROG_TURN_DIR_R) ? CMD_ACT_TURN_RIGHT
                                                         : CMD_ACT_TURN_LEFT, 0);
            vTaskDelay(pdMS_TO_TICKS(1100));
            break;
        case PROG_LINE:                         /* 巡线直行（v1 兜底 5 秒当"到路口"） */
            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_LINE, 0);
            for (int s = 0; s < 5 && s_running; s++) {
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_STOP, 0);
            break;
        case PROG_STOP:
            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_STOP, 0);
            vTaskDelay(pdMS_TO_TICKS(300));
            break;
        case PROG_SPEED:                        /* 速度档直接设（经 up/down 逼近） */
            /* v1：与现有 ±10 档对齐，超档部分忽略 */
            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_SPEED_UP, 0);
            break;
        case PROG_VOICE:
            bsp_audio_chime(AUDIO_CHIME_OK);    /* v1 占位 */
            vTaskDelay(pdMS_TO_TICKS(300));
            break;
        default:
            break;
        }
    }
    app_cmd_submit(CMD_SRC_KEY, CMD_ACT_STOP, 0);
    s_running = false;
    s_run_task = NULL;
    ESP_LOGI(RUN_TAG, "程序执行结束");
    render_page();                              /* 停止按钮弹回"运行" */
    vTaskDelete(NULL);
}

static void prog_run_start(void)
{
    if (s_running) {
        return;
    }
    s_running = true;
    render_page();
    if (xTaskCreate(prog_run_task, "prog_run", 4096, NULL, 5, &s_run_task) != pdPASS) {
        s_running = false;
        ESP_LOGE(RUN_TAG, "prog_run 任务创建失败");
    }
}

void ui_prog_abort(void)
{
    if (s_running) {
        s_running = false;
        ESP_LOGW(RUN_TAG, "程序被中止");
    }
}

bool ui_prog_running(void)
{
    return s_running;
}

/* ═══════════════════ 输入 ═══════════════════ */

bool ui_prog_key(uint8_t key_id, uint8_t evt)
{
    if (evt != KEY_EVT_SHORT) {
        return true;                            /* 长按：main 自己处理关机，这里只消化 */
    }
    if (s_overlay) {
        s_overlay = false;
        render();
        return true;
    }
    /* ★v0.25.1 物理三键 = 点屏幕底栏三按钮（虚拟触摸坐标，位置一一对应）：
     *   左键 KEY_ID_1 → btn0 删除；中键 KEY_ID_3(K3) → btn1 运行/停止；
     *   右键 KEY_ID_2 → btn2 添加。
     *   走 ui_prog_touch 的 TAP 路径 = 和手指点屏幕完全同一套逻辑。 */
    const int btn = (key_id == KEY_ID_1) ? 0 :
                    (key_id == KEY_ID_3) ? 1 : 2;
    const uint16_t tx = BAR_BTN_CX(btn);        /* 按钮中心 x */
    const uint16_t ty = BAR_Y + BAR_H / 2;      /* 按钮中心 y */
    ESP_LOGI(RUN_TAG, "@@KEY 物理键 K%d→底栏 btn%d (%u,%u)", key_id, btn, tx, ty);
    return ui_prog_touch(tx, ty, TOUCH_EVT_TAP);
}

bool ui_prog_touch(uint16_t x, uint16_t y, uint8_t evt)
{
    /* ── 拖动手势（DOWN/MOVE/UP，★v0.24.0 重写为跟手+插入指示）── */
    if (evt == TOUCH_EVT_DOWN) {
        s_drag_idx = -1;
        s_dragging = false;
        s_drop_slot = -1;
        if (y >= BLK_Y0 - 2 && y < BAR_Y - 6 && !s_overlay) {
            const int idx = s_voff + ((int)y - BLK_Y0) / STRIDE;
            /* 必须落在可见窗口内、且不是开始帽块 */
            if (idx > 0 && idx < s_count && idx < s_voff + MAX_VIEW) {
                s_drag_idx = idx;
                s_drag_y0 = y;
                s_drag_y = y;
            }
        }
        return true;
    }
    if (evt == TOUCH_EVT_MOVE) {
        if (s_drag_idx < 0) { return true; }
        /* 越过阈值进入拖动 */
        if (!s_dragging && abs((int)y - s_drag_y0) >= 10) {
            s_dragging = true;
            ESP_LOGI(RUN_TAG, "@@TP 开始拖动块 %d", s_drag_idx);
        }
        if (s_dragging) {
            const int new_slot = calc_drop_slot(y);
            /* 只有位置或槽位变了才重绘，避免刷屏拖慢跟手 */
            if (s_drag_y != (int)y || s_drop_slot != new_slot) {
                s_drag_y = y;
                s_drop_slot = new_slot;
                if (!s_running) { render_page(); }   /* 实时跟手 */
            }
        }
        return true;
    }
    if (evt == TOUCH_EVT_UP) {
        if (s_dragging && s_drag_idx >= 0) {
            const int from = s_drag_idx;
            const int slot = s_drop_slot;
            prog_insert(from, slot);             /* 真正插入到指示线位置 */
            prog_save();
            ESP_LOGI(RUN_TAG, "@@TP 块 %d 松手插入到槽 %d（共 %d 块）",
                     from, slot, s_count);
            ensure_visible();
        }
        s_drag_idx = -1;
        s_dragging = false;
        s_drop_slot = -1;
        if (!s_running) { render(); }
        return true;
    }

    if (evt != TOUCH_EVT_TAP) {                 /* 其余事件不处理 */
        return true;
    }
    s_drag_idx = -1;
    s_dragging = false;
    if (y < 40) {                               /* 顶部：浮层=关闭浮层；主页=返回 */
        if (s_overlay) {
            s_overlay = false;
            render();
        } else {
            if (s_running) {
                ui_prog_abort();
            }
            return false;                       /* 请求 main 返回主界面 */
        }
        return true;
    }

    if (s_overlay) {
        /* 页签区 40~60：v1 不切换（整页展示） */
        if (y >= 44 && y < 317) {
            int idx = ((int)y - 44) / PAL_H;
            if (idx < 0) idx = 0;
            if (idx > 6) idx = 6;
            static const prog_step_t pal[7] = {
                { PROG_FWD, 2 }, { PROG_BACK, 2 }, { PROG_TURN, 1 },
                { PROG_LINE, 0 }, { PROG_STOP, 0 }, { PROG_SPEED, 60 },
                { PROG_VOICE, 0 },
            };
            if (s_count < PROG_MAX_STEPS) {
                s_steps[s_count++] = pal[idx];
                s_sel = s_count - 1;
                ensure_visible();
                prog_save();
                ESP_LOGI(RUN_TAG, "添加积木 %d，共 %d 块", pal[idx].type, s_count);
            }
            s_overlay = false;
            render();
        } else {
            s_overlay = false;                  /* 点底部提示条 = 关闭 */
            render();
        }
        return true;
    }

    /* ★v0.25.1 底栏 3 大按钮：0=删除(左) 1=运行(中K3) 2=添加(右)
     *   命中按新几何逐按钮判断（72px 宽 + 6px 间距 + 起点 4），不再用旧 /47。 */
    if (y >= BAR_Y - 4) {
        int btn = -1;
        for (int i = 0; i < 3; i++) {
            const int bx = BAR_BTN_X0 + i * (BAR_BTN_W + BAR_BTN_GAP);
            if ((int)x >= bx && (int)x < bx + BAR_BTN_W) { btn = i; break; }
        }
        if (btn < 0) return true;
        switch (btn) {
        case 0:                                 /* 删除（开始帽块不可删） */
            if (s_count > 1 && s_sel > 0) {
                memmove(&s_steps[s_sel], &s_steps[s_sel + 1],
                        sizeof(prog_step_t) * (s_count - s_sel - 1));
                s_count--;
                if (s_sel >= s_count) s_sel = s_count - 1;
                ensure_visible();
                prog_save();
            }
            break;
        case 1:                                 /* 运行/停止（中键 K3） */
            if (s_running) {
                ui_prog_abort();
            } else {
                prog_run_start();
                return true;                    /* 任务里会重绘 */
            }
            break;
        case 2:                                 /* 添加：开仓库浮层 */
            s_overlay = true;
            break;
        }
        ensure_visible();
        render();
        return true;
    }

    /* 块区：点参数框直接换值（★v0.24.1 去掉"先选中"两步操作）；点其他位置=选中 */
    const int hit = (int)y - BLK_Y0 + s_voff * STRIDE;
    if (hit >= 0) {
        const int idx = s_voff + hit / STRIDE;
        if (idx >= s_voff && idx < s_count && idx - s_voff < MAX_VIEW) {
            /* 参数框热区：用与绘制相同的几何 + 4px 容差，且框本身要有字 */
            const int by = BLK_Y0 + (idx - s_voff) * STRIDE;
            int pbx, pby, pbw, pbh;
            param_box_geom(by, BLK_H, s_steps[idx].type, s_steps[idx].param,
                           &pbx, &pby, &pbw, &pbh);
            if (pbw > 0 && x >= pbx - 4 && x <= pbx + pbw + 4 &&
                y >= pby - 4 && y <= pby + pbh + 4) {
                param_cycle(&s_steps[idx]);     /* 点框即换值，无需先选中 */
                s_sel = idx;
                prog_save();
            } else if (idx > 0) {
                s_sel = idx;                    /* 开始帽块固定 0 不可选改 */
            }
        } else if (s_count < PROG_MAX_STEPS) {
            /* 点添加块 = 开浮层 */
            s_overlay = true;
        }
        ensure_visible();
        render();
    }
    return true;
}

/* ═══════════════════ 入口 ═══════════════════ */

void ui_prog_open(void)
{
    prog_load();
    s_sel = (s_count > 1) ? 1 : 0;
    s_voff = 0;
    s_overlay = false;
    render();
}
