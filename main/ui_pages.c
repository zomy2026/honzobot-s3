/**
 * @file  ui_pages.c
 * @brief v0.3.0 新增页面：遥控/运动、摄像头预览、AI对话占位
 *
 * 用 ui.c 的公开 fb 封装绘制（ui_fb_*），与 ui_prog.c 同架构。
 * ★ Flash 仅剩 ~44KB：本文件刻意紧凑，字符串短、无大缓冲。
 */

#include "ui_pages.h"
#include "ui.h"
#include "app_config.h"
#include "app_cmd.h"
#include "voice.h"
#include "voice_kws.h"
#include "drv_cam.h"
#include "drv_touch.h"
#include "bsp_audio.h"
#include "bsp_power.h"
#include "esp_log.h"
#include <stdio.h>
#include <string.h>

static const char *TAG = "ui_pages";

/* 调色板（★ v0.3.7 与 ui.c 主页/子页完全统一）
 *   原来是另一套自定色：C_BL=0x4CBF 亮蓝，主页用的是 0x2C9F 运动蓝，
 *   同一个「前进/遥控」在两张页上是两种蓝 —— 用户说的「风格不对」就是这个。
 *   现在两边共用 Scratch 编程机器人那套色板。 */
#define C_BG      0x1082
#define C_BAR     0x0000
#define C_WHITE   0xFFFF
#define C_DIM     0x6B4D
#define C_BL      0x2C9F     /* 运动·蓝 */
#define C_PU      0x9B5F     /* 外观·紫 */
#define C_TL      0xFD84     /* 主强调·琥珀金（★ v0.3.18 与 ui.c 同步；原 0x2DF6 青） */
#define C_OR      0xFC00     /* 控制·橙（v0.3.18 新增，驾驶页标题用） */
#define C_RD      0xE1C8     /* 故障·红 */
#define C_YE      0xFE60     /* 事件·黄 */
#define C_GR      0x5DA6     /* 运算·绿 */
#define C_PN      0x2945     /* 面板 */

/* 通用页头（★ v0.3.7 重做，全站统一）
 *   0..20 状态栏（与主页同一条） + 22..44 圆角彩色标题条 + 右侧返回胶囊。
 *   🔴 上一版这里是「0..22 标题条、没有状态栏」，而 main.c 的返回判定是
 *   y>=20 && y<40 —— 返回按钮画在 y=3..19，判定区只蹭到标题条底下 2px，
 *   所以点「返回」怎么点都没反应（春哥 2026-11-26 实测）。结构统一后，
 *   整条 20..40 都是返回热区，按下必中。 */
static void page_head(const char *title, uint16_t c)
{
    ui_fb_clear(C_BG);
    ui_status_bar(bsp_power_vbat_percent(), bsp_power_charging(), MODE_IDLE, 0, 0);
    /* 与 ui.c 的 page_header 同一张尺：2..238 / y 20..40 / 返回胶囊 182..234 */
    ui_fb_round(2, 20, 236, 20, 6, c);
    ui_fb_text(10, 21, title, C_BG);   /* 18px 字身，条内上下各留 1px */
    /* ★ v0.3.23 与 ui.c page_header 同步：白胶囊 + 标题色深字（去黑块） */
    ui_fb_round(180, 21, 54, 18, 9, C_WHITE);
    ui_fb_text(183, 21, "<返回", c);   /* 18px 字宽 47，胶囊 180..234 ⇒ 183 起，右留 4px */
}

/* 居中文本 */
static void text_center(int y, const char *s, uint16_t fg)
{
    ui_fb_text((240 - ui_text_w(s)) / 2, y, s, fg);
}

/* ═══════════════ 遥控/运动页 ═══════════════
 * 布局（240×320）：
 *   0..20    状态栏（ui_status_bar，与主页同一条）
 *   22..44   圆角标题条 + 右侧返回胶囊
 *   52..220  十字方向盘（面板色圆角卡 + 2px 彩色描边 + 彩字，中心停止键填红）
 *   224..256 速度条
 *   262..296 减速 / 加速
 *   298..318 一行状态（动作 + 速度）—— 触摸反馈就画在这一行
 *
 * ★ v0.3.8 重做（春哥 2026-11-26：「点返回死机，UI 完全不对，颜色不对，怎么有黑色的」）
 *   ① 死机根因（真 bug）：main.c 这一页对**所有**触摸事件都调 ui_remote_show
 *      整屏重画，而 drv_touch 按住不放时每 20ms 推一个 TOUCH_EVT_MOVE ⇒
 *      每 20ms 来一次 ~170ms 的重绘，永远画不完 ⇒ 界面彻底卡死。
 *      现在触摸只认 DOWN，且按下只刷底部一行（~82ms），整页只在进页时画一次。
 *   ② 配色根因：原来方向键是整块实心亮色浮在近黑底(#101820)上，圆角外侧
 *      露出底色 ⇒ 看着就是「颜色不对、一块块黑的」。改成与主页同风格：
 *      面板色圆角卡 + 2px 彩色描边 + 彩色字；只有「停止」填红突出。
 *   ③ 删掉底部「前进/返回/停止」三格按键条——这是触摸屏，底部那个「返回」
 *      反而让人误点（点了落在无效区）。返回统一在右上角胶囊。
 */
#define REM_KX_L   16
#define REM_KX_M   88
#define REM_KX_R   160
#define REM_KW     64
#define REM_KH     52
#define REM_KY_U   52
#define REM_KY_M   110
#define REM_KY_D   168
#define REM_BAR_Y  242
#define REM_BTN_Y  262
#define REM_BTN_H  34
#define REM_LINE_H 20    /* 帧缓冲一行 20px（320/16 行）：局部刷新按行算 */

/* 页面内状态（footer 与触摸共用） */
static uint8_t s_rem_speed;
static bool    s_rem_moving;
static const char *s_rem_act = "待机";

/* 圆角卡：外圈彩边 + 内面板 + 居中彩字 */
static void rem_card(int x, int y, const char *lab, uint16_t edge)
{
    ui_fb_round(x, y, REM_KW, REM_KH, 12, edge);
    ui_fb_round(x + 2, y + 2, REM_KW - 4, REM_KH - 4, 10, C_PN);
    ui_fb_text(x + (REM_KW - ui_text_w(lab)) / 2, y + (REM_KH - UI_TEXT_H) / 2, lab, edge);
}

/* 加宽圆角按钮（减速/加速），宽 90 高 34 */
static void rem_btn(int x, const char *lab)
{
    ui_fb_round(x, REM_BTN_Y, 90, REM_BTN_H, 10, C_DIM);
    ui_fb_round(x + 2, REM_BTN_Y + 2, 86, REM_BTN_H - 4, 8, C_PN);
    ui_fb_text(x + (90 - ui_text_w(lab)) / 2, REM_BTN_Y + (REM_BTN_H - UI_TEXT_H) / 2, lab, C_WHITE);
}

/* 速度条（y 242..256，整条在 12 行内，单独刷这一行即可刷新） */
static void rem_bar(uint8_t speed)
{
    ui_fb_round(16, REM_BAR_Y, 208, 14, 7, C_DIM);
    ui_fb_round(17, REM_BAR_Y + 1, 206, 12, 6, C_PN);
    if (speed > 2) {
        ui_fb_round(17, REM_BAR_Y + 1, 206 * speed / 100, 12, 6, C_GR);
    }
}

/* 底部一行状态：动作 + 速度（局部刷新 1 行 ≈82ms） */
static void rem_footer(void)
{
    ui_fb_box(0, 298, 240, 22, C_BG);
    char b[32];
    snprintf(b, sizeof(b), "%s  %d%%", s_rem_act ? s_rem_act : "待机", s_rem_speed);
    ui_fb_text(8, 301, b, s_rem_moving ? C_GR : C_DIM);
    ui_fb_round(216, 303, 12, 12, 6, s_rem_moving ? C_GR : C_DIM);   /* 运行指示灯 */
    ui_fb_flush(15, 16);
}

void ui_remote_open(void)
{
    s_rem_speed  = 0;
    s_rem_moving = false;
    s_rem_act    = "待机";
    ui_remote_show(0, false, "待机");
}

/* 只刷「速度条 + 底部状态行」两行（≈164ms）。
 * 整页 ui_remote_show 要 170ms，操作反馈不能走整页，否则又回到「越点越卡」。 */
void ui_remote_footer(const char *act, bool moving, uint8_t speed)
{
    if (act != NULL) {
        s_rem_act = act;
    }
    s_rem_moving = moving;
    s_rem_speed  = speed;
    rem_bar(speed);
    ui_fb_flush(12, 13);
    rem_footer();
}

void ui_remote_show(uint8_t speed, bool moving, const char *status)
{
    s_rem_speed  = speed;
    s_rem_moving = moving;
    if (status != NULL) {
        s_rem_act = status;
    }

    page_head("手动驾驶", C_OR);   /* v0.3.18 原「遥控运动」：本机驾驶台 ≠ 去遥控别人 */

    /* 十字：上=前进 中左=左转 中中=停 中右=右转 下=后退 */
    rem_card(REM_KX_M, REM_KY_U, "前进", C_BL);
    rem_card(REM_KX_L, REM_KY_M, "左转", C_TL);
    /* 中心「停止」实心红：唯一需要一眼找到的键 */
    ui_fb_round(REM_KX_M, REM_KY_M, REM_KW, REM_KH, 12, C_RD);
    text_center(REM_KY_M + 18, "停止", C_WHITE);
    rem_card(REM_KX_R, REM_KY_M, "右转", C_TL);
    rem_card(REM_KX_M, REM_KY_D, "后退", C_PU);

    /* 速度：标签 + 圆角进度条（百分比数值放在底部状态行，不占额外一行） */
    ui_fb_text(16, 224, "速度", C_DIM);
    rem_bar(speed);

    /* 加减 */
    rem_btn(20, "减速 -");
    rem_btn(130, "加速 +");

    rem_footer();
    ui_fb_flush(0, UI_FB_ROWS);
}

/* ★ v0.3.19 触摸反馈：按下就把那个键变样
 *   原来 DOWN 只改底部一行小字（「前进 40%」），手指底下的键本身一动不动，
 *   用户根本判断不出「认没认这一下」⇒ 结论是「触摸在这里用不了」。
 *   现在按下 = 白外圈 + 实心彩底 + 白字，抬起/还原 = 原样式。
 *   act == NULL 或 down == false 走「整组还原」，避免记状态遗漏。 */
void ui_remote_key_press(const char *act, bool down)
{
    if (act != NULL && down) {
        int x = -1, y = -1, w = REM_KW, h = REM_KH;
        uint16_t edge = C_BL;
        if      (strcmp(act, "前进") == 0) { x = REM_KX_M; y = REM_KY_U; edge = C_BL; }
        else if (strcmp(act, "后退") == 0) { x = REM_KX_M; y = REM_KY_D; edge = C_PU; }
        else if (strcmp(act, "左转") == 0) { x = REM_KX_L; y = REM_KY_M; edge = C_TL; }
        else if (strcmp(act, "右转") == 0) { x = REM_KX_R; y = REM_KY_M; edge = C_TL; }
        else if (strcmp(act, "停止") == 0) { x = REM_KX_M; y = REM_KY_M; edge = C_RD; }
        else if (strcmp(act, "减速") == 0) { x = 20;  y = REM_BTN_Y; w = 90; h = REM_BTN_H; edge = C_DIM; }
        else if (strcmp(act, "加速") == 0) { x = 130; y = REM_BTN_Y; w = 90; h = REM_BTN_H; edge = C_DIM; }

        if (x >= 0) {
            ui_fb_round(x, y, w, h, (h > 40) ? 12 : 10, C_WHITE);
            ui_fb_round(x + 3, y + 3, w - 6, h - 6, (h > 40) ? 9 : 7, edge);
            ui_fb_text(x + (w - ui_text_w(act)) / 2, y + (h - UI_TEXT_H) / 2, act, C_WHITE);
            ui_fb_flush(y / REM_LINE_H, (y + h + REM_LINE_H - 1) / REM_LINE_H);
            return;
        }
    }

    /* 整组还原（按下抬起、或点了空白落回原样） */
    rem_card(REM_KX_M, REM_KY_U, "前进", C_BL);
    rem_card(REM_KX_L, REM_KY_M, "左转", C_TL);
    ui_fb_round(REM_KX_M, REM_KY_M, REM_KW, REM_KH, 12, C_RD);
    text_center(REM_KY_M + 18, "停止", C_WHITE);
    rem_card(REM_KX_R, REM_KY_M, "右转", C_TL);
    rem_card(REM_KX_M, REM_KY_D, "后退", C_PU);
    ui_fb_flush(REM_KY_U / REM_LINE_H,
                (REM_KY_D + REM_KH + REM_LINE_H - 1) / REM_LINE_H);
    rem_btn(20, "减速 -");
    rem_btn(130, "加速 +");
    ui_fb_flush(REM_BTN_Y / REM_LINE_H,
                (REM_BTN_Y + REM_BTN_H + REM_LINE_H - 1) / REM_LINE_H);
}

/* 触摸：返回动作名（NULL=点空白），只改页面状态不下发命令 */
const char *ui_remote_input(uint8_t evt, uint16_t x, uint16_t y, uint8_t *speed_out)
{
    if (evt != TOUCH_EVT_DOWN) {
        return NULL;
    }
    const int tx = x, ty = y;

    if (ty >= REM_KY_U && ty < REM_KY_U + REM_KH &&
        tx >= REM_KX_M && tx < REM_KX_M + REM_KW) {
        return "前进";
    }
    if (ty >= REM_KY_D && ty < REM_KY_D + REM_KH &&
        tx >= REM_KX_M && tx < REM_KX_M + REM_KW) {
        return "后退";
    }
    if (ty >= REM_KY_M && ty < REM_KY_M + REM_KH) {
        if (tx >= REM_KX_L && tx < REM_KX_L + REM_KW) { return "左转"; }
        if (tx >= REM_KX_M && tx < REM_KX_M + REM_KW) { return "停止"; }
        if (tx >= REM_KX_R && tx < REM_KX_R + REM_KW) { return "右转"; }
    }
    if (ty >= REM_BTN_Y && ty < REM_BTN_Y + REM_KH) {
        int sp = speed_out ? *speed_out : 0;
        const char *act = NULL;
        if (tx >= 20 && tx < 110) {
            sp -= SPEED_STEP_PCT;
            act = "减速";
        } else if (tx >= 130 && tx < 220) {
            sp += SPEED_STEP_PCT;
            act = "加速";
        } else {
            return NULL;
        }
        if (sp < SPEED_MIN_PCT) sp = SPEED_MIN_PCT;
        if (sp > SPEED_MAX_PCT) sp = SPEED_MAX_PCT;
        if (speed_out) *speed_out = (uint8_t)sp;
        return act;
    }
    return NULL;
}

/* ═══════════════ 摄像头预览页 ═══════════════ */
void ui_cam_open(void)
{
    ui_cam_show(false, "探测摄像头...");
}

void ui_cam_show(bool present, const char *info)
{
    page_head("摄像头", C_TL);
    /* 预览框：圆角双层（外层 2px 边 + 内层面板），不做 JPEG 解码：
     * 屏 240×320，桥接模块只回 JPEG 字节流。y 从 54 起避开新标题条(22..44)。 */
    ui_fb_round(20, 54, 200, 182, 12, C_DIM);
    ui_fb_round(22, 56, 196, 178, 10, C_PN);
    text_center(128, present ? "模块在线" : "未检测到", present ? C_GR : C_DIM);
    /* ★ v0.3.18 文案纠正：原来写「点屏幕拍照」，但代码里点预览框只是重新
     *   probe 一遍模块（没有拍照、没有上传通道），按字面点下去什么都没发生。
     *   改成它真正做的事。 */
    text_center(158, "点屏幕重新检测", C_DIM);
    /* 信息行 */
    ui_fb_text(8, 248, info, C_YE);
    ui_page_hint("点屏幕上方返回");
    ui_fb_flush(0, UI_FB_ROWS);
}

/* ★ v0.3.18 删除 ui_cam_input()：定义了但全工程没有调用者（摄像头页的
 *   触摸分发直接在 main.c 里做：右上胶囊=返回、其它=重新探测）。 */

/* ═══════════════ 语音助手页（原「AI 对话」） ═══════════════
 * ★ v0.3.13 重做（春哥 2026-11-27：「按住变白闪一下又回紫、说话没用、
 *   图形不对、门限 20 那东西不要」）
 *
 *   ① 「按住还是紫」真因：按下只画了一次白，200ms 的 ui_ai_tick 每拍都把
 *      s_ai_btn_down 清掉重画回紫 ⇒ 视觉上只是闪了一下。
 *      现在按下/抬起由触摸事件驱动，tick 不再碰按钮。
 *   ② 「说话没用」有两条固件原因：
 *      a) KWS 模板为空时引擎照样在跑，但一个动作也产不出来 ⇒ 屏上永远
 *         「等待说话」，用户以为按钮坏了。现在页面直接写「未训练」，
 *         按钮变成「开始训练」，点它就地起训练（引导画面在语音测试页）。
 *      b) 原来识别词用 voice_word_cn(kws_idx) 取——k_acts[] 11 项、
 *         k_words[] 20 项，两张表下标语义不同，显示会串词（喊「前进」
 *         屏上出「停车」）。改用 voice_kws_action_name()，与识别同一张表。
 *   ③ 删掉「门限 %d」：那是现场标定用的内部数字，用户不需要看。
 *   ④ 图形改成与主页同一张机器人脸（面板卡 + 紫顶条 + 双眼 + 五段笑嘴），
 *      下方 8 段电平条只表示「听见多大声」，按住说话时按真电平跳。
 */
#define AI_CARD_X   6
#define AI_CARD_Y   44
#define AI_CARD_W   228
#define AI_CARD_H   188
#define AI_EYE_Y    96
#define AI_MOUTH_Y  164
#define AI_ST_Y     184             /* 状态字 184..200（第 9 行） */
#define AI_LV_Y     204             /* 电平 8 段 204..214（第 10 行） */
#define AI_BTN_X    8
#define AI_BTN_W    152
#define AI_BTN_Y    240
#define AI_BTN_H    60
#define AI_CAM_X    166
#define AI_CAM_W    66

#define AI_HOLD_TICKS  10           /* 结果保持 10 拍（200ms×10 = 2s） */
#define AI_DOWN_TICKS  30           /* 按下超时 6s 自动释放（防 UP 丢失卡死） */

typedef enum {
    AI_ST_IDLE = 0,                 /* 请说话 */
    AI_ST_LISTEN,                   /* 按住识别中 */
    AI_ST_RESULT,                   /* 显示识别结果 */
    AI_ST_NOTRAIN,                  /* 模板为空 → 按钮=开始训练 */
    AI_ST_NOTREADY,                 /* 引擎没起来 → 只能提示 */
} ai_state_t;

static ai_state_t s_ai_state;
static bool       s_ai_down;
static int        s_ai_base;        /* 按下瞬间的 last_idx（判这期间有没有新命中） */
static int        s_ai_hold;        /* 结果剩余保持拍数 */
static int        s_ai_down_cnt;    /* 按住已持续拍数 */
static int        s_ai_lv_shown;    /* 上次画的电平段数（变化才刷） */
static char       s_ai_word[16];
static int        s_ai_tmpl_done;   /* 已落盘模板数（未训练时显示进度用） */
static int        s_ai_tmpl_all;

static const char *ai_state_text(void)
{
    static char nb[20];
    switch (s_ai_state) {
    case AI_ST_LISTEN:   return "请说话";
    case AI_ST_RESULT:   return s_ai_word;
    case AI_ST_NOTRAIN:
        /* ★ v0.3.18 显示训练进度：模板是每训完一个词就落盘的，
         *   所以中断也不会归零 —— 用户能看到「已存 15/33」，知道还差多少，
         *   而不是只看到「未训练」以为白训了（春哥昨天的实际遭遇）。 */
        snprintf(nb, sizeof(nb), "已存 %d/%d", s_ai_tmpl_done, s_ai_tmpl_all);
        return nb;
    case AI_ST_NOTREADY: return "未就绪";
    default:             return "请说话";
    }
}

static uint16_t ai_state_color(void)
{
    switch (s_ai_state) {
    case AI_ST_LISTEN:   return C_GR;
    case AI_ST_RESULT:   return C_YE;
    case AI_ST_NOTRAIN:  return C_RD;
    case AI_ST_NOTREADY: return C_RD;
    default:             return C_TL;
    }
}

/* 机器人脸（与主页同一套尺：双眼 44×44 + 五段笑嘴）——静态，只在进页画一次 */
static void ai_draw_face(void)
{
    ui_fb_round(AI_CARD_X, AI_CARD_Y, AI_CARD_W, AI_CARD_H, 16, C_PN);
    ui_fb_round(AI_CARD_X + 2, AI_CARD_Y, AI_CARD_W - 4, 6, 3, C_PU);
    ui_fb_text(AI_CARD_X + 10, AI_CARD_Y + 10, "HONZOBOT", C_DIM);

    for (int e = 0; e < 2; e++) {
        const int ex = AI_CARD_X + 58 + e * 68;
        ui_fb_round(ex,      AI_EYE_Y,      44, 44, 12, C_TL);
        ui_fb_round(ex + 6,  AI_EYE_Y + 6,  32, 32, 8,  C_PN);
        ui_fb_round(ex + 11, AI_EYE_Y + 12, 11, 11, 4,  C_WHITE);
    }

    const int mx = 120, my = AI_MOUTH_Y;
    ui_fb_round(mx - 20, my,     40, 5, 2, C_TL);
    ui_fb_round(mx - 28, my - 5,  8, 5, 2, C_TL);
    ui_fb_round(mx + 20, my - 5,  8, 5, 2, C_TL);
    ui_fb_round(mx - 34, my - 9,  6, 5, 2, C_TL);
    ui_fb_round(mx + 28, my - 9,  6, 5, 2, C_TL);
}

/* 第 9 行：状态字（就绪/识别中/结果/未训练） */
static void ai_draw_state_line(void)
{
    const char *s = ai_state_text();
    ui_fb_box(AI_CARD_X + 4, AI_ST_Y - 2, AI_CARD_W - 8, 20, C_PN);
    ui_fb_text((240 - ui_text_w(s)) / 2, AI_ST_Y, s, ai_state_color());
}

/* 第 10 行：8 段电平（只有按住说话时才亮） */
static void ai_draw_level(int lv)
{
    ui_fb_box(AI_CARD_X + 4, AI_LV_Y - 2, AI_CARD_W - 8, 14, C_PN);
    for (int i = 0; i < 8; i++) {
        ui_fb_round(35 + i * 22, AI_LV_Y, 16, 10, 3,
                    (i < lv) ? C_GR : C_DIM);
    }
    s_ai_lv_shown = lv;
}

/* 按钮（第 12~15 行）：说话 / 开始训练 / 按下变白 */
static void ai_draw_btn(void)
{
    const bool train = (s_ai_state == AI_ST_NOTRAIN || s_ai_state == AI_ST_NOTREADY);
    const uint16_t bg = s_ai_down ? C_WHITE : (train ? C_YE : C_PU);
    const uint16_t fg = s_ai_down ? C_PU : (train ? C_BG : C_WHITE);
    const char *lab = s_ai_down ? "识别中" : (train ? "开始训练" : "说话");

    ui_fb_round(AI_BTN_X, AI_BTN_Y, AI_BTN_W, AI_BTN_H, 18, bg);
    ui_fb_text(AI_BTN_X + (AI_BTN_W - ui_text_w(lab)) / 2, AI_BTN_Y + 22, lab, fg);

    /* 相机：与遥控页车门卡同一风格（彩边 + 面板 + 彩字），
     * 原来是深灰实心块，在近黑底上就是一块「黑的」（用户已提过一次）。 */
    ui_fb_round(AI_CAM_X, AI_BTN_Y, AI_CAM_W, AI_BTN_H, 18, C_TL);
    ui_fb_round(AI_CAM_X + 2, AI_BTN_Y + 2, AI_CAM_W - 4, AI_BTN_H - 4, 16, C_PN);
    ui_fb_text(AI_CAM_X + (AI_CAM_W - ui_text_w("相机")) / 2, AI_BTN_Y + 22,
               "相机", C_TL);
}

/* 引擎/模板状态：每次进页与每拍复核（训练完自动从「未训练」变「请说话」） */
static void ai_refresh_state(void)
{
    if (voice_kws_get_thresh() < 0) {          /* 引擎没跑：音频通路或内存失败 */
        s_ai_state = AI_ST_NOTREADY;
        return;
    }
    int tm = 0;
    for (int i = 0; i < voice_kws_action_count(); i++) {
        tm += voice_kws_tmpl_of(i);
    }
    s_ai_tmpl_done = tm;
    s_ai_tmpl_all  = voice_kws_action_count() * KWS_TMPL_PER_ACT;
    /* ★ v0.3.45 修：原 (tm==0) 判「未训练」是逻辑洞——
     *   春哥训了一半存了 2/33 个模板，tm=2≠0 ⇒ 判成「已就绪」⇒ 按钮显示「说话」
     *   ⇒ 训练入口彻底消失 ⇒ 说命令词必然「未识别」⇒ 死循环，怎么点都进不了训练。
     *   改为「没训满就一直可训练」：tm < 应需总数 ⇒ 按钮=开始训练（点它跳语音测试页引导）。
     *   只有 33/33 全训完才切回「说话」识别态。 */
    s_ai_state = (tm < s_ai_tmpl_all) ? AI_ST_NOTRAIN : AI_ST_IDLE;
}

void ui_ai_open(void)
{
    page_head("语音识别", C_PU);
    s_ai_down     = false;
    s_ai_hold     = 0;
    s_ai_down_cnt = 0;
    s_ai_base     = -1;
    s_ai_lv_shown = -1;
    s_ai_word[0]  = '\0';
    ai_refresh_state();

    ai_draw_face();
    ai_draw_state_line();
    ai_draw_level(0);
    ai_draw_btn();
    ui_fb_flush(0, UI_FB_ROWS);
}

/* ★ 周期刷新（200ms）：只刷第 9/10 两行。
 *   整页 16 行要 1.3s，比周期还长 ⇒ 触点永远排队 ⇒「按钮按不了」的老病。 */
void ui_ai_tick(void)
{
    /* ① UP 丢了（手指滑出屏外等）也要能自动回到待机 */
    if (s_ai_down && ++s_ai_down_cnt > AI_DOWN_TICKS) {
        s_ai_down = false;
        s_ai_state = AI_ST_IDLE;
        ai_draw_btn();
        ui_fb_flush(12, 16);
    }

    /* ② 按住期间命中即出结果（不等松手，反馈更快） */
    if (s_ai_down && s_ai_state == AI_ST_LISTEN) {
        const int idx = voice_last_word_idx();
        if (idx >= 0 && idx != s_ai_base) {
            const char *w = voice_kws_action_name(idx);
            if (w != NULL && w[0] != '\0') {
                snprintf(s_ai_word, sizeof(s_ai_word), "%s", w);
                s_ai_state = AI_ST_RESULT;
                s_ai_hold  = AI_HOLD_TICKS;
                /* ★ v0.3.44 回音闭环：识别命中立刻播这个词（春哥「说一句回一句」）。
                 *   voice_say_clip 内部 amp_on/off + 600ms 回采静默，播报声不会
                 *   被自己回采成新命令；idx 与 g_voice_clips 下标同源，直接传。 */
                voice_say_clip(idx);
                ESP_LOGW(TAG, "@@AI 命中回读 [%d] %s", idx, w);
            }
        }
    }

    /* ③ 结果到点回待机（按住不放时先留着，松手再看 2s） */
    if (s_ai_state == AI_ST_RESULT && !s_ai_down && --s_ai_hold <= 0) {
        s_ai_state = AI_ST_IDLE;
        ai_draw_state_line();
        ui_fb_flush(9, 10);
    }

    /* ④ 模板状态复核：BLE `KWS CLEAR` 或训练完成要能反映到屏上 */
    if (!s_ai_down && (s_ai_state == AI_ST_IDLE || s_ai_state == AI_ST_NOTRAIN ||
                       s_ai_state == AI_ST_NOTREADY)) {
        const ai_state_t before = s_ai_state;
        ai_refresh_state();
        if (before != s_ai_state) {
            ai_draw_state_line();
            ai_draw_btn();
            ui_fb_flush(9, 10);
            ui_fb_flush(12, 16);
        }
    }

    /* ⑤ 电平：只有按住时才跳，静止不刷（省 SPI） */
    int lv = 0;
    if (s_ai_down) {
        const float db = voice_live_db();            /* 负 dB */
        lv = (int)((db + 55.0f) * 0.2f);             /* -55dB→0 段，-15dB→8 段 */
        if (lv < 0) { lv = 0; }
        if (lv > 8) { lv = 8; }
    }
    if (lv != s_ai_lv_shown) {
        ai_draw_level(lv);
        ui_fb_flush(10, 11);
    }
}

/* 返回值见 ui_pages.h 的 ui_ai_act_t：main 据此切页。
 * ★ 触摸反馈只用 DOWN/UP，不认 MOVE —— 按住时每 20ms 一个 MOVE 会把 UI 刷死
 *   （遥控页 v0.3.8 踩过同一个坑）。 */
int ui_ai_input(uint8_t evt, uint16_t x, uint16_t y)
{
    /* 相机：只认按下（UP 再触发会连进两次） */
    if (evt == TOUCH_EVT_DOWN &&
        x >= AI_CAM_X && x < AI_CAM_X + AI_CAM_W &&
        y >= AI_BTN_Y && y < AI_BTN_Y + AI_BTN_H) {
        return UI_AI_ACT_CAM;
    }

    const bool on_btn = (x >= AI_BTN_X && x < AI_BTN_X + AI_BTN_W &&
                         y >= AI_BTN_Y && y < AI_BTN_Y + AI_BTN_H);

    if (evt == TOUCH_EVT_DOWN && on_btn) {
        /* 未训练/未就绪：这个按钮先当「开始训练」用 */
        if (s_ai_state == AI_ST_NOTRAIN || s_ai_state == AI_ST_NOTREADY) {
            const esp_err_t e = voice_kws_train(-1);   /* 异步排队 */
            ESP_LOGI(TAG, "@@AI 开始训练 => %s", esp_err_to_name(e));
            if (e == ESP_OK) {
                bsp_audio_beep(1800, 60);
                return UI_AI_ACT_TRAIN;
            }
            ui_fb_round(AI_BTN_X, AI_BTN_Y, AI_BTN_W, AI_BTN_H, 18, C_RD);
            ui_fb_text(AI_BTN_X + (AI_BTN_W - ui_text_w("失败")) / 2,
                       AI_BTN_Y + 22, "失败", C_WHITE);
            ui_fb_flush(12, 16);
            return UI_AI_ACT_NONE;
        }
        s_ai_down     = true;
        s_ai_down_cnt = 0;
        s_ai_base     = voice_last_word_idx();
        s_ai_state    = AI_ST_LISTEN;
        s_ai_word[0]  = '\0';
        ai_draw_btn();
        ai_draw_state_line();
        ui_fb_flush(9, 10);
        ui_fb_flush(12, 16);
        /* ★ v0.3.44：原 50ms 一声滴太轻、春哥反馈「按下没提示音」。
         *   改 180ms 双拍（1200Hz+1800Hz），一按就明确知道已进入识别态。 */
        bsp_audio_chime(AUDIO_CHIME_OK);
        ESP_LOGI(TAG, "@@AI 按住说话 base=%d", s_ai_base);
        return UI_AI_ACT_NONE;
    }

    if (evt == TOUCH_EVT_UP && s_ai_down) {
        s_ai_down = false;
        const int idx = voice_last_word_idx();
        if (idx >= 0 && idx != s_ai_base) {
            const char *w = voice_kws_action_name(idx);
            snprintf(s_ai_word, sizeof(s_ai_word), "%s",
                     (w != NULL && w[0] != '\0') ? w : "未识别");
            s_ai_state = AI_ST_RESULT;
            s_ai_hold  = AI_HOLD_TICKS;
            /* ★ v0.3.44 松手命中也回读；与 tick 里命中去重（s_ai_state 已改 RESULT，
             *   tick 那条只认 LISTEN，不会二次播报）。 */
            voice_say_clip(idx);
            ESP_LOGW(TAG, "@@AI 松手回读 [%d] %s", idx, s_ai_word);
        } else if (s_ai_state == AI_ST_LISTEN) {
            snprintf(s_ai_word, sizeof(s_ai_word), "未识别");
            s_ai_state = AI_ST_RESULT;
            s_ai_hold  = AI_HOLD_TICKS;
            /* ★ v0.3.44 没听懂给反馈音，不再「什么都没有」 */
            bsp_audio_chime(AUDIO_CHIME_NACK);
            ESP_LOGW(TAG, "@@AI 未识别（NACK 提示）");
        }
        ai_draw_btn();
        ai_draw_state_line();
        ai_draw_level(0);
        ui_fb_flush(9, 11);
        ui_fb_flush(12, 16);
        ESP_LOGI(TAG, "@@AI 松开 idx=%d word=%s", idx, s_ai_word);
        return UI_AI_ACT_NONE;
    }
    return UI_AI_ACT_NONE;
}
