/**
 * @file  proto.c
 * @brief 0xAA55 帧协议 + 客户文本协议 + Lua API 原语
 */
#include "proto.h"
#include "app_config.h"
#include "app_types.h"
#include "board_pins.h"
#include "bsp_audio.h"      /* ★ v0.3.26 TONE 命令：放纯音听底噪 */
#include "bsp_i2c.h"
#include "bsp_io.h"
#include "bsp_power.h"
#include "crc16.h"
#include "drv_gray.h"
#include "drv_motor.h"
#include "line_follow.h"
#include "port_manager.h"
#include "app_cmd.h"
#include "voice.h"
#include "voice_kws.h"
#include "voice_clips.h"    /* ★ v0.3.36 SAY 命令：直接播语音片段 */
#include "voice_uart.h"
#include "wifi_sta.h"
#include "wifi_ota.h"
#include "wifi_prov.h"      /* ★ v0.29.4 PROV 命令：串口直接开配网热点（调试/验证入口） */
#include "ui.h"
/* #include "ota_update.h" */  /* 2026-11-23 恢复共存架构，纯 OTA 模式模块不用 */

#include "esp_log.h"
#include "esp_random.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

static const char *TAG = "proto";

static proto_tx_fn        s_tx;
static proto_app_hooks_t  s_hooks;
static SemaphoreHandle_t  s_tx_lock;
static uint8_t            s_seq;

/* 收帧状态机 */
typedef enum { RX_HUNT, RX_LEN, RX_BODY } rx_state_t;
static rx_state_t s_rx_state = RX_HUNT;
static uint8_t    s_rx_len_b[2];
static uint16_t   s_rx_len;
static uint16_t   s_rx_got;
static uint8_t    s_rx_buf[BLE_FRAME_MAX + 8];

/* 文本模式（客户 CX:/endLua） */
static char     s_text_buf[1024];
static size_t   s_text_len;
static bool     s_text_mode;

void proto_set_hooks(const proto_app_hooks_t *hooks)
{
    if (hooks) {
        s_hooks = *hooks;
    }
}

uint16_t proto_crc16(const uint8_t *data, size_t len)
{
    return crc16_ccitt(data, len);
}

esp_err_t proto_init(proto_tx_fn tx)
{
    s_tx = tx;
    s_tx_lock = xSemaphoreCreateMutex();
    s_rx_state = RX_HUNT;
    s_text_len = 0;
    s_text_mode = false;
    ESP_LOGI(TAG, "协议层就绪（AA55 帧 + CX:/endLua 文本）");
    return ESP_OK;
}

/* ───────── 发送 ───────── */

esp_err_t proto_send(uint8_t type, const void *payload, uint16_t len)
{
    if (s_tx == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    if (len + 5 > BLE_FRAME_MAX) {
        return ESP_ERR_INVALID_SIZE;
    }

    uint8_t pkt[BLE_FRAME_MAX + 8];
    uint16_t plen = (uint16_t)(len + 1);       /* LEN = TYPE + PAYLOAD */
    pkt[0] = 0xAA;
    pkt[1] = 0x55;
    pkt[2] = (uint8_t)(plen & 0xFF);
    pkt[3] = (uint8_t)(plen >> 8);
    pkt[4] = s_seq++;
    pkt[5] = type;
    if (len > 0 && payload != NULL) {
        memcpy(&pkt[6], payload, len);
    }
    /* CRC 覆盖：LEN(2) + SEQ(1) + TYPE(1) + PAYLOAD(len) = len + 4 = plen + 3 */
    uint16_t crc = proto_crc16(&pkt[2], (size_t)plen + 3);
    pkt[6 + len] = (uint8_t)(crc & 0xFF);
    pkt[7 + len] = (uint8_t)(crc >> 8);

    if (s_tx_lock) {
        xSemaphoreTake(s_tx_lock, portMAX_DELAY);
    }
    s_tx(pkt, (size_t)(8 + len));
    if (s_tx_lock) {
        xSemaphoreGive(s_tx_lock);
    }
    return ESP_OK;
}

void proto_log(const char *fmt, ...)
{
    char buf[160];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    proto_send(FRAME_LOG, buf, (uint16_t)strlen(buf));
}

/* ───────── 文本命令 ───────── */

/** 把 "M1(1,1,200)" 规整成 "M1 1 1 200"，便于 sscanf */
static void normalize(const char *src, char *dst, size_t n)
{
    size_t j = 0;
    bool last_space = true;
    for (size_t i = 0; src[i] != '\0' && j + 1 < n; i++) {
        char c = src[i];
        if (c == '(' || c == ')' || c == ',' || c == '\r' || c == '\n' || c == '\t') {
            c = ' ';
        }
        if (c == ' ') {
            if (last_space) {
                continue;
            }
            last_space = true;
        } else {
            last_space = false;
            /* ★ 只对 ASCII 小写转大写：toupper() 对 UTF-8 多字节（中文命令词
             *   "停/前进"）属未定义行为，不同 libc 结果不一，会破坏中文匹配。 */
            if (c >= 'a' && c <= 'z') {
                c = (char)(c - 'a' + 'A');
            }
        }
        dst[j++] = c;
    }
    dst[j] = '\0';
}

/* ═════════ 文本命令：按命令族拆分（一函数一业务域） ═════════
 * 每个 try_exec_xxx() 返回 true 表示"这条命令归我处理"，
 * 具体成败由 *out_err + resp 表达，便于 exec_text_nolock() 只做编排。
 */

/**
 * @brief 电机命令族：M1 <口> <方向> <速度> / M1 <口> <带符号速度> / STOP
 * @param n  sscanf 成功解析的参数个数（含命令名本身）
 */
static bool try_exec_motor(const char *name, int a, int b, int c, int n,
                          char *resp, size_t resp_len, esp_err_t *out_err)
{
    if (strcmp(name, "M1") != 0 && strcmp(name, "STOP") != 0) {
        return false;
    }

    if (strcmp(name, "STOP") == 0) {
        for (int p = 1; p <= PORT_COUNT; p++) {
            const port_state_t *st = port_manager_get((uint8_t)p);
            if (st != NULL && st->online && st->type == MOD_MOTOR) {
                motor_stop((uint8_t)p, st->i2c_addr);
            }
        }
        if (resp != NULL) {
            snprintf(resp, resp_len, "OK STOP ALL");
        }
        *out_err = ESP_OK;
        return true;
    }

    /* M1 的两种写法：四参数显式给方向；三参数用速度正负表方向 */
    const bool explicit_dir = (n >= 4);
    if (!explicit_dir && n != 3) {
        if (resp != NULL) {
            snprintf(resp, resp_len, "ERR USAGE M1 <port> <dir> <speed>");
        }
        *out_err = ESP_ERR_INVALID_ARG;
        return true;
    }

    const uint8_t port = (uint8_t)a;
    if (a < 1 || a > PORT_COUNT) {
        if (resp != NULL) {
            snprintf(resp, resp_len, "ERR PORT %d", a);
        }
        *out_err = ESP_ERR_INVALID_ARG;
        return true;
    }

    int spd = explicit_dir ? c : b;
    motor_mode_t mode;
    if (explicit_dir) {
        mode = (b == 0) ? MOTOR_MODE_REV : MOTOR_MODE_FWD;
    } else {
        mode = (spd >= 0) ? MOTOR_MODE_FWD : MOTOR_MODE_REV;
    }
    if (spd < 0) {
        spd = -spd;
    }
    if (spd > 255) {
        spd = 255;
    }
    const uint8_t duty = (uint8_t)((spd * PCT_MAX) / 255);   /* 0~255 → 0~100% */

    const port_state_t *st = port_manager_get(port);
    if (st == NULL || !st->online || st->type != MOD_MOTOR) {
        if (resp != NULL) {
            snprintf(resp, resp_len, "ERR NO MOTOR ON J%d", port);
        }
        *out_err = ESP_ERR_NOT_FOUND;
        return true;
    }

    *out_err = motor_set(port, st->i2c_addr, mode, duty);
    if (resp != NULL) {
        if (explicit_dir) {
            snprintf(resp, resp_len, "%s J%d %s %d%%",
                     (*out_err == ESP_OK) ? "OK" : "ERR",
                     port, (b == 0) ? "REV" : "FWD", duty);
        } else {
            snprintf(resp, resp_len, "%s J%d %s %d%%",
                     (*out_err == ESP_OK) ? "OK" : "ERR",
                     port, (mode == MOTOR_MODE_FWD) ? "FWD" : "REV", duty);
        }
    }
    return true;
}

/**
 * @brief 客户 Lua API 原语：S1 舵机 / K1 按键 / H1 巡线 / W2 灯 / R3 随机 / DS 延时
 */
static bool try_exec_lua_api(const char *name, int a, int b, int n,
                             char *resp, size_t resp_len, esp_err_t *out_err)
{
    *out_err = ESP_OK;

    if (strcmp(name, "S1") == 0) {
        if (n < 2) {
            if (resp != NULL) snprintf(resp, resp_len, "ERR USAGE S1 <angle>");
            *out_err = ESP_ERR_INVALID_ARG;
            return true;
        }
        int ang = (a < 0) ? 0 : ((a > SERVO_ANGLE_MAX) ? SERVO_ANGLE_MAX : a);
        servo_set_angle((uint8_t)ang);
        if (resp != NULL) snprintf(resp, resp_len, "OK SERVO %d", ang);
        return true;
    }
    if (strcmp(name, "K1") == 0) {
        int v = key_is_down(KEY_ID_2) ? 0 : 1;   /* 0=按下 1=松开（客户语义） */
        if (resp != NULL) snprintf(resp, resp_len, "%d", v);
        return true;
    }
    if (strcmp(name, "H1") == 0) {
        uint8_t p = port_manager_find_role(ROLE_GRAY_MAIN);
        gray_sample_t s;
        if (p != 0 && gray_read(p, &s) == ESP_OK) {
            int v = (s.state_bits & GRAY_STATE_MASK) ? 0 : 1;   /* 0=检测到线 */
            if (resp != NULL) snprintf(resp, resp_len, "%d", v);
            return true;
        }
        if (resp != NULL) snprintf(resp, resp_len, "-1");
        *out_err = ESP_ERR_NOT_FOUND;
        return true;
    }
    if (strcmp(name, "W2") == 0) {
        /* 单颗 WS2812：用亮度控制整体亮度，颜色保持绿色系 */
        int br = (a < 0) ? 0 : ((a > 255) ? 255 : a);
        led_set_rgb((uint8_t)(br / 4), (uint8_t)br, (uint8_t)(br / 4));
        if (resp != NULL) snprintf(resp, resp_len, "OK BRIGHT %d", br);
        return true;
    }
    if (strcmp(name, "R3") == 0) {
        if (n < 3) {
            if (resp != NULL) snprintf(resp, resp_len, "ERR USAGE R3 <min> <max>");
            *out_err = ESP_ERR_INVALID_ARG;
            return true;
        }
        int lo = (a < b) ? a : b;
        int hi = (a < b) ? b : a;
        int v = (hi == lo) ? lo : (lo + (int)(esp_random() % (uint32_t)(hi - lo + 1)));
        if (resp != NULL) snprintf(resp, resp_len, "%d", v);
        return true;
    }
    if (strcmp(name, "DS") == 0) {
        /* 真延时由 Lua 层做，这里只应答，避免阻塞 BLE 任务 */
        if (resp != NULL) snprintf(resp, resp_len, "OK DS %d", a);
        return true;
    }
    return false;
}

/**
 * @brief `KWS` 命令族（板上自研识别引擎的训练与自检入口）
 * @param sub 命令名之后的原文（可为空）
 *
 * 用法：
 *   `KWS`              查状态（引擎名、模板数、门限、最近命中与距离）
 *   `KWS LIST`         逐动作列模板数，形如 `1:3 2:3 3:0 ...`
 *   `KWS TRAIN`        训练全部 8 个动作（约 2 分钟，期间识别暂停）
 *   `KWS TRAIN 3`      只重训第 3 个动作（1 起）
 *   `KWS THR 30`       运行时改判据门限（现场标定，不用重新烧固件）
 *   `KWS CLEAR`        清空全部模板
 *
 * @note  训练是异步的：命令立刻返回 OK，任务在后台逐遍提示音。进度看串口日志。
 */
static esp_err_t exec_kws(const char *sub, char *resp, size_t resp_len)
{
    while (*sub == ' ') {
        sub++;
    }

    if (*sub == '\0') {
        if (resp != NULL) {
            voice_kws_report(resp, resp_len);
        }
        return ESP_OK;
    }

    if (strcmp(sub, "CLEAR") == 0) {
        const esp_err_t err = voice_kws_clear();
        if (resp != NULL) {
            snprintf(resp, resp_len, "%s KWS CLEARED",
                     (err == ESP_OK) ? "OK" : "ERR");
        }
        return err;
    }

    if (strcmp(sub, "LIST") == 0) {
        if (resp != NULL) {
            size_t used = 0;
            used += (size_t)snprintf(resp, resp_len, "OK KWS");
            const int n = voice_kws_action_count();
            for (int i = 0; i < n && used + 8 < resp_len; i++) {
                /* 只报模板数，不报名字：名字太长会把 96 字节的应答撑爆，
                 * 序号↔名字的对照在启动日志与本文档里都有。 */
                used += (size_t)snprintf(resp + used, resp_len - used, " %d:%d",
                                         i + 1, voice_kws_tmpl_of(i));
            }
        }
        return ESP_OK;
    }

    if (strncmp(sub, "THR", 3) == 0) {
        int v = 0;
        const esp_err_t err = (sscanf(sub + 3, "%d", &v) == 1)
                              ? ((voice_kws_set_thresh(v) < 0) ? ESP_ERR_INVALID_STATE : ESP_OK)
                              : ESP_ERR_INVALID_ARG;
        if (resp != NULL) {
            if (err == ESP_OK) {
                snprintf(resp, resp_len, "OK KWS THR %d", voice_kws_get_thresh());
            } else {
                snprintf(resp, resp_len, "ERR KWS THR <n>（%d..%d）",
                         KWS_THRESH_MIN, KWS_THRESH_MAX);
            }
        }
        return err;
    }

    if (strncmp(sub, "TRAIN", 5) == 0) {
        const char *p = sub + 5;
        while (*p == ' ') {
            p++;
        }
        int idx = -1;                      /* -1 = 全部 */
        if (*p != '\0' && sscanf(p, "%d", &idx) == 1) {
            idx -= 1;                      /* 对外 1 起，对内 0 起 */
        }
        const esp_err_t err = voice_kws_train(idx);
        if (resp != NULL) {
            if (err == ESP_OK) {
                snprintf(resp, resp_len, "OK KWS TRAIN %s —— 听提示音逐遍说，进度看串口日志",
                         (idx < 0) ? "ALL" : "1");
            } else {
                snprintf(resp, resp_len, "ERR KWS TRAIN %s", esp_err_to_name(err));
            }
        }
        return err;
    }

    if (resp != NULL) {
        snprintf(resp, resp_len, "ERR KWS USAGE: KWS|LIST|TRAIN [n]|CLEAR");
    }
    return ESP_ERR_INVALID_ARG;
}

/**
 * @brief 我方扩展命令：VER / MODE / RESCAN / CODE / BOOT / CAL / CALS / SENSOR
 */
static bool try_exec_system(const char *name, int a, int n,
                            char *resp, size_t resp_len, esp_err_t *out_err)
{
    *out_err = ESP_OK;

    if (strcmp(name, "VER") == 0) {
        if (resp != NULL) snprintf(resp, resp_len, "%s %s", FW_NAME, FW_VERSION);
        return true;
    }
    if (strcmp(name, "MODE") == 0) {
        if (n < 2) {
            if (resp != NULL) snprintf(resp, resp_len, "ERR USAGE MODE <0-3>");
            *out_err = ESP_ERR_INVALID_ARG;
            return true;
        }
        if (s_hooks.set_mode != NULL) {
            s_hooks.set_mode((uint8_t)a);
        }
        if (resp != NULL) snprintf(resp, resp_len, "OK MODE %d", a);
        return true;
    }
    if (strcmp(name, "LCD") == 0) {
        /* LCD TEST：画 8 色竖带 1.5s，用来判断屏的数据通路（SPI/DC/复位）通不通。
         * 不用重启板子，屏黑的时候先发这一条。 */
        ui_color_bars(LCD_SELFTEST_MS);
        if (resp != NULL) snprintf(resp, resp_len, "OK LCD TEST");
        return true;
    }
    if (strcmp(name, "RESCAN") == 0) {
        if (s_hooks.rescan != NULL) s_hooks.rescan();
        if (resp != NULL) snprintf(resp, resp_len, "OK RESCAN");
        return true;
    }
    if (strcmp(name, "CODE") == 0) {
        /* 补发 D48 SIG 地址编码（十口并行，≈370ms，会阻塞） */
        if (s_hooks.addr_code != NULL) s_hooks.addr_code();
        if (resp != NULL) snprintf(resp, resp_len, "OK CODE");
        return true;
    }
    if (strcmp(name, "BOOT") == 0) {
        /* BOOT <口>：让该口模块进烧录态（SIG 拉低 350ms ≥300ms 门限） */
        if (n < 2 || a < 1 || a > PORT_COUNT) {
            if (resp != NULL) snprintf(resp, resp_len, "ERR PORT");
            *out_err = ESP_ERR_INVALID_ARG;
            return true;
        }
        if (s_hooks.boot_port != NULL) s_hooks.boot_port((uint8_t)a);
        if (resp != NULL) snprintf(resp, resp_len, "OK BOOT J%d", a);
        return true;
    }
    if (strcmp(name, "KEY") == 0 || strcmp(name, "KEYL") == 0) {
        /* ★ v0.3.2 调试命令：`KEY <1-3>` 注入短按 / `KEYL <1-3>` 注入长按。
         *   用途：不碰面板按键也能验证 UI 导航链路（按键队列→ui_task→页面切换），
         *   把"按键没反应"拆成两半：注入有反应=软件通，面板按下无反应=硬件/按键。 */
        const bool is_long = (name[3] == 'L');
        if (n < 1 || a < 1 || a > 3) {
            if (resp != NULL) snprintf(resp, resp_len, "ERR USAGE KEY[L] <1-3>");
            *out_err = ESP_ERR_INVALID_ARG;
            return true;
        }
        if (s_hooks.key_inject != NULL) {
            s_hooks.key_inject((uint8_t)(a - 1),
                               (uint8_t)(is_long ? KEY_EVT_LONG : KEY_EVT_SHORT));
        }
        if (resp != NULL) snprintf(resp, resp_len, "OK KEY %d %s", a, is_long ? "LONG" : "SHORT");
        return true;
    }
    if (strcmp(name, "CAL") == 0) {
        if (s_hooks.cal_begin != NULL) s_hooks.cal_begin();
        if (resp != NULL) snprintf(resp, resp_len, "OK CAL BEGIN");
        return true;
    }
    if (strcmp(name, "CALS") == 0) {
        if (s_hooks.cal_step != NULL) s_hooks.cal_step();
        if (resp != NULL) snprintf(resp, resp_len, "OK CAL STEP");
        return true;
    }
    if (strcmp(name, "SENSOR") == 0) {
        if (s_hooks.get_sensor != NULL) {
            s_hooks.get_sensor(resp, resp_len);
        }
        return true;
    }
    if (strcmp(name, "ESTOP") == 0) {
        /* 上位机手动急停：锁存，必须再发 `VOICE 前进` 或按键才能解除 */
        app_cmd_estop(CMD_SRC_BLE);
        if (resp != NULL) snprintf(resp, resp_len, "OK ESTOP LATCHED");
        return true;
    }
    if (strcmp(name, "VSTAT") == 0) {
        voice_stats_t vs;
        voice_stats(&vs);
        if (resp != NULL) {
            /* UART 后端的四个计数只在 VOICE_ENGINE_SEL=3 时有意义，其他引擎恒 0。
             * RX 是"线通不通"的唯一判据：模块没插 / Pin2 没接模块 TX，RX 永远是 0；
             * SENT 涨而 UNK 也涨 = 模块吐的词不在 voice.c 的 k_words[] 里。 */
            voice_uart_stats_t us;
            voice_uart_stats(&us);
            snprintf(resp, resp_len,
                     "%s HEARD%lu MATCH%lu REJ%lu RX%lu SENT%lu BAD%lu UNK%lu LAST:%s",
                     voice_engine_name(vs.engine),
                     (unsigned long)vs.heard, (unsigned long)vs.matched,
                     (unsigned long)vs.rejected,
                     (unsigned long)us.rx_bytes, (unsigned long)us.sentences,
                     (unsigned long)us.bad, (unsigned long)us.unknown,
                     vs.last_text);
        }
        return true;
    }
    return false;
}

/* ───────── `WIFI` 命令族（网络前置，AI 本地对话不依赖，预留） ─────────
 *
 *   `WIFI`                    查状态（是否配置/连上/IP/信号）
 *   `WIFI <ssid> <pass>`      配置并连接（写入 NVS，重启自动回连）
 *   `WIFI OFF`                断开（凭据保留）
 *
 * ★ 必须在 normalize() 之前用原文匹配：SSID / 密码区分大小写，
 *   normalize 会把小写转大写，过一遍命令就废了。子命令词本身不区分大小写。
 */
static esp_err_t exec_wifi(const char *rest, char *resp, size_t resp_len)
{
    /* 跳过前导空格 */
    while (*rest == ' ') {
        rest++;
    }

    if (*rest == '\0') {
        char st[96];
        app_wifi_status(st, sizeof(st));
        if (resp != NULL) {
            snprintf(resp, resp_len, "%s", st);
        }
        return ESP_OK;
    }

    /* 子命令：OFF（不区分大小写） */
    char sub[8] = {0};
    size_t si = 0;
    const char *p = rest;
    while (*p != '\0' && *p != ' ' && si + 1 < sizeof(sub)) {
        char c = *p++;
        if (c >= 'a' && c <= 'z') {
            c = (char)(c - 'a' + 'A');
        }
        sub[si++] = c;
    }
    sub[si] = '\0';

    if (strcmp(sub, "OFF") == 0) {
        app_wifi_disconnect();
        if (resp != NULL) {
            snprintf(resp, resp_len, "OK WIFI OFF");
        }
        return ESP_OK;
    }

    /* `WIFI <ssid> <pass>`：ssid 取第一个空格前的串，密码取余下全部（可含空格） */
    const char *ssid = rest;
    const char *pass = "";
    const char *sp = strchr(rest, ' ');
    if (sp != NULL) {
        pass = sp + 1;                      /* 跳过空格，密码保留原始大小写 */
        while (*pass == ' ') {
            pass++;
        }
    }
    /* ssid 长度钳位（ proto 行缓冲足够，这里防手滑超长把 NVS 写爆） */
    char ssid_buf[33];
    size_t sl = (size_t)(sp != NULL ? (sp - rest) : strlen(rest));
    if (sl > 32) {
        sl = 32;
    }
    memcpy(ssid_buf, ssid, sl);
    ssid_buf[sl] = '\0';

    esp_err_t err = app_wifi_connect(ssid_buf, pass);
    if (resp != NULL) {
        if (err == ESP_OK) {
            snprintf(resp, resp_len, "OK WIFI connecting \"%s\" —— 用 WIFI 查状态", ssid_buf);
        } else {
            snprintf(resp, resp_len, "ERR WIFI %s", esp_err_to_name(err));
        }
    }
    return err;
}

/* ───────── `PROV` 命令族（2026-11-25 v0.29.4） ─────────
 *   `PROV`      开配网热点 HONZO-SETUP（异步就绪，回 OK 后约 1s 可搜到）
 *   `PROV OFF`  关热点回 STA
 *   `PROV ?`    查状态
 * ★ 用途：面板触摸之外，PC 串口/BLE 也能直接开热点——既方便现场验证
 *   「热点到底有没有广播」，也是长期备用的配网入口。 */
static esp_err_t exec_prov(const char *sub, char *resp, size_t resp_len)
{
    while (*sub == ' ') {
        sub++;
    }
    esp_err_t err = ESP_OK;
    if (strcmp(sub, "OFF") == 0) {
        wifi_prov_stop();
        if (resp != NULL) snprintf(resp, resp_len, "OK PROV OFF 热点已关回 STA");
    } else if (strcmp(sub, "?") == 0 || strcmp(sub, "STAT") == 0) {
        if (resp != NULL) {
            snprintf(resp, resp_len, "PROV state=%s ssid=HONZO-SETUP pass=12345678 ip=192.168.4.1",
                     wifi_prov_active() ? "ON" : "OFF");
        }
    } else {
        err = wifi_prov_start();
        if (resp != NULL) {
            if (err == ESP_OK) {
                snprintf(resp, resp_len, "OK PROV 热点已开 HONZO-SETUP，约1秒后可搜到；用 PROV OFF 关");
            } else {
                snprintf(resp, resp_len, "ERR PROV %s", esp_err_to_name(err));
            }
        }
    }
    return err;
}

/* ───────── `WIFIOTA` 命令（2026-11-24 WiFi OTA） ─────────
 *
 *   `WIFIOTA`                       查状态/用法
 *   `WIFIOTA http://IP:端口/firmware.bin`   触发 OTA（异步，立即返回）
 *
 * ★ 同 WIFI：URL 大小写敏感，必须在 normalize 之前用原文处理。
 */
static esp_err_t exec_wifi_ota(const char *rest, char *resp, size_t resp_len)
{
    while (*rest == ' ') {
        rest++;
    }

    /* 无参：查状态 + 用法 */
    if (*rest == '\0') {
        char st[128];
        wifi_ota_status(st, sizeof(st));
        if (resp != NULL) {
            snprintf(resp, resp_len,
                     "%s | 用法: WIFIOTA http://<电脑IP>:8070/firmware.bin", st);
        }
        return ESP_OK;
    }

    esp_err_t err = wifi_ota_start(rest);
    if (resp != NULL) {
        if (err == ESP_OK) {
            snprintf(resp, resp_len, "OK WIFIOTA 开始下载 %s —— 用 WIFIOTA 查进度", rest);
        } else {
            snprintf(resp, resp_len, "ERR WIFIOTA %s", esp_err_to_name(err));
        }
    }
    return err;
}

/**
 * @brief 文本命令总入口（调用方已持 I²C 锁）
 * @note  按"电机族 → Lua 原语族 → 系统族"顺序分发，命中即返回。
 *        三族都不认识 ⇒ ERR UNKNOWN。
 */
static esp_err_t exec_text_nolock(const char *line, char *resp, size_t resp_len)
{
    if (line == NULL) {
        return ESP_ERR_INVALID_ARG;
    }

    /* ★ WIFIOTA 特例：URL 大小写敏感（路径/文件名），必须在 normalize 之前原文处理。
     *   放在 WIFI 特例前面，避免 "WIFIOTA" 被当成 WIFI 的子命令。 */
    {
        const char *raw = line;
        while (*raw == ' ') {
            raw++;
        }
        char head[8] = {0};
        for (int i = 0; i < 7 && raw[i] != '\0'; i++) {
            char c = raw[i];
            if (c >= 'a' && c <= 'z') {
                c = (char)(c - 'a' + 'A');
            }
            head[i] = c;
        }
        if (strcmp(head, "WIFIOTA") == 0 &&
            (raw[7] == '\0' || raw[7] == ' ' || raw[7] == '\t')) {
            return exec_wifi_ota(raw + 7, resp, resp_len);
        }
    }

    /* ★ WIFI 特例：必须用原文（normalize 会转大写，毁掉 SSID/密码的大小写）。
     *   大小写不敏感地认 "WIFI " 前缀，参数部分保持原样传下去。 */
    {
        const char *raw = line;
        while (*raw == ' ') {
            raw++;
        }
        char head[5] = {0};
        for (int i = 0; i < 4 && raw[i] != '\0'; i++) {
            head[i] = raw[i];
        }
        for (int i = 0; i < 4; i++) {
            if (head[i] >= 'a' && head[i] <= 'z') {
                head[i] = (char)(head[i] - 'a' + 'A');
            }
        }
        if (strcmp(head, "WIFI") == 0 &&
            (raw[4] == '\0' || raw[4] == ' ' || raw[4] == '\t')) {
            return exec_wifi(raw + 4, resp, resp_len);
        }
    }

    char cmd[CMD_LINE_MAX];
    normalize(line, cmd, sizeof(cmd));

    if (resp != NULL && resp_len != 0) {
        resp[0] = '\0';
    }

    /* ★ VOICE 特例：需要完整原文，不能交给 sscanf（它只取 3 个整型参数）。
     *   用途：STUB 引擎下做端到端联调 —— BLE 发 `VOICE 停` 等价于麦克风听到「停」，
     *   从匹配 → 命令总线 → 控制任务 → 电机 的整条链路都能在没有麦克风时验证。
     *   真引擎接入后这条命令保留，作为回归测试入口。 */
    if (strncmp(cmd, "VOICE", 5) == 0 && (cmd[5] == '\0' || cmd[5] == ' ')) {
        const char *txt = cmd + 5;
        while (*txt == ' ') {
            txt++;
        }
        cmd_act_t act = voice_inject(txt);
        if (resp != NULL) {
            if (act == CMD_ACT_NONE) {
                snprintf(resp, resp_len, "ERR NO MATCH");
            } else {
                snprintf(resp, resp_len, "OK VOICE %s", app_cmd_act_name(act));
            }
        }
        return (act == CMD_ACT_NONE) ? ESP_ERR_NOT_FOUND : ESP_OK;
    }

    /* ★ KWS 特例：与 VOICE 同理，需要完整原文（TRAIN/LIST/CLEAR 是字符串子命令，
     *   sscanf 的 %d 取不到）。这是板上自研识别引擎的唯一配置入口。 */
    if (strncmp(cmd, "KWS", 3) == 0 && (cmd[3] == '\0' || cmd[3] == ' ')) {
        return exec_kws(cmd + 3, resp, resp_len);
    }

    /* ★ PROV 特例：子命令 OFF/? 是字符串，sscanf %d 取不到，用原文（已 normalize 成大写）。 */
    if (strncmp(cmd, "PROV", 4) == 0 && (cmd[4] == '\0' || cmd[4] == ' ')) {
        return exec_prov(cmd + 4, resp, resp_len);
    }

    /* ★ OTA 特例（2026-11-23 恢复 proj8 v0.1.6 共存架构）：
     *   OTA 服务（0x8018/0x8020/0x8022）已常驻在当前 BLE 里，无需切模式。
     *   `OTA` 命令只回提示（兼容老脚本），PC 端 ble_ota_client.py 直接连本机
     *   往 0x8022 发 START/固件/STOP 即可 —— 当年 704KB 就是这样传成功的。 */
    if (strcmp(cmd, "OTA") == 0) {
        if (resp != NULL) {
            snprintf(resp, resp_len, "ENTERING_OTA (OTA svc 0x8018 always-on)");
        }
        return ESP_OK;
    }

    /* ★ v0.3.26 TONE：放一段纯正弦，用来分辨「喇叭底噪」和「语音素材问题」。
     *   用法：`TONE 1000 3000` = 1kHz 响 3 秒。
     *   判断：纯音干净 = 功放/时钟没问题，那"噪音"来自素材或增益；
     *         纯音本身就沙 = 硬件（ES8311 时钟/功放）或音量过大削顶。 */
    if (strncmp(cmd, "TONE", 4) == 0 && (cmd[4] == '\0' || cmd[4] == ' ')) {
        int f = 1000, ms = 1000;
        sscanf(cmd + 4, "%d %d", &f, &ms);
        if (f < 200) { f = 200; }
        if (f > 5000) { f = 5000; }
        if (ms < 50) { ms = 50; }
        if (ms > 5000) { ms = 5000; }
        ESP_LOGW(TAG, "TONE %dHz %dms（听底噪用）", f, ms);
        bsp_audio_amp_on();
        bsp_audio_beep((uint16_t)f, (uint16_t)ms);
        bsp_audio_amp_off();
        if (resp != NULL) {
            snprintf(resp, resp_len, "OK TONE %d %d", f, ms);
        }
        return ESP_OK;
    }

    /* ★ v0.3.36 SAY：直接播一段语音，用来测「让它说话」+ 任意音量下的杂音。
     *   与 VOICE 的区别：VOICE <词> 只注入命令、不播报（无麦克风联调用），
     *   SAY 走的是 voice_post_act() 同一套 amp_on→play→amp_off→flush 时序，
     *   不动车、不依赖 KWS 模板有没有训练好、不需要对着麦克风说话。
     *   用法：SAY          → 播「停车」(默认 1)
     *         SAY 3        → 播第 3 条（0急停 1停车 2前进 3后退 4左转 5右转
     *                        6加速 7减速 8巡线 9运行 10暂停）
     *         SAY ALL      → 11 条依次播一遍（每条间隔 400ms），一次听全 */
    if (strncmp(cmd, "SAY", 3) == 0 && (cmd[3] == '\0' || cmd[3] == ' ')) {
        const char *arg = cmd + 3;
        while (*arg == ' ') {
            arg++;
        }
        const bool all = (strncmp(arg, "ALL", 3) == 0);
        int ci = 1;                       /* 默认「停车」 */
        if (!all && *arg != '\0' && sscanf(arg, "%d", &ci) != 1) {
            ci = 1;
        }
        if (ci < 0) { ci = 0; }
        if (ci >= VOICE_CLIP_COUNT) { ci = VOICE_CLIP_COUNT - 1; }
        const int first = all ? 0 : ci;
        const int last  = all ? (VOICE_CLIP_COUNT - 1) : ci;
        int n = 0;
        for (int i = first; i <= last; i++) {
            voice_say_clip(i);          /* 唯一入口：AMPEN 时序 + 清 RX + 回采静默 */
            n++;
            if (all && i < last) {
                vTaskDelay(pdMS_TO_TICKS(400));
            }
        }
        if (resp != NULL) {
            snprintf(resp, resp_len, "OK SAY %s clips=%d vol=%d%%",
                     all ? "ALL" : "", n, (int)bsp_audio_get_volume_pct());
        }
        return ESP_OK;
    }

    char name[CMD_NAME_MAX] = {0};
    int a = 0, b = 0, c = 0;
    int n = sscanf(cmd, "%7s %d %d %d", name, &a, &b, &c);

    esp_err_t err = ESP_OK;
    if (try_exec_motor(name, a, b, c, n, resp, resp_len, &err) ||
        try_exec_lua_api(name, a, b, n, resp, resp_len, &err) ||
        try_exec_system(name, a, n, resp, resp_len, &err)) {
        return err;
    }

    ESP_LOGW(TAG, "未知命令: %s", cmd);
    if (resp != NULL) {
        snprintf(resp, resp_len, "ERR UNKNOWN %s", name);
    }
    return ESP_ERR_NOT_SUPPORTED;
}

esp_err_t proto_exec_text(const char *line, char *resp, size_t resp_len)
{
    /* 文本命令会直接摸 I²C（电机/灰度），必须与巡线任务互斥 */
    bsp_i2c_lock();
    esp_err_t err = exec_text_nolock(line, resp, resp_len);
    bsp_i2c_unlock();
    return err;
}

/* ───────── 收帧 ───────── */

static void handle_frame(uint8_t seq, uint8_t type, const uint8_t *payload, uint16_t len)
{
    switch (type) {
    case FRAME_CMD: {
        uint8_t sub = (len > 0) ? payload[0] : 0;
        uint8_t ack[2] = { seq, 0x01 };
        switch (sub) {
        case CMD_RESET:
            ack[1] = 0x04;
            proto_send(FRAME_ACK, ack, 2);
            vTaskDelay(pdMS_TO_TICKS(50));
            if (s_hooks.reset) s_hooks.reset();
            break;
        case CMD_ENTER_BOOT:
            ack[1] = 0x04;
            proto_send(FRAME_ACK, ack, 2);
            ESP_LOGW(TAG, "收到进入烧录请求（USB-JTAG 需手动 BOOT）");
            break;
        case CMD_READ_VERSION: {
            char v[32];
            snprintf(v, sizeof(v), "%s %s", FW_NAME, FW_VERSION);
            proto_send(FRAME_ACK, v, (uint16_t)strlen(v));
            break;
        }
        case CMD_GET_SENSOR:
            proto_report_sensors();
            break;
        case CMD_RESCAN_PORT:
            if (s_hooks.rescan) s_hooks.rescan();
            proto_send(FRAME_ACK, ack, 2);
            break;
        case CMD_SET_MODE:
            if (s_hooks.set_mode && len >= 2) s_hooks.set_mode(payload[1]);
            proto_send(FRAME_ACK, ack, 2);
            break;
        case CMD_CAL_BEGIN:
            if (s_hooks.cal_begin) s_hooks.cal_begin();
            proto_send(FRAME_ACK, ack, 2);
            break;
        case CMD_CAL_STEP:
            if (s_hooks.cal_step) s_hooks.cal_step();
            proto_send(FRAME_ACK, ack, 2);
            break;
        default:
            ack[1] = 0x02;
            proto_send(FRAME_NACK, ack, 2);
            break;
        }
        break;
    }
    case FRAME_PROG_BEGIN:
    case FRAME_PROG_DATA:
    case FRAME_PROG_END:
    case FRAME_PROG_COMMIT: {
        /* 程序下载：本版只做"收下 + 回 ACK"，Lua 解释器与存储槽尚未接入（见 README 待办） */
        uint8_t ack[2] = { seq, (type == FRAME_PROG_COMMIT) ? 0x04 : 0x01 };
        proto_send(FRAME_ACK, ack, 2);
        break;
    }
    default:
        ESP_LOGD(TAG, "未处理帧 type=0x%02X len=%u", type, len);
        break;
    }
}

static void rx_reset(void)
{
    s_rx_state = RX_HUNT;
    s_rx_got = 0;
    s_rx_len = 0;
}

static void text_flush(void)
{
    s_text_buf[s_text_len] = '\0';
    if (s_text_len > 0) {
        char resp[96];
        proto_exec_text(s_text_buf, resp, sizeof(resp));
        if (resp[0]) {
            /* 文本协议应答：0x07 + 结果码，兼容客户 §2.3 */
            uint8_t ack[2] = { 0x07, 0x01 };
            proto_send(FRAME_LOG, ack, 2);
            proto_log("%s", resp);
        }
    }
    s_text_len = 0;
    s_text_mode = false;
}

void proto_feed(const uint8_t *data, size_t len)
{
    for (size_t i = 0; i < len; i++) {
        uint8_t b = data[i];

        /* 文本模式：一直收到 endLua / \n 或缓冲满
         * ★ 照电刺激定案（D:/电刺激 app_state.c）：PC 发裸 ASCII 命令以 \n 结尾，
         *   收到换行即执行一次。D56 早期只认 C 前缀 + endLua，导致 OTA\n 被当
         *   二进制帧丢弃、COTAendLua 又被 normalize 成 COTA 匹配失败 —— OTA 命令
         *   永远到不了 exec_text_nolock。这里补上 \n 行结束，两种协议并存。 */
        if (s_text_mode) {
            if (b == '\n' || b == '\r') {
                text_flush();              /* 电刺激标准：换行即行结束 */
                continue;
            }
            if (s_text_len + 1 < sizeof(s_text_buf)) {
                s_text_buf[s_text_len++] = (char)b;
            }
            if (s_text_len >= 5 &&
                memcmp(&s_text_buf[s_text_len - 5], "endLua", 5) == 0) {
                s_text_len -= 5;           /* 去掉结束标记 */
                text_flush();
            } else if (s_text_len + 8 >= sizeof(s_text_buf)) {
                text_flush();              /* 超长，按命令行整体执行 */
            }
            continue;
        }

        /* 文本命令触发：任意字母开头（电刺激裸命令 OTA\n / PING\n 等），
         * 兼容客户旧协议 CX:...endLua（C 同样落在本分支）。\r\n 按字节流自然处理。 */
        if (s_rx_state == RX_HUNT &&
            ((b >= 'A' && b <= 'Z') || (b >= 'a' && b <= 'z'))) {
            s_text_mode = true;
            s_text_len = 0;
            s_text_buf[s_text_len++] = (char)b;
            continue;
        }

        switch (s_rx_state) {
        case RX_HUNT:
            if (b == 0xAA) {
                s_rx_state = RX_LEN;
                s_rx_got = 0;
            }
            break;

        case RX_LEN:
            /* 进入本状态前刚收到 0xAA，这里只接受 0x55 */
            if (b == 0x55) {
                s_rx_state = RX_BODY;
                s_rx_got = 0;
            } else if (b != 0xAA) {
                rx_reset();
            }
            break;

        case RX_BODY:
            if (s_rx_got < 2) {
                s_rx_len_b[s_rx_got] = b;
            } else if (s_rx_got == 2) {
                s_rx_len = (uint16_t)s_rx_len_b[0] | ((uint16_t)s_rx_len_b[1] << 8);
                if (s_rx_len < 3 || s_rx_len > BLE_FRAME_MAX) {
                    rx_reset();
                    break;
                }
            }
            if (s_rx_got < sizeof(s_rx_buf)) {
                s_rx_buf[s_rx_got] = b;
            }
            s_rx_got++;

            /* 收齐：2(LEN) + LEN + 2(CRC) */
            /* 整帧 = LEN(2) + SEQ(1) + TYPE(1) + PAYLOAD(LEN-1) + CRC(2) = LEN + 5 */
            if (s_rx_got >= (uint16_t)(s_rx_len + 5)) {
                uint8_t  seq = s_rx_buf[2];
                uint8_t  type = s_rx_buf[3];
                uint16_t plen = (uint16_t)(s_rx_len - 1);
                uint16_t crc_rx = (uint16_t)s_rx_buf[3 + s_rx_len] |
                                  ((uint16_t)s_rx_buf[4 + s_rx_len] << 8);
                /* s_rx_buf = LEN(2)+SEQ(1)+TYPE(1)+PAYLOAD(LEN-1) = LEN+3 字节 */
                uint16_t crc_calc = proto_crc16(s_rx_buf, (size_t)s_rx_len + 3);
                if (crc_rx == crc_calc) {
                    handle_frame(seq, type, &s_rx_buf[4], plen);
                } else {
                    uint8_t nack[2] = { seq, 0x03 };
                    proto_send(FRAME_NACK, nack, 2);
                }
                rx_reset();
            }
            break;

        default:
            /* 状态值越界（理论上不可达）：丢弃残余，回到寻帧态，防止卡死 */
            rx_reset();
            break;
        }
    }
}

/* ───────── 传感器上报 ───────── */

/* 上报负载布局（我方扩展帧 FRAME_SENSOR，非客户协议原文）。
 * ★ 用枚举而非裸偏移：客户端解析代码与固件必须引用同一套名字。 */
enum {
    RPT_OFS_MODE  = 0,                              /* [0]    运行模式       */
    RPT_OFS_VBAT  = 1,                              /* [1]    电池百分比     */
    RPT_OFS_FLAGS = 2,                              /* [2]    bit0 充电/bit1 USB */
    RPT_OFS_PORT  = 3,                              /* [3..]  十口类型，每口 1 字节 */
    RPT_OFS_GRAY  = RPT_OFS_PORT + PORT_COUNT,      /* [13..] 主灰度 5 路 NORM */
    RPT_OFS_ERR   = RPT_OFS_GRAY + GRAY_CH_COUNT,   /* [18..] 偏差 ×100 (int16 LE) */
    RPT_LEN       = RPT_OFS_ERR + 2,
};

void proto_report_sensors(void)
{
    uint8_t p[RPT_LEN];
    memset(p, 0xFF, sizeof(p));

    p[RPT_OFS_MODE]  = s_hooks.get_mode ? (uint8_t)s_hooks.get_mode() : (uint8_t)MODE_IDLE;
    int pct = bsp_power_vbat_percent();
    p[RPT_OFS_VBAT]  = (uint8_t)((pct < 0) ? 0 : ((pct > PCT_MAX) ? PCT_MAX : pct));
    p[RPT_OFS_FLAGS] = (uint8_t)((bsp_power_charging() ? 0x01 : 0x00) |
                                 (bsp_power_usb_present() ? 0x02 : 0x00));

    for (int i = 0; i < PORT_COUNT; i++) {
        const port_state_t *st = port_manager_get((uint8_t)(i + 1));
        p[RPT_OFS_PORT + i] = (uint8_t)((st != NULL) ? st->type : MOD_NONE);
    }

    uint8_t gp = port_manager_find_role(ROLE_GRAY_MAIN);
    if (gp != 0) {
        gray_sample_t s;
        if (gray_read(gp, &s) == ESP_OK) {
            for (int i = 0; i < GRAY_CH_COUNT; i++) {
                /* 12bit ADC 原始值 → 0~100 百分比（整数运算，避免浮点除法误差累积） */
                uint32_t v = ((uint32_t)s.analog[i] * PCT_MAX) / ADC_FULL_SCALE_12B;
                p[RPT_OFS_GRAY + i] = (uint8_t)((v > PCT_MAX) ? PCT_MAX : v);
            }
        }
    }

    int16_t err100 = 0;
    if (s_hooks.get_error != NULL) {
        float e = s_hooks.get_error();
        if (e > LF_ERR_CLAMP) {
            e = LF_ERR_CLAMP;
        }
        if (e < -LF_ERR_CLAMP) {
            e = -LF_ERR_CLAMP;
        }
        err100 = (int16_t)(e * 100.0f);
    }
    p[RPT_OFS_ERR]     = (uint8_t)((uint16_t)err100 & 0xFFu);
    p[RPT_OFS_ERR + 1] = (uint8_t)((uint16_t)err100 >> 8);
    proto_send(FRAME_SENSOR, p, sizeof(p));
}
