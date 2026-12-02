/**
 * @file  main.c
 * @brief 寻迹小车主控（ESP32-S3RH2）—— 启动编排 + 状态机 + 三个常驻任务
 *
 * 硬件对应关系见 04_项目文档/设计文档/主机/主机_原理图功能对应表_v1.0_2026-11-11.md
 *
 * 上电顺序（错了会掉电重启，别乱改）：
 *   ① PWR_HOLD(GPIO35)=1 锁电源
 *   ② 3V3 稳定即用（D56 起 5V 轨常开：U10 EN=R19→BAT_P，无软件开关）
 *   ③ 等 500ms 让十口模块起来 → 再枚举
 */
#include "app_config.h"
#include "app_types.h"
#include "app_cmd.h"
#include "board_pins.h"
#include "bsp_audio.h"
#include "bsp_i2c.h"
#include "bsp_io.h"
#include "bsp_power.h"
#include "drv_gray.h"
#include "drv_motor.h"
#include "drv_cam.h"        /* ★ v0.3.0 摄像头页 cam_probe */
#include "line_follow.h"
#include "port_manager.h"
#include "drv_touch.h"      /* GT911 电容触摸（J15B，I²C 0x14，轮询） */
#include "ui_prog.h"        /* ★ v0.22.0 板载编程页（积木互扣 UI） */
#include "ui_pages.h"       /* ★ v0.3.0 新页面：遥控/摄像头/AI对话 */
#include "proto.h"
#include "ui.h"
#include "voice.h"
#include "voice_kws.h"      /* 语音测试页 KEY1/2 调门限 */
#include "wifi_sta.h"
#include "wifi_prov.h"      /* ★ v0.29.0 扫码配网 */
#include "wifi_ota.h"       /* ★ v0.27.0 面板固件升级 */
#include "ota_config.h"
#include "ble_link.h"
/* #include "ota_update.h" */  /* 2026-11-23 恢复共存架构，纯 OTA 模式模块不用 */

#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_mac.h"      /* ★ v0.3.15 蓝牙信息页取 MAC */
#include "driver/gpio.h"   /* v0.2.22d：app_main 首行屏线抢占 */
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "nvs.h"           /* ★ v0.23.0 关机黑匣子（offlog） */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "main";

static volatile car_mode_t s_mode = MODE_IDLE;

/* ★ v0.3.18 主页主按钮「已画出的模式」：模式变了才重画按钮那 4 行。
 *   不存这个就会每秒重画一次（330ms），白占 SPI。初值给 MODE_MAX = 一定会画一次。 */
static car_mode_t s_home_mode_shown = MODE_MAX;
static volatile bool       s_stop_request;
static float               s_last_error;
static lf_output_t         s_last_out;
static int16_t             s_last_l_duty = -999;
static int16_t             s_last_r_duty = -999;

/* 手动短动作（语音"后退/左转/右转"）状态 */
static cmd_act_t           s_manual_act = CMD_ACT_NONE;
static int64_t             s_manual_until_ms;
/* 急停提示音只播一次的边沿标记（锁存期间每 10ms 都会进这个分支，别连播） */
static bool                s_estop_chimed;
/* 巡线基础速度（语音"加速/减速"可改） */
static uint8_t             s_base_speed = LF_BASE_SPEED;

/* MC902 式五项菜单（KEY1 左 / KEY2 右 / KEY3 短按确认），默认停在端口页 */
static int                 s_menu_sel = 2;

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

/* ═══ 关机黑匣子（v0.23.0，2026-11-22）═══
 * 病根：自关机反复出现但从未定性——关机瞬间的证据只在串口上，脱机使用抓不到。
 * 方案：200ms 采一组 {按键, VBAT, PWR_HOLD, CDET} 存内存环（10s），
 *       do_power_off() 一进就把「原因 + 环」写 NVS；
 *       下次开机自动整段打印。三条关机路径（长按/低电/软关机）全走 do_power_off，
 *       只要是固件主动关机，这里必留痕；
 *       ★ 若开机黑匣子里是旧数据（本次关机没写新记录）⇒ 不是固件关的，
 *         是电源链自己掉的（Q2/PWRG/C85 硬件层），按五节审开关机电路。 */
#define OFFLOG_N        50                  /* 50 × 200ms = 10s */
typedef struct {
    uint32_t t_ms;                          /* 开机以来 ms */
    uint8_t  keys;                          /* bit0 K1 / bit1 K2 / bit2 K3（stable） */
    uint16_t vbat_mv;
    uint8_t  hold;                          /* PWR_HOLD 电平 */
    uint8_t  cdet;                          /* USB 在位（充电判定） */
} offlog_samp_t;                            /* 9B × 50 = 450B */
static offlog_samp_t s_offlog[OFFLOG_N];
static int s_offlog_len = 0;                /* 已采条数（≤N） */
static int s_offlog_pos = 0;                /* 下一写入位置（环形） */

static void offlog_sample(void)
{
    offlog_samp_t *s = &s_offlog[s_offlog_pos];
    s->t_ms   = (uint32_t)now_ms();
    s->keys   = (uint8_t)(key_is_down(KEY_ID_1) | key_is_down(KEY_ID_2) << 1 |
                          key_is_down(KEY_ID_3) << 2);
    s->vbat_mv = (uint16_t)bsp_power_vbat_mv();
    s->hold   = (uint8_t)gpio_get_level(PIN_PWR_HOLD);
    s->cdet   = bsp_power_charging() ? 1 : 0;
    s_offlog_pos = (s_offlog_pos + 1) % OFFLOG_N;
    if (s_offlog_len < OFFLOG_N) {
        s_offlog_len++;
    }
}

static void offlog_save(const char *reason)
{
    nvs_handle_t h;
    if (nvs_open("diag", NVS_READWRITE, &h) != ESP_OK) {
        ESP_LOGE(TAG, "黑匣子：NVS open 失败，关机原因没存上");
        return;
    }
    uint8_t buf[8 + OFFLOG_N * sizeof(offlog_samp_t)];
    const uint32_t boot_ms = (uint32_t)now_ms();
    memcpy(buf, &boot_ms, 4);
    buf[4] = (uint8_t)s_offlog_len;
    strncpy((char *)&buf[5], reason, 3);
    /* reason 可能很长，单独存字符串键，结构里只留首 3 字节校验 */
    memcpy(&buf[8], s_offlog, sizeof(offlog_samp_t) * s_offlog_len);
    nvs_set_blob(h, "offlog", buf, (size_t)(8 + sizeof(offlog_samp_t) * s_offlog_len));
    nvs_set_str(h, "offlog_why", reason);
    nvs_commit(h);
    nvs_close(h);
    ESP_LOGW(TAG, "@@OFFLOG 黑匣子已写：原因=%s，采样 %d 条", reason, s_offlog_len);
}

static void offlog_print_boot(void)
{
    nvs_handle_t h;
    if (nvs_open("diag", NVS_READONLY, &h) != ESP_OK) {
        return;                                     /* 没存过 = 首次 */
    }
    uint8_t buf[8 + OFFLOG_N * sizeof(offlog_samp_t)];
    size_t len = sizeof(buf);
    char why[64] = {0};
    size_t why_len = sizeof(why);
    const bool has = nvs_get_blob(h, "offlog", buf, &len) == ESP_OK &&
                     nvs_get_str(h, "offlog_why", why, &why_len) == ESP_OK;
    nvs_close(h);
    if (!has) {
        return;
    }
    const int n = buf[4];
    ESP_LOGW(TAG, "@@OFFLOG ── 上次关机黑匣子：原因=%s，采样 %d 条 ──", why, n);
    const offlog_samp_t *s = (const offlog_samp_t *)&buf[8];
    const uint32_t off_ms = (uint32_t)buf[0] | ((uint32_t)buf[1] << 8) |
                            ((uint32_t)buf[2] << 16) | ((uint32_t)buf[3] << 24);
    for (int i = 0; i < n; i++) {
        ESP_LOGW(TAG, "@@OFFLOG -%5.1fs K=%d%d%d VBAT=%u HOLD=%u CDET=%u",
                 (off_ms - s[i].t_ms) / 1000.0,
                 s[i].keys & 1, (s[i].keys >> 1) & 1, (s[i].keys >> 2) & 1,
                 s[i].vbat_mv, s[i].hold, s[i].cdet);
    }
    ESP_LOGW(TAG, "@@OFFLOG ── 判读：VBAT<6300=低电关机；K3 连续 2s=长按关机；"
                  "两者都不是=电源链硬件掉电 ──");
}

/* 前向声明：do_power_off() 先于 stop_all() 定义，需提前声明避免隐式声明 */
static void stop_all(void);

/**
 * @brief 统一的关机出口（照「蓝牙语音输入器」power_off 的先后次序）
 *
 *   输入器里的顺序是：振动反馈 → 关 LED → 关麦克风 → 拉低 PWR_HOLD → 深睡兜底。
 *   本板对应：提示音反馈 → 停电机 → 灭屏提示 → bsp_power_off()（关 5V / 释放锁存 / 兜底）。
 *
 * ★ 为什么强调"先给反馈再断电"：断电是瞬间的，用户按了没按到根本无从判断 ——
 *   按 2s 没反应会以为死机接着猛按，反而把 Q1 反复开合。响一声 + 屏上出字，
 *   用户就知道"按到了"。
 *
 * @note 本函数不返回（bsp_power_off 末尾要么断电、要么深睡）。
 */
static void do_power_off(const char *reason)
{
    bsp_power_off_begin();             /* ★ 先立关机标志：锁存看门狗让路（单元库防重入条） */
    ESP_LOGW(TAG, "关机：%s", reason);
    offlog_save(reason);               /* ★ 黑匣子先落盘（断电前最后的写入窗口） */

    /* ★ v0.3.33 关机第一刀：停掉 KWS 识别任务。
     *   关机提示音(POWOFF) 必然要开功放，若识别任务还活着，它的 MIC 正采到的
     *   就是这声提示音 → 命中「停车」→ voice_post_act 又开功放念一遍 →
     *   用户听到"关机尖叫 + 停车 + 底噪"。停任务是从源头斩断这条路，
     *   比任何静默时间戳都可靠（关机后本来也不再听命令）。 */
    voice_kws_stop();
    ESP_LOGW(TAG, "@@OFF-ECHO 关机：KWS 已停，防提示音被回采成停车");

    /* ★★ 2026-11-12 春哥定：长按 2s 到点，**按住状态就关机**，让用户知道可以松手 ★★
     *
     * 反馈顺序按"最快、最不依赖其它模块"排：
     *   ① 响一声（几十 ms 到耳朵）
     *   ② 灭灯（瞬时）
     *   ③ 灭背光 ← 最明确的"已关机"信号，黑屏=可以松手
     * 这里**不再画 "POWER OFF" 文字**：背光一灭字也看不见，白等 250ms，
     * 而用户要的恰恰是"到点立刻给信号"。 */
    bsp_audio_chime(AUDIO_CHIME_POWOFF);   /* 关机下行双音：用户听到就知可以松手 */
    led_set_off();
    backlight_set(0);                  /* ★ 黑屏 = 已关机，可以松手 */
    stop_all();                        /* 停电机，防止断电前乱转 */
    bsp_power_off();                   /* 关 5V → 释放 PWR_HOLD → 断电 / 软关机 */
    while (1) {                        /* 理论上到不了这里 */
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/**
 * @brief 复位原因的中文名
 *
 * ★ 反复重启时这是**唯一能定性**的证据：
 *   BROWNOUT = 供电跟不上（射频/背光一开就塌），改代码没用，得看电池和 5V 轨；
 *   PANIC/看门狗 = 固件 bug，会有 backtrace；
 *   上电 = 真的是在掉电。
 */
static const char *reset_reason_name(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return "上电复位";
    case ESP_RST_EXT:       return "外部 RST 脚";
    case ESP_RST_SW:        return "软件重启";
    case ESP_RST_PANIC:     return "★ panic（固件异常）";
    case ESP_RST_INT_WDT:   return "★ 中断看门狗";
    case ESP_RST_TASK_WDT:  return "★ 任务看门狗";
    case ESP_RST_WDT:       return "看门狗";
    case ESP_RST_DEEPSLEEP: return "深睡唤醒";
    case ESP_RST_BROWNOUT:  return "★★ 欠压 brownout（供电塌了）";
    case ESP_RST_SDIO:      return "SDIO";
    case ESP_RST_USB:       return "USB 复位（烧录器/串口工具触发）";
    case ESP_RST_JTAG:      return "JTAG 复位";
    default:                return "未知";
    }
}

/* ───────── 电机分发 ───────── */

static void apply_side(uint8_t port, int16_t pct)
{
    if (port == 0) {
        return;
    }
    const port_state_t *st = port_manager_get(port);
    if (st == NULL || !st->online || st->type != MOD_MOTOR) {
        return;
    }
    if (pct == 0) {
        motor_stop(port, st->i2c_addr);
        return;
    }
    motor_mode_t m = (pct > 0) ? MOTOR_MODE_FWD : MOTOR_MODE_REV;
    uint8_t duty = (uint8_t)((pct > 0 ? pct : -pct) > 100 ? 100 : (pct > 0 ? pct : -pct));
    motor_set(port, st->i2c_addr, m, duty);
}

static void drive_all(int16_t left, int16_t right)
{
    /* 变化小于 2% 不重发，省 I²C 带宽（100Hz 下否则每轮 8 次写） */
    if (s_last_l_duty != DRIVE_DUTY_INVALID && abs((int)(left - s_last_l_duty)) < DRIVE_DEADBAND_PCT &&
        abs((int)(right - s_last_r_duty)) < DRIVE_DEADBAND_PCT) {
        return;
    }
    s_last_l_duty = left;
    s_last_r_duty = right;

    bsp_i2c_lock();
    apply_side(port_manager_find_role(ROLE_MOTOR_LF), left);
    apply_side(port_manager_find_role(ROLE_MOTOR_LR), left);
    apply_side(port_manager_find_role(ROLE_MOTOR_RR), right);
    apply_side(port_manager_find_role(ROLE_MOTOR_RF), right);
    bsp_i2c_unlock();
}

static void stop_all(void)
{
    s_last_l_duty = -999;
    s_last_r_duty = -999;
    bsp_i2c_lock();
    for (int p = 1; p <= PORT_COUNT; p++) {
        const port_state_t *st = port_manager_get((uint8_t)p);
        if (st && st->online && st->type == MOD_MOTOR) {
            motor_stop((uint8_t)p, st->i2c_addr);
        }
    }
    bsp_i2c_unlock();
}

/* ───────── 命令执行（唯一执行入口） ───────── */

/**
 * @brief 命令来源的中文名（★ 只给屏显用；日志与 BLE 协议仍用英文 token）
 */
static const char *src_cn(cmd_src_t s)
{
    switch (s) {
    case CMD_SRC_LINE:  return "巡线";
    case CMD_SRC_VOICE: return "语音";
    case CMD_SRC_BLE:   return "蓝牙";
    case CMD_SRC_KEY:   return "按键";
    default:            return "保护";
    }
}

/**
 * @brief 命令的听觉反馈分发：语音来源→播命令词语音，其他来源→提示音
 * @note  ★ 语音来源不播 chime：命令词 clip 在语音任务里播（播音期间 KWS
 *          任务被阻塞不读 MIC，喇叭声不会回流成二次识别）；若在这里再播
 *          chime 会与 clip 混音。按键/BLE 没有词可念，用短提示音确认。
 */
static void cmd_feedback(const cmd_event_t *ev, audio_chime_t chime_id)
{
    if (ev->src == CMD_SRC_VOICE) {
        return;     /* 词语音由 voice_inject() 的回声链路播，此处静默 */
    }
    bsp_audio_chime(chime_id);
}

/**
 * @brief 把一条命令落到模式/电机上
 * @param ev 命令快照，不可为 NULL
 *
 * @note ★ 这是**全车唯一的命令执行点**：语音、BLE、按键三种来源都汇到这里。
 *          新增来源（遥控器/云端）只需 app_cmd_submit()，不许另写执行逻辑，
 *          否则又会出现"语音停不住车"的问题。
 *       语音说"后退/左转/右转"是瞬时意图 → 进入 MODE_MANUAL 跑固定时长，
 *       到点自动回 IDLE；要它一直动就连续喊（每喊一次刷新计时）。
 */
static void cmd_apply(const cmd_event_t *ev)
{
    if (ev == NULL) {
        return;
    }

    switch (ev->act) {
    case CMD_ACT_STOP:
        stop_all();
        line_follow_reset();
        s_manual_act = CMD_ACT_NONE;
        s_mode = MODE_IDLE;
        /* ★ v0.3.15 不再整屏弹「停车」：
         *   原来任何 STOP 都会 ui_message 覆盖整屏（遥控页返回、语音停车、
         *   某处误触都算），画完就没人重绘 => 用户看到「跳出来一个停车，
         *   直接跑那里去了」，而且回不到原页面。停车是常态操作，
         *   用提示音 + 状态栏就够了；急停(ESTOP)才保留强提示。 */
        cmd_feedback(ev, AUDIO_CHIME_STOP);     /* ★ 电机已停后才响，停车零延迟 */
        ESP_LOGI(TAG, "停车（来源 %s）", app_cmd_src_name(ev->src));
        break;

    case CMD_ACT_FORWARD:
    case CMD_ACT_LINE:
    case CMD_ACT_RUN:
        /* "前进"同时是急停的解除动作：喊了前进 = 明确要它再动。
         * 巡线/运行 与前进同效（现阶段车上唯一可执行程序就是巡线程序；
         * 等积木程序引擎落地后，RUN 改为执行 NVS 里的积木程序）。 */
        app_cmd_clear_estop();
        line_follow_reset();
        s_manual_act = CMD_ACT_NONE;
        s_mode = MODE_LINE;
        /* 同上：不再整屏弹窗 */
        cmd_feedback(ev, AUDIO_CHIME_RESUME);   /* 起步上行双音 = 已在跑 */
        ESP_LOGI(TAG, "起步巡线（%s，来源 %s，基础速度 %d%%）",
                 app_cmd_act_name(ev->act), app_cmd_src_name(ev->src), s_base_speed);
        break;

    case CMD_ACT_PAUSE:
        /* 程序挂起：停电机、保留速度档与 PID 状态，"运行/前进"即恢复。
         * 与"停车"的区别：停车是彻底回 IDLE 清巡线状态。 */
        stop_all();
        s_manual_act = CMD_ACT_NONE;
        s_mode = MODE_IDLE;
        /* 同上：不再整屏弹窗 */
        cmd_feedback(ev, AUDIO_CHIME_STOP);
        ESP_LOGI(TAG, "暂停（来源 %s，速度档保留 %d%%）",
                 app_cmd_src_name(ev->src), s_base_speed);
        break;

    case CMD_ACT_BACKWARD:
    case CMD_ACT_TURN_LEFT:
    case CMD_ACT_TURN_RIGHT:
        s_manual_act = ev->act;
        s_manual_until_ms = now_ms() + MANUAL_ACTION_MS;
        s_mode = MODE_MANUAL;
        cmd_feedback(ev, AUDIO_CHIME_OK);       /* 短动作确认音 */
        ESP_LOGI(TAG, "%s（来源 %s，%dms）", app_cmd_act_name(ev->act),
                 app_cmd_src_name(ev->src), MANUAL_ACTION_MS);
        break;

    case CMD_ACT_SPEED_UP:
    case CMD_ACT_SPEED_DOWN: {
        int v = (int)s_base_speed +
                ((ev->act == CMD_ACT_SPEED_UP) ? SPEED_STEP_PCT : -SPEED_STEP_PCT);
        if (v < SPEED_MIN_PCT) {
            v = SPEED_MIN_PCT;
        }
        if (v > SPEED_MAX_PCT) {
            v = SPEED_MAX_PCT;
        }
        s_base_speed = (uint8_t)v;
        line_follow_set_speed(s_base_speed);
        cmd_feedback(ev, AUDIO_CHIME_OK);
        ESP_LOGI(TAG, "基础速度 → %d%%", s_base_speed);
        break;
    }

    case CMD_ACT_ESTOP:
        /* 急停在 app_cmd_submit() 里已转成锁存，正常不会走到这里；
         * 万一走到，也按急停处理，不做任何"继续跑"的动作。 */
        app_cmd_estop(ev->src);
        break;

    case CMD_ACT_NONE:
    default:
        ESP_LOGW(TAG, "收到未知命令 %d，忽略", (int)ev->act);
        break;
    }
}

/* ───────── 各模式的单步执行（一模式一函数） ───────── */

/**
 * @brief 巡线模式单步：读灰度 → PID → 差速下发
 * @param dt_ms 距上一轮的毫秒数（PID 的积分/微分用）
 * @note  失败处理分两类：找不到灰度模块 = 进 FAULT；单次读失败 = 只恢复总线、
 *        保持上一轮输出，避免偶发 I²C 抖动直接停车。
 */
static void step_line_mode(uint32_t dt_ms)
{
    uint8_t gp = port_manager_find_role(ROLE_GRAY_MAIN);
    if (gp == 0) {
        ui_message("无灰度模块", "检查J5J6", UI_RED);
        s_mode = MODE_FAULT;
        stop_all();
        return;
    }

    gray_sample_t s;
    bsp_i2c_lock();
    esp_err_t err = gray_read(gp, &s);
    bsp_i2c_unlock();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "J%d 灰度读失败: %s", gp, esp_err_to_name(err));
        bsp_i2c_recover(gp);
        return;
    }

    line_follow_step(s.state_bits, s.analog, s.thresh, dt_ms, &s_last_out);
    s_last_error = s_last_out.error;

    if (s_last_out.stop) {
        stop_all();
        led_set_fault();
    } else {
        drive_all(s_last_out.left_pct, s_last_out.right_pct);
        led_set_running();
    }
}

/**
 * @brief 手动短动作单步：后退 / 原地转，到点自动停车回 IDLE
 * @param now 当前毫秒
 * @note  超时用绝对时刻比较而非累加 tick，单次调度卡顿不会让动作超期。
 */
static void step_manual_mode(int64_t now)
{
    if (now >= s_manual_until_ms) {
        stop_all();
        s_manual_act = CMD_ACT_NONE;
        s_mode = MODE_IDLE;
        return;
    }

    switch (s_manual_act) {
    case CMD_ACT_BACKWARD:
        drive_all(-MANUAL_SPEED_PCT, -MANUAL_SPEED_PCT);
        break;
    case CMD_ACT_TURN_LEFT:
        drive_all(-MANUAL_SPEED_PCT, MANUAL_SPEED_PCT);
        break;
    case CMD_ACT_TURN_RIGHT:
        drive_all(MANUAL_SPEED_PCT, -MANUAL_SPEED_PCT);
        break;
    default:
        /* 没设定动作就停下，不带病跑 */
        stop_all();
        s_mode = MODE_IDLE;
        break;
    }
}

/**
 * @brief 空转/故障态：只保证电机是停的，不反复刷 I²C
 */
static void step_idle_mode(void)
{
    /* 进 IDLE 的第一轮把电停掉，之后不再刷总线 */
    if (s_last_l_duty != 0 || s_last_r_duty != 0) {
        stop_all();
        s_last_l_duty = 0;
        s_last_r_duty = 0;
    }
}

/* ───────── 控制任务（100Hz） ───────── */

static void ctrl_task(void *arg)
{
    (void)arg;
    int64_t t_prev = now_ms();
    uint8_t report_cnt = 0;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(LF_PERIOD_MS));
        int64_t t_now = now_ms();
        uint32_t dt = (uint32_t)(t_now - t_prev);
        t_prev = t_now;

        /* ★① 急停锁存：全车最高优先级，不排队、不看当前模式、不等命令队列。
         *     即使队列被塞满、语音任务卡死，这一条也照样执行 —— 这是"喊停必须停"
         *     的兜底保证。解除只能靠「前进」命令或人工按键。 */
        if (app_cmd_estop_latched()) {
            /* 急停锁存边沿：只播一次（2400Hz 急促三连，全表最刺耳）。
             * 播放放在 stop_all() 之后——先保安全，再给反馈。 */
            if (!s_estop_chimed) {
                s_estop_chimed = true;
                stop_all();
                bsp_audio_chime(AUDIO_CHIME_ESTOP);
            }
            if (s_mode != MODE_FAULT) {
                stop_all();
                s_mode = MODE_FAULT;
                s_manual_act = CMD_ACT_NONE;
                ui_message("急停", "按K1解除", UI_RED);
                ESP_LOGW(TAG, "急停锁存中（来源 %s），喊「前进」或按 KEY1 解除",
                         app_cmd_src_name(app_cmd_estop_source()));
            }
            if (++report_cnt >= REPORT_EVERY_N_CTRL) {
                report_cnt = 0;
                proto_report_sensors();
            }
            continue;
        }
        s_estop_chimed = false;         /* 解除后重新武装边沿标记 */

        /* ★② 消化命令：一轮可能来多条（连喊两句），全部按优先级取完 */
        cmd_event_t ev;
        while (app_cmd_take(&ev)) {
            cmd_apply(&ev);
        }

        /* ★③ 按模式执行单步 */
        switch (s_mode) {
        case MODE_LINE:
            step_line_mode(dt);
            break;
        case MODE_MANUAL:
            step_manual_mode(t_now);
            break;
        case MODE_IDLE:
        case MODE_FAULT:
        default:
            step_idle_mode();
            break;
        }

        /* 5Hz 上报传感器（BLE 未连时 proto_send 会直接丢） */
        if (++report_cnt >= REPORT_EVERY_N_CTRL) {
            report_cnt = 0;
            proto_report_sensors();
        }
    }
}

/* ───────── 端口扫描任务（1Hz） ───────── */

static void port_task(void *arg)
{
    (void)arg;
    uint64_t last_low_check = 0;

    while (1) {
        port_manager_tick();

        /* 低电保护：1s 判一次，连续 3s 低于 6.3V 才关机 */
        uint64_t t = (uint64_t)(now_ms() / 1000);
        if (t != last_low_check) {
            last_low_check = t;
            /* 插着 USB 充电时不因"电压低"关机（此时电压不代表电池真实状态） */
            if (!bsp_power_usb_present() && bsp_power_should_cutoff()) {
                ESP_LOGW(TAG, "电池低压 %d mV，主动关机", bsp_power_vbat_mv());
                bsp_audio_chime(AUDIO_CHIME_LOWBAT);   /* 低电慢三连，再接关机下行音 */
                do_power_off("LOW BATTERY");
            }
        }
        vTaskDelay(pdMS_TO_TICKS(PORT_SCAN_PERIOD_MS));
    }
}

/* ───────── UI / 按键任务（5Hz） ───────── */

/* ───────── 按键独立任务 ─────────
 * ★ 2026-11-12 新增：按键原来在 ui_task 里轮询，但刷一屏要 1.2 秒（1MHz SPI
 *   阻塞发送），这段时间按键完全不响应：按下去没动静、长按也判不准。
 *   开关机是安全动作，必须独立成任务、20ms 一轮，事件走队列交给 ui_task 处理。 */
typedef struct {
    key_event_t ev;
    key_id_t    id;
} key_msg_t;

static QueueHandle_t s_key_q;

static void key_task(void *arg)
{
    (void)arg;
    uint8_t dbg = 0;                 /* ★ v0.14.3 按键诊断：500ms 打一次原始电平 */
    while (1) {
        key_id_t id = KEY_ID_MAX;
        key_event_t ev = keys_poll(&id);

        /* ★@@KEYDBG：K1/K2 无反应，先分清是软件读不到还是硬件电平不变。
         *   1 = 松开（上拉），0 = 按下（接地）。
         *   按住 K1 时这行里 K1 不变 0 → 硬件问题（按键/走线/上拉）；
         *   变 0 但 UI 没反应 → 软件问题（到这里查）。 */
        if (++dbg >= 25) {
            dbg = 0;
            /* ★ 2026-11-21 排查"自动关机"：这行带上电源三要素——
             *   VBAT（低电误判？） / PWR_HOLD（锁存掉了？） / CDET（USB 判定？）。
             *   自动关机瞬间的这一行就是判据：VBAT 掉到 6.3V 以下=低电关机正常；
             *   VBAT 满但 HOLD 突变 0=固件主动关机（往下翻日志看谁调的）；
             *   全都正常却断电=硬件断（复位/欠压），看复位原因行。 */
            ESP_LOGI(TAG, "@@KEYDBG K1=%d K2=%d K3=%d VBAT=%dmV PCT=%d%% HOLD=%d CDET=%d",
                     gpio_get_level(PIN_KEY_1),
                     gpio_get_level(PIN_KEY_2),
                     gpio_get_level(PIN_KEY_PWR),
                     bsp_power_vbat_mv(),
                     bsp_power_vbat_percent(),
                     gpio_get_level(PIN_PWR_HOLD),
                     (int)bsp_power_usb_present());
        }

        /* ★★ 关机绝不排队（2026-11-12）★★
         * 原先 KEY3 长按走队列交给 ui_task，而 ui_task 刷一屏要 1.2s，
         * 用户按住 2s 到点后最坏还要再等 1.2s 才灭屏 —— 手感就是"按了没反应"，
         * 于是继续猛按。关机是安全动作，必须在这里就地执行。 */
        if (ev == KEY_EVT_LONG && id == KEY_ID_3) {
            do_power_off("KEY3 LONG 2s");
        }

        /* 黑匣子采样：10 × 20ms = 200ms 一条（独立于刷屏，永远活着） */
        static uint8_t s_offlog_tick = 0;
        if (++s_offlog_tick >= 10) {
            s_offlog_tick = 0;
            offlog_sample();
            bsp_power_latch_watchdog();   /* ★v0.23.3 锁存看门狗（200ms，单元库 README 条款） */
        }

        if (ev != KEY_EVT_NONE && s_key_q != NULL) {
            key_msg_t m = { ev, id };
            if (xQueueSend(s_key_q, &m, 0) != pdTRUE) {
                ESP_LOGW(TAG, "按键队列满，丢弃事件 ev=%d id=%d", (int)ev, (int)id);
            } else {
                /* ★ v0.3.2 修误导：key_id_t 从 0 开始（KEY_ID_1=0），原来打 id 直接输出，
                 *   日志写「1=KEY1」实际 id=1 是 KEY2，排查时被带偏过一次。这里 +1 打。 */
                ESP_LOGI(TAG, "@@KEY 事件 ev=%d(%s) id=%d(KEY%d)",
                         (int)ev, (ev == KEY_EVT_SHORT ? "短按" : "长按"),
                         (int)id + 1, (int)id + 1);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

/* ── UI 两级导航状态（v0.9.0）：-1 = 主界面，0~3 = JMC2108 四大子页 ── */
#define UI_PAGE_VOICE_TEST  4       /* v0.13.0 语音测试页（内置测试「语音」格进入） */
#define UI_PAGE_PROG        5       /* ★ v0.22.0 板载编程页（主界面「程序应用」卡进入） */
#define UI_PAGE_OTA         6       /* ★ v0.27.0 固件升级页（系统设置「固件升级」进入） */
#define UI_PAGE_PROV        7       /* ★ v0.29.0 扫码配网页（升级页「扫码配网」按钮进入） */
#define UI_PAGE_REMOTE      8       /* ★ v0.3.0 遥控/运动页（主页「程序应用」卡长按或子页进入） */
#define UI_PAGE_CAM         9       /* ★ v0.3.0 摄像头预览页 */
#define UI_PAGE_AI         10       /* ★ v0.3.0 AI对话页（本地KWS占位） */
#define UI_PAGE_INFO       11       /* ★ v0.3.15 通用信息页（蓝牙/版本/自检读数） */
#define UI_PAGE_AUDIODIAG  12       /* ★ v0.3.43 音频检测页：6 段声音逐段试听（语音测试页长按K2进入） */
static int     s_ui_page  = -1;         /* ★ v0.3.2 开机进主界面（原 =UI_PAGE_VOICE_TEST 是
                                         *   v0.13.1 触摸/按键都不可用时的临时首屏，已恢复） */
static uint8_t s_item_cnt = 4;
static uint8_t s_home_sel = 0;          /* ★ v0.3.6 记住主界面 Dock 选中格，
                                         *   从子页/遥控/AI 返回时高亮回到原来那格 */
static bool    s_ota_confirm = false;   /* 升级页二次确认标志：第一次按3武装，第二次才触发 */
/* ★ v0.3.13 从语音助手页「开始训练」进来的训练会话：
 *   训练结束（或取消）后自动退回语音助手页，看得到「请说话」，形成闭环。
 *   必须等"真的进过训练"再判结束 —— 刚排队的那几拍 training 还是 false。 */
static bool    s_voice_from_ai   = false;
static bool    s_voice_seen_train = false;

/* ★ v0.3.10 升级页状态刷新（WiFi 通道关闭后重写）
 *   原来显示「WiFi 已连接 / 未配网扫二维码」，现在只报蓝牙链路：
 *   BLE OTA（0x8018）常驻监听，手机/电脑连上就能发固件，屏上不需要做任何事，
 *   所以这里只是把"能不能升级"这个事实显示出来，不再有开始按钮。
 *   wifi_ota_status() 保留调用（桩会回 IDLE），万一以后恢复 WiFi 通道不用改。 */
static void ota_page_refresh(void)
{
    char ost[96] = {0};
    wifi_ota_status(ost, sizeof(ost));
    const char *btshort = ble_link_connected() ? "已连接" : "未连接";
    const char *oshort  = strstr(ost, "RUNNING") ? "升级中请稍候"
                        : strstr(ost, "SUCCESS") ? "升级完成"
                        : "待机";
    ui_ota_show(btshort, oshort, -1, s_ota_confirm);
}

/* ═══════ 通用信息页（★ v0.3.15）═══════
 * 设置里的「蓝牙」「版本」、自检里的「光电」「触碰」原来都是点了没反应或
 * 只响一声。现在统一跳到这一页，把真实数值摆出来，触摸/K3 返回设置页。 */
static char        s_info_buf[6][44];
static const char *s_info_ptr[6];
/* ★ v0.3.18 信息页返回目标 + 标题留档（供 ui_repaint 重画）
 *   原来返回写死回「系统设置」，从自检页点「光电/触碰」进来的信息页
 *   一按返回就被扔到设置里，用户找不到自己刚才在哪个菜单。 */
static const char *s_info_title = "";
static uint16_t    s_info_color = UI_C_TL;
static int         s_info_back  = 3;

static void info_show(const char *title, uint16_t color)
{
    for (int i = 0; i < 6; i++) {
        s_info_ptr[i] = (s_info_buf[i][0] != '\0') ? s_info_buf[i] : NULL;
    }
    s_info_title = title;
    s_info_color = color;
    s_ui_page = UI_PAGE_INFO;
    ui_info_open(title, color, s_info_ptr, 6);
}

static void info_clear(void)
{
    memset(s_info_buf, 0, sizeof(s_info_buf));
}

/* 蓝牙信息页：名称/MAC/连接状态/怎么用 */
static void show_ble_page(void)
{
    uint8_t mac[6] = { 0 };
    esp_read_mac(mac, ESP_MAC_BT);
    info_clear();
    snprintf(s_info_buf[0], sizeof(s_info_buf[0]), "蓝牙名称 HONZOBOT");
    snprintf(s_info_buf[1], sizeof(s_info_buf[1]),
             "MAC %02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    snprintf(s_info_buf[2], sizeof(s_info_buf[2]), "状态 %s",
             ble_link_connected() ? "已连接" : "广播中");
    snprintf(s_info_buf[3], sizeof(s_info_buf[3]), "手机 App 连接后用");
    snprintf(s_info_buf[4], sizeof(s_info_buf[4]), "可语音/升级固件");
    s_info_back = 3;
    info_show("蓝牙连接", UI_C_BL);
    ESP_LOGW(TAG, "@@INFO 蓝牙页");
}

/* 版本信息页 */
static void show_ver_page(void)
{
    info_clear();
    snprintf(s_info_buf[0], sizeof(s_info_buf[0]), "固件 v%s", FW_VERSION);
    snprintf(s_info_buf[1], sizeof(s_info_buf[1]), "编译 %s", __DATE__);
    snprintf(s_info_buf[2], sizeof(s_info_buf[2]), "电池 %d.%02dV",
             bsp_power_vbat_mv() / 1000, (bsp_power_vbat_mv() % 1000) / 10);
    snprintf(s_info_buf[3], sizeof(s_info_buf[3]), "蓝牙 %s",
             ble_link_connected() ? "已连接" : "未连接");
    snprintf(s_info_buf[4], sizeof(s_info_buf[4]), "语音 %s",
             voice_kws_training() ? "训练中" : (voice_kws_get_thresh() >= 0 ? "就绪" : "未就绪"));
    s_info_back = 3;
    info_show("关于本机", UI_C_PU);
    ESP_LOGW(TAG, "@@INFO 版本页 v%s", FW_VERSION);
}

static void ui_repaint(void);       /* 前向：selftest_enter 的彩灯分支要用 */

/* ═══════ 设备自检 6 格统一入口（★ v0.3.18）═══════
 * 格序：0光电 1触碰 2彩灯 / 3马达 4语音 5摄像头
 * 原来触摸分支实现了 6 格，中键分支只写了 3/4/5，光电/触碰/彩灯按中键
 * 只响一声 beep —— 同一页面两套逻辑，按键用户会以为「这几个格子坏了」。
 * 现在两边都走这里，谁也别想漏。 */
static void selftest_enter(int idx)
{
    if (idx < 0) {
        idx = 0;
    }
    if (idx > 5) {
        idx = 5;
    }
    s_menu_sel = (uint8_t)idx;

    switch (idx) {
    case 3:                                     /* 马达 → 遥控/运动页 */
        s_ui_page = UI_PAGE_REMOTE;
        ui_remote_open();
        ESP_LOGW(TAG, "@@SELF 马达 → 遥控页");
        return;
    case 4:                                     /* 语音 → 语音测试页 */
        s_ui_page = UI_PAGE_VOICE_TEST;
        ui_voice_test_open();
        ESP_LOGW(TAG, "@@SELF 语音 → 语音测试页");
        return;
    case 5:                                     /* 摄像头 → 预览页 */
        s_ui_page = UI_PAGE_CAM;
        ui_cam_open();
        ESP_LOGW(TAG, "@@SELF 摄像头 → 预览页");
        return;
    case 0: {                                   /* 光电 → 5 路读数 */
        const uint8_t gp = port_manager_find_role(ROLE_GRAY_MAIN);
        gray_sample_t smp;
        memset(&smp, 0, sizeof(smp));
        info_clear();
        if (gp >= 1 && gray_read(gp, &smp) == ESP_OK && smp.valid) {
            snprintf(s_info_buf[0], sizeof(s_info_buf[0]),
                     "光电 口%d 状态 %02X", gp, smp.state_bits);
            snprintf(s_info_buf[1], sizeof(s_info_buf[1]),
                     "CH1 %u CH2 %u CH3 %u",
                     smp.analog[0], smp.analog[1], smp.analog[2]);
            snprintf(s_info_buf[2], sizeof(s_info_buf[2]),
                     "CH4 %u CH5 %u", smp.analog[3], smp.analog[4]);
        } else {
            snprintf(s_info_buf[0], sizeof(s_info_buf[0]), "光电 未检测到模块");
            snprintf(s_info_buf[1], sizeof(s_info_buf[1]), "检查 J5/J6 接线");
        }
        s_info_back = 1;                        /* 回到自检页，不是设置页 */
        info_show("光电", UI_C_GR);
        return;
    }
    case 1:                                     /* 触碰 → 三个键实时电平 */
        info_clear();
        snprintf(s_info_buf[0], sizeof(s_info_buf[0]), "K1 %s",
                 gpio_get_level(PIN_KEY_1) ? "松开" : "按下");
        snprintf(s_info_buf[1], sizeof(s_info_buf[1]), "K2 %s",
                 gpio_get_level(PIN_KEY_2) ? "松开" : "按下");
        snprintf(s_info_buf[2], sizeof(s_info_buf[2]), "K3 %s",
                 gpio_get_level(PIN_KEY_PWR) ? "松开" : "按下");
        s_info_back = 1;
        info_show("触碰", UI_C_YE);
        return;
    default: {                                  /* 彩灯 → 循环换色 */
        static const uint8_t kc[4][3] = {
            { 255, 0, 0 }, { 0, 255, 0 }, { 0, 0, 255 }, { 255, 255, 255 }
        };
        static int ci = 0;
        ci = (ci + 1) & 3;
        led_set_rgb(kc[ci][0], kc[ci][1], kc[ci][2]);
        ui_repaint();
        ESP_LOGW(TAG, "@@SELF 彩灯 → 第 %d 色", ci);
        return;
    }
    }
}

static int ui_item_count(int page)
{
    static const uint8_t n[4] = { 2, 6, 6, 6 };   /* 程序应用2(v0.3.18去假项) / 设备自检6 / 运行参数6 / 系统设置6 */
    return (page >= 0 && page < 4) ? (int)n[page] : 4;
}

/* ★ v0.3.18 信息页返回（左键 / 中键 / 右上胶囊三处共用）
 *   回到进来的那一页：设置(3) 或 自检(1)。原来一律回设置页。 */
static void info_back(void)
{
    if (s_info_back == 1) {
        s_ui_page = 1;
        s_menu_sel = 0;
        s_item_cnt = ui_item_count(1);
        ui_subpage(1, 0);
    } else {
        s_ui_page = 3;
        s_item_cnt = ui_item_count(3);
        ui_subpage(3, s_menu_sel);
    }
    ESP_LOGI(TAG, "@@INFO 返回 page=%d", s_ui_page);
}

/* ★ v0.3.6 主界面入口分发（触摸 Dock 与物理中键共用）
 *   0 = 板载编程页  1 = 遥控/运动页  2 = AI 对话页  3 = 系统设置子页
 *   原 1~3 是「内置测试/修改数据/系统设置」——产线自检菜单占着首页一级入口，
 *   真正的遥控/AI 反而藏在自检页第 3/7 格后面（春哥 2026-11-26 指出）。
 *   现在自检/参数表降级到 设置 →「设备自检」「电机参数」。 */
static void home_enter(int idx)
{
    s_home_sel = (uint8_t)((idx < 0) ? 0 : (idx > 3 ? 3 : idx));
    switch (idx) {
    case 0:
        s_ui_page = UI_PAGE_PROG;
        ui_prog_open();
        ESP_LOGI(TAG, "@@HOME 进编程页");
        return;
    case 1:
        s_ui_page = UI_PAGE_REMOTE;
        ui_remote_open();
        ESP_LOGI(TAG, "@@HOME 进遥控页");
        return;
    case 2:
        s_ui_page = UI_PAGE_AI;
        ui_ai_open();
        ESP_LOGI(TAG, "@@HOME 进AI对话页");
        return;
    default:
        s_ui_page = 3;
        s_menu_sel = 0;
        s_item_cnt = ui_item_count(3);
        ui_subpage(3, 0);
        ESP_LOGI(TAG, "@@HOME 进系统设置页");
        return;
    }
}

/* ★ v0.3.6 新页面统一返回
 *   摄像头页是从 AI 页进的 → 返回 AI 页；其余（遥控/AI）→ 回主界面。
 *   原来这两处都退回「内置测试」子页（v0.3.0 的临时接法），自检已不再是
 *   一级入口，再退到那里等于把用户扔进售后菜单。 */
/* ★ v0.3.36 离开「训练引导/语音测试页」必须停掉训练任务。
 *   春哥实测：AI 页点「开始训练」→ 说一句 → 点返回，喇叭还在滴滴滴。
 *   根因：触摸「抬头区返回」直接把 s_ui_page 改走，全无通知；K3 路径虽置了
 *   s_cancel，但采集循环/收尾流程不认这个标志，仍跑完 3s 采集 + 标定 + 存盘
 *   + 结束双响。统一在这里收口，覆盖全部返回路径，不再逐条手工补。 */
static void leave_voice_train(void)
{
    if (s_ui_page == UI_PAGE_VOICE_TEST) {
        voice_kws_train_cancel();
    }
}

/* ★ v0.3.43 音频检测页：当前段 + 唯一播放入口。
 *   触摸点行 与 面板 K1/K2 切段 都走这一个函数，符合「同页不两套分发」铁律。 */
static int s_ad_cur = 0;                    /* 音频检测当前段 0~5 */

static void audiodiag_play(int seg)
{
    if (seg < 0 || seg > 5) {
        return;
    }
    s_ad_cur = seg;
    ui_audiodiag_line(seg);                 /* 先高亮，播完再高亮一次防被刷掉 */
    voice_diag_play(seg);                   /* 阻塞播完即停，不改音量数值 */
    ESP_LOGW(TAG, "@@AUDIODIAG 试听段 %d 完成", seg);
}

static void audiodiag_open(void)
{
    s_ad_cur = 0;
    s_ui_page = UI_PAGE_AUDIODIAG;
    ui_audiodiag_open(s_ad_cur);
    ESP_LOGW(TAG, "@@AUDIODIAG 进入音频检测页（6 段逐段试听）");
}

static void back_to_home(void)
{
    leave_voice_train();
    s_voice_from_ai = false;            /* ★ v0.3.13 任何回主页路径都要清训练会话 */
    s_voice_seen_train = false;
    if (s_ui_page == UI_PAGE_REMOTE) {
        app_cmd_submit(CMD_SRC_KEY, CMD_ACT_STOP, 0);   /* 离开遥控页先停车 */
    }
    s_ui_page = -1;
    s_menu_sel = s_home_sel;
    s_item_cnt = 4;
    ui_dbg_dump("回主页前");
    int64_t t0 = esp_timer_get_time();
    ui_home_show(s_home_sel, s_mode);
    ESP_LOGW(TAG, "@@HOME 主界面重绘 %d ms",
             (int)((esp_timer_get_time() - t0) / 1000));
    ui_dbg_dump("回主页后");
}

static void back_to_ai(void)
{
    leave_voice_train();
    s_ui_page = UI_PAGE_AI;
    ui_ai_open();
}

static void ui_repaint(void)
{    /* 开机首屏绘制期间禁止按键触发重画：两个任务并发位拆同一组 SPI 引脚
     * 会把面板打进乱码/黑屏（v0.13.1 花屏→黑屏的病根，见 ui.c tick 守卫注释） */
    if (g_lcd_diag_active) {
        return;
    }
    if (s_ui_page < 0) {
        ui_home_show(s_menu_sel, s_mode);
    } else if (s_ui_page == UI_PAGE_OTA) {
        ota_page_refresh();
    } else if (s_ui_page == UI_PAGE_PROV) {
        ui_prov_show();
    } else if (s_ui_page == UI_PAGE_REMOTE) {
        ui_remote_show(s_base_speed, false, "待机");
    } else if (s_ui_page == UI_PAGE_CAM) {
        ui_cam_open();
    } else if (s_ui_page == UI_PAGE_AI) {
        ui_ai_open();
    } else if (s_ui_page == UI_PAGE_INFO) {
        /* ★ v0.3.18 信息页重画：原来没有这个分支 ⇒ 走到 else 里
         *   ui_subpage(11) 被钳成「系统设置」，按键后画面莫名变设置页。 */
        ui_info_open(s_info_title, s_info_color, s_info_ptr, 6);
    } else if (s_ui_page == UI_PAGE_AUDIODIAG) {
        ui_audiodiag_open(s_ad_cur);
    } else {
        ui_subpage(s_ui_page, s_menu_sel);
    }
}

#if DBG_AUTO_BACK
static void dbg_tap_task(void *arg)
{
    (void)arg;
    /* ★ v0.3.11 背光/面板可见性测试（替代原来的遥控页往返测试）
     *   已知事实：帧缓冲内容正确（采样点=面板色/背景/黄）、SPI 零失败、
     *   屏初始化日志全绿，但一开机就黑 ⇒ 只剩「背光没亮」或「面板没电」两种。
     *   用全白 + 70% 背光做肉眼判定：看得见白 → 面板好的，回去查绘制；
     *   看不见 → 硬件侧（背光 LED 串 / GPIO14 MOS / 5VB）。 */
    vTaskDelay(pdMS_TO_TICKS(6000));
    ui_dbg_dump("背光测试前");

    /* ① 停 PWM，GPIO14 恒高 + 全屏白：若这一下仍全黑，软件侧彻底排除 */
    ESP_LOGW(TAG, "@@DBG ① GPIO14 恒高(100%%) + 全屏白，12 秒");
    backlight_force_on();
    ui_clear(0xFFFF);
    vTaskDelay(pdMS_TO_TICKS(12000));

    /* ② 恒高下全屏绿：再给一次肉眼确认（白/绿都不显示 = 面板没通电或没接） */
    ESP_LOGW(TAG, "@@DBG ② 恒高 + 全屏绿，5 秒");
    ui_clear(0x07E0);
    vTaskDelay(pdMS_TO_TICKS(5000));

    ESP_LOGW(TAG, "@@DBG ③ 恢复主界面（PWM 已停，需重启才回到 60%%）");
    ui_home_show(s_home_sel, s_mode);
    ui_dbg_dump("测试后");
    vTaskDelete(NULL);
}
#endif

static void ui_task(void *arg)
{
    (void)arg;
    uint8_t tick = 0;
    uint8_t vt_tick = 0;           /* 语音测试页 150ms 节拍 */
    uint8_t gp = 0, mc = 0, cc = 0;
    uint8_t led_tick = 0;          /* 状态灯 250ms 节拍 */

#if DBG_AUTO_BACK
    /* 临时：开机 6 秒后做背光/面板可见性测试（全白→全绿→回主界面）。用完删除。 */
    xTaskCreatePinnedToCore(dbg_tap_task, "dbgvis", 3072, NULL, 2, NULL, 1);
#endif

    while (1) {
        /* 按键事件从队列取（真正的轮询在 key_task 里，20ms 一轮） */
        key_msg_t m;
        while (s_key_q != NULL && xQueueReceive(s_key_q, &m, 0) == pdTRUE) {
            /* ★★ v0.15.0：K1 短按 = 解除急停锁存（任何页面、最优先）★★
             *   日志一直写「喊前进或按 KEY1 解除」，但代码里只实现了一半：
             *   全工程只有 CMD_ACT_FORWARD 调 app_cmd_clear_estop()，**根本没有按键路径**。
             *   于是用户按 K1 想解除急停 → 什么都不发生 → 看起来就是"K1 没反应"。
             *   这里补上，并且给屏上明确回执。 */
            if (m.id == KEY_ID_1 && m.ev == KEY_EVT_SHORT && app_cmd_estop_latched()) {
                app_cmd_clear_estop();
                s_estop_chimed = false;
                ui_message("急停解除", "可以继续", UI_GREEN);
                ESP_LOGW(TAG, "@@EST 已按 K1 解除急停锁存");
                continue;                       /* 这一下不再参与页面切换 */
            }
            if (m.ev == KEY_EVT_SHORT) {
                if (s_ui_page == UI_PAGE_PROG) {           /* ★ v0.22.0 编程页自有键位 */
                    ui_prog_key((uint8_t)m.id, (uint8_t)m.ev);
                    continue;
                }
                if (s_ui_page == UI_PAGE_INFO && m.id == KEY_ID_1) {
                    /* ★ v0.3.18 信息页左键 = 返回来源页（原来落到子页通用逻辑
                     *   「上一项」→ ui_repaint → 画面变成系统设置，逻辑全乱） */
                    info_back();
                    continue;
                }
                if (s_ui_page == UI_PAGE_REMOTE) {
                    /* ★ v0.3.1 遥控页按键驾驶（原来只有触摸，按键全废）：
                     *   K1 短按 = 前进    K2 短按 = 停止    K3 短按 = 返回
                     *   速度用长按 K1/K2 调（见 KEY_EVT_LONG 分支） */
                    if (m.id == KEY_ID_1) {
                        app_cmd_submit(CMD_SRC_KEY, CMD_ACT_FORWARD, s_base_speed);
                        ui_remote_footer("前进", true, s_base_speed);
                        ESP_LOGI(TAG, "@@KEY 遥控前进 sp=%d", s_base_speed);
                        continue;
                    }
                    if (m.id == KEY_ID_2) {
                        app_cmd_submit(CMD_SRC_KEY, CMD_ACT_STOP, 0);
                        ui_remote_footer("停止", false, s_base_speed);
                        ESP_LOGI(TAG, "@@KEY 遥控停止");
                        continue;
                    }
                }
                if (s_ui_page == UI_PAGE_CAM || s_ui_page == UI_PAGE_AI) {
                    /* ★ v0.3.6 左键返回：摄像头 → AI 页（相机是从 AI 页进的）；
                     *   AI → 主界面。原来两页都退回「内置测试」。 */
                    if (m.id == KEY_ID_1) {
                        if (s_ui_page == UI_PAGE_CAM) {
                            back_to_ai();
                        } else {
                            back_to_home();
                        }
                        ESP_LOGI(TAG, "@@KEY 左键返回（摄像头/AI 页）");
                        continue;
                    }
                }
                if (s_ui_page == UI_PAGE_PROV) {           /* ★ v0.29.0 配网页：任意键返回 */
                    wifi_prov_stop();
                    s_ui_page = UI_PAGE_OTA;
                    ota_page_refresh();
                    ESP_LOGI(TAG, "@@PROV 配网返回升级页");
                    continue;
                }
                if (s_ui_page == UI_PAGE_OTA) {            /* ★ v0.27.0 升级页键位 */
                    if (m.id == KEY_ID_1) {
                        /* K1 = 返回主界面（取消确认） */
                        s_ui_page = -1;
                        s_menu_sel = 0;
                        s_item_cnt = 4;
                        s_ota_confirm = false;
                        ui_home_show(0, s_mode);
                        ESP_LOGI(TAG, "@@OTA 升级页返回");
                    } else if (m.id == KEY_ID_3) {
                        /* ★ v0.3.10 升级改走 BLE：按中键不再触发拉固件，
                         *   只提示一声（BLE OTA 由客户端发起，板子无需动作）。 */
                        bsp_audio_beep(1400, 60);
                        ESP_LOGW(TAG, "@@OTA 升级走蓝牙：手机/电脑连上后直接发固件");
                        ota_page_refresh();
                    }
                    continue;
                }
                /* ★ v0.3.43 音频检测页键位（必须在通用 s_ui_page>=0 分支之前截住）：
                 *   K1=上一段  K2=下一段  K3=返回语音测试页。切段即试听。 */
                if (s_ui_page == UI_PAGE_AUDIODIAG) {
                    if (m.id == KEY_ID_3) {
                        s_ui_page = UI_PAGE_VOICE_TEST;
                        ui_voice_test_open();
                        ESP_LOGI(TAG, "@@AUDIODIAG K3 返回语音测试页");
                    } else {
                        int seg = s_ad_cur + ((m.id == KEY_ID_2) ? 1 : -1);
                        if (seg < 0) { seg = 5; }
                        if (seg > 5) { seg = 0; }
                        audiodiag_play(seg);
                    }
                    continue;
                }
                if (s_ui_page == UI_PAGE_VOICE_TEST) {
                    /* ★ v0.15.0 键位重定（上一版键位是我设计错了）：
                     *   K1 短按 = 门限 -5     K2 短按 = 门限 +5
                     *   K1 长按 2s = 开始训练（屏幕大字引导，见 KEY_EVT_LONG 分支）
                     *   K3 短按 = 返回主界面；训练中按下 = 取消训练
                     *   ★ K3 短按**不再触发训练**：上一版一按 K3 就开始 24 遍训练，
                     *     用户完全不知道发生了什么，只看到屏黑了（闪存擦写后重启）。 */
                    if (m.id == KEY_ID_3) {
                        /* ★ v0.3.36 K3 = 返回：无论是否在训练，一律先停训练再退页。
                         *   原来训练中只置 s_cancel 且仍留在测试页，用户以为「返回没生效」；
                         *   而采集循环根本不认 s_cancel ⇒ 继续滴滴滴。 */
                        leave_voice_train();
                        s_voice_from_ai = false;     /* 手动退出 = 结束上次训练会话 */
                        s_voice_seen_train = false;
                        s_ui_page = -1;
                        s_menu_sel = 0;
                        s_item_cnt = ui_item_count(s_ui_page);
                        ui_repaint();
                        ESP_LOGI(TAG, "@@K3 返回主界面（训练已停）");
                    } else {
                        const int cur = voice_kws_get_thresh();
                        const int n = voice_kws_set_thresh(cur + ((m.id == KEY_ID_2) ? 5 : -5));
                        ESP_LOGI(TAG, "@@KWS 门限 %d → %d（K1 -5 / K2 +5）", cur, n);
                    }
                } else if (s_ui_page < 0 && m.id == KEY_ID_1) {
                    /* ★ v0.3.1 修 bug：原来 K1=移到本行左列、K2=移到本行右列，
                     *   sel 永远在 0↔1 之间来回，2×2 四卡里下排两张（修改数据/
                     *   系统设置）按键永远选不到 —— 用户实测"按键进不去下面"。
                     *   改为 K1=上一卡、K2=下一卡，四卡循环全可达。 */
                    s_menu_sel = (uint8_t)((s_menu_sel + 3) % 4);
                    s_home_sel = s_menu_sel;
                    ui_repaint();
                    ESP_LOGI(TAG, "@@KEY 主页 K1→上一卡 sel=%d", s_menu_sel);
                } else if (s_ui_page < 0 && m.id == KEY_ID_2) {
                    s_menu_sel = (uint8_t)((s_menu_sel + 1) % 4);
                    s_home_sel = s_menu_sel;
                    ui_repaint();
                    ESP_LOGI(TAG, "@@KEY 主页 K2→下一卡 sel=%d", s_menu_sel);
                } else if (s_ui_page >= 0 && m.id == KEY_ID_1) {
                    /* ★ v0.3.3 修键位（春哥 2026-11-26 实测确认）：
                     *   物理键 = 左 SW3(KEY1,GPIO17) / 右 SW1(KEY2,GPIO46) / 中 SW2(KEY3,电源键)。
                     *   左键的手感是"向上"，原来子页里却写成"一按就退回主页"，
                     *   跟主页"左=上一卡"完全相反 —— 用户按左想上移，结果被踢出子页。
                     *   改为：左=上一项；已在第一项再按 = 返回主界面（到顶越界即退出）。 */
                    if (s_menu_sel == 0) {
                        bsp_audio_beep(900, 40);
                        /* ★ v0.3.6 自检/参数页是从「系统设置」进的 → 先回设置页，
                         *   而不是把用户直接弹回主界面（原来的接法会让用户找不到
                         *   自己刚在哪个菜单里）。 */
                        if (s_ui_page == 1 || s_ui_page == 2) {
                            const uint8_t back = (s_ui_page == 1) ? 3 : 4;
                            s_ui_page = 3;
                            s_menu_sel = back;
                            s_item_cnt = ui_item_count(3);
                            ui_subpage(3, back);
                            ESP_LOGI(TAG, "@@KEY 子页左键(顶部再上)→返回系统设置 %d", back);
                            continue;
                        }
                        back_to_home();
                        ESP_LOGI(TAG, "@@KEY 子页左键(顶部再上)→返回主界面");
                        continue;
                    }
                    s_menu_sel = (uint8_t)(s_menu_sel - 1);
                    ui_repaint();
                    ESP_LOGI(TAG, "@@KEY 子页左键→上一项 sel=%d", s_menu_sel);
                } else if (s_ui_page >= 0 && m.id == KEY_ID_2) {
                    /* 右键 = 下一项（循环回第一项） */
                    s_menu_sel = (uint8_t)((s_menu_sel + 1) % s_item_cnt);
                    ui_repaint();
                    ESP_LOGI(TAG, "@@KEY 子页右键→下一项 sel=%d", s_menu_sel);
                } else if (m.id == KEY_ID_3) {
                    /* KEY3 = 进入 / 返回（关机仍是长按 2s，key_task 就地执行） */
                    /* ★ v0.3.6 新页面 KEY3 短按 = 返回：摄像头→AI 页，遥控/AI→主界面 */
                    if (s_ui_page == UI_PAGE_REMOTE || s_ui_page == UI_PAGE_CAM ||
                        s_ui_page == UI_PAGE_AI || s_ui_page == UI_PAGE_INFO) {
                        if (s_ui_page == UI_PAGE_CAM) {
                            back_to_ai();
                        } else if (s_ui_page == UI_PAGE_INFO) {
                            info_back();
                        } else {
                            back_to_home();
                        }
                        ESP_LOGI(TAG, "@@KEY3 新页面返回");
                        continue;
                    }
                    if (s_ui_page < 0) {
                        /* ★ v0.3.6 主界面按中键 = 进当前选中的 Dock 格
                         *   （编程/遥控/AI/设置，与触摸点格同一分发） */
                        home_enter(s_menu_sel);
                        s_menu_sel = 0;
                        continue;                        /* home_enter 已绘制本页 */
                    } else if (s_ui_page == 1) {
                        /* ★ v0.3.18 自检 6 格全部走统一入口 selftest_enter()。
                         *   原来这里只写了 3马达/4语音/5摄像头，光电/触碰/彩灯
                         *   按中键只响一声「暂无子页」beep，而触摸点同一格是好的
                         *   —— 同一页面两套逻辑，按键用户以为是硬件坏。 */
                        selftest_enter(s_menu_sel);
                        continue;
                    } else if (s_ui_page == 3) {
                        /* ★ v0.3.6 系统设置 6 项：0固件升级 1蓝牙 2声音
                         *   3设备自检 4电机参数 5版本 */
                        if (s_menu_sel == 0) {           /* 固件升级 */
                            s_ui_page = UI_PAGE_OTA;
                            s_ota_confirm = false;
                            ui_ota_open();
                            ota_page_refresh();
                            ESP_LOGI(TAG, "@@KEY3 进固件升级页");
                            continue;
                        } else if (s_menu_sel == 1) {     /* ★ v0.3.15 蓝牙 → 信息页 */
                            show_ble_page();
                            ESP_LOGW(TAG, "@@KEY3 设置-蓝牙");
                            continue;
                        } else if (s_menu_sel == 2) {     /* 声音行 = 纯调速，中键不触发任何发声 */
                            /* ★ v0.3.41：删掉 v0.3.14 的「中键=4.6s 分段自检」陷阱，
                             *   与触摸路径统一：声音行只有减/加，无任何隐藏发声。
                             *   要听声音：语音测试页 K2 长按 或 BLE TONE/SAY 命令。 */
                            ESP_LOGW(TAG, "@@KEY3 声音行（纯调速，无试听）");
                            continue;
                        } else if (s_menu_sel == 3) {     /* 设备自检 → 6 格 */
                            s_ui_page = 1;
                            s_menu_sel = 0;
                            s_item_cnt = ui_item_count(1);
                            ui_subpage(1, 0);
                            ESP_LOGI(TAG, "@@KEY3 进设备自检页");
                            continue;
                        } else if (s_menu_sel == 4) {     /* 运行参数 → 6 行 *//* */
                            s_ui_page = 2;
                            s_menu_sel = 0;
                            s_item_cnt = ui_item_count(2);
                            ui_subpage(2, 0);
                            ESP_LOGI(TAG, "@@KEY3 进运行参数页");
                            continue;
                        } else if (s_menu_sel == 5) {     /* ★ v0.3.15 版本 → 信息页 */
                            show_ver_page();
                            ESP_LOGI(TAG, "@@KEY3 设置-版本 FW=%s", FW_VERSION);
                            continue;
                        } else {
                            bsp_audio_beep(1200, 40);
                            ESP_LOGW(TAG, "@@KEY3 设置项 %d 暂无动作", s_menu_sel);
                            continue;
                        }
                    } else if (s_ui_page == 0) {
                        /* ★ v0.3.18 程序应用 2 项（删掉「下载音频/下载程序」两个假项） */
                        if (s_menu_sel == 0) {           /* 开始巡线 */
                            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_RUN, 0);
                            bsp_audio_beep(1800, 60);
                            ESP_LOGW(TAG, "@@KEY3 程序应用 开始巡线");
                            continue;
                        }
                        s_ui_page = UI_PAGE_PROG;        /* 选择程序 → 编程页 */
                        ui_prog_open();
                        ESP_LOGW(TAG, "@@KEY3 进编程页(选择程序)");
                        continue;
                    } else if (s_ui_page == 2) {
                        /* ★ v0.3.18 运行参数 6 行：中键 = 该行的「+」。
                         *   原来这里还是 v0.3.1 的 E001~E012 老逻辑（奇数 -5、
                         *   偶数 +5 全在改语音门限），按第 4/5 行（固件/电池，只读）
                         *   也在偷偷改门限 —— 和屏上显示的 6 行完全对不上。 */
                        switch (s_menu_sel) {
                        case 0: {
                            int sp = (int)line_follow_get_speed() + 10;
                            if (sp > 100) {
                                sp = 0;                 /* 到顶回 0，一按到底不用减 */
                            }
                            line_follow_set_speed((uint8_t)sp);
                            s_base_speed = (uint8_t)sp;
                            ESP_LOGI(TAG, "@@KEY3 参数 速度 → %d%%", sp);
                            break;
                        }
                        case 1: {
                            const int cur = voice_kws_get_thresh();
                            ESP_LOGI(TAG, "@@KEY3 参数 门限 %d → %d",
                                     cur, voice_kws_set_thresh(cur + 5));
                            break;
                        }
                        case 2: {
                            int v = (int)bsp_audio_get_volume_pct();
                            v = (v / 5) * 5 + 5;
                            if (v > 100) {
                                v = 0;
                            }
                            bsp_audio_set_volume_pct((uint8_t)v);
                            bsp_audio_save_volume();
                            /* ★ v0.3.40：调音量不发声（滴声是卡住/关机根源） */
                            ESP_LOGI(TAG, "@@KEY3 参数 音量 → %d%%", v);
                            break;
                        }
                        default:                        /* 3固件 4电池 5蓝牙：只读 */
                            bsp_audio_beep(1200, 40);
                            ESP_LOGI(TAG, "@@KEY3 参数第 %d 行只读", s_menu_sel);
                            break;
                        }
                        ui_param_line(s_menu_sel, s_menu_sel);
                        continue;
                    } else {
                        s_ui_page = -1;                  /* 子页 → 回主界面 */
                    }
                    s_item_cnt = ui_item_count(s_ui_page);
                    if (s_menu_sel >= s_item_cnt) {
                        s_menu_sel = 0;
                    }
                    ui_repaint();
                    ESP_LOGI(TAG, "@@KEY3 page=%d sel=%d", s_ui_page, s_menu_sel);
                }
            } else if (m.ev == KEY_EVT_LONG) {
                /* KEY3 长按关机已在 key_task 里就地执行（不排队，见 key_task），
                 * 走到这里只可能是其它键的长按。
                 * ★ v0.14.2：语音测试页上 KEY1 长按 = 开始训练全部 8 个动作。
                 *   训练原来只有 BLE `KWS TRAIN` 一条入口，而本机触摸已废、
                 *   面板按键又只能调门限 ⇒ 没有任何办法开训，语音功能等于死的。
                 *   现在屏上直接提示「K1按=训练」，24 遍全程大字引导。 */
                if (s_ui_page == UI_PAGE_VOICE_TEST && m.id == KEY_ID_1) {
                    const esp_err_t e = voice_kws_train(-1);
                    ESP_LOGW(TAG, "@@KWS 训练请求（全部动作）= %s", esp_err_to_name(e));
                }
                /* ★ v0.3.43 语音测试页 K2 长按 = 进入「音频检测页」逐段试听。
                 *   原 v0.3.36 的「长按试听停车」搬进检测页当段 4，功能没丢还更强：
                 *   现在 0~3 纯音/静音 + 4/5 真实语音，六段可选、可反复听、可定位杂音来源。
                 *   （K2 短按仍是门限 +5，不冲突。） */
                if (s_ui_page == UI_PAGE_VOICE_TEST && m.id == KEY_ID_2) {
                    audiodiag_open();
                    ESP_LOGW(TAG, "@@VOICE K2 长按 → 进音频检测页");
                }
                /* ★ v0.3.1 遥控页：长按 K1 减速 / 长按 K2 加速
                 *   ★ 速度必须同步给 line_follow，否则界面改了实际还按旧速度跑 */
                if (s_ui_page == UI_PAGE_REMOTE && (m.id == KEY_ID_1 || m.id == KEY_ID_2)) {
                    int sp = s_base_speed + ((m.id == KEY_ID_2) ? SPEED_STEP_PCT : -SPEED_STEP_PCT);
                    if (sp < SPEED_MIN_PCT) sp = SPEED_MIN_PCT;
                    if (sp > SPEED_MAX_PCT) sp = SPEED_MAX_PCT;
                    s_base_speed = (uint8_t)sp;
                    line_follow_set_speed(s_base_speed);
                    ui_remote_footer("速度", false, s_base_speed);
                    ESP_LOGI(TAG, "@@KEY 遥控速度 → %d（已下发 line_follow）", s_base_speed);
                }
            }
        }

        /* 触摸事件（GT911 轮询，25ms）：点击顶部菜单条直接切页 */
        touch_msg_t tm;
        while (drv_touch_get(&tm)) {
            if (tm.evt == TOUCH_EVT_TAP) {
                ESP_LOGI(TAG, "@@TP TAP x=%u y=%u", tm.x, tm.y);
            }
            if (s_ui_page == UI_PAGE_PROG) {           /* ★ v0.22.0 编程页触摸
                                                        * ★ v0.23.0 全事件进编程页（DOWN/MOVE/UP 拖动） */
                if (!ui_prog_touch(tm.x, tm.y, (uint8_t)tm.evt)) {
                    s_ui_page = -1;                    /* ui_prog 请求返回主界面 */
                    s_menu_sel = 0;
                    s_item_cnt = 4;
                    ui_home_show(0, s_mode);
                    ESP_LOGI(TAG, "@@TP 编程页返回主界面");
                }
                continue;
            }
            /* ★ v0.3.0 新页面自有触摸分发（遥控/摄像头/AI对话）
             * ★ v0.3.8 遥控页重写（🔴 春哥 2026-11-26「点返回死机」）：
             *   原来这里对**所有**触摸事件都调 ui_remote_show() 整屏重画，
             *   而 drv_touch 按住不放每 20ms 推一个 TOUCH_EVT_MOVE ⇒
             *   每 20ms 来一次 ~170ms 的重绘，队列永远清不完 ⇒ 界面彻底卡死。
             *   现在：只认 DOWN；按方向键 → 下发命令 + 只刷底部一行（82ms）。 */
            if (s_ui_page == UI_PAGE_REMOTE) {
                /* ★ v0.3.19 抬起就把按键外观还原（原来 UP 直接 continue，
                 *   键一直保持按下色的话会像"卡住"）。TAP 也一并还原。 */
                if (tm.evt == TOUCH_EVT_UP || tm.evt == TOUCH_EVT_TAP) {
                    ui_remote_key_press(NULL, false);
                    continue;
                }
                if (tm.evt != TOUCH_EVT_DOWN) {
                    continue;
                }
                /* 返回热区收紧到右上角那个圆角胶囊（x 182..234，y 20..40），
                 * 原来整条标题条都算返回，点标题左边也会误退。 */
                if (tm.y >= 20 && tm.y <= 44 && tm.x >= 178) {
                    ESP_LOGI(TAG, "@@TP 遥控页返回");
                    back_to_home();
                    continue;
                }
                uint8_t sp_before = s_base_speed;
                const char *act = ui_remote_input((uint8_t)tm.evt, tm.x, tm.y, &s_base_speed);
                if (act == NULL) {
                    continue;                        /* 点空白：什么都不做，绝不重绘整页 */
                }
                /* ★ v0.3.19 立刻把按下的键画成高亮 —— 这是「操作有没有被认」的唯一
                 *   可见证据。原来只改底部一行小字，用户会认为触摸坏了。 */
                ui_remote_key_press(act, true);
                if (s_base_speed != sp_before) {
                    line_follow_set_speed(s_base_speed);   /* 触摸调速也要下发给巡线 */
                }
                const bool moving = (strcmp(act, "停止") != 0 && strcmp(act, "待机") != 0);
                if (strcmp(act, "减速") == 0 || strcmp(act, "加速") == 0) {
                    ESP_LOGI(TAG, "@@TP 遥控%s → %d%%", act, s_base_speed);
                    ui_remote_footer(act, false, s_base_speed);
                    continue;
                }
                if (strcmp(act, "前进") == 0) {
                    app_cmd_submit(CMD_SRC_KEY, CMD_ACT_FORWARD, s_base_speed);
                } else if (strcmp(act, "后退") == 0) {
                    app_cmd_submit(CMD_SRC_KEY, CMD_ACT_BACKWARD, s_base_speed);
                } else if (strcmp(act, "左转") == 0) {
                    app_cmd_submit(CMD_SRC_KEY, CMD_ACT_TURN_LEFT, 0);
                } else if (strcmp(act, "右转") == 0) {
                    app_cmd_submit(CMD_SRC_KEY, CMD_ACT_TURN_RIGHT, 0);
                } else {
                    app_cmd_submit(CMD_SRC_KEY, CMD_ACT_STOP, 0);
                }
                ESP_LOGI(TAG, "@@TP 遥控 %s", act);
                ui_remote_footer(act, moving, s_base_speed);
                continue;
            }
            if (s_ui_page == UI_PAGE_CAM) {
                if (tm.evt == TOUCH_EVT_DOWN) {
                    /* ★ v0.3.7 重定：标题条「返回」= 回 AI 页；
                     *   点预览框 = 重新探测摄像头。
                     *   原来第一次点任意处才探测、第二次点才返回，
                     *   用户点一下没退、再点才退，手感就是「返回按不了」。 */
                    if (tm.y >= 20 && tm.y <= 44 && tm.x >= 178) {
                        back_to_ai();
                    } else {
                        uint8_t port = port_manager_find_role(ROLE_CAM);
                        esp_err_t ce = cam_probe(port);
                        char ci[48];
                        snprintf(ci, sizeof(ci), "%s port=%u",
                                 (ce == ESP_OK) ? "模块在线" : "未检测到", port);
                        ui_cam_show(ce == ESP_OK, ci);
                        ESP_LOGW(TAG, "@@CAM probe => %s port=%u", esp_err_to_name(ce), port);
                    }
                }
                continue;
            }
            if (s_ui_page == UI_PAGE_AI) {
                /* ★ v0.3.13 ui_ai_input 返回动作码：
                 *   CAM = 点了「相机」→ 摄像头页；TRAIN = 未训练，已排队训练 → 训练引导页 */
                const int aiact = ui_ai_input((uint8_t)tm.evt, tm.x, tm.y);
                if (aiact == UI_AI_ACT_CAM) {
                    s_ui_page = UI_PAGE_CAM;
                    ui_cam_open();
                    ESP_LOGI(TAG, "@@TP AI页→摄像头页");
                    continue;
                }
                if (aiact == UI_AI_ACT_TRAIN) {
                    s_voice_from_ai    = true;
                    s_voice_seen_train = false;
                    s_ui_page = UI_PAGE_VOICE_TEST;   /* 训练引导画面在这页 */
                    ui_voice_test_open();
                    ESP_LOGI(TAG, "@@TP AI页→训练引导（语音测试页）");
                    continue;
                }
                /* ★ v0.3.8 返回只认 DOWN：按住手指在标题条上移动会上报
                 *   MOVE（每 20ms 一个），原来 MOVE 也会触发返回，一碰就跑。 */
                if (tm.evt == TOUCH_EVT_DOWN && tm.y >= 20 && tm.y <= 44 && tm.x >= 178) {
                    ESP_LOGI(TAG, "@@TP AI页返回");
                    back_to_home();
                }
                continue;
            }
            /* ★ v0.3.46 语音测试页触摸入口（原缺失，触摸点了完全没反应）：
             *   春哥全程用触摸屏，不用物理键。原代码这页只有 KEY1 长按能开训，
             *   触摸分发里根本没有 UI_PAGE_VOICE_TEST 分支 ⇒ 点屏幕任何处都无效。
             *   现补：返回胶囊=退出；点大框(y84~132)=开始训练；训练中再点=取消。
             *   只认 TOUCH_EVT_DOWN（铁律：不用 TAP，避免 MOVE 抖动误触发）。 */
            if (s_ui_page == UI_PAGE_VOICE_TEST) {
                if (tm.evt != TOUCH_EVT_DOWN) {
                    continue;
                }
                /* ★ v0.3.47 返回区收紧到 x≥205（原 x≥178 太宽，春哥点 y=34 x=201 误触返回），
                 *   且必须 y≤44。避免"想开训却点了返回"把排队中的训练取消。 */
                if (tm.y >= 20 && tm.y <= 44 && tm.x >= 205) {
                    leave_voice_train();
                    s_voice_from_ai = false;
                    s_voice_seen_train = false;
                    back_to_home();
                    ESP_LOGI(TAG, "@@VT 触摸返回主界面");
                    continue;
                }
                /* ★ v0.3.47 开训触发区放大到整个屏幕上部 y20~150（原只有大框 y84~132，
                 *   春哥理解成"屏幕最上方"点到 y19/y34 都没命中）。除右上角返回胶囊外，
                 *   屏幕上半部随便点都开训；训练中再点=取消。y>150 网格保持无效。 */
                if (tm.y >= 16 && tm.y <= 150) {
                    if (voice_kws_training() || voice_kws_train_pending()) {
                        leave_voice_train();
                        ESP_LOGW(TAG, "@@VT 触摸=取消训练");
                    } else {
                        const esp_err_t e = voice_kws_train(-1);
                        ESP_LOGW(TAG, "@@VT 触摸=开始训练 => %s", esp_err_to_name(e));
                    }
                    continue;
                }
                /* ★ v0.3.48 一键试听按钮（y268~298，原死区）：点一下后台依次播
                 *   11 个词（约20s），验证播报噪音。异步任务，不阻塞 UI。训练时不响应。 */
                if (tm.y >= 268 && tm.y <= 300) {
                    if (!voice_kws_training() && !voice_kws_train_pending()) {
                        voice_say_all_async();
                        ESP_LOGW(TAG, "@@VT 触摸=一键试听11词");
                    } else {
                        ESP_LOGW(TAG, "@@VT 试听忽略：训练中");
                    }
                    continue;
                }
                continue;
            }
            if (s_ui_page == UI_PAGE_INFO) {
                /* ★ v0.3.15/v0.3.18 信息页：点右上胶囊返回来源页（设置或自检） */
                if (tm.evt == TOUCH_EVT_DOWN && tm.y >= 20 && tm.y <= 44 && tm.x >= 178) {
                    info_back();
                }
                continue;
            }
            /* ★ v0.3.43 音频检测页触摸：只认 DOWN（铁律：不用 TAP）。
             *   抬头胶囊 = 返回语音测试页；点 6 行之一 = 播该段（对齐 ui.c y=48+i*40）。 */
            if (s_ui_page == UI_PAGE_AUDIODIAG) {
                if (tm.evt != TOUCH_EVT_DOWN) {
                    continue;
                }
                if (tm.y >= 20 && tm.y <= 44 && tm.x >= 178) {
                    s_ui_page = UI_PAGE_VOICE_TEST;
                    ui_voice_test_open();
                    ESP_LOGI(TAG, "@@AUDIODIAG 触摸返回语音测试页");
                    continue;
                }
                const int seg = ((int)tm.y - 48) / 40;
                if (seg >= 0 && seg <= 5) {
                    audiodiag_play(seg);
                }
                continue;
            }

            /* ★ v0.28.1 关键修复：导航一律用 TOUCH_EVT_DOWN（按下第一帧，
             *   必产生、无附加条件），不再用 TOUCH_EVT_TAP。
             *   TAP 要求位移<12px 且时长<800ms，手指稍慢/稍移就判定失败 ⇒
             *   DOWN 正常上报、但 TAP 从不入队 ⇒ 界面"点了没反应"。
             *   之前主界面四卡偶尔能点=恰好轻点满足了 TAP 条件，设置页项
             *   目标小、按压略久就全丢。改用 DOWN 后点哪进哪、必响应。 */
            if (tm.evt == TOUCH_EVT_DOWN) {
                ESP_LOGI(TAG, "@@TP NAV x=%u y=%u page=%d", tm.x, tm.y, s_ui_page);
                if (s_ui_page < 0) {
                    /* ★ v0.3.5 主界面重做：底部 Dock 四格（y 240..316，
                     *   x = 7/65/123/181 各 52 宽）+ 中间角色卡（点卡=进入选中格）。
                     *   原来这里按 2×2 四卡划分坐标，已随新版界面一起作废。 */
                    if (tm.y >= 238) {
                        int idx = ((int)tm.x - 7) / 58;
                        if (idx < 0) { idx = 0; }
                        if (idx > 3) { idx = 3; }
                        ESP_LOGI(TAG, "@@TP Dock x=%u → 第 %d 格", tm.x, idx);
                        home_enter(idx);
                    } else if (tm.x >= UI_HOME_RUN_X && tm.x < UI_HOME_RUN_X + UI_HOME_RUN_W &&
                               tm.y >= UI_HOME_RUN_Y && tm.y < UI_HOME_RUN_Y + UI_HOME_RUN_H) {
                        /* ★ v0.3.18 主页主按钮：巡线中/故障 → 停车；其它 → 开始巡线。
                         *   命令走队列，s_mode 由控制任务稍后改，所以这里只给提示音，
                         *   按钮外观由 1s tick 里的模式变化检测重画（约 300ms 后）。 */
                        if (s_mode == MODE_LINE || s_mode == MODE_FAULT) {
                            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_STOP, 0);
                            ESP_LOGW(TAG, "@@TP 主页主按钮 → 停车");
                        } else {
                            app_cmd_submit(CMD_SRC_KEY, CMD_ACT_RUN, 0);
                            ESP_LOGW(TAG, "@@TP 主页主按钮 → 开始巡线");
                        }
                        bsp_audio_beep(1800, 60);
                    } else if (tm.y >= 22 && tm.y < 236) {
                        home_enter(s_menu_sel);
                    }
                } else {
                    /* ── 子页触摸分发（v0.28.0 补全）──
                     * ★ 之前这里只有「抬头返回」+「OTA 确认条」，设置页 8 项、
                     *   内置测试 8 格、程序应用 4 项点了全没反应。触摸链路本身是通的
                     *   （主界面四卡可点），缺的就是这段分发。坐标严格对齐 ui.c 绘制。 */
                    if (tm.y >= 20 && tm.y < 40) {
                        /* 抬头区 = 返回主界面
                         * ★ v0.3.36 这是训练引导页最主要的返回路径（春哥点的就是它）：
                         *   以前直接改 s_ui_page 不通知训练任务 ⇒ 返回后还滴滴滴。 */
                        leave_voice_train();
                        s_voice_from_ai = false;
                        s_voice_seen_train = false;
                        s_ui_page = -1;
                        s_menu_sel = 0;
                        s_item_cnt = 4;
                        s_ota_confirm = false;
                        ui_home_show(0, s_mode);
                        ESP_LOGI(TAG, "@@TP 返回主界面");
                    } else if (s_ui_page == UI_PAGE_PROV) {
                        /* WiFi 配网已下架（FEATURE_WIFI_OTA=0）：这个页面永远不会被打开，
                         *   保留分支只为万一恢复 WiFi 通道时不用重写。 */
                        s_ui_page = UI_PAGE_OTA;
                        ota_page_refresh();
                        ESP_LOGI(TAG, "@@TP 配网页（已停用）返回升级页");
                    } else if (s_ui_page == UI_PAGE_OTA) {
                        /* ★ v0.3.10 升级页不再有按钮区：BLE OTA 由客户端发起，
                         *   板子这边只显示状态。点卡片给个声音反馈即可。 */
                        bsp_audio_beep(1400, 40);
                        ESP_LOGI(TAG, "@@TP 升级页（BLE 升级，屏上无按钮）");
                    } else if (s_ui_page == 3) {
                        /* 系统设置：6 竖项，y0=44 ih=34 gap=4（对齐 ui.c v0.3.6） */
                        const int y0 = 44, ih = 34, gap = 4;
                        if (tm.y >= y0 && tm.y < y0 + 6 * (ih + gap)) {
                            const int idx = ((int)tm.y - y0) / (ih + gap);
                            if (idx >= 0 && idx < 6) {
                                s_menu_sel = (uint8_t)idx;
                                if (idx == 0) {            /* 首项「固件升级」→ 进升级页 */
                                    s_ui_page = UI_PAGE_OTA;
                                    s_ota_confirm = false;
                                    ui_ota_open();
                                    ota_page_refresh();
                                    ESP_LOGW(TAG, "@@TP 进固件升级页");
                                } else if (idx == 1) {      /* ★ v0.3.15「蓝牙」→ 真实信息页 */
                                    show_ble_page();
                                } else if (idx == 2) {
                                    /* ★ v0.3.41 「声音」行内调速（对齐 ui.c set_vol_row）。
                                     *   🔴 删掉 v0.3.14 埋的「点标签/空白 = 5 段自检」陷阱：
                                     *      现场日志铁证（11-29 00:44）——用户点 + 时 x=183，
                                     *      差 1px 落在加号区(184起)外 → 触发 bsp_audio_diag_tone()
                                     *      阻塞 UI 4.6s + 开功放播 1kHz（=噪音+卡死）。
                                     *      三次点击被堆积，自检完一起处理 → 音量 0→5→10→15% 跳变。
                                     *   规范修法：声音行只有减/加两个动作，空白区静默忽略；
                                     *      加号区左扩到 176 做容差，1~2px 手指偏移不再踩空。
                                     *   要测底噪走语音测试页 / BLE TONE 命令，不挂在日常设置页。 */
                                    int v = (int)bsp_audio_get_volume_pct();
                                    v = (v / 5) * 5;            /* 先对齐到 5 的倍数 */
                                    if (tm.x >= 108 && tm.x < 142) {
                                        v = (v >= 5) ? v - 5 : 0;
                                    } else if (tm.x >= 176 && tm.x < 214) {
                                        v = (v <= 95) ? v + 5 : 100;
                                    } else {
                                        continue;      /* 空白区：不发声、不阻塞、不改数值 */
                                    }
                                    bsp_audio_set_volume_pct((uint8_t)v);
                                    bsp_audio_save_volume();
                                    ui_settings_vol_line(s_menu_sel == 2);
                                    ESP_LOGW(TAG, "@@TP 音量 → %d%%%s", v,
                                             (v > 0) ? "" : "（0% 静音档）");
                                } else if (idx == 3) {      /* 「设备自检」→ 6 格自检页 */
                                    s_ui_page = 1; s_menu_sel = 0;
                                    s_item_cnt = ui_item_count(1);
                                    ui_subpage(1, 0);
                                    ESP_LOGW(TAG, "@@TP 进设备自检页");
                                } else if (idx == 4) {      /* 「运行参数」→ 6 行参数页 */
                                    s_ui_page = 2; s_menu_sel = 0;
                                    s_item_cnt = ui_item_count(2);
                                    ui_subpage(2, 0);
                                    ESP_LOGW(TAG, "@@TP 进运行参数页");
                                } else if (idx == 5) {      /* ★ v0.3.15「版本」→ 真实信息页 */
                                    show_ver_page();
                                } else {
                                    ui_repaint();
                                    ESP_LOGI(TAG, "@@TP 设置项 sel=%d", idx);
                                }
                            }
                        }
                    } else if (s_ui_page == 1) {
                        /* 设备自检：6 格 3列×2行（对齐 ui.c v0.3.15）
                         * gx=6 gy=52 tw=72 th=62 sx=76 sy=72
                         * 格序：0光电 1触碰 2彩灯 / 3马达 4语音 5摄像头 */
                        const int gx = 6, gy = 52, tw = 72, th = 62, sx = 76, sy = 72;
                        const int tx = (int)tm.x, ty = (int)tm.y;
                        if (tx >= gx && tx < gx + 3 * sx && ty >= gy && ty < gy + 2 * sy) {
                            const int col = (tx - gx) / sx, row = (ty - gy) / sy;
                            if (col < 3 && row < 2 &&
                                (tx - gx) % sx < tw && (ty - gy) % sy < th) {
                                /* ★ v0.3.18 与中键共用同一个入口函数 */
                                selftest_enter(row * 3 + col);
                            }
                        }
                    } else {
                        /* ★ v0.3.15 运行参数页：6 行，行高 34 间距 6，y0=48
                         *   对齐 ui.c param_draw_all() 的坐标 */
                        if (s_ui_page == 2) {
                            const int y0 = 48, stp = 40;
                            if (tm.y >= y0 && tm.y < y0 + 6 * stp) {
                                const int i = ((int)tm.y - y0) / stp;
                                if (i >= 0 && i < 6) {
                                    s_menu_sel = (uint8_t)i;
                                    int d = 0;
                                    if (tm.x >= 170 && tm.x < 196) {
                                        d = -1;
                                    } else if (tm.x >= 198 && tm.x < 224) {
                                        d = +1;
                                    }
                                    if (d != 0) {
                                        if (i == 0) {           /* 速度 0~100 步 10 */
                                            int sp = (int)line_follow_get_speed() + d * 10;
                                            if (sp < 0) { sp = 0; }
                                            if (sp > 100) { sp = 100; }
                                            line_follow_set_speed((uint8_t)sp);
                                            s_base_speed = (uint8_t)sp;
                                        } else if (i == 1) {    /* 语音门限 步 5 */
                                            int cur = voice_kws_get_thresh();
                                            if (cur >= 0) {
                                                voice_kws_set_thresh(cur + d * 5);
                                            }
                                        } else if (i == 2) {    /* 音量 步 10 */
                                            int v = (int)bsp_audio_get_volume_pct();
                                            v = (v / 5) * 5 + d * 5;   /* ★ v0.3.16 步长 5% */
                                            if (v < 0) { v = 0; }
                                            if (v > 100) { v = 100; }
                                            bsp_audio_set_volume_pct((uint8_t)v);
                                            bsp_audio_save_volume();
                                            /* ★ v0.3.40：调音量不发声（滴声是卡住/关机根源） */
                                        }
                                        ESP_LOGI(TAG, "@@TP 参数 %d %s", i, d > 0 ? "+" : "-");
                                    }
                                    ui_param_line(i, s_menu_sel);
                                }
                            }
                            continue;
                        }
                        /* 程序应用 2 竖项(y0=48 step=60) —— ★ v0.3.18 由 4 项减到 2 项 */
                        const int cnt = 2;
                        const int y0 = (s_ui_page == 0) ? 48 : 50;
                        const int step = 60;
                        if (tm.y >= y0 && tm.y < y0 + cnt * step) {
                            const int idx = ((int)tm.y - y0) / step;
                            if (idx >= 0 && idx < cnt) {
                                s_menu_sel = (uint8_t)idx;
                                if (s_ui_page == 0 && idx == 0) {
                                    /* ★ v0.3.0「运行程序」→ 提交 RUN（现=巡线） */
                                    app_cmd_submit(CMD_SRC_KEY, CMD_ACT_RUN, 0);
                                    bsp_audio_beep(1800, 60);
                                    ESP_LOGW(TAG, "@@TP 运行程序 RUN");
                                } else if (s_ui_page == 0 && idx == 1) {
                                    /* ★ v0.3.0「选择程序」→ 进板载编程页 */
                                    s_ui_page = UI_PAGE_PROG;
                                    ui_prog_open();
                                    ESP_LOGW(TAG, "@@TP 进编程页(选择程序)");
                                    continue;
                                }
                                ui_repaint();
                                ESP_LOGI(TAG, "@@TP 项选中 page=%d sel=%d", s_ui_page, idx);
                            }
                        }
                    }
                }
            }
        }

        /* 语音测试页：150ms 局部刷新（电平条/高亮/统计），系统状态条暂停 */
        if (s_ui_page == UI_PAGE_VOICE_TEST) {
            if (++vt_tick >= 3) {    /* 50ms × 3 = 150ms */
                vt_tick = 0;
                ui_voice_test_tick();
            }
            /* ★ v0.3.13 训练会话收尾：从语音助手页点「开始训练」进来，
             *   训练结束/取消后自动回助手页。不回的话用户停在测试页，
             *   看不到「请说话」，又会以为按钮坏。 */
            if (s_voice_from_ai) {
                if (voice_kws_training()) {
                    s_voice_seen_train = true;
                } else if (s_voice_seen_train) {
                    s_voice_from_ai = false;
                    s_voice_seen_train = false;
                    s_ui_page = UI_PAGE_AI;
                    ui_ai_open();
                    ESP_LOGI(TAG, "@@AI 训练结束，回语音助手页");
                }
            }
        }
        /* ★ v0.3.13 语音助手页：200ms 局部刷新（状态行 + 电平两行）
         *   识别词由 ui_pages.c 内部用 voice_kws_action_name() 取，与识别同一张表
         *   （原来在这里用 voice_word_cn(kws_idx)，两表下标语义不同 → 显示串词）。 */
        else if (s_ui_page == UI_PAGE_AI) {
            if (++vt_tick >= 4) {    /* 50ms × 4 = 200ms */
                vt_tick = 0;
                ui_ai_tick();
            }
        }

        /* 每 1s 刷一次状态条、十口格子、状态灯，避免 SPI 占用过高
         * ★ v0.3.19 修：这一支原来是上面两条 `else if` 的尾巴 ⇒
         *   **语音测试页 / 语音助手页根本不刷状态栏**，电量、模式名、
         *   十口在线数全冻在进页面那一刻（春哥：「一直充着电还显示 89%」——
         *   就是这条链造成的，离开页面才跳变）。现在改成独立节拍，
         *   不受页面局部刷新分支影响。 */
        if (++tick >= 20) {          /* 50ms × 20 = 1s */
            tick = 0;
#if !LCD_DIAG_ONLY
            /* 屏诊断接管期间（g_lcd_diag_active）esp_lcd 对象已释放，
             * 引脚被 BB 位拆占用——禁止刷屏，否则抢总线必崩。 */
            /* ★ v0.9.0：这里绝不能整屏重画！
             * 全屏 16 行 = 1312ms，而本段周期只有 1s ⇒ 永远画不完 ⇒
             * 屏幕持续从上往下滚，肉眼就是"界面乱了"（这是老版本的病根）。
             * 现在只重画状态栏第 0 行（82ms），内容区换页时由 ui_home 整屏重绘。
             * ★v0.23.1：编程页有自己的顶栏（返回/程序1 N块），跳过主页状态栏
             *   覆盖——否则每秒顶栏被 stomped 一次。 */
            if (!g_lcd_diag_active && s_ui_page != UI_PAGE_PROG && s_ui_page != UI_PAGE_OTA && s_ui_page != UI_PAGE_PROV) {
                port_manager_stats(&gp, &mc, &cc);
                ui_status_bar(bsp_power_vbat_percent(), bsp_power_charging(),
                              s_mode, gp, mc);   /* 只刷第 0 行，82ms */
            }
            /* ★ v0.3.18 主页主按钮跟随模式：待机「开始巡线」↔ 巡线中「停止巡线」。
             *   只在模式变化时刷 4 行（≈330ms），平时不碰。 */
            if (!g_lcd_diag_active && s_ui_page < 0 && s_mode != s_home_mode_shown) {
                s_home_mode_shown = s_mode;
                ui_home_run_btn(s_mode);
            }
            /* ★ v0.27.0 升级页：每秒刷一次 WiFi/OTA 状态（整页重画，仅此页，
             *   升级中也要看进度；此页不刷通用状态条，避免两层画冲突） */
            if (!g_lcd_diag_active && s_ui_page == UI_PAGE_OTA) {
                ota_page_refresh();
            }
#endif

            /* ★ 状态灯（v0.2.23f 按春哥要求改）：开机后常亮，不再闪烁——
             *   充电快闪与"重启循环"肉眼无法区分，一律显示电量色。 */
            if (++led_tick >= 5) {           /* 50ms × 5 = 250ms */
                led_tick = 0;
                led_set_battery(bsp_power_vbat_percent());
            }
        }
        /* ★ 50ms 轮询（原 200ms）：关机是安全动作，不能排在刷屏后面等。
         *   输入器的按键任务是 50ms 一轮，这里对齐 —— 长按 2s 才能及时被捕获，
         *   否则最坏情况要 1.4s 才关机，用户会以为没按到。 */
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}

/* ───────── proto 钩子 ───────── */

static void hook_set_mode(uint8_t mode)
{
    if (mode >= MODE_MAX) {
        return;
    }
    if (mode == MODE_LINE) {
        line_follow_reset();
    } else {
        stop_all();
    }
    s_mode = (car_mode_t)mode;
    ESP_LOGI(TAG, "模式 → %d", mode);
}

static void hook_rescan(void)      { port_manager_rescan(); }
/* ★ v0.3.2 调试：把 BLE 命令 `KEY/KEYL` 变成一次真实按键事件，走同一条
 *   按键队列 → ui_task 分发链路，用来单独验证软件导航（不依赖面板按键手感）。 */
static void hook_key_inject(uint8_t id, uint8_t ev)
{
    if (s_key_q == NULL) return;
    key_msg_t m = { (key_event_t)ev, (key_id_t)id };
    if (xQueueSend(s_key_q, &m, 0) != pdTRUE) {
        ESP_LOGW(TAG, "@@KEY 注入队列满 id=%d", (int)id);
    } else {
        ESP_LOGI(TAG, "@@KEY 注入 id=%d(KEY%d) ev=%s", (int)id + 1, (int)id + 1,
                 ev == KEY_EVT_LONG ? "长按" : "短按");
    }
}
/* 🔴 2026-11-21：重启前必须先关功放+停 I²S —— 否则复位瞬间 ES8311 DAC
 * 输出毛刺被还开着的 NS4150B 放大成尖叫（D56 实测「重启有尖叫吓人」）。
 * 复位后到本固件重新 init 音频前，AMPEN(GPIO45) 靠 strap 下拉保持功放关闭。 */
static void hook_reset(void)
{
    bsp_audio_deinit();
    esp_restart();
}
static car_mode_t hook_get_mode(void) { return s_mode; }
static float hook_get_error(void)  { return s_last_error; }

/* 这两个动作只动 GPIO，但要阻塞几百毫秒，别占着 I²C 互斥锁让巡线任务干等 */
static void hook_addr_code(void)
{
    bsp_i2c_unlock();
    port_sig_addr_code_all();
    bsp_i2c_lock();
}

static void hook_boot_port(uint8_t port)
{
    bsp_i2c_unlock();
    port_sig_bootloader(port);
    bsp_i2c_lock();
}

static void hook_cal_begin(void)
{
    uint8_t p = port_manager_find_role(ROLE_GRAY_MAIN);
    if (p) {
        bsp_i2c_lock();
        gray_cal_begin(p);
        bsp_i2c_unlock();
        s_mode = MODE_CALIB;
    }
}

static void hook_cal_step(void)
{
    uint8_t p = port_manager_find_role(ROLE_GRAY_MAIN);
    if (p) {
        bsp_i2c_lock();
        gray_cal_step(p);
        uint8_t st = 0, res = 0;
        gray_cal_status(p, &st, &res);
        bsp_i2c_unlock();
        ESP_LOGI(TAG, "标定状态 %d 结果 %d", st, res);
    }
}

static int hook_get_sensor(char *out, size_t n)
{
    if (out == NULL || n == 0) {
        return 0;
    }
    uint8_t gp = port_manager_find_role(ROLE_GRAY_MAIN);
    gray_sample_t s;
    if (gp && gray_read(gp, &s) == ESP_OK) {
        return snprintf(out, n, "J%d %04X %d %d %d %d %d", gp, s.state_bits,
                        s.analog[0], s.analog[1], s.analog[2], s.analog[3], s.analog[4]);
    }
    return snprintf(out, n, "NO GRAY");
}

/* ───────── 入口 ───────── */


/* ───────── 音频通路拉起 ─────────
 * 单独成函数有两个原因：
 *   ① app_main 已经很长，把"失败要降级"的处理塞进去会看不清主流程；
 *   ② 上板调试音频时只需盯这一处的日志。
 * ★ 失败不返回错误：没贴 ES8311 / 喇叭坏，车照样要能跑。 */
static void audio_bringup(void)
{
    esp_err_t err = bsp_audio_init();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "音频不可用（%s）—— 语音识别将降级，其余功能不受影响",
                 esp_err_to_name(err));
        return;
    }
    /* 🔴 v0.3.27：开机提示音**彻底删除**（春哥 2026-11-27 令"每次开机都有尖叫，必须去掉"）。
     *   历史：v0.20.0 上电尖叫 → v0.20.3 把 settle 提到 100ms + 音高降到 880/1320 + 幅度 45%
     *   → 仍被听成“尖叫”。两个原因都在这句里：
     *     ① 880→1320Hz 正弦本身就是刺耳高频，小车产品不需要开机音；
     *     ② 任何 amp_enable(true) 都要冒一次模拟级冲击风险（DAC 偏置 + NS4150B 使能）。
     *   ✅ 删掉这一句后，整个开机流程不存在任何 amp_enable(true)（AMPEN 由 R80 1k↓ 保持低），
     *      喇叭物理上不出声 —— 既没提示音，也不可能放出 DAC 垃圾噪声。
     *   日后若要开机有声，走语音片段（voice.c 同一套 amp 时序 + 播报冷却），不要恢复提示音。 */
    /* 回读关键寄存器：静音类故障不报错，只能靠回读判断写没写进去 */
    bsp_audio_dump_regs();
}

/* v0.5.1：display_test_task 已由 ui_bb_display_task（ui.c）替代 */

void app_main(void)
{
    /* ═══ ① 锁电源：必须真的是第一件事 ═══
     * 冷上电时全靠用户按住 KEY3 供电，MCU 一旦在锁存前松手就断电。
     * 原先这一句排在 nvs_flash_init() 之后（首次上电要擦 NVS，几百 ms），
     * 用户"短按 0.5 秒"大概率赶不上 ⇒ 表现为"开不了机"。
     * 现改为第一行，PWR_HOLD 在 app_main 进入后几毫秒内就置高。
     * 2026-11-12 春哥定：短按 0.5s 开机 / 长按 2s 关机。 */
    ESP_ERROR_CHECK(bsp_power_init());

    /* ═══ ② 屏线抢占：次优先，消灭引脚悬空窗口 ═══
     * 上电到驱动接管前 SCL/SDA 悬空，噪声时钟会把接口打进乱状态。
     * 此处把三根线立即驱动为确定电平：
     * SCL=0（mode3 的空闲电平之后由驱动重设）、SDA=0、DC=0，从第一毫秒起封死噪声。
     * ★ D56 三根新增脚此处不碰，各按硬件上电态安全悬置：
     *   LCS=GPIO33（R17 10k↑ 空闲高，bb 任务/硬件 SPI 接管后由软件驱动）
     *   RST=GPIO44、TINT=GPIO21（R38/R57/R86 上拉，由 drv_touch 复位序列统一定义）
     * ★ v0.5.0 补 esp_rom_gpio_pad_select_gpio()：只调 gpio_set_direction 不够，
     *   IO_MUX 若还挂在别的外设上，方向设置了也不生效（4.4 版曾因此让 OE 假死）。 */
    esp_rom_gpio_pad_select_gpio(PIN_LCD_SCLK);
    esp_rom_gpio_pad_select_gpio(PIN_LCD_MOSI);
    esp_rom_gpio_pad_select_gpio(PIN_LCD_DC);
    gpio_set_direction(PIN_LCD_SCLK, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_LCD_MOSI, GPIO_MODE_OUTPUT);
    gpio_set_direction(PIN_LCD_DC,   GPIO_MODE_OUTPUT);
    gpio_set_level(PIN_LCD_SCLK, 0);
    gpio_set_level(PIN_LCD_MOSI, 0);
    gpio_set_level(PIN_LCD_DC,   0);

    esp_reset_reason_t rr = esp_reset_reason();
    ESP_LOGI(TAG, "==== %s %s (%s) ====", FW_NAME, FW_VERSION, FW_BUILD_DATE);
    ESP_LOGW(TAG, "复位原因 = %d %s", (int)rr, reset_reason_name(rr));
    ESP_LOGW(TAG, "启动类型 = %s", bsp_power_wake_from_sleep() ? "深睡唤醒" : "冷上电（KEY3）");
    ESP_LOGW(TAG, "启动堆：内部 %u B / PSRAM %u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));

    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }
    offlog_print_boot();               /* ★ 黑匣子：上次关机原因 + 前 10s 采样 */

    /* ═══ ②b OTA 模式（2026-11-23 恢复 proj8 v0.1.6 共存架构）═══
     * 不再用 v0.21.0 的"纯 OTA 模式互斥"：那版把 OTA 服务拆成独立栈，
     * 业务模式下 0x8018 消失 ⇒ PC 工具连上无处写，OTA 从此失效。
     * 现回到当年端到端验证成功的做法：OTA 服务常驻在业务 BLE 里，
     * PC 直接连 Honzobot-S3 往 0x8022 发 START 传固件，无需切模式/无需 kick。
     * 下面两句（纯 OTA 分流 + 标记有效）在共存架构下不需要，已移除。 */

    /* ① 锁电源 —— 已在函数最开头完成（见上），此处不再重复调用 */

    /* ② IO：按键/LED/舵机/背光/功放
     *    ★ D56 起 5VB 常供，但这里仍不点灯/不动舵机：等 3V3 时钟域稳定
     *      与 WS2812 上电静默窗口过后统一驱动（见 ③ 段 80ms 延时说明） */
    ESP_ERROR_CHECK(bsp_io_init());


    /* ③ D56：5V 常开无需使能；保留延时给外设模块一个稳定启动窗口 */
    vTaskDelay(pdMS_TO_TICKS(T_5V_EN_MS));
    bsp_power_5v_enable(true);

    /* ★ 5VB 已常供，这里再等 80ms 是给 WS2812 的上电静默窗口（顺序错了：灯不亮 / 舵机乱抖）
     *   10ms 太短：WS2812B 上电后要先静默 ≥50µs 才收数据，而 5VB 从 0 爬到
     *   4.9V 还要几毫秒。之前 10ms 时点灯，首帧常被当成噪声丢掉 → 灯不亮。
     *   这里给到 80ms，并且下面启动完成后再补发一次（WS2812 是锁存型，
     *   重发同一帧不会有任何闪烁，纯粹是防"第一帧丢了就永远黑"）。 */
    vTaskDelay(pdMS_TO_TICKS(80));
    led_set_idle();
    servo_set_angle(90);

    vTaskDelay(pdMS_TO_TICKS(T_MODULE_BOOT_MS));

    /* ④ I²C 主总线 + 双 mux */
    ESP_ERROR_CHECK(bsp_i2c_init());

    /* ⑤ 十口管理（首轮枚举） */
    ESP_ERROR_CHECK(port_manager_init());
    port_manager_tick();

    /* ⑤b 电容触摸 GT911（主 I²C 0x14；D56 起 RST/TINT 进 MCU，T5 复位序列可完整执行；25ms 轮询）
     *     ★ 此序列同时硬件复位屏（共用 RST=GPIO44），必须先于 ⑦ 屏初始化
     *     失败不影响开机：排线没插 / 屏未上电都只打一条告警 */
    if (drv_touch_start() == ESP_OK) {
        ESP_LOGW(TAG, "@@TP 触摸已启动（GT911 0x%02X）", I2C_ADDR_GT911);
    } else {
        ESP_LOGW(TAG, "@@TP 触摸不可用（降级为纯按键操作）");
    }

    /* ⑥ 音频通路（ES8311 + I²S）：语音识别的前置条件，失败自动降级 */
    audio_bringup();

    /* ⑦ 屏（5V 已起，背光才有效）
     *   LCD_DIAG_ONLY=1：完全跳过 LCD 初始化和画图——面板保持上电原始态，
     *   让 ui_lcd_raw_diag 的 PH0/PH1 背光 A/B 对照测到真正的"未被驱动"面板。 */
#if !LCD_DIAG_ONLY
    /* ★★ v0.5.1：忠实复刻 08:36 成功路径，直接作为显示通道 ★★
     * 08:36 唯一一次点亮 = bit-bang + 最小序列（无厂家参数）+ 白填充。
     * 之后换成 esp_lcd + 厂家 18 条 → 全黑。嫌疑收敛到厂家参数。
     * 本版绕开整个 SPI 外设与厂家序列，bit-bang 常驻循环刷白/黑。 */
    xTaskCreatePinnedToCore(ui_bb_display_task, "bbdisp", 4096, NULL, 2, NULL, 0);
#else
    ESP_LOGW(TAG, "LCD_DIAG_ONLY=1：跳过 LCD 初始化，面板保持原始态，进光学判定实验");
#endif

    /* ⑧ 命令总线：语音/BLE/按键三类来源的统一入口，必须早于任何任务启动 */
    ESP_ERROR_CHECK(app_cmd_init());

    /* ⑨ BLE + 协议
     *   ★ 不用 ESP_ERROR_CHECK：BLE 起不来只丢无线，车必须照常能跑。
     *     之前这里一旦返回错误就整机 abort → 重启 → 屏跟着黑，现象像"屏坏了"。 */
    ESP_LOGW(TAG, "BLE 前堆：内部 %u B（历史最低 %u B）/ PSRAM %u B",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
    esp_err_t berr = ble_link_init();
    if (berr != ESP_OK) {
        ESP_LOGE(TAG, "BLE 初始化失败（%s）—— 已降级：无无线，其余功能照常",
                 esp_err_to_name(berr));
    }


    proto_app_hooks_t hooks = {
        .set_mode   = hook_set_mode,
        .rescan     = hook_rescan,
        .cal_begin  = hook_cal_begin,
        .cal_step   = hook_cal_step,
        .reset      = hook_reset,
        .addr_code  = hook_addr_code,
        .boot_port  = hook_boot_port,
        .key_inject = hook_key_inject,
        .get_sensor = hook_get_sensor,
        .get_mode   = hook_get_mode,
        .get_error  = hook_get_error,
    };
    proto_set_hooks(&hooks);
    ESP_ERROR_CHECK(proto_init(ble_link_notify));

    /* ⑩ 巡线算法参数 */
    line_follow_init(LF_KP, LF_KI, LF_KD, s_base_speed, LF_MAX_TURN);

    /* ⑪ 语音识别（增强功能：初始化失败必须降级，不能用 ESP_ERROR_CHECK 卡死启动） */
    esp_err_t verr = voice_init();
    if (verr != ESP_OK) {
        ESP_LOGW(TAG, "语音初始化返回 %s，已降级运行（车照常可跑）", esp_err_to_name(verr));
    }
    voice_task_start();

    /* ⑫a WiFi（★ 2026-11-23 v0.24.9：改为按需初始化，照电刺激参考——正常模式不碰 WiFi）
     *   根因：开机无条件 esp_wifi_start() 后，S3 单射频的 WiFi 驱动把 NimBLE 广播挤掉，
     *   现象 = 横幅打了"BLE 广播中"后几秒扫描全空 ⇒ OTA/手机都连不上。
     *   电刺激参考（D:/电刺激/）全程不初始化 WiFi，BLE 广播常驻。
     *   现在只在 BLE 收到 `WIFI <ssid> <pass>` 时由 app_wifi_connect() 内部按需 init。 */
    ESP_LOGI(TAG, "WiFi 未开机初始化（按需）：射频全给 BLE 广播，收到 WIFI 命令再启");

    /* ⑫ 常驻任务
     * ★ v0.2.6 修复：ui_task 必须无条件创建 —— KEY3 长按关机（安全功能）
     *   和 LED 电量七色灯都在 ui_task 里。之前 v0.2.5 在 diag 模式下砍掉它，
     *   导致"关机键失效 + LED 不变色"（春哥 2026-11-12 09:12 反馈）。
     *   diag 模式下 ui_task 只跳过 LCD 刷屏（硬件 SPI 让给 BB 诊断），按键+LED 照常。 */
    /* ★ 按键队列 + 独立按键任务（必须先建队列，再建任务） */
    s_key_q = xQueueCreate(8, sizeof(key_msg_t));
    if (s_key_q == NULL) {
        ESP_LOGE(TAG, "按键队列创建失败：关机键将不可用！");
    }
    xTaskCreatePinnedToCore(key_task,  "key",  TASK_STACK_KEY,  NULL, PRIO_KEY,  NULL, 0);
    xTaskCreatePinnedToCore(ctrl_task, "ctrl", TASK_STACK_CTRL, NULL, PRIO_CTRL, NULL, 1);
    xTaskCreatePinnedToCore(port_task, "port", TASK_STACK_PORT, NULL, PRIO_PORT, NULL, 0);
    xTaskCreatePinnedToCore(ui_task,   "ui",   TASK_STACK_UI,   NULL, PRIO_UI,   NULL, 0);

    uint8_t g = 0, m = 0, c = 0;
    port_manager_stats(&g, &m, &c);
    voice_stats_t vs;
    voice_stats(&vs);
    ESP_LOGI(TAG, "启动完成：灰度 %d / 电机 %d / 摄像头 %d，电池 %d mV，语音 %s，模式 IDLE",
             g, m, c, bsp_power_vbat_mv(), voice_engine_name(vs.engine));

    /* ★ 补发一次状态灯：WS2812B 是锁存型，重发同一帧不会闪；
     *   万一 5V 刚起那次首帧被吞掉，这里保证开机一定有灯。 */
    led_set_idle();
    ESP_LOGI(TAG, "@@LED 待机灯已确认点亮（蓝）");

    /* KEY1 短按起步；也可 BLE `MODE 1`；语音喊「前进」
     * ★ v0.5.0：display_test_task 已接管屏幕（g_lcd_diag_active=true），
     *   这里不再画状态栏，避免两边抢 SPI 把画面切成碎块。 */
#if !LCD_DIAG_ONLY
    char line[40];
    snprintf(line, sizeof(line), "灰%d 电%d %d%%",
             g, m, bsp_power_vbat_percent());
    if (!g_lcd_diag_active) {
        ui_message("就绪 按键起步", line, UI_WHITE);
    } else {
        ESP_LOGI(TAG, "显示自检接管中（纯色轮播），状态栏暂不绘制：%s", line);
    }
    (void)c;
#endif

#if LCD_DIAG_ON_BOOT
    /* ★ v0.2.23j：屏诊断改走硬件 SPI（esp_lcd 官方驱动），不再用 BB 位拆。
     * 依据：08:36 唯一一次白屏就是用 esp_lcd 硬件 SPI 初始化的；BB 位拆
     * 时序靠软件延时，始终有"波形不标准"的隐含风险。本版一个字节都不
     * 自己拼，全屏填充由 esp_lcd_panel_draw_bitmap 完成，负载脉冲时间
     * 也从 6s 降到 0.03s，对电源冲击最小。KEY3 长按 2s 关机 / 短按 0.5s 开机。 */
    ui_lcd_hw_diag();               /* 不返回：白红绿蓝四色全屏循环 */
#endif
}
