/**
 * @file  app_cmd.c
 * @brief 动作命令总线实现 —— 优先级仲裁 + 急停锁存
 *
 * @details 实现要点（对应 app_cmd.h 的设计说明）：
 *          1. 环形队列**静态分配**，绝不 malloc（规则铁律 4）；
 *          2. 队满时淘汰"来源优先级最低"的旧命令，保住新命令；
 *          3. 急停不入队，只置锁存位 —— 保证任何队列阻塞都不影响刹车；
 *          4. 取命令时按 (src 高 → seq 小) 排序，先到先得且高优先级优先。
 *
 * @note  本模块只做"意图排队"，不碰任何硬件。执行由 main.c 的控制任务完成，
 *        这样语音/蓝牙/按键三种来源共用同一套执行路径，不会各写一份。
 */

#include "app_cmd.h"

#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

static const char *TAG = "cmd";

/* ───────── 内部数据 ───────── */

#define CMD_QUEUE_DEPTH   8      /* 深度只需覆盖"人手连按几下"，8 足够 */

static cmd_event_t   s_queue[CMD_QUEUE_DEPTH];
static uint8_t       s_count;
static uint32_t      s_seq;
static portMUX_TYPE  s_mux = portMUX_INITIALIZER_UNLOCKED;

static bool          s_estop;
static cmd_src_t     s_estop_src;

/* ───────── 内部工具 ───────── */

static const char *const k_act_name[CMD_ACT_MAX] = {
    "NONE", "STOP", "FORWARD", "BACKWARD",
    "TURN_L", "TURN_R", "SPEED_UP", "SPEED_DOWN", "ESTOP",
    "LINE", "RUN", "PAUSE",
};

static const char *const k_src_name[CMD_SRC_MAX] = {
    "NONE", "LINE", "VOICE", "BLE", "KEY", "SAFETY",
};

/**
 * @brief 把 index 之后的元素整体前移一位（用于从队列中间删除）
 * @note  depth=8，最多搬 7 次结构体拷贝，代价可忽略；换取"无动态内存"
 */
static void queue_remove_at(uint8_t index)
{
    for (uint8_t i = index; i + 1 < s_count; i++) {
        s_queue[i] = s_queue[i + 1];
    }
    s_count--;
}

/* ───────── 对外接口 ───────── */

esp_err_t app_cmd_init(void)
{
    taskENTER_CRITICAL(&s_mux);
    memset(s_queue, 0, sizeof(s_queue));
    s_count = 0;
    s_seq = 0;
    s_estop = false;
    s_estop_src = CMD_SRC_NONE;
    taskEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "命令总线就绪（队列深度 %d，急停锁存 = 关）", CMD_QUEUE_DEPTH);
    return ESP_OK;
}

esp_err_t app_cmd_submit(cmd_src_t src, cmd_act_t act, int16_t arg)
{
    if (src <= CMD_SRC_NONE || src >= CMD_SRC_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (act <= CMD_ACT_NONE || act >= CMD_ACT_MAX) {
        return ESP_ERR_INVALID_ARG;
    }

    /* 急停走锁存，不进队列：队列被占满时刹车仍然有效 */
    if (act == CMD_ACT_ESTOP) {
        app_cmd_estop(src);
        return ESP_OK;
    }

    esp_err_t ret = ESP_OK;

    taskENTER_CRITICAL(&s_mux);

    if (s_count >= CMD_QUEUE_DEPTH) {
        /* 淘汰队列里来源优先级最低且最早的一条，给新命令腾位置 */
        uint8_t victim = 0;
        bool found = false;
        for (uint8_t i = 0; i < s_count; i++) {
            if (!found || s_queue[i].src < s_queue[victim].src) {
                victim = i;
                found = true;
            }
        }
        if (!found || s_queue[victim].src > src) {
            /* 新命令本身优先级更低 → 直接丢弃新命令 */
            taskEXIT_CRITICAL(&s_mux);
            ESP_LOGW(TAG, "队列满且新命令 %s 优先级低，丢弃", app_cmd_act_name(act));
            return ESP_ERR_NO_MEM;
        }
        queue_remove_at(victim);
        ret = ESP_ERR_NO_MEM;   /* 已入队，但如实告知发生了淘汰 */
    }

    s_queue[s_count].src = src;
    s_queue[s_count].act = act;
    s_queue[s_count].arg = arg;
    s_queue[s_count].seq = ++s_seq;
    s_count++;

    taskEXIT_CRITICAL(&s_mux);

    ESP_LOGI(TAG, "提交 %s/%s arg=%d (seq=%lu)",
             app_cmd_src_name(src), app_cmd_act_name(act), arg, (unsigned long)s_seq);
    return ret;
}

bool app_cmd_take(cmd_event_t *out)
{
    if (out == NULL) {
        return false;
    }

    bool got = false;

    taskENTER_CRITICAL(&s_mux);
    if (s_count > 0) {
        /* 选：来源优先级最高；同源取 seq 最小（先到先执行） */
        uint8_t pick = 0;
        for (uint8_t i = 1; i < s_count; i++) {
            if (s_queue[i].src > s_queue[pick].src ||
                (s_queue[i].src == s_queue[pick].src && s_queue[i].seq < s_queue[pick].seq)) {
                pick = i;
            }
        }
        *out = s_queue[pick];
        queue_remove_at(pick);
        got = true;
    }
    taskEXIT_CRITICAL(&s_mux);

    return got;
}

void app_cmd_estop(cmd_src_t src)
{
    taskENTER_CRITICAL(&s_mux);
    if (!s_estop) {
        s_estop = true;
        s_estop_src = src;
    }
    taskEXIT_CRITICAL(&s_mux);

    ESP_LOGW(TAG, "★ 急停锁存（来源 %s）", app_cmd_src_name(src));
}

bool app_cmd_estop_latched(void)
{
    taskENTER_CRITICAL(&s_mux);
    bool v = s_estop;
    taskEXIT_CRITICAL(&s_mux);
    return v;
}

void app_cmd_clear_estop(void)
{
    taskENTER_CRITICAL(&s_mux);
    bool was = s_estop;
    s_estop = false;
    s_estop_src = CMD_SRC_NONE;
    taskEXIT_CRITICAL(&s_mux);

    if (was) {
        ESP_LOGI(TAG, "急停已解除");
    }
}

cmd_src_t app_cmd_estop_source(void)
{
    taskENTER_CRITICAL(&s_mux);
    cmd_src_t v = s_estop_src;
    taskEXIT_CRITICAL(&s_mux);
    return v;
}

const char *app_cmd_act_name(cmd_act_t act)
{
    if (act < 0 || act >= CMD_ACT_MAX) {
        return "?";
    }
    return k_act_name[act];
}

const char *app_cmd_src_name(cmd_src_t src)
{
    if (src < 0 || src >= CMD_SRC_MAX) {
        return "?";
    }
    return k_src_name[src];
}
