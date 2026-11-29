/**
 * @file  app_cmd.h
 * @brief 动作命令总线 —— 所有控制意图的唯一入口（框架层，先于功能存在）
 *
 * @details 为什么需要这一层：
 *          主机有三类动作来源（BLE 上位机 / 语音识别 / 实体按键），
 *          若各自直接改 s_mode、直接调 motor_set()，会出现三个问题：
 *            ① 谁最后写谁生效，无法判断"当前该听谁的"；
 *            ② 语音"停"可能被下一轮巡线覆盖 → 喊了不停，安全事故；
 *            ③ 加第四种来源（遥控器/云端）时要再改一遍控制任务。
 *          本模块把"命令"与"执行"解耦：来源只提交意图，控制任务按
 *          **固定优先级**取用，优先级由本层裁决，不由调用顺序决定。
 *
 * @note  急停（ESTOP）不走队列：它是一条**锁存标志**，控制任务每轮最先检查，
 *        任何来源都不能覆盖它，只能由 app_cmd_clear_estop() 显式解除。
 *        这是"语音喊停必须真的停"的架构级保证，不依赖算法时序。
 *
 * @target ESP32-S3RH2 (QFN-56-EP, 2MB Quad PSRAM + 16MB flash)
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#ifndef APP_CMD_H_INCLUDED
#define APP_CMD_H_INCLUDED

#include <stdbool.h>
#include <stdint.h>

#include "app_types.h"
#include "esp_err.h"

/* ── 命令来源（数值越大优先级越高，SAFETY 永远最高） ── */
typedef enum {
    CMD_SRC_NONE = 0,      /* 无来源（空槽） */
    CMD_SRC_LINE = 1,      /* 巡线自动决策（最低，可被人工随时接管） */
    CMD_SRC_VOICE = 2,     /* 语音识别 */
    CMD_SRC_BLE = 3,       /* 上位机 / App */
    CMD_SRC_KEY = 4,       /* 实体按键（人手直接操作，仅次于急停） */
    CMD_SRC_SAFETY = 5,    /* 急停 / 低电 / 故障保护 */
    CMD_SRC_MAX
} cmd_src_t;

/* ── 动作意图 ── */
typedef enum {
    CMD_ACT_NONE = 0,      /* 无动作 */
    CMD_ACT_STOP,          /* 停车，转 IDLE（可再被"前进"恢复） */
    CMD_ACT_FORWARD,       /* 起步 / 恢复巡线 */
    CMD_ACT_BACKWARD,      /* 直线后退（脱离卡位） */
    CMD_ACT_TURN_LEFT,     /* 原地左转 */
    CMD_ACT_TURN_RIGHT,    /* 原地右转 */
    CMD_ACT_SPEED_UP,      /* 速度档 +1 */
    CMD_ACT_SPEED_DOWN,    /* 速度档 -1 */
    CMD_ACT_ESTOP,         /* 急停：锁存，必须显式清除 */
    /* ★ 2026-11-22 编程场景命令扩充（追加在末尾，不许插中间：
     *   KWS 模板按枚举序号落盘，插入会让已训模板错位） */
    CMD_ACT_LINE,          /* 巡线：启动巡线模式（与前进同效，词面更明确） */
    CMD_ACT_RUN,           /* 运行：执行当前积木程序（现阶段=巡线程序，为 Blockly 预留） */
    CMD_ACT_PAUSE,         /* 暂停：程序挂起（停电机、保留速度档，可用"运行/前进"恢复） */
    CMD_ACT_MAX
} cmd_act_t;

/** 命令事件（提交时快照，队列里存的类型） */
typedef struct {
    cmd_src_t src;         /* 谁下的 */
    cmd_act_t act;         /* 想干什么 */
    int16_t   arg;         /* 附加参数：速度档位 / 目标角度 / 0 = 不用 */
    uint32_t  seq;         /* 单调递增序号，便于调试时判断新鲜度 */
} cmd_event_t;

/**
 * @brief 初始化命令总线（清空队列、解除锁存）
 * @return ESP_OK
 */
esp_err_t app_cmd_init(void);

/**
 * @brief 提交一条命令（任意任务/中断均可调用，内部短临界区保护）
 * @param src  命令来源
 * @param act  动作意图
 * @param arg  附加参数，无则填 0
 * @return ESP_OK 入队成功；ESP_ERR_INVALID_ARG 来源或动作越界；ESP_ERR_NO_MEM 队列满
 * @note  队列满时**丢弃最低优先级**的旧命令而非新命令：新命令通常更重要。
 *        CMD_ACT_ESTOP 不入队，直接置锁存标志（见 app_cmd_estop()）。
 */
esp_err_t app_cmd_submit(cmd_src_t src, cmd_act_t act, int16_t arg);

/**
 * @brief 取出一条生效命令（控制任务每轮调用）
 * @param out  [out] 命令快照，不可为 NULL
 * @return true 取到命令；false 队列空或 out 为 NULL
 * @note  只返回**当前最高优先级**的那条；同优先级按 FIFO。
 *        低于 CMD_SRC_LINE 的槽位为空时也返回 false。
 */
bool app_cmd_take(cmd_event_t *out);

/**
 * @brief 触发急停（锁存）。任何来源都可调用，effects 立即生效于下一控制周期
 */
void app_cmd_estop(cmd_src_t src);

/** @brief 急停是否处于锁存状态 */
bool app_cmd_estop_latched(void);

/** @brief 解除急停锁存（必须由明确的人为动作触发，例如"前进"命令或按键） */
void app_cmd_clear_estop(void);

/** @brief 最近一次急停的来源（调试/上报用） */
cmd_src_t app_cmd_estop_source(void);

/** @brief 命令名（日志用），越界返回 "?" */
const char *app_cmd_act_name(cmd_act_t act);

/** @brief 来源名（日志用），越界返回 "?" */
const char *app_cmd_src_name(cmd_src_t src);

#endif /* APP_CMD_H_INCLUDED */
