/**
 * @file  ui_prog.h
 * @brief 板载编程页（240×320 积木互扣 UI，v0.22.0）
 *
 * 参考：ui_mockup_v6_板载编程_积木互扣.html（春哥 2026-11-22 定稿）
 *   - Scratch/Blockly 积木语言：切角外形 + 顶部半圆缺口 / 底部半圆凸起互扣
 *   - 参数框微圆角矩形 + 右侧倒三角（可点换值）
 *   - 动作图标：播放/箭头/赛道弯/八角停止牌等（fb 方块拼）
 *   - 底栏（v0.25.1）：仅 3 大按钮 删除 / 运行 / 添加，对准物理左中右三键；
 *     顺序调整靠拖动，不再设上移下移；配色按功能分类（黄/蓝/紫/青/绿/橙/红/粉）
 *   - 无舞台、无下发：程序就在车上拼，拼完直接运行
 *
 * 交互分工：
 *   - 触摸：点块选中、点参数框换值、拖块改顺序、底栏三键
 *   - 按键（v0.25.1）：左键=删除、中键 K3=运行/停止切换、右键=添加（长按关机不变）
 *   - 存储：NVS 命名空间 "prog"，键 "steps1"（steps 二进制 blob）
 *   - 执行：复用 app_cmd_submit() 命令总线（ Forward=起步巡线、TURN=原地转），
 *     急停/低电保护自动生效，不绕过任何安全逻辑
 */

#ifndef UI_PROG_H_INCLUDED
#define UI_PROG_H_INCLUDED

#include <stdbool.h>
#include <stdint.h>

/* 积木动作类型（存储格式，追加在末尾、不许插中间——NVS blob 按序号解释） */
typedef enum {
    PROG_START = 0,     /* 开始（帽块，每个程序有且只有一个，固定第 0 块） */
    PROG_FWD,           /* 前进 n 秒（起步巡线走 n 秒） */
    PROG_TURN,          /* 左/右转：param 0=45° 1=90° 2=135° 3=180°；dir 由 param bit7 */
    PROG_LINE,          /* 巡线直行到路口（v1：巡线 5 秒兜底） */
    PROG_STOP,          /* 停车 */
    PROG_SPEED,         /* 速度档：param 直接是百分比（20~80） */
    PROG_VOICE,         /* 喊 ▢ 回应 ▢（v1 占位：播提示音） */
    PROG_BACK,          /* 后退 n 秒（★v0.23.5 春哥令：加在末尾防旧程序 NVS 错位） */
    PROG_TYPE_MAX
} prog_type_t;

#define PROG_MAX_STEPS  12      /* 含开始帽块；屏上一屏最多 5 块 + 添加块，可滚动 */
#define PROG_TURN_DIR_L 0x00    /* PROG_TURN param bit7：0=左转 1=右转 */
#define PROG_TURN_DIR_R 0x80

/** 进入编程页：从 NVS 载入程序并整页重绘 */
void ui_prog_open(void);

/** 按键入口。返回 true=本页已消化（main 不再走菜单逻辑） */
bool ui_prog_key(uint8_t key_id, uint8_t evt);

/** 触摸入口（TOUCH_EVT_TAP 时调用）。返回 true=已消化，false=请求返回主界面 */
bool ui_prog_touch(uint16_t x, uint16_t y, uint8_t evt);

/** 程序是否正在执行（main 的按键任务里 K3 长按关机前可先查它停程序） */
bool ui_prog_running(void);

/** 强制停止执行（关机/切页前调用，幂等） */
void ui_prog_abort(void);

#endif /* UI_PROG_H_INCLUDED */
