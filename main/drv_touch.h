/**
 * @file  drv_touch.h
 * @brief 电容触摸 GT911（J15B 8P FPC，主 I²C 0x14）
 *
 * 硬件事实（D56 网表 2026-11-17 定案）：
 *   J15B.1 GND / .2 RST / .3 TINT / .4 SDA / .5 SCL / .6 3V3 / .7·8 GND
 *   · RST  = PIN_LCD_RST(GPIO44)，**屏+触摸共用复位**（D56 新增，软件可控）
 *   · TINT = PIN_TP_INT(GPIO21)，R86 10k↑3V3（D56 新增进 MCU；复位期输出低 55ms）
 *   ⇒ 复位序列可完整执行（GT911 规格书 p11 T2~T5 时序），AFE 能正常启动；
 *     运行期 25ms 轮询 0x814E（40Hz 足够），中断模式留待实测后开启。
 *   （旧板两脚均未接 MCU，AFE 永远起不来——11-13 定案根因，D56 已消除）
 *
 * 数据格式（GT911 手册 §5）：
 *   0x8140~43 产品 ID '9','1','1'
 *   0x814E     状态：bit7 = 有新数据，bit3~0 = 触点数
 *   0x8150     第 1 点：id, x_lo, x_hi, y_lo, y_hi, size_lo, size_hi, rsv（8 字节/点）
 *   读完后必须写 0x814E = 0，否则不会再置位（关键，漏了这一步永远只报一次）
 */

#ifndef DRV_TOUCH_H_INCLUDED
#define DRV_TOUCH_H_INCLUDED

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

/** 触摸事件类型 */
typedef enum {
    TOUCH_EVT_NONE = 0,
    TOUCH_EVT_DOWN,     /* 手指按下（第一帧） */
    TOUCH_EVT_MOVE,     /* 按住移动 */
    TOUCH_EVT_UP,       /* 抬起 */
    TOUCH_EVT_TAP,      /* 轻点：按下→抬起，位移 < 12px，时长 < 800ms */
    TOUCH_EVT_LONG,     /* 长按：按住 ≥ 800ms 未移动 */
} touch_evt_t;

typedef struct {
    touch_evt_t evt;
    uint16_t    x;      /* 0~239（已按屏分辨率钳位） */
    uint16_t    y;      /* 0~319 */
} touch_msg_t;

/** GT911 配置表长度（0x8047~0x8100 共 186 字节，末两字节为校验和与 Fresh） */
#define GT911_CFG_LEN   186
extern const uint8_t gt911_cfg[GT911_CFG_LEN];

/** 初始化：探测 0x14、校验产品 ID、打印配置里的 X/Y 满量程 */
esp_err_t drv_touch_init(void);

/** 最近一次原始坐标（调试用，未做事件判定） */
bool drv_touch_last(uint16_t *x, uint16_t *y, uint8_t *points);

/** 取一个事件（非阻塞）。返回 false = 当前没有事件 */
bool drv_touch_get(touch_msg_t *out);

/** 创建一个 25ms 周期轮询任务（内部已含去抖与点击判定） */
esp_err_t drv_touch_start(void);

/* 临时调试：注入一个触摸事件（DBG_AUTO_BACK 自检用，用完删除） */
void drv_touch_inject(touch_evt_t evt, uint16_t x, uint16_t y);

/** 自检：读产品 ID 与配置版本，返回是否认到 GT911 */

#endif /* DRV_TOUCH_H_INCLUDED */
