/**
 * @file  port_manager.h
 * @brief 十口设备管理：枚举 / 热插拔 / 角色分配 / SIG 编码
 *
 * 设计原则：
 *   ★ 十口同构、可盲插 —— 模块类型靠 I²C 探测得出，不靠人工接线表
 *   ★ 角色（左前电机 / 主灰度…）是"逻辑位"，可由 BLE 命令或 NVS 改写，
 *     默认按「同类模块的端口号升序」自动分配，保证上电就能跑
 *   ★ 探测失败不拔线也不重扫全部：在线口做轻量校验，离线口每 5 轮才全量扫
 */

#ifndef PORT_MANAGER_H_INCLUDED
#define PORT_MANAGER_H_INCLUDED

#include "app_types.h"
#include "board_pins.h"
#include "esp_err.h"
#include <stdbool.h>
#include <stdint.h>

typedef enum {
    ROLE_NONE = 0,
    ROLE_MOTOR_LF,      /* 左前 */
    ROLE_MOTOR_LR,      /* 左后 */
    ROLE_MOTOR_RR,      /* 右后 */
    ROLE_MOTOR_RF,      /* 右前 */
    ROLE_GRAY_MAIN,     /* 主灰度（巡线用） */
    ROLE_GRAY_AUX,      /* 辅助灰度 */
    ROLE_CAM,
    ROLE_MAX
} port_role_t;

esp_err_t port_manager_init(void);

/** 扫描一轮（内部按周期做全量/轻量切换），由 port_task 每 1s 调一次 */
void port_manager_tick(void);

/** 强制全量重扫（按键触发 / BLE 命令） */
void port_manager_rescan(void);

/** 取端口快照；port 1~10，不存在返回 NULL */
const port_state_t *port_manager_get(uint8_t port);

/** 取某角色的端口号，找不到返回 0 */
uint8_t port_manager_find_role(port_role_t role);

/** 设置角色（写 NVS，下次上电仍生效） */
esp_err_t port_manager_set_role(uint8_t port, port_role_t role);

/** 当前角色表快照（调试/UI 用） */
void port_manager_roles(uint8_t out_port_of_role[ROLE_MAX]);

/** 已在线模块数量统计 */
void port_manager_stats(uint8_t *gray_cnt, uint8_t *motor_cnt, uint8_t *cam_cnt);

/** 十口快照（拷贝 10 项，UI / BLE 用，不暴露内部指针） */
void port_manager_snapshot(port_state_t out[PORT_COUNT]);

/* ── SIG（Pin2）用法 ── */

/** D48 地址编码：十口并行，总时长 ≈370ms。（D50 后不再必须，保留兼容） */
void port_sig_addr_code_all(void);

/** 单口地址编码：前导 50ms + N×(10ms 低 + 20ms 高) */
void port_sig_addr_code(uint8_t port);

/** 请求某口模块进烧录态：SIG 拉低 ≥300ms（与地址编码/重发 ID 区分开） */
void port_sig_bootloader(uint8_t port);

/** 释放 SIG 为输入（平时保持高阻，模块自己开漏发 ID 帧） */
void port_sig_release_all(void);

/* ── 保留口（不参与枚举 / 不碰 SIG） ──
 * 场景：某个口挂了非 I²C 设备，比如外挂离线语音模块（Pin2 当 UART RX）。
 * 该口的 SIG 被 UART 外设接管后，任何 gpio_config() 或驱动输出都会把它废掉，
 * 所以必须显式保留：枚举跳过、地址编码跳过、烧录态请求直接拒绝。
 */
esp_err_t port_manager_reserve(uint8_t port, const char *why);

/** @return true 该口已被保留 */
bool port_manager_is_reserved(uint8_t port);

#endif /* PORT_MANAGER_H_INCLUDED */
