/**
 * @file  ble_link.h
 * @brief BLE 5.0 GATT 链路（客户协议：两服务三特征，MTU 512）
 *
 * UUID 见 客户端软件_主板_通讯协议说明书_v0.1 §2.2（客户已定死，不能改）：
 *   数据服务 37c72020-d705-458f-abd1-c2e351b27d79
 *     ├ TX(通知)  6c54747e-5053-4d35-9f65-ef1f63a40bab   主板→App
 *     └ RX(写入)  95344b63-cae1-43d2-b49b-30097dbc548b   App→主板
 *   指令服务 d2702351-2bd9-4de9-8785-bffff443a720
 *     └ 写+通知  63b69c73-fdeb-4f9b-8dd9-eaa7312d8b21
 *
 * 广播必须带 128-bit 完整 Service UUID（AD type 0x07），否则客户 App 扫不到。
 */

#ifndef BLE_LINK_H_INCLUDED
#define BLE_LINK_H_INCLUDED

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t ble_link_init(void);

/** 是否已连接 */
bool ble_link_connected(void);

/** 当前连接句柄（BLE_HS_CONN_HANDLE_NONE=未连接）—— ble_ota notify 用 */
uint16_t ble_link_conn(void);

/** 当前 MTU（未连接返回 23） */
uint16_t ble_link_mtu(void);

/** 通知（自动按 MTU 分片）—— 注册给 proto 当 tx 回调 */
void ble_link_notify(const uint8_t *data, size_t len);

#endif /* BLE_LINK_H_INCLUDED */
