/**
 * @file  ble_ota.h
 * @brief BLE OTA 升级 —— 从电刺激（NNC6521）项目移植，协议 100% 兼容
 *
 * 源项目：D:/电刺激/01_软件代码/firmware/main/ble_ota.c + ota_update.c
 *  - 电刺激是 Bluedroid 栈，本项目是 NimBLE 栈 → GATT 层重写
 *  - 协议（帧格式/命令/ACK/CRC16-CCITT）与 PC 端工具
 *    ble_ota_client.py 完全兼容（OTA 服务 0x8018，特征 0x8020/0x8022/0x8023）
 *  - flash 写入（ringbuf + ota_task + esp_ota_*）与协议栈无关，原样移植
 *
 * 分区方案（4MB flash 装不下 A/B 双 OTA 分区）：
 *  factory 2560K + ota_0 1024K（原 storage，未使用）交替启动：
 *  factory 在跑 → 写 ota_0 → 切 ota_0；ota_0 在跑 → 写 factory → 切回。
 *
 * 协议：
 *  START [0x01,0x00, len_le32]   STOP [0x02,0x00]
 *  固件帧 [sector_lo, sector_hi, seq, payload...]，seq=0xFF 表示本扇区最后一包
 *  ACK 通过 RECV_FW/CMD 特征 notify 下发（20 字节带 CRC16）
 */
#ifndef BLE_OTA_H_INCLUDED
#define BLE_OTA_H_INCLUDED

#include <stdint.h>
#include "host/ble_gatt.h"

/** OTA GATT 服务定义（挂进 ble_link.c 的 count/add 链） */
const struct ble_gatt_svc_def *ble_ota_svc(void);

/** 创建 OTA 写 flash 任务（ble_link_init 后调用一次） */
void ble_ota_init(void);

#endif /* BLE_OTA_H_INCLUDED */
