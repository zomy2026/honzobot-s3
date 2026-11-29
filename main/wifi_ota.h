/**
 * @file  wifi_ota.h
 * @brief WiFi OTA —— 电脑起 HTTP 服务、板子拉取（ESP-IDF 官方 esp_https_ota）
 *
 * @details 用法（BLE 文本命令）：
 *            WIFI <ssid> <pass>              配网（现成，凭据存 NVS）
 *            WIFIOTA http://192.168.1.5:8070/firmware.bin
 *                                            触发 OTA（异步任务，立即返回）
 *            WIFIOTA                         查状态/用法
 *
 *          固件从 URL 拉到 ota_0 分区，写完自动设 boot 分区并重启。
 *          分区交替：factory 在跑写 ota_0、ota_0 在跑写回 factory（见 partitions.csv）。
 *
 * @target ESP32-S3（板上 WiFi，与 BLE 共存共用天线；OTA 期间建议 BLE 不传数据）
 */

#ifndef WIFI_OTA_H_INCLUDED
#define WIFI_OTA_H_INCLUDED

#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"

/** @brief 触发 WiFi OTA（异步，启动任务后立即返回）
 *  @param url 固件 URL，http:// 或 https://；最长 256 字节
 *  @return ESP_OK 任务已创建；其他=创建失败（URL 非法/内存不足/已在升级）
 */
esp_err_t wifi_ota_start(const char *url);

/** @brief 是否正在升级中 */
bool wifi_ota_busy(void);

/** @brief 状态一行文本（`WIFIOTA` 无参命令返回用） */
void wifi_ota_status(char *buf, size_t len);

#endif /* WIFI_OTA_H_INCLUDED */
