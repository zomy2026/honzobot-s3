/**
 * @file  wifi_sta.h
 * @brief WiFi STA 管理 —— 网络前置（★ 当前 AI 走本地对话，本模块预留不依赖；
 *        后续 AI 升级云端/OTA 升级包时直接可用）
 *
 * @details 设计要点：
 *          ① 凭据存 NVS（namespace "wifi"），BLE 发 `WIFI <ssid> <pass>` 配置，
 *             重启后自动回连 —— 用户不用每次开机都配。
 *          ② 失败必须降级：没配 WiFi / 连不上路由器，车照常跑、
 *             本地 KWS 命令词照常识别，只是网络能力（后续云端 AI / OTA）不可用。
 *          ③ 断线自动重连最多 5 次，超了停手打日志（不无限重试：
 *             路由器关机时无限重试会反复拉射频，与 BLE 抢时隙、还多耗电）。
 *
 * @target ESP32-S3（板上 WiFi，与 BLE 共存共用天线）
 */

#ifndef WIFI_STA_H_INCLUDED
#define WIFI_STA_H_INCLUDED

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

/**
 * @brief 初始化 WiFi 子系统（netif + 事件循环 + STA）
 * @return ESP_OK 完成初始化；有 NVS 凭据则同时发起连接
 * @note  必须在 nvs_flash_init() 之后调用。重复调用安全（幂等）。
 */
esp_err_t app_wifi_init(void);

/**
 * @brief 配置并连接（凭据写入 NVS，重启后仍生效）
 * @param ssid AP 名（区分大小写，最长 32 字节）
 * @param pass 密码（区分大小写，最长 64 字节；开放网络传 ""）
 * @return ESP_OK 已发起连接（异步，结果看 app_wifi_ready() / 事件日志）
 */
esp_err_t app_wifi_connect(const char *ssid, const char *pass);

/** @brief 断开连接（凭据保留，下次重启仍会自动回连） */
void app_wifi_disconnect(void);

/** @brief 是否已拿到 IP */
bool app_wifi_ready(void);

/** @brief 是否配置过凭据（NVS 里有 ssid） */
bool app_wifi_configured(void);

/**
 * @brief 状态一行文本（BLE `WIFI` 命令返回用）
 * @note  形如 `WIFI state=CONNECTED ssid=MyHome ip=192.168.1.23 rssi=-58`
 */
void app_wifi_status(char *buf, size_t len);

#endif /* WIFI_STA_H_INCLUDED */
