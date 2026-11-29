/**
 * @file  ota_config.h
 * @brief WiFi OTA 集中配置（2026-11-25）—— 面板「固件升级」用
 *
 * 设计意图（春哥 2026-11-25 定）：
 *   · 配网要简单：手机 BLE 发 `WIFI <ssid> <pass>` 一次，凭据存 NVS，永久回连。
 *     面板不做字符输入（触摸当前不可用，物理键只有 3 个）。
 *   · OTA 地址固定写死在本文件，面板一点「固件升级」就直接拉这个地址。
 *   · 电脑侧起 HTTP 服务：tools/wifi_ota_server.py firmware.bin，
 *     保证电脑和板子在同一 WiFi，且 OTA_URL 里的 IP = 电脑局域网 IP。
 *
 * 🔴 换网络/换电脑时只改本文件两个宏 + 重编译，不用动其它代码。
 */
#ifndef OTA_CONFIG_H_INCLUDED
#define OTA_CONFIG_H_INCLUDED

/* 电脑 HTTP 服务的固件地址（2026-11-25 本机实测 192.168.2.6）
 * 🔴 换 WiFi/换电脑时只改这两个宏（IP 必须和板子连的 WiFi 同网段），重编译烧录。 */
#define OTA_URL_DEFAULT   "http://192.168.2.6:8070/firmware.bin"

/* 面板升级页展示用的短地址（屏宽有限，去掉 http:// 前缀便于显示） */
#define OTA_URL_SHOW      "192.168.2.6:8070"

#endif /* OTA_CONFIG_H_INCLUDED */
