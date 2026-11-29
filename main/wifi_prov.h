#ifndef WIFI_PROV_H_INCLUDED
#define WIFI_PROV_H_INCLUDED

#include <stdbool.h>
#include "esp_err.h"

/**
 * @brief 启动配网：开 SoftAP「HONZO-SETUP」+ DNS 劫持 + HTTP 配网页。
 *        手机扫屏幕二维码连上热点 → 自动弹配网页 → 输家里 WiFi 名/密码 →
 *        板子调用 app_wifi_connect() 连接 → 5 秒后自动关热点回 STA。
 * @note  必须在 nvs_flash_init() 之后。可重复调用（内部幂等）。
 */
esp_err_t wifi_prov_start(void);

/** @brief 关闭配网热点、停 HTTP/DNS 服务，恢复纯 STA */
void wifi_prov_stop(void);

/** @brief 配网是否正在进行 */
bool wifi_prov_active(void);

#endif /* WIFI_PROV_H_INCLUDED */
