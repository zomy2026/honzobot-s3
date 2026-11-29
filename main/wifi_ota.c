/**
 * @file  wifi_ota.c
 * @brief WiFi OTA —— 照抄 ESP-IDF 官方 simple_ota_example 的 esp_https_ota 调用
 *
 * 参考：framework-espidf/examples/system/ota/simple_ota_example/main/simple_ota_example.c
 * 差异：① URL 由 BLE 命令运行时传入（不编译期固化）② 等 WiFi ready ③ 异步任务
 *       ④ 本地 HTTP 免证书（官方 https 证书逻辑保留为条件编译）
 */

#include "app_config.h"
#include "wifi_ota.h"
#include <stdio.h>

#if !FEATURE_WIFI_OTA
/* ★ v0.3.10 WiFi 升级通道关闭：只留桩，一行 esp_http_client/esp_wifi 都不碰，
 *   链接器才能把 mbedtls（TLS）+ esp_http_client + lwip 整块剔掉。
 *   调用点（main.c 的升级页、proto.c 的 WIFIOTA 命令）不用改，会收到 NOT_SUPPORTED。 */
esp_err_t wifi_ota_start(const char *url)
{
    (void)url;
    return ESP_ERR_NOT_SUPPORTED;
}
bool wifi_ota_busy(void) { return false; }
void wifi_ota_status(char *buf, size_t len)
{
    if (buf != NULL && len > 0) {
        snprintf(buf, len, "IDLE(no wifi, use BLE)");
    }
}

#else /* FEATURE_WIFI_OTA —— 真实现 */

#include "wifi_sta.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>
#include <strings.h>

/* https 证书束：仅当工程使能 crt bundle 时才挂（本地 http 不需要） */
#if defined(CONFIG_ESP_TLS_CERTIFICATE_BUNDLE) || defined(CONFIG_ESP_CRT_BUNDLE)
#define WIFI_OTA_HAS_CRT_BUNDLE 1
#include "esp_crt_bundle.h"
#endif

static const char *TAG = "WIFI_OTA";

static char     s_url[256];
static volatile bool s_busy = false;
static volatile bool s_last_ok = false;

/* HTTP 事件回调：打印下载进度（官方 _http_event_handler 精简版） */
static esp_err_t http_event_handler(esp_http_client_event_t *evt)
{
    static int total = 0;
    switch (evt->event_id) {
    case HTTP_EVENT_ON_DATA:
        total += evt->data_len;
        if ((total % (256 * 1024)) < evt->data_len) {
            ESP_LOGI(TAG, "已下载 %d KB...", total / 1024);
        }
        break;
    case HTTP_EVENT_ERROR:
        ESP_LOGE(TAG, "HTTP_EVENT_ERROR");
        break;
    case HTTP_EVENT_ON_FINISH:
        ESP_LOGI(TAG, "HTTP 下载结束，共 %d KB", total / 1024);
        total = 0;
        break;
    case HTTP_EVENT_DISCONNECTED:
        total = 0;
        break;
    default:
        break;
    }
    return ESP_OK;
}

/* 等 WiFi 拿到 IP：最多 30 秒，每 500ms 查一次 */
static bool wait_wifi(uint32_t timeout_ms)
{
    uint32_t waited = 0;
    while (!app_wifi_ready()) {
        if (waited >= timeout_ms) {
            ESP_LOGE(TAG, "等待 WiFi 超时（%u ms）。先用 `WIFI <ssid> <pass>` 配网", timeout_ms);
            return false;
        }
        vTaskDelay(pdMS_TO_TICKS(500));
        waited += 500;
    }
    return true;
}

static void ota_task(void *arg)
{
    ESP_LOGI(TAG, "========== WiFi OTA 开始 ==========");
    ESP_LOGI(TAG, "URL: %s", s_url);

    /* 官方要求：OTA 期间关 WiFi 省电，保证吞吐与时序 */
    esp_wifi_set_ps(WIFI_PS_NONE);

    if (!wait_wifi(30000)) {
        s_last_ok = false;
        goto done;
    }

    esp_http_client_config_t http_cfg = {
        .url = s_url,
        .event_handler = http_event_handler,
        .keep_alive_enable = true,
#if WIFI_OTA_HAS_CRT_BUNDLE
        .crt_bundle_attach = esp_crt_bundle_attach,
#endif
    };
    /* 本地 PC HTTP 服务：不需要证书；https 靠 crt bundle（若编译进来） */
    esp_https_ota_config_t ota_cfg = {
        .http_config = &http_cfg,
    };

    ESP_LOGI(TAG, "开始从 URL 拉取固件...");
    esp_err_t ret = esp_https_ota(&ota_cfg);
    if (ret == ESP_OK) {
        ESP_LOGI(TAG, "✓ OTA 成功，正在重启加载新固件...");
        s_last_ok = true;
        esp_restart();     /* 不会返回 */
    } else {
        ESP_LOGE(TAG, "✗ OTA 失败: %s (0x%x)", esp_err_to_name(ret), ret);
        s_last_ok = false;
    }

done:
    ESP_LOGI(TAG, "========== WiFi OTA 结束（未重启） ==========");
    s_busy = false;
    vTaskDelete(NULL);
}

esp_err_t wifi_ota_start(const char *url)
{
    if (url == NULL || url[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    size_t len = strlen(url);
    if (len >= sizeof(s_url)) {
        return ESP_ERR_INVALID_SIZE;
    }
    /* 只接受 http/https，避免 esp_http_client 拿到奇怪 scheme 崩掉 */
    if (!(strncasecmp(url, "http://", 7) == 0 ||
          strncasecmp(url, "https://", 8) == 0)) {
        ESP_LOGE(TAG, "URL 必须以 http:// 或 https:// 开头: %s", url);
        return ESP_ERR_INVALID_ARG;
    }
    if (s_busy) {
        ESP_LOGW(TAG, "已有 OTA 任务在跑，忽略本次请求");
        return ESP_ERR_INVALID_STATE;
    }
    if (!app_wifi_configured()) {
        ESP_LOGW(TAG, "未配置 WiFi，先用 `WIFI <ssid> <pass>` 配网");
        return ESP_ERR_INVALID_STATE;
    }

    /* ★ v0.27.0：面板点「固件升级」时若 WiFi 子系统还没起（开机不自动 init），
     *   这里按需初始化——内部会从 NVS 载入上次配的凭据并自动回连。
     *   这样用户只要用手机 BLE 配过一次网，之后面板一点就能升级。 */
    if (!app_wifi_ready()) {
        esp_err_t ie = app_wifi_init();
        if (ie != ESP_OK) {
            ESP_LOGE(TAG, "WiFi 初始化失败：%s", esp_err_to_name(ie));
            return ie;
        }
    }

    strlcpy(s_url, url, sizeof(s_url));
    s_busy = true;
    s_last_ok = false;
    BaseType_t ok = xTaskCreate(ota_task, "wifi_ota", 8192, NULL, 5, NULL);
    if (ok != pdPASS) {
        s_busy = false;
        ESP_LOGE(TAG, "创建 OTA 任务失败（内存不足）");
        return ESP_ERR_NO_MEM;
    }
    return ESP_OK;
}

bool wifi_ota_busy(void)
{
    return s_busy;
}

void wifi_ota_status(char *buf, size_t len)
{
    if (s_busy) {
        snprintf(buf, len, "WIFIOTA RUNNING url=%s", s_url);
    } else {
        snprintf(buf, len, "WIFIOTA %s", s_last_ok ? "SUCCESS(已重启)" : "IDLE");
    }
}

#endif /* FEATURE_WIFI_OTA */
