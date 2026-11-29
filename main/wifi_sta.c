/**
 * @file  wifi_sta.c
 * @brief WiFi STA 管理 —— 实现
 *
 * @details 状态机（事件驱动，无轮询任务）：
 *            事件 STA_START  → esp_wifi_connect()
 *            事件 STA_DISCONNECTED → 重试计数 <5 时重连，超了停手打日志
 *            事件 GOT_IP     → s_ready=true，重试计数清零
 *
 * @note  与 BLE 共存：S3 单天线，WiFi 连接后 BLE 吞吐会掉（OTA 慢），属正常现象。
 */

#include "wifi_sta.h"
#include "app_config.h"

#include <stdio.h>
#include <string.h>

/* ★ v0.3.10：WiFi 整体关闭时（FEATURE_WIFI_OTA=0），连 esp_wifi 的头文件都不许进，
 *   否则编译单元会带上 esp_wifi 依赖，链接器就没法把整个协议栈剔掉。
 *   所以头文件全部下移到「真实现」分支里。 */
#if !FEATURE_WIFI_OTA || defined(OTA_BRIDGE_SLIM)

/* ══════════ OTA 桥接瘦版（2026-11-21） ══════════
 * 背景：分区表 ota_0 只有 1MB，而完整固件 1.21MB 装不下 → BLE OTA 无法直接升级。
 * 方案：两跳升级 —— ①桥接固件（本宏生效，Wi-Fi 栈整个不实例化，flash 省
 *         ~450KB，<1MB 可进 ota_0）②桥接在 ota_0 运行时再 BLE OTA 完整版进
 *         factory（2.5MB 够），重启回 factory。
 * 实现：全部对外函数换成桩，不触碰 esp_wifi/lwip ⇒ 链接器 GC 自动剔除
 *         Wi-Fi+wpa_supplicant+lwip。proto.c 的 WIFI 串口命令会收到
 *         "bridge" 状态回包，属预期行为（桥接版无网络）。
 * 使用：platformio.ini [env:bridge]（build_src_flags 带 -DOTA_BRIDGE_SLIM）。
 * 完整版编译（env:esp32s3）不受任何影响。 */
esp_err_t app_wifi_init(void)        { return ESP_ERR_NOT_SUPPORTED; }
esp_err_t app_wifi_connect(const char *ssid, const char *pass)
{
    (void)ssid; (void)pass;
    return ESP_ERR_NOT_SUPPORTED;
}
void     app_wifi_disconnect(void)   { }
bool     app_wifi_ready(void)        { return false; }
bool     app_wifi_configured(void)   { return false; }
void     app_wifi_status(char *buf, size_t len)
{
    snprintf(buf, len, "WIFI disabled (BLE only)");
}

#else /* FEATURE_WIFI_OTA —— 完整版实现 */

#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "nvs.h"

static const char *TAG = "wifi";

#define NVS_NS          "wifi"
#define MAX_RETRY       5       /* 断线自动重试次数（超过就停手等人工重配） */

static bool s_inited;
static volatile bool s_ready;           /* 已拿 IP */
static volatile int  s_retry;
static int           s_rssi;            /* 最近一次查询到的信号强度（dBm） */
static char s_ssid[33];                 /* 32 字节 + 结尾 0（esp_wifi 结构体定长） */
static char s_pass[65];

/* ───────── NVS 凭据 ───────── */

static void creds_load(void)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NS, NVS_READONLY, &h) != ESP_OK) {
        return;                         /* 首次上电没有该命名空间，正常 */
    }
    size_t n = sizeof(s_ssid);
    nvs_get_str(h, "ssid", s_ssid, &n);
    n = sizeof(s_pass);
    nvs_get_str(h, "pass", s_pass, &n);
    nvs_close(h);
}

static void creds_save(const char *ssid, const char *pass)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "NVS 打不开（%s），凭据只在本次运行有效", esp_err_to_name(err));
        return;
    }
    nvs_set_str(h, "ssid", ssid);
    nvs_set_str(h, "pass", pass);
    nvs_commit(h);
    nvs_close(h);
}

/* ───────── 事件 ───────── */

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)data;

    if (base == WIFI_EVENT) {
        switch (id) {
        case WIFI_EVENT_STA_START:
            esp_wifi_connect();                       /* 自动发起第一次连接 */
            break;
        case WIFI_EVENT_STA_DISCONNECTED:
            s_ready = false;
            if (s_retry < MAX_RETRY) {
                s_retry++;
                ESP_LOGW(TAG, "断开，重连第 %d/%d 次", s_retry, MAX_RETRY);
                esp_wifi_connect();
            } else {
                ESP_LOGW(TAG, "连续 %d 次连不上，停止重试。"
                              "检查路由器/密码，BLE 发 `WIFI <ssid> <pass>` 重配", MAX_RETRY);
            }
            break;
        default:
            break;
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        s_ready = true;
        s_retry = 0;
        ESP_LOGI(TAG, "WiFi 已连接：" IPSTR "（AI 本地对话不受影响，网络能力就绪）",
                 IP2STR(&ev->ip_info.ip));
    }
}

/* ───────── 对外接口 ───────── */

esp_err_t app_wifi_init(void)
{
    if (s_inited) {
        return ESP_OK;
    }

    creds_load();

    /* netif + 默认事件循环（NimBLE 可能已建过循环，INVALID_STATE 属正常） */
    esp_err_t err = esp_netif_init();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "netif 初始化失败：%s —— 网络不可用，其余功能不受影响",
                 esp_err_to_name(err));
        return err;
    }
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) {
        ESP_LOGW(TAG, "事件循环创建失败：%s", esp_err_to_name(err));
        return err;
    }
    (void)esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    err = esp_wifi_init(&cfg);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WiFi 驱动初始化失败：%s（内存不足？）", esp_err_to_name(err));
        return err;
    }

    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               on_event, NULL));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM)); /* 凭据自己管（NVS） */

    err = esp_wifi_start();
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WiFi 启动失败：%s", esp_err_to_name(err));
        return err;
    }

    s_inited = true;
    ESP_LOGI(TAG, "WiFi STA 初始化完成%s",
             s_ssid[0] ? "，开始回连上次配置的 AP" : "（未配置：BLE 发 `WIFI <ssid> <pass>`）");
    return ESP_OK;
}

esp_err_t app_wifi_connect(const char *ssid, const char *pass)
{
    if (ssid == NULL || ssid[0] == '\0') {
        return ESP_ERR_INVALID_ARG;
    }
    if (strlen(ssid) > 32 || (pass != NULL && strlen(pass) > 64)) {
        return ESP_ERR_INVALID_SIZE;
    }

    /* 2026-11-23 v0.24.9：正常模式开机不再初始化 WiFi（保 BLE 广播），
     * 收到 WIFI 命令首次用时才按需初始化（app_wifi_init 内部 s_inited 幂等）。 */
    esp_err_t ierr = app_wifi_init();
    if (ierr != ESP_OK) {
        ESP_LOGW(TAG, "WiFi 按需初始化失败：%s", esp_err_to_name(ierr));
        return ierr;
    }

    strlcpy(s_ssid, ssid, sizeof(s_ssid));
    if (pass != NULL) {
        strlcpy(s_pass, pass, sizeof(s_pass));
    } else {
        s_pass[0] = '\0';
    }
    creds_save(s_ssid, s_pass);

    wifi_config_t wc = { 0 };
    strlcpy((char *)wc.sta.ssid, s_ssid, sizeof(wc.sta.ssid));
    strlcpy((char *)wc.sta.password, s_pass, sizeof(wc.sta.password));
    wc.sta.threshold.authmode = WIFI_AUTH_WPA_PSK;   /* 弱加密一律拒绝，防误连邻居网 */
    esp_err_t err = esp_wifi_set_config(WIFI_IF_STA, &wc);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "配置写入失败：%s", esp_err_to_name(err));
        return err;
    }

    s_retry = 0;
    s_ready  = false;
    esp_wifi_connect();                  /* 已在 STA 模式下直接发起（重配场景） */
    ESP_LOGI(TAG, "正在连接「%s」…… 结果看事件日志 / BLE `WIFI` 查状态", s_ssid);
    return ESP_OK;
}

void app_wifi_disconnect(void)
{
    s_ready = false;
    s_retry = MAX_RETRY;                 /* 置满：断开事件不再自动重连 */
    esp_wifi_disconnect();
    ESP_LOGI(TAG, "已断开（凭据保留，重启会自动回连）");
}

bool app_wifi_ready(void)      { return s_inited && s_ready; }
bool app_wifi_configured(void) { return s_ssid[0] != '\0'; }

void app_wifi_status(char *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return;
    }
    if (!s_inited) {
        snprintf(buf, len, "WIFI state=NOT_INIT");
        return;
    }
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) {
        s_rssi = ap.rssi;
    }
    esp_netif_ip_info_t ip;
    esp_netif_t *netif = esp_netif_get_handle_from_ifkey("WIFI_STA_DEF");
    if (netif != NULL && esp_netif_get_ip_info(netif, &ip) == ESP_OK && s_ready) {
        snprintf(buf, len, "WIFI state=CONNECTED ssid=%s ip=" IPSTR " rssi=%d",
                 s_ssid, IP2STR(&ip.ip), s_rssi);
    } else if (app_wifi_configured()) {
        snprintf(buf, len, "WIFI state=DISCONNECTED ssid=%s（连不上：查密码/信号）", s_ssid);
    } else {
        snprintf(buf, len, "WIFI state=UNCONFIGURED（BLE 发 `WIFI <ssid> <pass>`）");
    }
}

#endif /* FEATURE_WIFI_OTA */
