/**
 * wifi_prov.c —— 扫码配网（Captive Portal）
 * 板开 SoftAP「HONZO-SETUP」(192.168.4.1) + DNS 劫持 + 手写 HTTP server，
 * 用 lwip socket 实现，不引 esp_http_server 组件（省 flash）。
 * 手机扫屏幕二维码 → 连热点 → 自动弹配网页 → 提交家里 WiFi 名/密码 →
 * app_wifi_connect() 连接 → 延迟关热点回 STA。
 */
#include "app_config.h"
#include "wifi_prov.h"

#if !FEATURE_WIFI_OTA
/* ★ v0.3.10 WiFi 升级通道关闭：配网 SoftAP + captive portal 全部下架。
 *   这里只留桩，不 include esp_wifi/esp_netif/lwip，协议栈随之被剔除。 */
esp_err_t wifi_prov_start(void) { return ESP_ERR_NOT_SUPPORTED; }
void      wifi_prov_stop(void)  { }
bool      wifi_prov_active(void){ return false; }

#else /* FEATURE_WIFI_OTA —— 真实现 */

#include "wifi_sta.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "lwip/sockets.h"
#include "lwip/netdb.h"
#include "lwip/inet.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

static const char *TAG = "wifi_prov";

#define PROV_AP_SSID    "HONZO-SETUP"
#define PROV_AP_PASS    "12345678"
#define PROV_AP_IP      "192.168.4.1"
#define HTTP_PORT       80
#define DNS_PORT        53

static bool s_active = false;
static int  s_http_fd = -1;
static int  s_dns_fd  = -1;
static TaskHandle_t s_http_task = NULL;
static TaskHandle_t s_dns_task  = NULL;

/* 配网页（极简，无 JS；用户填家里 WiFi 名+密码）*/
static const char k_html[] =
    "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
    "Connection: close\r\n\r\n"
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>Honzobot 配网</title><style>"
    "body{font-family:sans-serif;background:#101820;color:#fff;margin:0;padding:24px}"
    "h1{color:#5CD2D2;font-size:22px}label{display:block;margin:16px 0 6px}"
    "input{width:100%%;max-width:320px;padding:12px;font-size:16px;border-radius:8px;border:0}"
    "button{margin-top:20px;padding:14px 28px;font-size:18px;background:#5CD2D2;"
    "border:0;border-radius:8px;color:#101820;font-weight:bold}"
    "</style></head><body><h1>Honzobot WiFi 配网</h1>"
    "<form method='get' action='/set'>"
    "<label>WiFi 名称</label><input name='s' placeholder='家里WiFi名' required>"
    "<label>密码</label><input name='p' type='password' placeholder='WiFi密码'>"
    "<button type='submit'>连接</button></form></body></html>";

static const char k_html_ok[] =
    "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\n"
    "Connection: close\r\n\r\n"
    "<!doctype html><html><head><meta charset='utf-8'>"
    "<meta name='viewport' content='width=device-width,initial-scale=1'>"
    "<title>已提交</title></head><body style='font-family:sans-serif;background:#101820;color:#fff;padding:24px'>"
    "<h1 style='color:#5DC05C'>已提交，正在连接…</h1>"
    "<p>可关闭本页。板子连上后热点会自动关闭。</p></body></html>";

/* URL 解码：%XX → 字节，+ → 空格 */
static void url_decode(char *dst, size_t dstlen, const char *src)
{
    size_t j = 0;
    for (const char *p = src; *p && j + 1 < dstlen; p++, j++) {
        if (*p == '%' && p[1] && p[2]) {
            char hex[3] = { p[1], p[2], 0 };
            dst[j] = (char)strtol(hex, NULL, 16);
            p += 2;
        } else if (*p == '+') {
            dst[j] = ' ';
        } else {
            dst[j] = *p;
        }
    }
    dst[j] = '\0';
}

/* 从 HTTP 请求行提取 /set?s=xxx&p=yyy 的参数；返回 true 表示是提交请求 */
static bool parse_set(const char *req, char *ssid, size_t sslen,
                      char *pass, size_t pslen)
{
    const char *q = strstr(req, "/set?");
    if (q == NULL) {
        return false;
    }
    ssid[0] = pass[0] = '\0';
    const char *sp = strstr(q, "s=");
    const char *pp = strstr(q, "&p=");
    if (sp != NULL) {
        sp += 2;
        size_t n = 0;
        while (sp[n] && sp[n] != '&' && sp[n] != ' ' && n < sslen - 1) n++;
        char tmp[64];
        size_t tn = n < sizeof(tmp) - 1 ? n : sizeof(tmp) - 1;
        memcpy(tmp, sp, tn); tmp[tn] = '\0';
        url_decode(ssid, sslen, tmp);
    }
    if (pp != NULL) {
        pp += 3;
        size_t n = 0;
        while (pp[n] && pp[n] != '&' && pp[n] != ' ' && n < pslen - 1) n++;
        char tmp[96];
        size_t tn = n < sizeof(tmp) - 1 ? n : sizeof(tmp) - 1;
        memcpy(tmp, pp, tn); tmp[tn] = '\0';
        url_decode(pass, pslen, tmp);
    }
    return ssid[0] != '\0';
}

static void http_task(void *arg)
{
    char *buf = malloc(2048);
    if (buf == NULL) { vTaskDelete(NULL); return; }
    while (s_active && s_http_fd >= 0) {
        int fd = accept(s_http_fd, NULL, NULL);
        if (fd < 0) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
        int len = recv(fd, buf, 2047, 0);
        if (len > 0) {
            buf[len] = '\0';
            char ssid[64], pass[96];
            if (parse_set(buf, ssid, sizeof(ssid), pass, sizeof(pass))) {
                ESP_LOGW(TAG, "配网提交 ssid=%s passlen=%d", ssid, strlen(pass));
                send(fd, k_html_ok, strlen(k_html_ok), 0);
                app_wifi_connect(ssid, pass);
                /* 提交后延迟关热点回 STA，让手机先看到成功页 */
                vTaskDelay(pdMS_TO_TICKS(3000));
                wifi_prov_stop();
            } else {
                send(fd, k_html, strlen(k_html), 0);
            }
        }
        close(fd);
    }
    free(buf);
    s_http_task = NULL;
    vTaskDelete(NULL);
}

/* DNS 劫持：任何查询都回 192.168.4.1（让手机弹 captive portal）*/
static void dns_task(void *arg)
{
    unsigned char *buf = malloc(512);
    if (buf == NULL) { vTaskDelete(NULL); return; }
    while (s_active && s_dns_fd >= 0) {
        struct sockaddr_in from;
        socklen_t flen = sizeof(from);
        int len = recvfrom(s_dns_fd, buf, 511, 0, (struct sockaddr *)&from, &flen);
        if (len < 12) continue;
        unsigned char resp[512];
        int qd = (buf[4] << 8) | buf[5];
        if (qd < 1) continue;
        /* 找 question 结束：跳过 label 链 + QTYPE/QCLASS(4) */
        int i = 12;
        while (i < len && buf[i] != 0) i += buf[i] + 1;
        i += 1 + 4;
        if (i > len) continue;
        int qlen = i - 12;
        memcpy(resp, buf, 12);
        resp[0] = buf[0]; resp[1] = buf[1];    /* 保留事务 ID */
        resp[2] = 0x81; resp[3] = 0x80;        /* QR=1, RA=1, rcode=0 */
        resp[4] = 0; resp[5] = 1;              /* QDCOUNT=1 */
        resp[6] = 0; resp[7] = 1;              /* ANCOUNT=1 */
        resp[8] = resp[9] = resp[10] = resp[11] = 0;
        memcpy(resp + 12, buf + 12, qlen);
        int off = 12 + qlen;
        unsigned char ans[] = {
            0xC0, 0x0C,             /* name pointer → question */
            0x00, 0x01,             /* TYPE A */
            0x00, 0x01,             /* CLASS IN */
            0x00, 0x00, 0x00, 0x3C, /* TTL 60s */
            0x00, 0x04,             /* RDLENGTH */
            192, 168, 4, 1          /* IP */
        };
        memcpy(resp + off, ans, sizeof(ans));
        off += sizeof(ans);
        sendto(s_dns_fd, resp, off, 0, (struct sockaddr *)&from, flen);
    }
    free(buf);
    s_dns_task = NULL;
    vTaskDelete(NULL);
}

esp_err_t wifi_prov_start(void)
{
    if (s_active) return ESP_OK;

    /* 确保 WiFi 已初始化（app_wifi_init 幂等），否则 SoftAP netif 未建 */
    esp_err_t e = app_wifi_init();
    if (e != ESP_OK) { ESP_LOGE(TAG, "app_wifi_init 失败 %s", esp_err_to_name(e)); return e; }

    /* ★ v0.29.3 真 bug 修复：app_wifi_init() 只建了 STA netif，没建 AP netif。
     *   缺 AP netif → esp_wifi_start() 虽能广播 SSID，但拿不到 192.168.4.1、
     *   DHCP/DNS 全瘫 → 手机连上热点也弹不出配网页，看起来像「搜不到/连不上」。
     *   这里补建默认 AP netif（IDF 内部对重复创建返回 INVALID_STATE，属正常，忽略）。 */
    esp_netif_t *ap_netif = esp_netif_create_default_wifi_ap();
    if (ap_netif == NULL) {
        ESP_LOGW(TAG, "AP netif 创建返回 NULL（可能已存在，继续）");
    }

    /* ★ v0.29.5 真 bug 根因：app_wifi_init() 已经 esp_wifi_start() 过（STA 模式），
     *   其后单纯 set_mode(APSTA)+set_config(AP) 不会重启 AP beacon 发射 ——
     *   软件层(DHCP/HTTP/DNS)全起来，但空中没有信标 ⇒ 手机/电脑都搜不到热点。
     *   必须 stop → 设国家码/模式/config → start 的完整重启序列，AP 才会发 beacon。 */
    e = esp_wifi_stop();
    if (e != ESP_OK) { ESP_LOGW(TAG, "wifi_stop 失败 %s（继续）", esp_err_to_name(e)); }

    /* 显式设国家码 CN（信道 1~13 全合法），避免默认 regdom 限制 AP 信道不发 */
    wifi_country_t country = {
        .cc = "CN", .schan = 1, .nchan = 13, .policy = WIFI_COUNTRY_POLICY_AUTO
    };
    e = esp_wifi_set_country(&country);
    if (e != ESP_OK) { ESP_LOGW(TAG, "set_country 失败 %s（继续）", esp_err_to_name(e)); }

    e = esp_wifi_set_mode(WIFI_MODE_APSTA);
    if (e != ESP_OK) { ESP_LOGE(TAG, "set_mode APSTA 失败 %s", esp_err_to_name(e)); return e; }

    wifi_config_t apcfg = { 0 };
    strlcpy((char *)apcfg.ap.ssid, PROV_AP_SSID, sizeof(apcfg.ap.ssid));
    strlcpy((char *)apcfg.ap.password, PROV_AP_PASS, sizeof(apcfg.ap.password));
    apcfg.ap.ssid_len = strlen(PROV_AP_SSID);
    apcfg.ap.channel = 6;
    apcfg.ap.max_connection = 4;
    apcfg.ap.authmode = WIFI_AUTH_WPA_WPA2_PSK;
    e = esp_wifi_set_config(WIFI_IF_AP, &apcfg);
    if (e != ESP_OK) { ESP_LOGE(TAG, "set_config AP 失败 %s", esp_err_to_name(e)); return e; }
    e = esp_wifi_start();
    if (e != ESP_OK) { ESP_LOGE(TAG, "wifi start 失败 %s", esp_err_to_name(e)); return e; }

    s_active = true;

    /* HTTP socket */
    struct sockaddr_in addr = { 0 };
    addr.sin_family = AF_INET;
    addr.sin_port = htons(HTTP_PORT);
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    s_http_fd = socket(AF_INET, SOCK_STREAM, 0);
    int one = 1;
    setsockopt(s_http_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    if (s_http_fd >= 0 && bind(s_http_fd, (struct sockaddr *)&addr, sizeof(addr)) == 0 &&
        listen(s_http_fd, 2) == 0) {
        xTaskCreate(http_task, "prov_http", 3072, NULL, 3, &s_http_task);
        ESP_LOGI(TAG, "HTTP 配网页就绪 :%d", HTTP_PORT);
    } else {
        ESP_LOGW(TAG, "HTTP bind 失败");
    }

    /* DNS socket（劫持所有查询 → 192.168.4.1） */
    struct sockaddr_in daddr = { 0 };
    daddr.sin_family = AF_INET;
    daddr.sin_port = htons(DNS_PORT);
    daddr.sin_addr.s_addr = htonl(INADDR_ANY);
    s_dns_fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (s_dns_fd >= 0 && bind(s_dns_fd, (struct sockaddr *)&daddr, sizeof(daddr)) == 0) {
        xTaskCreate(dns_task, "prov_dns", 2048, NULL, 3, &s_dns_task);
        ESP_LOGI(TAG, "DNS 劫持就绪 :%d", DNS_PORT);
    } else {
        ESP_LOGW(TAG, "DNS bind 失败");
    }

    ESP_LOGW(TAG, "配网热点已开：%s / %s，扫屏幕二维码", PROV_AP_SSID, PROV_AP_PASS);
    return ESP_OK;
}

void wifi_prov_stop(void)
{
    if (!s_active) return;
    s_active = false;
    vTaskDelay(pdMS_TO_TICKS(100));
    if (s_http_fd >= 0) { close(s_http_fd); s_http_fd = -1; }
    if (s_dns_fd  >= 0) { close(s_dns_fd);  s_dns_fd  = -1; }
    esp_wifi_set_mode(WIFI_MODE_STA);
    ESP_LOGI(TAG, "配网结束，已关热点回 STA");
}

bool wifi_prov_active(void) { return s_active; }

#endif /* FEATURE_WIFI_OTA */
