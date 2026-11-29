/**
 * @file  ble_link.c
 * @brief NimBLE GATT 实现（客户两个服务 / 三个特征）
 */
#include "ble_link.h"
#include "ble_ota.h"
#include "app_config.h"
#include "proto.h"

#include "esp_log.h"
#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"
#include <string.h>

static const char *TAG = "ble";

/* ── UUID（字节序 = little-endian，BLE_UUID128_INIT 要求倒序） ── */
static const ble_uuid128_t s_uuid_svc_data =
    BLE_UUID128_INIT(0x79, 0x7d, 0xb2, 0x51, 0xe3, 0xc2, 0xd1, 0xab,
                     0x8f, 0x45, 0x05, 0xd7, 0x20, 0x20, 0xc7, 0x37);
static const ble_uuid128_t s_uuid_chr_tx =
    BLE_UUID128_INIT(0xab, 0x0b, 0xa4, 0x63, 0x1f, 0xef, 0x65, 0x9f,
                     0x35, 0x4d, 0x53, 0x50, 0x7e, 0x74, 0x54, 0x6c);
static const ble_uuid128_t s_uuid_chr_rx =
    BLE_UUID128_INIT(0x8b, 0x54, 0xbc, 0x7d, 0x09, 0x30, 0x9b, 0xb4,
                     0xd2, 0x43, 0xe1, 0xca, 0x63, 0x4b, 0x34, 0x95);
static const ble_uuid128_t s_uuid_svc_cmd =
    BLE_UUID128_INIT(0x20, 0xa7, 0x43, 0xf4, 0xff, 0xbf, 0x85, 0x87,
                     0xe9, 0x4d, 0xd9, 0x2b, 0x51, 0x23, 0x70, 0xd2);
static const ble_uuid128_t s_uuid_chr_cmd =
    BLE_UUID128_INIT(0x21, 0x8b, 0x2d, 0x31, 0xa7, 0xea, 0xd9, 0x8d,
                     0x9b, 0x4f, 0xeb, 0xfd, 0x73, 0x9c, 0xb6, 0x63);

static uint8_t  s_own_addr_type;
static uint16_t s_conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_mtu = 23;
static uint16_t s_hdl_tx;
static uint16_t s_hdl_cmd;

/* ── GATT 访问 ── */
static int gatt_access(uint16_t conn, uint16_t attr,
                       struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn;
    (void)attr;
    (void)arg;

    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_WRITE_CHR: {
        uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
        uint8_t  buf[BLE_MTU_PREFERRED];
        if (len > sizeof(buf)) {
            len = sizeof(buf);
        }
        uint16_t out = 0;
        if (ble_hs_mbuf_to_flat(ctxt->om, buf, len, &out) != 0) {
            return BLE_ATT_ERR_UNLIKELY;
        }
        proto_feed(buf, out);
        return 0;
    }
    case BLE_GATT_ACCESS_OP_READ_CHR: {
        const char *v = FW_VERSION;
        return os_mbuf_append(ctxt->om, v, (uint16_t)strlen(v)) == 0
                   ? 0 : BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

static const struct ble_gatt_svc_def s_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_svc_data.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid      = &s_uuid_chr_tx.u,
                .access_cb = gatt_access,
                .flags     = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_hdl_tx,
            },
            {
                .uuid      = &s_uuid_chr_rx.u,
                .access_cb = gatt_access,
                .flags     = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
            },
            { 0 },
        },
    },
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_svc_cmd.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid      = &s_uuid_chr_cmd.u,
                .access_cb = gatt_access,
                .flags     = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP |
                             BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_hdl_cmd,
            },
            { 0 },
        },
    },
    { 0 },
};

/* ── 广播 ── */
static int ble_gap_event_cb(struct ble_gap_event *event, void *arg);

static void advertise(void)
{
    struct ble_hs_adv_fields fields = {0};
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.uuids128 = &s_uuid_svc_data;
    fields.num_uuids128 = 1;
    fields.uuids128_is_complete = 1;
    /* 16bit OTA 服务（0x8018）一并广播：PC 端 ble_ota_client.py 按服务扫描直接命中
     * 31B 装得下：Flags(3) + 128bit UUID(18) + 16bit UUID(4) = 25B */
    static const ble_uuid16_t uuid_ota = BLE_UUID16_INIT(0x8018);
    fields.uuids16 = &uuid_ota;
    fields.num_uuids16 = 1;
    fields.uuids16_is_complete = 1;
    int rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) {
        ESP_LOGE(TAG, "广播字段设置失败 rc=%d", rc);
        return;
    }

    /* ★ 2026-11-11：设备名必须放扫描响应包。
     *   广播包 31B = Flags(3) + 128bit UUID(18) = 21B，剩余 10B 装不下
     *   13B 的 "Honzobot-S3" —— 之前名字哪都没发，手机只能看到无名设备。 */
    struct ble_hs_adv_fields rsp = {0};
    rsp.name = (const uint8_t *)BLE_DEVICE_NAME;
    rsp.name_len = strlen(BLE_DEVICE_NAME);
    rsp.name_is_complete = 1;
    rc = ble_gap_adv_rsp_set_fields(&rsp);
    if (rc != 0) {
        ESP_LOGE(TAG, "扫描响应字段设置失败 rc=%d", rc);
        return;
    }

    struct ble_gap_adv_params params = {0};
    params.conn_mode = BLE_GAP_CONN_MODE_UND;
    params.disc_mode = BLE_GAP_DISC_MODE_GEN;
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER, &params, ble_gap_event_cb, NULL);
    if (rc != 0 && rc != BLE_HS_EALREADY) {
        ESP_LOGE(TAG, "广播启动失败 rc=%d", rc);
    } else {
        ESP_LOGI(TAG, "BLE 广播中（adv: UUID / rsp: %s）", BLE_DEVICE_NAME);
    }
}

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) {
        ESP_LOGE(TAG, "ensure_addr 失败 rc=%d", rc);
        return;
    }
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) {
        ESP_LOGE(TAG, "推断地址类型失败 rc=%d", rc);
        return;
    }
    advertise();
}

static void on_reset(int reason)
{
    ESP_LOGW(TAG, "BLE 协议栈复位，原因 %d", reason);
}

static void host_task(void *param)
{
    (void)param;
    nimble_port_run();              /* 不会返回 */
    nimble_port_freertos_deinit();
}

esp_err_t ble_link_init(void)
{
    esp_err_t err = nimble_port_init();
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "nimble_port_init 失败: %s", esp_err_to_name(err));
        return err;
    }

    ble_hs_cfg.sync_cb  = on_sync;
    ble_hs_cfg.reset_cb = on_reset;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    /* OTA 服务（电刺激协议）先 count 后 add，与业务服务同一注册链 */
    const struct ble_gatt_svc_def *ota_svcs = ble_ota_svc();
    int rc = ble_gatts_count_cfg(s_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_count_cfg rc=%d", rc);
        return ESP_FAIL;
    }
    rc = ble_gatts_count_cfg(ota_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "OTA count_cfg rc=%d", rc);
        return ESP_FAIL;
    }
    rc = ble_gatts_add_svcs(s_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "ble_gatts_add_svcs rc=%d", rc);
        return ESP_FAIL;
    }
    rc = ble_gatts_add_svcs(ota_svcs);
    if (rc != 0) {
        ESP_LOGE(TAG, "OTA add_svcs rc=%d", rc);
        return ESP_FAIL;
    }
    ble_svc_gap_device_name_set(BLE_DEVICE_NAME);

    nimble_port_freertos_init(host_task);
    ble_ota_init();                  /* OTA 写 flash 任务（ringbuf 消费端） */
    ESP_LOGI(TAG, "BLE 栈启动，设备名 %s，目标 MTU %d", BLE_DEVICE_NAME, BLE_MTU_PREFERRED);
    return ESP_OK;
}

uint16_t ble_link_conn(void)
{
    return s_conn;
}

bool ble_link_connected(void)
{
    return s_conn != BLE_HS_CONN_HANDLE_NONE;
}

uint16_t ble_link_mtu(void)
{
    return s_mtu;
}

void ble_link_notify(const uint8_t *data, size_t len)
{
    if (!ble_link_connected() || data == NULL || len == 0) {
        return;
    }
    /* notify 单包上限 = ATT_MTU - 3（3 字节 opcode + handle 开销）。
     * 协商未完成时按规范默认 MTU 23 → 20 字节。 */
    const uint16_t chunk = (s_mtu > BLE_NOTIFY_HDR_LEN)
                         ? (uint16_t)(s_mtu - BLE_NOTIFY_HDR_LEN)
                         : (uint16_t)(BLE_ATT_DEFAULT_MTU - BLE_NOTIFY_HDR_LEN);
    size_t off = 0;
    while (off < len) {
        size_t n = len - off;
        if (n > chunk) {
            n = chunk;
        }
        struct os_mbuf *om = ble_hs_mbuf_from_flat(data + off, (uint16_t)n);
        if (om == NULL) {
            return;
        }
        ble_gatts_notify_custom(s_conn, s_hdl_tx, om);
        off += n;
    }
}

/* ── 连接事件（用 GAP 回调挂 MTU 与句柄） ── */
static int ble_gap_event_cb(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn = event->connect.conn_handle;
            ESP_LOGI(TAG, "已连接 handle=%d", s_conn);
        } else {
            s_conn = BLE_HS_CONN_HANDLE_NONE;
            advertise();
        }
        break;
    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "断开 reason=%d", event->disconnect.reason);
        s_conn = BLE_HS_CONN_HANDLE_NONE;
        s_mtu = 23;
        advertise();
        break;
    case BLE_GAP_EVENT_MTU:
        s_mtu = event->mtu.value;
        ESP_LOGI(TAG, "MTU=%d", s_mtu);
        break;
    case BLE_GAP_EVENT_ADV_COMPLETE:
        advertise();
        break;
    default:
        break;
    }
    return 0;
}
