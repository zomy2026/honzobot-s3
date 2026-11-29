/**
 * @file  ble_ota.c
 * @brief BLE OTA 升级（NimBLE 版）—— 从电刺激 NNC6521 项目移植
 *
 * 源码：D:/电刺激/01_软件代码/firmware/main/ble_ota.c（Bluedroid，Apache-2.0，
 *       Espressif 官方 ble_ota 组件 vendored）+ ota_update.c
 * 移植：协议状态机 / ACK 格式 / CRC16-CCITT / ringbuf+ota_task 逐段照抄，
 *       仅 GATT 注册层从 esp_gatts_* 改写为 NimBLE。
 * 加固（继承电刺激 2026-11-10 F5/F6/H5/H8 补丁）：
 *   - OOM 立即回 REJECT，不让 PC 端挂到超时
 *   - 累积缓冲三重校验（长度下界/NULL/容量上界），绝不越界写堆
 *   - 传输超时 3s 回正常态，不重启（主机不是独立 OTA 模式，车要保持可跑）
 */
#include <string.h>
#include <stdbool.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/ringbuf.h"
#include "freertos/semphr.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_partition.h"

#include "nimble/nimble_port.h"
#include "host/ble_hs.h"
#include "os/os_mbuf.h"

#include "ble_ota.h"
#include "ble_link.h"

#define TAG "BLE_OTA"

#define OTA_RINGBUF_SIZE   32768  /* 2026-11-11 实测：8KB 只够 1~2 扇区，写 flash 期间
                                    * PC 端还在灌数据 → ringbuf 满后 xRingbufferSend
                                    * 静默丢整扇区。放大到 32KB（8 扇区余量）。 */
#define OTA_TASK_STACK     8192
#define OTA_SECTOR_BUF     4096   /* 扇区累积缓冲（协议扇区大小） */
#define OTA_ACK_LEN        20
/* 2026-11-11 实测：PC 端有应答写实测 ~100ms/包（一扇区 ~1s），Windows 蓝牙栈
 * 偶发 3s+ 卡顿属正常；3s 超时会误杀正常传输（run4 假成功的根因）。放宽到 20s。 */
#define OTA_RECV_TIMEOUT_MS 20000

/* ── 命令码（电刺激同款） ── */
#define BLE_OTA_START_CMD  0x0001
#define BLE_OTA_STOP_CMD   0x0002
#define BLE_OTA_ACK_CMD    0x0003

typedef enum { BLE_OTA_CMD_ACK = 0, BLE_OTA_FW_ACK = 1 } ack_type_t;
enum {
    ACK_SUCCESS = 0x0000,
    ACK_REJECT  = 0x0001,
};
enum {
    FW_SUCCESS = 0x0000,
    FW_CRC_ERR = 0x0001,
    FW_IND_ERR = 0x0002,   /* 扇区/序号错 */
    FW_LEN_ERR = 0x0003,
};

/* ── 特征序号（.arg 用） ── */
enum { CHR_RECVFW = 1, CHR_CMD = 2, CHR_CUS = 3 };

/* ── UUID（16-bit，PC 端工具按 0000xxxx-0000-1000-8000-00805f9b34fb 匹配） ── */
static const ble_uuid16_t s_uuid_svc    = BLE_UUID16_INIT(0x8018);
static const ble_uuid16_t s_uuid_recvfw = BLE_UUID16_INIT(0x8020);
static const ble_uuid16_t s_uuid_cmd    = BLE_UUID16_INIT(0x8022);
static const ble_uuid16_t s_uuid_cus    = BLE_UUID16_INIT(0x8023);

static uint16_t s_hdl_recvfw = 0;
static uint16_t s_hdl_cmd    = 0;
static uint16_t s_hdl_cus    = 0;

/* ── 协议状态（照抄电刺激全局变量） ── */
static volatile bool     s_started   = false;
static volatile unsigned s_total_len = 0;
static unsigned s_cur_sector = 0;
static uint8_t  s_cur_packet = 0;
static uint8_t  s_sector_buf[OTA_SECTOR_BUF];
static unsigned s_sector_off = 0;

static RingbufHandle_t s_rb = NULL;
static SemaphoreHandle_t s_start_sem = NULL;
static volatile bool s_task_busy = false;   /* ota_task 正在写 flash */

/* ───────── CRC16-CCITT（照抄电刺激） ───────── */
static uint16_t crc16_ccitt(const uint8_t *buf, int len)
{
    uint16_t crc = 0;
    while (len--) {
        crc ^= (uint16_t)(*buf++) << 8;
        for (int i = 0; i < 8; i++) {
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021)
                                 : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

/* ───────── notify 助手 ───────── */
static void ota_notify(uint16_t chr_hdl, const uint8_t *data, uint8_t len)
{
    uint16_t conn = ble_link_conn();
    if (chr_hdl == 0 || conn == BLE_HS_CONN_HANDLE_NONE) {
        return;                     /* 未连接/未订阅：丢了也无妨，PC 端靠重试 */
    }
    struct os_mbuf *om = ble_hs_mbuf_from_flat(data, len);
    if (om != NULL) {
        ble_gatts_notify_custom(conn, chr_hdl, om);
    }
}

/* ───────── ACK 发送（帧格式照抄电刺激 esp_ble_ota_send_ack_data） ───────── */
static void send_ack(ack_type_t type, uint16_t status, uint16_t param)
{
    uint8_t a[OTA_ACK_LEN] = {0};
    if (type == BLE_OTA_CMD_ACK) {
        a[0] = BLE_OTA_ACK_CMD & 0xFF;        a[1] = (BLE_OTA_ACK_CMD >> 8) & 0xFF;
        a[2] = param & 0xFF;                  a[3] = (param >> 8) & 0xFF;
        a[4] = status & 0xFF;                 a[5] = (status >> 8) & 0xFF;
        uint16_t crc = crc16_ccitt(a, 18);
        a[18] = crc & 0xFF;                   a[19] = (crc >> 8) & 0xFF;
        ota_notify(s_hdl_cmd, a, sizeof(a));
    } else {                                  /* BLE_OTA_FW_ACK */
        a[0] = param & 0xFF;                  a[1] = (param >> 8) & 0xFF;
        a[2] = status & 0xFF;                 a[3] = (status >> 8) & 0xFF;
        a[4] = s_cur_sector & 0xFF;           a[5] = (s_cur_sector >> 8) & 0xFF;
        uint16_t crc = crc16_ccitt(a, 18);
        a[18] = crc & 0xFF;                   a[19] = (crc >> 8) & 0xFF;
        ota_notify(s_hdl_recvfw, a, sizeof(a));
    }
}

/* ───────── 写 flash 任务（照抄电刺激 ota_task，超时回正常态不重启） ───────── */
static void ota_task(void *arg)
{
    (void)arg;
    for (;;) {
        xSemaphoreTake(s_start_sem, portMAX_DELAY);
        s_task_busy = true;

        /* ★ v0.27.0：改用官方 esp_ota_get_next_update_partition() 自动选另一槽。
         *   旧逻辑 factory⇄ota_0 在对称双 OTA 表（无 factory）下会找不到目标而失败。
         *   新表 ota_0/ota_1 各 1984K，官方 API 会从当前槽自动选另一槽。 */
        const esp_partition_t *target = esp_ota_get_next_update_partition(NULL);
        if (target == NULL) {
            ESP_LOGE(TAG, "目标 OTA 分区不存在（分区表没 ota_0/ota_1？）");
            s_started = false;
            s_task_busy = false;
            continue;
        }

        esp_ota_handle_t h = 0;
        /* 用已知长度而非 OTA_SIZE_UNKNOWN：esp_ota_begin 按长度一次性规划擦除，
         * 避免逐扇区现场擦除（每次 ~100ms cache 关闭窗口）拖垮 BLE 时序 */
        esp_err_t err = esp_ota_begin(target, s_total_len, &h);
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "esp_ota_begin 失败: %s", esp_err_to_name(err));
            s_started = false;
            s_task_busy = false;
            continue;
        }
        ESP_LOGI(TAG, "OTA 开始：目标分区 %s，固件长度 %u",
                 target->label, (unsigned)s_total_len);

        uint32_t recv_len = 0;
        uint32_t fw_len   = s_total_len;   /* 缓存：STOP 会清零 s_total_len */
        bool ok = true;
        while (fw_len == 0 || recv_len < fw_len) {
            size_t sz = 0;
            uint8_t *data = (uint8_t *)xRingbufferReceive(s_rb, &sz,
                                                          pdMS_TO_TICKS(OTA_RECV_TIMEOUT_MS));
            if (data == NULL) {
                ESP_LOGE(TAG, "OTA 收数超时 %ds（recv=%" PRIu32 "/%" PRIu32
                             "），放弃本次，设备回正常模式",
                         OTA_RECV_TIMEOUT_MS / 1000, recv_len, fw_len);
                esp_ota_abort(h);
                ok = false;
                break;
            }
            err = esp_ota_write(h, data, sz);
            vRingbufferReturnItem(s_rb, data);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_ota_write 失败: %s", esp_err_to_name(err));
                esp_ota_abort(h);
                ok = false;
                break;
            }
            recv_len += sz;
        }

        if (ok) {
            err = esp_ota_end(h);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_ota_end 失败: %s（镜像不完整？）",
                         esp_err_to_name(err));
                ok = false;
            }
        }
        if (ok) {
            err = esp_ota_set_boot_partition(target);
            if (err != ESP_OK) {
                ESP_LOGE(TAG, "esp_ota_set_boot_partition 失败: %s",
                         esp_err_to_name(err));
                ok = false;
            }
        }

        s_started = false;
        s_task_busy = false;
        if (ok) {
            ESP_LOGW(TAG, "==== OTA 成功（%s，%" PRIu32 " 字节），1s 后重启 ====",
                     target->label, recv_len);
            vTaskDelay(pdMS_TO_TICKS(1000));
            esp_restart();
        }
        /* 失败不重启：车保持可跑，等 PC 端重试（新 START 会重新走一遍） */
    }
}

/* ───────── GATT 访问回调 ───────── */
static int gatt_ota_access(uint16_t conn_handle, uint16_t attr_handle,
                           struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle;
    (void)attr_handle;
    const int chr = (int)(intptr_t)arg;

    if (ctxt->op != BLE_GATT_ACCESS_OP_WRITE_CHR) {
        return BLE_ATT_ERR_READ_NOT_PERMITTED;
    }
    uint16_t len = OS_MBUF_PKTLEN(ctxt->om);
    if (len > 512) {
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    }
    uint8_t val[512];
    if (ble_hs_mbuf_to_flat(ctxt->om, val, sizeof(val), NULL) != 0) {
        return BLE_ATT_ERR_INSUFFICIENT_RES;
    }

    switch (chr) {
    case CHR_CMD:
        if (len >= 2 && val[0] == 0x01 && val[1] == 0x00) {
            /* START */
            if (s_started || s_task_busy) {
                send_ack(BLE_OTA_CMD_ACK, ACK_REJECT, BLE_OTA_START_CMD);
                break;
            }
            s_total_len = val[2] | (val[3] << 8) | ((unsigned)val[4] << 16)
                        | ((unsigned)val[5] << 24);
            if (s_total_len == 0) {
                send_ack(BLE_OTA_CMD_ACK, ACK_REJECT, BLE_OTA_START_CMD);
                break;
            }
            s_cur_sector = 0;
            s_cur_packet = 0;
            s_sector_off = 0;
            s_started = true;
            send_ack(BLE_OTA_CMD_ACK, ACK_SUCCESS, BLE_OTA_START_CMD);
            xSemaphoreGive(s_start_sem);
            ESP_LOGI(TAG, "START：固件长度 %u 字节", (unsigned)s_total_len);
        } else if (len >= 2 && val[0] == 0x02 && val[1] == 0x00) {
            /* STOP：完成判定由 recv_len>=fw_len 驱动，这里只回 ACK */
            send_ack(BLE_OTA_CMD_ACK,
                     s_started ? ACK_SUCCESS : ACK_REJECT, BLE_OTA_STOP_CMD);
            ESP_LOGI(TAG, "STOP 命令（started=%d）", (int)s_started);
        } else {
            ESP_LOGE(TAG, "未知命令 [%02x %02x]", val[0], val[1]);
        }
        break;

    case CHR_RECVFW: {
        if (!s_started) {
            ESP_LOGE(TAG, "OTA 未开始，丢弃 %u 字节", (unsigned)len);
            break;
        }
        /* 三重校验（电刺激 F6）：长度下界 / 空指针 / 容量上界 */
        if (len <= 3) {
            send_ack(BLE_OTA_FW_ACK, FW_LEN_ERR, s_cur_sector);
            break;
        }
        unsigned recv_sector = val[0] + ((unsigned)val[1] << 8);
        if (recv_sector != s_cur_sector && recv_sector != 0xFFFF) {
            ESP_LOGE(TAG, "扇区错 cur=%u recv=%u", s_cur_sector, recv_sector);
            send_ack(BLE_OTA_FW_ACK, FW_IND_ERR, recv_sector);
            break;
        }
        uint16_t payload = len - 3;
        if (s_sector_off + payload > OTA_SECTOR_BUF) {
            ESP_LOGE(TAG, "扇区缓冲溢出 off=%u +%u", s_sector_off, payload);
            send_ack(BLE_OTA_FW_ACK, FW_IND_ERR, recv_sector);
            break;
        }
        memcpy(s_sector_buf + s_sector_off, val + 3, payload);
        s_sector_off += payload;

        if (val[2] == 0xFF) {                    /* 本扇区最后一包 */
            if (xRingbufferSend(s_rb, s_sector_buf, s_sector_off,
                                pdMS_TO_TICKS(200)) != pdTRUE) {
                /* 🔴 ringbuf 满导致丢扇区：以前静默丢弃，是 run4 假成功的帮凶 */
                ESP_LOGE(TAG, "ringbuf 满，扇区 %u 丢失（PC 端过快）", recv_sector);
                send_ack(BLE_OTA_FW_ACK, FW_IND_ERR, recv_sector);
                s_sector_off = 0;
                s_started = false;   /* 数据已断流，让 PC 端重开会话重传 */
                break;
            }
            s_sector_off = 0;
            s_cur_packet = 0;
            s_cur_sector++;
            send_ack(BLE_OTA_FW_ACK, FW_SUCCESS, recv_sector);
        } else {
            s_cur_packet++;
        }
        break;
    }

    case CHR_CUS:
        /* 调试通道：回显收到的数据（链路测试用，后续可挂日志透传） */
        ota_notify(s_hdl_cus, val, (uint8_t)(len > 200 ? 200 : len));
        ESP_LOGI(TAG, "调试通道收到 %u 字节，已回显", (unsigned)len);
        break;

    default:
        break;
    }
    return 0;
}

/* ───────── GATT 服务定义 ───────── */
static const struct ble_gatt_svc_def s_ota_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_svc.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {
                .uuid       = &s_uuid_recvfw.u,
                .access_cb  = gatt_ota_access,
                .arg        = (void *)(intptr_t)CHR_RECVFW,
                .flags      = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP
                            | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_hdl_recvfw,
            },
            {
                .uuid       = &s_uuid_cmd.u,
                .access_cb  = gatt_ota_access,
                .arg        = (void *)(intptr_t)CHR_CMD,
                .flags      = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP
                            | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_hdl_cmd,
            },
            {
                .uuid       = &s_uuid_cus.u,
                .access_cb  = gatt_ota_access,
                .arg        = (void *)(intptr_t)CHR_CUS,
                .flags      = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP
                            | BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_hdl_cus,
            },
            { 0 },
        },
    },
    { 0 },
};

const struct ble_gatt_svc_def *ble_ota_svc(void)
{
    return s_ota_svcs;
}

void ble_ota_init(void)
{
    s_rb = xRingbufferCreate(OTA_RINGBUF_SIZE, RINGBUF_TYPE_BYTEBUF);
    s_start_sem = xSemaphoreCreateBinary();
    if (s_rb == NULL || s_start_sem == NULL) {
        ESP_LOGE(TAG, "OTA ringbuf/sem 创建失败，OTA 不可用");
        return;
    }
    if (xTaskCreate(ota_task, "ota", OTA_TASK_STACK, NULL, 5, NULL) != pdPASS) {
        ESP_LOGE(TAG, "OTA 任务创建失败");
    } else {
        ESP_LOGI(TAG, "BLE OTA 就绪（服务 0x8018，factory⇄ota_0 交替升级）");
    }
}
