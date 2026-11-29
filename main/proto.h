/**
 * @file  proto.h
 * @brief 应用层协议：0xAA55 帧 + 客户文本协议（CX:/endLua）+ 命令执行
 *
 * 依据 客户端软件_主板_通讯协议说明书_v0.1 §2/§3：
 *   ★ 同一条流上用首字节分流：'C' → 客户文本协议；0xAA → 我方二进制帧
 *   ★ 帧格式：AA 55 | LEN(2 LE) | SEQ | TYPE | PAYLOAD | CRC16(2 LE)
 *     LEN = TYPE + PAYLOAD 的长度；CRC16-CCITT(poly 0x1021, init 0xFFFF) 覆盖 LEN..PAYLOAD
 *   ★ 单包 ≤500B（客户 BLE 规定），BLE MTU 调 512
 */

#ifndef PROTO_H_INCLUDED
#define PROTO_H_INCLUDED

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "app_types.h"
#include "esp_err.h"

/* 帧类型（协议 §3.2） */
#define FRAME_PROG_BEGIN  0x20
#define FRAME_PROG_DATA   0x21
#define FRAME_PROG_END    0x22
#define FRAME_PROG_COMMIT 0x23
#define FRAME_OTA_DATA    0x01
#define FRAME_OTA_BEGIN   0x02
#define FRAME_OTA_END     0x03
#define FRAME_LOG         0x10
#define FRAME_CMD         0x11
#define FRAME_SENSOR      0x12
#define FRAME_ACK         0xF0
#define FRAME_NACK        0xF1

/* CMD 子命令 */
#define CMD_RESET         0x01
#define CMD_ENTER_BOOT    0x02
#define CMD_READ_VERSION  0x03
#define CMD_GET_SENSOR    0x04
#define CMD_RESCAN_PORT   0x05
#define CMD_SET_MODE      0x06
#define CMD_CAL_BEGIN     0x07
#define CMD_CAL_STEP      0x08

typedef void (*proto_tx_fn)(const uint8_t *data, size_t len);

/* 协议层不直接依赖业务层：由 main.c 填这些钩子 */
typedef struct {
    void (*set_mode)(uint8_t mode);
    void (*rescan)(void);
    void (*cal_begin)(void);
    void (*cal_step)(void);
    void (*reset)(void);
    void (*addr_code)(void);          /* 补发 SIG 地址编码（D48） */
    void (*boot_port)(uint8_t port);  /* 请求某口模块进烧录态（SIG 低 350ms） */
    void (*key_inject)(uint8_t id, uint8_t ev);  /* ★ v0.3.2 调试：注入按键事件（id 0~2，ev=KEY_EVT_*） */
    int  (*get_sensor)(char *out, size_t n);
    car_mode_t (*get_mode)(void);
    float (*get_error)(void);
} proto_app_hooks_t;

void proto_set_hooks(const proto_app_hooks_t *hooks);

esp_err_t proto_init(proto_tx_fn tx);

/** 收到任意字节流就喂进来（BLE / CDC 共用），内部自动分流 */
void proto_feed(const uint8_t *data, size_t len);

/** 发一帧（TYPE + PAYLOAD），内部算 CRC16 并分片回调 tx */
esp_err_t proto_send(uint8_t type, const void *payload, uint16_t len);

/** 主动上报传感器（0x12），由控制任务周期调用 */
void proto_report_sensors(void);

/** 文本命令执行（客户 Lua API 同名原语也走这里），resp 返回可读结果 */
esp_err_t proto_exec_text(const char *line, char *resp, size_t resp_len);

/** 日志帧 */
void proto_log(const char *fmt, ...);

uint16_t proto_crc16(const uint8_t *data, size_t len);

#endif /* PROTO_H_INCLUDED */
