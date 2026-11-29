/**
 * @file  app_types.h
 * @brief 跨层公共类型
 */

#ifndef APP_TYPES_H_INCLUDED
#define APP_TYPES_H_INCLUDED

#include <stdint.h>
#include <stdbool.h>

/** 十口上可能插的模块类型（由 I²C 探测得出，不靠人工配置） */
typedef enum {
    MOD_NONE = 0,
    MOD_GRAY,      /* 0x5D  5 路灰度，幻尔兼容段 */
    MOD_MOTOR,     /* 0x60~0x69 电机 / 码盘一体板（D1 / D55） */
    MOD_CAM,       /* 0x3C  摄像头（D54） */
    MOD_UNKNOWN,
} module_type_t;

/** 单个端口的状态（port_manager 维护，其它层只读快照） */
typedef struct {
    uint8_t       port;        /* 1~10 */
    module_type_t type;
    uint8_t       i2c_addr;    /* 实际应答地址 */
    bool          online;      /* 本轮探测到 */
    uint8_t       fail_cnt;    /* 连续失败次数 */
    uint8_t       fw_ver;      /* 模块固件版本（灰度 0x26 / 电机未定义时为 0） */
    uint8_t       hw_ver;      /* 灰度 0x27 */
    uint32_t      last_seen_ms;
} port_state_t;

/** 灰度一次读回的 5 路数据 */
typedef struct {
    uint8_t  state_bits;   /* 0x05：bit0~4 = CH1~CH5，1 = 压线 */
    uint16_t analog[5];    /* 0x06 起小端，0~4095（投光值 − 本底） */
    uint16_t thresh[5];    /* 0x16 起小端，黑白中点 */
    uint8_t  frame_cnt;    /* 0x3D，判新鲜度 */
    bool     valid;
} gray_sample_t;

/** 电机/码盘模块反馈（D1 §2.4 反馈区） */
typedef struct {
    int16_t  current_10ma;  /* 0x20 */
    int16_t  vm_100mv;      /* 0x22 */
    int16_t  speed_rpm;     /* 0x24 */
    int32_t  enc_cnt;       /* 0x26 */
    uint8_t  duty_act;      /* 0x2A */
    uint8_t  status;        /* 0x03 */
    uint8_t  fault;         /* 0x30 */
    bool     valid;
} motor_feedback_t;

/** 车辆模式 */
typedef enum {
    MODE_IDLE = 0,   /* 停（语音"停"、KEY1 停止后落在这里） */
    MODE_LINE,       /* 巡线（本地闭环） */
    MODE_REMOTE,     /* 遥控（BLE 直控） */
    MODE_MANUAL,     /* 手动短动作：后退/原地转，到时自动回 IDLE（见 MANUAL_ACTION_MS） */
    MODE_CALIB,      /* 灰度标定引导 */
    MODE_FAULT,      /* 故障 / 急停锁存 */
    MODE_MAX,        /* ★ 哨兵：非法值上界，模式校验一律对比它，不要对比 MODE_FAULT */
} car_mode_t;

#endif /* APP_TYPES_H_INCLUDED */
