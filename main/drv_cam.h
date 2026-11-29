/**
 * @file  drv_cam.h
 * @brief 摄像头模块驱动（I²C 0x3C，D54_摄像头模块I2C接口规范 v1.0）
 *
 * 模块内部 OV2640 + 桥接 MCU，主机只做三件事：设参数 → 拍照 → 搬 JPEG。
 * 典型 QVGA 一帧 12~18KB，400kHz 下 0.35s 搬完（D54 §8）。
 */

#ifndef DRV_CAM_H_INCLUDED
#define DRV_CAM_H_INCLUDED

#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

typedef enum {
    CAM_RES_QVGA = 0,   /* 320×240 */
    CAM_RES_VGA  = 1,   /* 640×480 */
} cam_res_t;

typedef enum {
    CAM_Q_HIGH = 0,
    CAM_Q_MID  = 1,
    CAM_Q_LOW  = 2,
} cam_quality_t;

/** 读 CHIP_ID = "CAM" + PROTO_VER */
esp_err_t cam_probe(uint8_t port);

/** 设分辨率 / 质量（掉电保存，通常只设一次） */
esp_err_t cam_config(uint8_t port, cam_res_t res, cam_quality_t quality);

/** 拍照 + 搬一帧到 buf。out_len 返回实际字节数。buf 建议 ≥32KB（VGA 最大 45KB） */
esp_err_t cam_capture(uint8_t port, uint8_t *buf, size_t cap, size_t *out_len, uint32_t timeout_ms);

/** 释放模块缓冲（拍照失败后也要调） */
esp_err_t cam_release(uint8_t port);

#endif /* DRV_CAM_H_INCLUDED */
