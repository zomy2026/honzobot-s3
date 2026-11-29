/**
 * @file  drv_cam.c
 * @brief 摄像头模块驱动（0x3C）
 */
#include "drv_cam.h"
#include "app_config.h"
#include "bsp_i2c.h"
#include "board_pins.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "cam";

#define REG_CHIP_ID   0x00
#define REG_PROTO_VER 0x03
#define REG_STATUS    0x04
#define REG_ERROR     0x05
#define REG_FRAME_LEN 0x06
#define REG_RES       0x08
#define REG_QUALITY   0x09
#define REG_CMD       0x0A
#define REG_LED       0x0B
#define REG_RD_PTR    0x10
#define REG_DATA      0x20

esp_err_t cam_probe(uint8_t port)
{
    /* 先探地址：空口只花一次地址探测，不发 3 字节读事务（同 gray_probe） */
    if (!bsp_i2c_probe(port, I2C_ADDR_CAM)) {
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t id[3] = {0};
    esp_err_t err = bsp_i2c_read_reg(port, I2C_ADDR_CAM, REG_CHIP_ID, id, 3);
    if (err != ESP_OK) {
        return err;
    }
    if (id[0] != 'C' || id[1] != 'A' || id[2] != 'M') {
        return ESP_ERR_NOT_FOUND;
    }
    uint8_t ver = 0;
    if (bsp_i2c_read_byte(port, I2C_ADDR_CAM, REG_PROTO_VER, &ver) == ESP_OK) {
        if (ver != 0x10) {
            ESP_LOGW(TAG, "J%d 摄像头协议版本 %02X（固件按 v1.0 写）", port, ver);
        }
    }
    return ESP_OK;
}

esp_err_t cam_config(uint8_t port, cam_res_t res, cam_quality_t quality)
{
    esp_err_t err = bsp_i2c_write_byte(port, I2C_ADDR_CAM, REG_RES, (uint8_t)res);
    if (err != ESP_OK) {
        return err;
    }
    return bsp_i2c_write_byte(port, I2C_ADDR_CAM, REG_QUALITY, (uint8_t)quality);
}

esp_err_t cam_release(uint8_t port)
{
    return bsp_i2c_write_byte(port, I2C_ADDR_CAM, REG_CMD, 2);
}

esp_err_t cam_capture(uint8_t port, uint8_t *buf, size_t cap, size_t *out_len, uint32_t timeout_ms)
{
    if (buf == NULL || out_len == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    *out_len = 0;

    /* ④ 拍照 */
    esp_err_t err = bsp_i2c_write_byte(port, I2C_ADDR_CAM, REG_CMD, 1);
    if (err != ESP_OK) {
        return err;
    }

    /* ⑤ 轮询 STATUS = 2（帧就绪）/ 3（错误），2000ms 上限（D54 §6.2） */
    TickType_t t0 = xTaskGetTickCount();
    uint8_t st = 0;
    while ((xTaskGetTickCount() - t0) < pdMS_TO_TICKS(CAM_STATUS_POLL_MS)) {
        if (bsp_i2c_read_byte(port, I2C_ADDR_CAM, REG_STATUS, &st) == ESP_OK) {
            if (st == CAM_STATUS_READY) {
                break;
            }
            if (st == 3) {
                uint8_t e = 0;
                bsp_i2c_read_byte(port, I2C_ADDR_CAM, REG_ERROR, &e);
                ESP_LOGE(TAG, "J%d 拍照失败，错误码 0x%02X", port, e);
                bsp_i2c_write_byte(port, I2C_ADDR_CAM, REG_CMD, 3);  /* RESET */
                return ESP_FAIL;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    if (st != 2) {
        ESP_LOGE(TAG, "J%d 等帧超时", port);
        bsp_i2c_write_byte(port, I2C_ADDR_CAM, REG_CMD, 3);
        return ESP_ERR_TIMEOUT;
    }

    /* ⑥ 帧长（大端） */
    uint8_t lb[2] = {0};
    err = bsp_i2c_read_reg(port, I2C_ADDR_CAM, REG_FRAME_LEN, lb, 2);
    if (err != ESP_OK) {
        return err;
    }
    size_t frame_len = ((size_t)lb[0] << 8) | lb[1];
    if (frame_len == 0 || frame_len > cap) {
        ESP_LOGE(TAG, "J%d 帧长 %u 超出缓冲 %u", port, (unsigned)frame_len, (unsigned)cap);
        cam_release(port);
        return ESP_ERR_INVALID_SIZE;
    }

    /* ⑦ 读指针归零（4 字节大端） */
    uint8_t ptr[4] = {0, 0, 0, 0};
    err = bsp_i2c_write_reg(port, I2C_ADDR_CAM, REG_RD_PTR, ptr, 4);
    if (err != ESP_OK) {
        return err;
    }

    /* ⑧ 分片搬数据，每片 64B */
    size_t got = 0;
    TickType_t t_start = xTaskGetTickCount();
    while (got < frame_len) {
        size_t n = frame_len - got;
        if (n > 64) {
            n = 64;
        }
        err = bsp_i2c_read_reg(port, I2C_ADDR_CAM, REG_DATA, buf + got, (uint16_t)n);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "J%d 取数失败 @%u", port, (unsigned)got);
            cam_release(port);
            return err;
        }
        got += n;
        if ((xTaskGetTickCount() - t_start) > pdMS_TO_TICKS(CAM_FRAME_TIMEOUT_MS)) {
            ESP_LOGE(TAG, "J%d 整帧搬运超时", port);
            cam_release(port);
            return ESP_ERR_TIMEOUT;
        }
    }

    /* ⑨ 校验 JPEG 结束标记 */
    if (frame_len >= 2 && !(buf[frame_len - 2] == 0xFF && buf[frame_len - 1] == 0xD9)) {
        ESP_LOGW(TAG, "J%d JPEG 尾标记缺失（可能仍可用，先照常返回）", port);
    }

    /* ⑩ 释放 */
    cam_release(port);
    *out_len = frame_len;
    (void)timeout_ms;
    return ESP_OK;
}
