/**
 * @file  drv_motor.c
 * @brief 电机模块驱动
 */
#include "drv_motor.h"
#include "bsp_i2c.h"

#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "motor";

#define REG_ID        0x00
#define REG_TYPE      0x01
#define REG_STATUS    0x03
#define REG_MODE      0x10
#define REG_DUTY      0x11
#define REG_VLIMIT    0x15
#define REG_FB        0x20   /* 0x20~0x2A 共 11 字节 */
#define REG_FB_LEN    11
#define REG_FAULT     0x30
#define REG_CMD       0x68

esp_err_t motor_probe(uint8_t port, uint8_t addr7)
{
    uint8_t id = 0, type = 0;
    esp_err_t err = bsp_i2c_read_byte(port, addr7, REG_ID, &id);
    if (err != ESP_OK || id != 0x5A) {
        return ESP_ERR_NOT_FOUND;
    }
    err = bsp_i2c_read_byte(port, addr7, REG_TYPE, &type);
    if (err != ESP_OK) {
        return err;
    }
    if (type != 0x0A) {
        ESP_LOGW(TAG, "J%d 0x%02X 的 MODULE_TYPE=%02X（期望 0x0A）", port, addr7, type);
        return ESP_ERR_NOT_FOUND;
    }
    return ESP_OK;
}

esp_err_t motor_set(uint8_t port, uint8_t addr7, motor_mode_t mode, uint8_t duty_pct)
{
    if (duty_pct > 100) {
        duty_pct = 100;
    }
    /* 协议 §2.5 第 4 步：先设 DUTY，再开 MODE */
    esp_err_t err = bsp_i2c_write_byte(port, addr7, REG_DUTY, duty_pct);
    if (err != ESP_OK) {
        return err;
    }
    return bsp_i2c_write_byte(port, addr7, REG_MODE, (uint8_t)mode);
}

esp_err_t motor_stop(uint8_t port, uint8_t addr7)
{
    esp_err_t err = bsp_i2c_write_byte(port, addr7, REG_MODE, MOTOR_MODE_COAST);
    if (err != ESP_OK) {
        return err;
    }
    return bsp_i2c_write_byte(port, addr7, REG_DUTY, 0);
}

esp_err_t motor_read_feedback(uint8_t port, uint8_t addr7, motor_feedback_t *fb)
{
    if (fb == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    uint8_t b[REG_FB_LEN];
    esp_err_t err = bsp_i2c_read_reg(port, addr7, REG_FB, b, sizeof(b));
    if (err != ESP_OK) {
        fb->valid = false;
        return err;
    }
    fb->current_10ma = (int16_t)((uint16_t)b[0] | ((uint16_t)b[1] << 8));
    fb->vm_100mv     = (int16_t)((uint16_t)b[2] | ((uint16_t)b[3] << 8));
    fb->speed_rpm    = (int16_t)((uint16_t)b[4] | ((uint16_t)b[5] << 8));
    fb->enc_cnt      = (int32_t)((uint32_t)b[6] | ((uint32_t)b[7] << 8) |
                                 ((uint32_t)b[8] << 16) | ((uint32_t)b[9] << 24));
    fb->duty_act     = b[10];
    fb->valid        = true;
    return ESP_OK;
}

esp_err_t motor_read_status(uint8_t port, uint8_t addr7, uint8_t *status, uint8_t *fault)
{
    esp_err_t err = bsp_i2c_read_byte(port, addr7, REG_STATUS, status);
    if (err != ESP_OK) {
        return err;
    }
    return bsp_i2c_read_byte(port, addr7, REG_FAULT, fault);
}

esp_err_t motor_cmd(uint8_t port, uint8_t addr7, uint8_t cmd)
{
    return bsp_i2c_write_byte(port, addr7, REG_CMD, cmd);
}

esp_err_t motor_set_vlimit(uint8_t port, uint8_t addr7, uint8_t tenth_v)
{
    return bsp_i2c_write_byte(port, addr7, REG_VLIMIT, tenth_v);
}
