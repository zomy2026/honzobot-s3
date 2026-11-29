/**
 * @file  drv_gray.c
 * @brief 灰度传感器驱动（只依赖 bsp_i2c，不碰 GPIO）
 */
#include "drv_gray.h"
#include "bsp_i2c.h"
#include "board_pins.h"

#include "esp_log.h"
#include <string.h>

static const char *TAG = "gray";

#define REG_ID        0x00
#define REG_FW        0x26
#define REG_HW        0x27
#define REG_BLOCK     0x05   /* 0x05~0x25 共 33 字节：state + analog[8] + thresh[8] */
#define REG_BLOCK_LEN 33
#define REG_FRAME_CNT 0x3D
#define REG_CAL_CMD   0x68
#define REG_CAL_STATE 0x77
#define REG_CAL_RESULT 0x79
#define REG_LIGHT     0x3C

/* ── 33 字节块的内部布局（协议 §2，全部小端）──
 *   [0]      state（bit0~4 = CH1~CH5）
 *   [1..16]  analog[8]，每路 2 字节；本机型只接 5 路，后 3 路忽略
 *   [17..32] threshold[8]，同布局
 * ★ 偏移必须由这两个宏推导：模拟量区始终占满 8 路（16 字节），
 *   所以阈值区从 1+16=17 开始，与实际接几路无关。 */
#define BLK_OFS_STATE     0
#define BLK_OFS_ANALOG    1
#define BLK_BYTES_PER_CH  2
#define BLK_CH_SLOTS      8                              /* 协议固定 8 路槽位 */
#define BLK_OFS_THRESH    (BLK_OFS_ANALOG + BLK_CH_SLOTS * BLK_BYTES_PER_CH)

/** WHO_AM_I 固定值（幻尔兼容段，协议 §2 REG 0x00） */
#define GRAY_ID_VALUE     0x5A

esp_err_t gray_probe(uint8_t port, uint8_t *fw_ver, uint8_t *hw_ver)
{
    /* ★ 先探地址再读寄存器（2026-11-11 上板实测）：
     *   空口直接发读事务会走完整 START/地址/数据/STOP 并带回 NACK 错误，
     *   十口轮询时每秒几十次。地址探测只发一个字节且走 probe 接口，
     *   空口代价最低，也不会产生错误日志。 */
    if (!bsp_i2c_probe(port, I2C_ADDR_GRAY)) {
        return ESP_ERR_NOT_FOUND;
    }

    uint8_t id = 0;
    esp_err_t err = bsp_i2c_read_byte(port, I2C_ADDR_GRAY, REG_ID, &id);
    if (err != ESP_OK) {
        return err;
    }
    if (id != GRAY_ID_VALUE) {
        return ESP_ERR_NOT_FOUND;
    }
    if (fw_ver) {
        uint8_t v = 0;
        if (bsp_i2c_read_byte(port, I2C_ADDR_GRAY, REG_FW, &v) == ESP_OK) {
            *fw_ver = v;
        }
    }
    if (hw_ver) {
        uint8_t v = 0;
        if (bsp_i2c_read_byte(port, I2C_ADDR_GRAY, REG_HW, &v) == ESP_OK) {
            *hw_ver = v;
        }
    }
    return ESP_OK;
}

esp_err_t gray_read(uint8_t port, gray_sample_t *out)
{
    if (out == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    memset(out, 0, sizeof(*out));

    uint8_t buf[REG_BLOCK_LEN];
    esp_err_t err = bsp_i2c_read_reg(port, I2C_ADDR_GRAY, REG_BLOCK, buf, sizeof(buf));
    if (err != ESP_OK) {
        return err;
    }

    out->state_bits = buf[BLK_OFS_STATE];
    /* 幻尔段小端：analog 从 buf[1] 起，每路 2 字节；threshold 从 buf[17] 起 */
    for (int i = 0; i < GRAY_CH_COUNT; i++) {
        const int k = BLK_OFS_ANALOG + i * BLK_BYTES_PER_CH;
        out->analog[i] = (uint16_t)buf[k] | ((uint16_t)buf[k + 1] << 8);
    }
    for (int i = 0; i < GRAY_CH_COUNT; i++) {
        const int k = BLK_OFS_THRESH + i * BLK_BYTES_PER_CH;
        out->thresh[i] = (uint16_t)buf[k] | ((uint16_t)buf[k + 1] << 8);
    }

    uint8_t fc = 0;
    if (bsp_i2c_read_byte(port, I2C_ADDR_GRAY, REG_FRAME_CNT, &fc) == ESP_OK) {
        out->frame_cnt = fc;
    }
    out->valid = true;
    return ESP_OK;
}

static esp_err_t cal_cmd(uint8_t port, uint8_t cmd)
{
    return bsp_i2c_write_byte(port, I2C_ADDR_GRAY, REG_CAL_CMD, cmd);
}

esp_err_t gray_cal_begin(uint8_t port)
{
    ESP_LOGI(TAG, "J%d 启动标定（第一步：学线）", port);
    return cal_cmd(port, 0x01);
}

esp_err_t gray_cal_step(uint8_t port)
{
    return cal_cmd(port, 0x02);
}

esp_err_t gray_cal_reset(uint8_t port)
{
    return cal_cmd(port, 0x03);
}

esp_err_t gray_cal_status(uint8_t port, uint8_t *state, uint8_t *result)
{
    esp_err_t err = bsp_i2c_read_byte(port, I2C_ADDR_GRAY, REG_CAL_STATE, state);
    if (err != ESP_OK) {
        return err;
    }
    return bsp_i2c_read_byte(port, I2C_ADDR_GRAY, REG_CAL_RESULT, result);
}

esp_err_t gray_set_light_mode(uint8_t port, uint8_t mode)
{
    if (mode > 4) {
        return ESP_ERR_INVALID_ARG;
    }
    return bsp_i2c_write_byte(port, I2C_ADDR_GRAY, REG_LIGHT, mode);
}
