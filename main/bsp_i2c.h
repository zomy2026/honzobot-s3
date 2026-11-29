/**
 * @file  bsp_i2c.h
 * @brief 主 I²C 总线 + 双 TCA9548A 通道管理（所有模块访问的唯一入口）
 *
 * 为什么必须走这一层：
 *   十口共用 SCL/SDA 主干，只有被选中的那一路通道才与主干连通。
 *   任何模块访问前都要先 bsp_i2c_select_port()，否则读到的是上一口 / 没人应答。
 */

#ifndef BSP_I2C_H_INCLUDED
#define BSP_I2C_H_INCLUDED

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

esp_err_t bsp_i2c_init(void);

/** 选中某口（1~10）。内部会先关掉另一片 mux，避免同地址设备同时上线 */
esp_err_t bsp_i2c_select_port(uint8_t port);

/** 全部通道断开（扫描前/异常后） */
esp_err_t bsp_i2c_mux_all_off(void);

/** 端口是否已选中（调试用） */
bool bsp_i2c_current_port(uint8_t *port_out);

/** 该口上是否有设备应答 */
bool bsp_i2c_probe(uint8_t port, uint8_t addr7);

/** 寄存器读写（先写寄存器指针，再读；标准复合事务） */
esp_err_t bsp_i2c_read_reg(uint8_t port, uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len);
esp_err_t bsp_i2c_write_reg(uint8_t port, uint8_t addr7, uint8_t reg, const uint8_t *buf, uint16_t len);
esp_err_t bsp_i2c_write_byte(uint8_t port, uint8_t addr7, uint8_t reg, uint8_t val);
esp_err_t bsp_i2c_read_byte(uint8_t port, uint8_t addr7, uint8_t reg, uint8_t *val);

/** 总线卡死恢复：9 个 SCL 脉冲 + 重新选通道（D54 §11） */
esp_err_t bsp_i2c_recover(uint8_t port);

/* ───────── 主总线直连设备（不经 TCA9548A） ─────────
 * 板材固定器件（ES8311 0x18、GT911 0x14）直接挂在主总线 SCL/SDA 上，
 * 不在任何一路 mux 通道后面，所以不能用带 port 参数的接口 ——
 * 那些接口会先把 mux 切走，语义上也不对。
 *
 * ★ 前提：该地址不得与十口模块地址冲突。地址冲突分析见
 *   04_项目文档/设计文档/主机/主机_原理图功能对应表_v1.0 第六节。
 * ★ 并发：本接口不加 mux 锁（主总线上只有板上固定器件），
 *   但同一设备请固定由一个任务访问，避免事务交错。
 */
esp_err_t bsp_i2c_main_write_byte(uint8_t addr7, uint8_t reg, uint8_t val);
esp_err_t bsp_i2c_main_read_byte(uint8_t addr7, uint8_t reg, uint8_t *val);
bool      bsp_i2c_main_probe(uint8_t addr7);

/** 主总线 i2c_master 句柄（官方 esp_codec_dev 组件接管 ES8311 时要挂到这条总线上） */
void *bsp_i2c_main_bus_handle(void);

/* 16 位寄存器地址（GT911：0x8140 产品ID / 0x814E 状态 / 0x8150 坐标） */
esp_err_t bsp_i2c_main_read16(uint8_t addr7, uint16_t reg, uint8_t *buf, size_t len);
esp_err_t bsp_i2c_main_write16(uint8_t addr7, uint16_t reg,
                               const uint8_t *buf, size_t len);
/* 长块写（GT911 配置表 186 字节） */
esp_err_t bsp_i2c_main_write16_long(uint8_t addr7, uint16_t reg,
                                    const uint8_t *buf, size_t len);

/** 加锁：多任务（巡线 100Hz / 端口扫描 / UI / BLE）共用一条总线 */
void bsp_i2c_lock(void);
void bsp_i2c_unlock(void);

#endif /* BSP_I2C_H_INCLUDED */
