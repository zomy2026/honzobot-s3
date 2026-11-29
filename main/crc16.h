/**
 * @file  crc16.h
 * @brief CRC16-CCITT（poly 0x1021, init 0xFFFF），协议帧与程序完整性校验共用
 *        标准校验值：对 "123456789" 计算结果为 0x29B1（CRC-16/CCITT-FALSE）
 */

#ifndef CRC16_H_INCLUDED
#define CRC16_H_INCLUDED

#include <stddef.h>
#include <stdint.h>

uint16_t crc16_ccitt(const uint8_t *data, size_t len);

#endif /* CRC16_H_INCLUDED */
