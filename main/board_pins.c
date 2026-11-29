/**
 * @file  board_pins.c
 * @brief 十口映射表（与 D50 一一对应，改板只改这里）
 */
#include "board_pins.h"

/* J1~J6 走 U4(0x70) CH0~CH5；J7~J10 走 U16(0x71) CH0~CH3（D50） */
const board_port_map_t g_board_ports[PORT_COUNT] = {
    { .port = 1,  .sig_gpio = PIN_SIG_1,  .mux_addr = MUX_U4_ADDR,  .mux_ch = 0 },
    { .port = 2,  .sig_gpio = PIN_SIG_2,  .mux_addr = MUX_U4_ADDR,  .mux_ch = 1 },
    { .port = 3,  .sig_gpio = PIN_SIG_3,  .mux_addr = MUX_U4_ADDR,  .mux_ch = 2 },
    { .port = 4,  .sig_gpio = PIN_SIG_4,  .mux_addr = MUX_U4_ADDR,  .mux_ch = 3 },
    { .port = 5,  .sig_gpio = PIN_SIG_5,  .mux_addr = MUX_U4_ADDR,  .mux_ch = 4 },
    { .port = 6,  .sig_gpio = PIN_SIG_6,  .mux_addr = MUX_U4_ADDR,  .mux_ch = 5 },
    { .port = 7,  .sig_gpio = PIN_SIG_7,  .mux_addr = MUX_U16_ADDR, .mux_ch = 0 },
    { .port = 8,  .sig_gpio = PIN_SIG_8,  .mux_addr = MUX_U16_ADDR, .mux_ch = 1 },
    { .port = 9,  .sig_gpio = PIN_SIG_9,  .mux_addr = MUX_U16_ADDR, .mux_ch = 2 },
    { .port = 10, .sig_gpio = PIN_SIG_10, .mux_addr = MUX_U16_ADDR, .mux_ch = 3 },
};
