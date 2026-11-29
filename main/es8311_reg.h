/**
 * @file  es8311_reg.h
 * @brief ES8311 音频编解码器寄存器地址与时钟系数结构
 *
 * @details 寄存器地址、时钟系数表结构、DAC 音量范围**全部取自 Espressif 官方
 *          esp_codec_dev 组件的 es8311 驱动**（device/es8311/es8311.c 与
 *          es8311_reg.h，Apache-2.0），不是凭记忆写的。
 *
 *          为什么要移植而不直接依赖该组件：
 *            ① 本工程的 BSP 层规范要求"每个外设一个 bsp_xxx.c"，不让第三方
 *               组件直接散落在业务代码里；
 *            ② 我们只需要 16kHz 单声道这一种配置，官方组件 700+ 行里有大半
 *               是等时播放、成对设备、LINE 模式等用不到的分支；
 *            ③ 移植后寄存器写入顺序、系数取值与官方逐位一致，可逐条对照核验。
 *
 * @warning ★ 本板 U12.2（MCLK）**悬空**（网表网络名 NCMCL，b44 核实），
 *          因此必须走「从 BCLK 派生内部主时钟」模式：
 *              REG 0x01 bit7 (MCLK_SEL) = 1  → 内部 MCLK 取 BCLK
 *          这是本板音频能不能出声的**唯一开关**。若误写 0，现象是
 *          「I²C 全部读写正常、I²S 有波形、但完全没声音、且不报任何错」。
 *
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#ifndef ES8311_REG_H_INCLUDED
#define ES8311_REG_H_INCLUDED

#include <stdint.h>

/* ───────── 寄存器地址（与官方 es8311_reg.h 逐条一致） ───────── */

#define ES8311_RESET_REG00        0x00   /* 复位 / 芯片状态机 / 主从模式 */
#define ES8311_CLK_MANAGER_REG01  0x01   /* 内部 MCLK 来源选择、时钟使能 */
#define ES8311_CLK_MANAGER_REG02  0x02   /* 时钟预分频 / 预倍频 */
#define ES8311_CLK_MANAGER_REG03  0x03   /* ADC fs_mode 与 OSR */
#define ES8311_CLK_MANAGER_REG04  0x04   /* DAC OSR */
#define ES8311_CLK_MANAGER_REG05  0x05   /* ADC / DAC 分频 */
#define ES8311_CLK_MANAGER_REG06  0x06   /* BCLK 反相与分频 */
#define ES8311_CLK_MANAGER_REG07  0x07   /* LRCK 分频高字节 */
#define ES8311_CLK_MANAGER_REG08  0x08   /* LRCK 分频低字节 */

#define ES8311_SDPIN_REG09        0x09   /* DAC 串行数据口（I²S 接收） */
#define ES8311_SDPOUT_REG0A       0x0A   /* ADC 串行数据口（I²S 发送） */

#define ES8311_SYSTEM_REG0B       0x0B
#define ES8311_SYSTEM_REG0C       0x0C
#define ES8311_SYSTEM_REG0D       0x0D   /* 上下电时序 */
#define ES8311_SYSTEM_REG0E       0x0E   /* 模拟电路上电 */
#define ES8311_SYSTEM_REG0F       0x0F
#define ES8311_SYSTEM_REG10       0x10
#define ES8311_SYSTEM_REG11       0x11
#define ES8311_SYSTEM_REG12       0x12   /* DAC 使能 */
#define ES8311_SYSTEM_REG13       0x13
#define ES8311_SYSTEM_REG14       0x14   /* DMIC 选择 / 模拟 PGA */

#define ES8311_ADC_REG15          0x15   /* ADC 爬升速率 */
#define ES8311_ADC_REG16          0x16   /* MIC 增益（0~8 档，每档 6dB） */
#define ES8311_ADC_REG17          0x17   /* ADC 音量 */
#define ES8311_ADC_REG18          0x18
#define ES8311_ADC_REG19          0x19
#define ES8311_ADC_REG1A          0x1A
#define ES8311_ADC_REG1B          0x1B
#define ES8311_ADC_REG1C          0x1C

#define ES8311_DAC_REG31          0x31   /* DAC 静音 */
#define ES8311_DAC_REG32          0x32   /* DAC 音量：0x00=-95.5dB, 0xFF=+32dB, 0.5dB/step */
#define ES8311_DAC_REG33          0x33
#define ES8311_DAC_REG34          0x34
#define ES8311_DAC_REG35          0x35
#define ES8311_DAC_REG37          0x37   /* DAC 爬升速率 */

#define ES8311_GPIO_REG44         0x44   /* 内部参考通路 / I²C 抗噪 */
#define ES8311_GP_REG45           0x45

#define ES8311_CHIP_ID1           0xFD
#define ES8311_CHIP_ID2           0xFE
#define ES8311_VERSION            0xFF

/* ───────── 位定义 ───────── */

/** REG00：bit7=CSM_ON 状态机, bit6=MSC 主从(1=主), bit4:0=各级复位 */
#define ES8311_REG00_CSM_ON       0x80
#define ES8311_REG00_MASTER       0x40
#define ES8311_REG00_RESET_ALL    0x1F

/** REG01：bit7=MCLK_SEL(1=取 BCLK), bit6=MCLK_INV, bit5=MCLK_ON,
 *          bit4=BCLK_ON, bit3=CLKADC_ON, bit2=CLKDAC_ON,
 *          bit1=ANACLKADC_ON, bit0=ANACLKDAC_ON */
#define ES8311_REG01_MCLK_SEL_BCLK 0x80
#define ES8311_REG01_MCLK_INV      0x40
#define ES8311_REG01_BASE          0x3F   /* 官方起始值：两路模拟时钟 + 数字时钟常开 */

/** REG02：bit7:5=DIV_PRE(值-1), bit4:3=MULT_PRE 编码(0=1,1=2,2=4,3=8) */
#define ES8311_REG02_MULT_SHIFT    3
#define ES8311_REG02_MULT_MASK     0x18

/** REG09/REG0A：bit4:2=字长(0=24b,1=20b,2=18b,3=16b,4=32b), bit1:0=格式(0=I2S) */
#define ES8311_SDP_WL_SHIFT        2
#define ES8311_SDP_WL_16           0x0C
#define ES8311_SDP_WL_32           0x10
#define ES8311_SDP_FMT_I2S         0x00

/** REG0D：官方要求先读，若不是 0xFA 则写 0xFA（内部参考上电） */
#define ES8311_REG0D_POWER_UP      0xFA

/* ───────── 时钟系数（官方 coeff_div[] 结构） ─────────
 * 字段顺序与官方 es8311.c 的 struct _coeff_div 完全一致：
 *   mclk, rate, pre_div, mult, adc_div, dac_div, fs_mode, lrck_h, lrck_l,
 *   bclk_div, adc_osr, dac_osr
 */
typedef struct {
    uint32_t mclk;      /* 内部 MCLK 目标频率（Hz） */
    uint32_t rate;      /* 采样率（Hz） */
    uint8_t  pre_div;   /* 预分频，写寄存器时值减 1 */
    uint8_t  mult;      /* 预倍频（1/2/4/8） */
    uint8_t  adc_div;
    uint8_t  dac_div;
    uint8_t  fs_mode;
    uint8_t  lrck_h;
    uint8_t  lrck_l;
    uint8_t  bclk_div;
    uint8_t  adc_osr;
    uint8_t  dac_osr;
} es8311_coeff_t;

/* ───────── REG06 BCLK 分频编码 ─────────
 * 官方实现：bclk_div < 19 时写 (bclk_div - 1)，≥19 时直接写原值。
 * 这是芯片寄存器编码规则，写死在表里容易看错，单独给个常量。 */
#define ES8311_BCLK_DIV_DIRECT_MIN  19

/* ───────── DAC 音量换算（官方 vol_range：0x00=-95.5dB, 0xFF=+32dB） ───────── */
#define ES8311_DAC_VOL_REG_MIN     0x00
#define ES8311_DAC_VOL_REG_MAX     0xFF
#define ES8311_DAC_VOL_DB_MIN      (-95.5f)
#define ES8311_DAC_VOL_DB_MAX      32.0f
#define ES8311_DAC_VOL_DB_0REG     0xBF   /* 0dB 对应寄存器值（官方换算结果） */

/* ───────── MIC 增益档位（写 REG16） ───────── */
typedef enum {
    ES8311_MIC_GAIN_0DB = 0,
    ES8311_MIC_GAIN_6DB,
    ES8311_MIC_GAIN_12DB,
    ES8311_MIC_GAIN_18DB,
    ES8311_MIC_GAIN_24DB,
    ES8311_MIC_GAIN_30DB,
    ES8311_MIC_GAIN_36DB,
    ES8311_MIC_GAIN_42DB,
    ES8311_MIC_GAIN_MAX
} es8311_mic_gain_t;

#endif /* ES8311_REG_H_INCLUDED */
