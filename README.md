# 主机固件 v0.20.0（D56 新板，2026-11-17 网表）

寻迹小车主机固件。ESP-IDF 6.0 / PlatformIO espressif32 7.0.1，代码按「板级 BSP → 驱动 → 业务」三层拆开。

> **引脚数字只写在 `main/board_pins.h` 一处**，任何 `.c` 里都不许出现裸 GPIO 号。
> 硬件对应关系以 `03_硬件设计/D56_更改清单_v5.0_删U2版_2026-11-15.md` §十二 11-17 终局审核为准。

## 本版要点（相对 proj12/v0.16.0，D56 实物板适配）

1. `board_pins.h` 按 11-17 网表 45 GPIO 新表重写：SIG3~6 顺移（5/6/7/13）、BADC→4、CDET→8、KEY2→46、AMPEN→45、删 5VEN/CHG_STAT、新增 IXRST=3
2. 新增 LCS(GPIO33) 片选：BB 路径逐命令包 CS（连续事务整体包裹），硬件 SPI 走 `spics_io_num`
3. RST(GPIO44) 屏+触摸共用真硬件复位：GT911 T5 时序（INT 低 55ms）完整执行——旧板 AFE 起不来的根因已由硬件消除
4. TINT(GPIO21) 进 MCU（运行期保持 25ms 轮询，中断模式留待实测后开启）
5. MCLK(GPIO43) 外部主时钟：I²S 输出 256×Fs=4.096MHz，ES8311 REG01 bit7=0，官方标准路径
6. 充电判定改 CDET(GPIO8 数字读)+BADC(GPIO4 电压趋势)；5V 轨常开（U10 EN=R19→BAT_P），`bsp_power_5v_enable()` 保留为空操作
7. log 走 USB CDC（GPIO43/44 已占 MCLK/RST，UART0 不复存在）

## 编译

```
# 本机唯一可用环境（勿再下载）：core_dir=D:\tools\.platformio
# 中文路径编不了 → 同步到 D:/_hzb_build/proj13 再编（后台 pio 会假 exit，必须前台跑）
pio run
```

烧录固定参数（`tools/` 下脚本）：`-b 115200 --before usb-reset --after no-reset -fm dio -ff 80m -fs keep`
产物校验：`LC_ALL=C grep -aqF "<特征串>" firmware.bin`（本机无 strings，管道 grep 会假阴性）。

## 目录

| 文件 | 职责 |
|---|---|
| `board_pins.h/.c` | **引脚单一真源**（45 GPIO + 十口 → mux/通道） |
| `app_config.h` | 周期、阈值、PID 参数、I²C 速率（**唯一参数文件**） |
| `app_cmd.c` | **命令总线**：语音/BLE/按键统一入口 + 优先级仲裁 + 急停锁存 |
| `voice.c` / `voice_kws.c` / `kws_dsp.c` | 语音引擎抽象 / 板上自研 KWS（MFCC+DTW）/ 特征前端 |
| `bsp_audio.c/.h` | **音频通路**：I²S 全双工（含 MCLK 输出）+ ES8311 + 提示音 + 麦克风 |
| `es8311_reg.h` | ES8311 寄存器地址与 16k 时钟系数（移植自官方 esp_codec_dev） |
| `bsp_power.c` | PWR_HOLD 锁电、CDET+BADC 充电判定、低电关机、软关机兜底 |
| `bsp_i2c.c` | 主 I²C + 双 TCA9548A（0x70/0x71）通道选择、总线恢复 |
| `bsp_io.c` | 三按键、WS2812B（RMT）、舵机、背光、功放使能（GPIO45 strap 禁高） |
| `port_manager.c` | 十口枚举 / 热插拔 / 角色分配 |
| `drv_gray.c` / `drv_motor.c` / `drv_cam.c` | 灰度 0x5D / 电机码盘 0x60 / 摄像头 0x3C |
| `line_follow.c` | 5 路加权偏差 + PID + 差速（纯计算） |
| `drv_touch.c/.h` + `ui_gt911_cfg.c` | GT911 驱动：T5 复位序列 + 41B 读法定式 + 0x814E 清状态 |
| `ui.c` / `ui_font*.c` | ST7789 厂家 RGB666 18 条 init + BB/SPI 双通道 + 中文字库 |
| `proto.c` | 0xAA55 帧 + `CX:`/Lua API + `VOICE`/`ESTOP` 扩展 |
| `ble_link.c` | 客户 GATT（MTU 512）+ `ble_ota.c` 固件升级 |

## 首件上电验证顺序（对照 v5.0 §12）

1. USB 插入 → 串口横幅 `honzobot-s3 v0.20.0`（USB CDC）
2. `@@TP 硬件复位完成（RST=44 INT=21）` → 产品 ID `911` → 配置下发复验通过 → 触摸点屏出坐标
3. 屏：厂家 18 条 → 黑屏过渡 → UI 首屏（若黑：先查背光，再 `LCD SWEEP`）
4. `@@PWR` 电池电压与 CDET 状态；长按电源键 2s 关机 / 拔电重开
5. 语音页喊「前进/停」看 KWS 门限与绿条；`VSTAT` 查识别统计
