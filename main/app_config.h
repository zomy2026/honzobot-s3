/**
 * @file  app_config.h
 * @brief 全局参数（改行为改这里，不散落在 .c 里）
 */

/* ── 版本 ── */
#ifndef APP_CONFIG_H_INCLUDED
#define APP_CONFIG_H_INCLUDED

#define FW_NAME              "honzobot-s3"
#ifdef OTA_BRIDGE_SLIM
/* OTA 桥接瘦版：横幅带 -bridge 后缀，启动日志一眼分清跑的是 ota_0 桥还是 factory 完整版 */
#define FW_VERSION           "0.3.49"  /* v0.3.49：一键试听——语音测试页触摸下半部(y268~298)点一下，后台任务依次播11词(约20s)验证噪音，异步不阻塞UI；播报中按钮显示"播放中"防连点。语音测试页终于触摸可用(原试听藏三层菜单、只能物理K2长按进音频检测页，春哥全程触摸当然点不到) || v0.3.48：语音播报噪音根治——真凶是 gen_voice_clips.py 采样格式常量写错(0x10=8bit)，SAPI 全程输出8bit，量化噪声SNR≈32dB固化进素材(只63个电平)；A/B铁证前半段沙后半段净。改用正确常量Type=18(16k/16bit/mono)重录12条(11词+请说)，逐条缩放到旧峰值保响度不变，电平数63→~4000，量化SNR≈90dB。硬件/音量曲线/功放全部无辜 || v0.3.47：修训练触摸误触——日志铁证春哥点x201,y34命中返回胶囊(x≥178太宽)取消排队中的训练；返回收紧x≥205，开训触发区放大到y16~150随便点，新增voice_kws_train_pending覆盖排队窗口防连点 || v0.3.46：语音测试页补触摸入口——原触摸分发缺UI_PAGE_VOICE_TEST分支，点屏幕全无效，只能K1长按；现点上方大框=开始训练/取消、右上返回，屏上文案同步 || v0.3.45：修AI页训练入口死循环——原 tm==0 才判未训练，训了一半(2/33)按钮就变「说话」再也进不了训练；改为 tm<33 一直显示「开始训练」，训满才切识别 || v0.3.44：AI页说话键回音闭环——①按下提示音 50ms 滴改 AUDIO_CHIME_OK 明确音 ②识别命中（tick/松手两路）voice_say_clip 播识别到的词，实现「说一句回一句」③未识别给 AUDIO_CHIME_NACK 反馈，不再「什么都没有」|| v0.3.43：新增「音频检测页」6 段逐段试听定位杂音来源（语音测试页长按K2进入；0静零/1零/2低音-32dB/3大音-12dB/4停车/5运行，点哪行播哪行可反复听）；bsp_audio_diag_tone 连播版重构成单段函数 bsp_audio_diag_seg 之上包装 || v0.3.42：训练语音引导「请说XX」（共享1条请说前缀+现有11词，仅+50KB） || v0.3.41：调音量卡死/噪音真凶——设置页「声音」行中间空白藏 4.6s 分段自检(bsp_audio_diag_tone)，点+时 x=183 差1px 落空白区触发开功放播1kHz+阻塞UI。改：声音行纯调速、空白静默、加号区左扩容差 || v0.3.40：调音量彻底不发声——滴声是卡住/卡死关机的根源（v0.3.39 异步任务抢占 UI 引关机，v0.3.37 同步阻塞 UI 240ms 引卡住）；音量由 REG32 曲线决定、屏幕数字即反馈，试听走 K2 长按 || v0.3.39：音量 beep 改异步队列 || v0.3.38：训练回读——学习语音时每采到一句立刻播对应词（k_acts下标==g_voice_clips下标），说一句回一句，用户当场知道这句算不算数 || v0.3.37：音量全段均匀——①撤销 v0.3.35 的 <20% 禁声（软件主动跳过 beep 才是「20% 以下没声」的直接原因），改 0% 唯一静音档 ②曲线重做：5%(-30dB)→100%(0dB) 严格线性 dB，1~4% 由 0% 占位点平滑过渡，每档阶梯均匀 || v0.3.36：①音量曲线改 6 点感知折线（20% 以下不再无声、80% 以上不再饱和、100% 恰好 0dB 不削顶）②训练引导页返回立刻停 beep（触摸抬头返回/K3/回主页全路径统一取消 + 采集循环与延时可中断 + 取消后跳过标定/存盘/结束双响）③新增 BLE 命令 SAY [n|ALL] 直接播语音测「说话」与任意音量下的杂音 || 0.3.35：①驾驶加减速范围 20~80→0~100（春哥）②低音量(10/5/0%)试听杂音根治——beep固定-12dBFS经REG32衰减后与NS4150B模拟底噪同量级，0%更静音但功放仍开⇒纯沙沙声。<20%跳过beep不开功放。 || 旧 v0.3.34：静置误命中停车根治——实测日志「命中停车 距离3 8帧」，8帧=128ms是噪声尖峰非人声。VAD_MIN_FRAMES 8→20(320ms)、ON_DB 2.6→4.0。 || 旧 v0.3.33：关机三 symptom 根治——①关机入口停 KWS 任务(提示音不再被回采) ②播放期间 amp_on 立 busy 标志+capture_sentence 逐帧查静默(堵采音中途窗口) ③命中提交前最后一道静默闸 ④POWOFF 幅度 100→45 消除尖叫 || 旧 v0.3.32：修「关机跳停车 / 莫名说停车 / 停车带噪音」——根因是提示音(chime/beep)路径没打回声静默，喇叭声被 MIC 回采命中「停车」(日志距离3/门限20)。把静默+清RX下沉到 bsp_audio_amp_off() 公共出口，voice_echo_cooldown() 合并两套打点 || v0.3.31：撤销音量下限——恢复 0~100% 步进5（春哥：最小只能20%不对）；NVS 里 0~100 一律照用 || 旧 v0.3.30：底噪自检扩为 5 段阶梯（新增「功放开+DAC硬静音」段，可把 DAC 自噪与功放/5VB 底噪彻底分开；正弦改 -12dBFS/-32dBFS 双电平判削顶） || 旧 v0.3.29：引入底噪分段自检 bsp_audio_diag_tone()——「设置-声音」试听改为 ①纯数字零 1.0s → ②1kHz 正弦 1.2s → ③静音 0.6s，一次按下就能切开“功放/供电自身底噪”与“信号相关噪声”；调音量后的试听音 1800Hz/60ms → 1kHz/150ms || 历史 v0.3.28：音量下限 20% ~~~ 旧 v0.3.28：修「语音播报底部噪声」——NVS 里存着 5% 音量（DAC -44dB，信号仅功放底噪量级），开机一直恢复这个值；现加音量下限 20%（低于则抳到下限，NVS 旧值<20 视为无效→默认 35%） || 历史 v0.3.27：彻底删除开机提示音 ~~~ 旧 v0.3.27：彻底删除开机提示音（main.c audio_bringup 不再调 AUDIO_CHIME_BOOT）——开机流程零次 amp_enable(true)，喇叭物理不出声；修复「每次开机尖叫」 || 历史 v0.3.26：播报后清 I²S RX+600ms 冷却+800ms 去抖 ~~~ 旧 v0.3.26：修「有时自己突然说停车」——播报后清 I²S RX 积压(约90ms喇叭自身声)+冷却600ms不听+同动作800ms去抖；新增 BLE 命令 TONE <f> <ms> 放纯音分辨底噪来源；语音素材实测峰值仅 -11dBFS(见 tools/analyze_voice_clips.py) || 历史 v0.3.25：主页主按钮改24px粗体等 ~~~ 旧 v0.3.25：主页主按钮「开始/停止巡线」改 24px 雅黑粗体大字（原 18px 常规）；Dock「AI」改 24px 粗体（原 8×16 ASCII 显小）；新增 ui_font_big 字模表(tools/gen_font_big.py，中文9字+大写数字36字，3.2KB Flash)；未收录字退回18px字模不丢字 || 历史 v0.3.24：logo二值化(去灰点毛刺)+右对齐；2S锂电曲线+充电判满100%%；修状态栏刷新；电量±2%%滞回防跳字；电池改回按电量分色(>60绿/25-60黄/<=25红)；充电按峰值电压算只升不降；@@SBAR取证日志；补字库(备/一/不/自等150字)修屏上乱码；返回胶囊改白底深字去黑块；设置页文案通俗化；中文字模改微软雅黑18×18(原黑体16×16)：更圆润现代+字号+2px；ASCII底对齐；返回按钮/电池数字位置修正 */
#else
#define FW_VERSION           "0.3.49"  /* v0.3.49：一键试听——语音测试页触摸下半部(y268~298)点一下，后台任务依次播11词(约20s)验证噪音，异步不阻塞UI；播报中按钮显示"播放中"防连点。语音测试页终于触摸可用(原试听藏三层菜单、只能物理K2长按进音频检测页，春哥全程触摸当然点不到) || v0.3.48：语音播报噪音根治——真凶是 gen_voice_clips.py 采样格式常量写错(0x10=8bit)，SAPI 全程输出8bit，量化噪声SNR≈32dB固化进素材(只63个电平)；A/B铁证前半段沙后半段净。改用正确常量Type=18(16k/16bit/mono)重录12条(11词+请说)，逐条缩放到旧峰值保响度不变，电平数63→~4000，量化SNR≈90dB。硬件/音量曲线/功放全部无辜 || v0.3.47：修训练触摸误触——日志铁证春哥点x201,y34命中返回胶囊(x≥178太宽)取消排队中的训练；返回收紧x≥205，开训触发区放大到y16~150随便点，新增voice_kws_train_pending覆盖排队窗口防连点 || v0.3.46：语音测试页补触摸入口——原触摸分发缺UI_PAGE_VOICE_TEST分支，点屏幕全无效，只能K1长按；现点上方大框=开始训练/取消、右上返回，屏上文案同步 || v0.3.45：修AI页训练入口死循环——原 tm==0 才判未训练，训了一半(2/33)按钮就变「说话」再也进不了训练；改为 tm<33 一直显示「开始训练」，训满才切识别 || v0.3.44：AI页说话键回音闭环——①按下提示音 50ms 滴改 AUDIO_CHIME_OK 明确音 ②识别命中（tick/松手两路）voice_say_clip 播识别到的词，实现「说一句回一句」③未识别给 AUDIO_CHIME_NACK 反馈，不再「什么都没有」|| v0.3.43：新增「音频检测页」6 段逐段试听定位杂音来源（语音测试页长按K2进入；0静零/1零/2低音-32dB/3大音-12dB/4停车/5运行，点哪行播哪行可反复听）；bsp_audio_diag_tone 连播版重构成单段函数 bsp_audio_diag_seg 之上包装 || v0.3.42：训练语音引导「请说XX」（共享1条请说前缀+现有11词，仅+50KB） || v0.3.41：调音量卡死/噪音真凶——设置页「声音」行中间空白藏 4.6s 分段自检(bsp_audio_diag_tone)，点+时 x=183 差1px 落空白区触发开功放播1kHz+阻塞UI。改：声音行纯调速、空白静默、加号区左扩容差 || v0.3.40：调音量彻底不发声——滴声是卡住/卡死关机的根源（v0.3.39 异步任务抢占 UI 引关机，v0.3.37 同步阻塞 UI 240ms 引卡住）；音量由 REG32 曲线决定、屏幕数字即反馈，试听走 K2 长按 || v0.3.39：音量 beep 改异步队列 || v0.3.38：训练回读——学习语音时每采到一句立刻播对应词（k_acts下标==g_voice_clips下标），说一句回一句，用户当场知道这句算不算数 || v0.3.37：音量全段均匀（0%唯一静音档 / 5~100%线性dB阶梯） || v0.3.36：音量曲线 6 点感知折线修 0/100% 对不上 + 训练返回立即停止 + SAY 语音测试命令 || v0.3.31：撤销音量下限——恢复 0~100% 步进5（春哥：最小只能20%不对）；NVS 里 0~100 一律照用 || 旧 v0.3.30：底噪自检扩为 5 段阶梯（新增「功放开+DAC硬静音」段，可把 DAC 自噪与功放/5VB 底噪彻底分开；正弦改 -12dBFS/-32dBFS 双电平判削顶） || 旧 v0.3.29：引入底噪分段自检 bsp_audio_diag_tone()——「设置-声音」试听改为 ①纯数字零 1.0s → ②1kHz 正弦 1.2s → ③静音 0.6s，一次按下就能切开“功放/供电自身底噪”与“信号相关噪声”；调音量后的试听音 1800Hz/60ms → 1kHz/150ms || 历史 v0.3.28：音量下限 20% ~~~ 旧 v0.3.28：修「语音播报底部噪声」——NVS 里存着 5% 音量（DAC -44dB，信号仅功放底噪量级），开机一直恢复这个值；现加音量下限 20%（低于则抳到下限，NVS 旧值<20 视为无效→默认 35%） || 历史 v0.3.27：彻底删除开机提示音 ~~~ 旧 v0.3.27：彻底删除开机提示音（main.c audio_bringup 不再调 AUDIO_CHIME_BOOT）——开机流程零次 amp_enable(true)，喇叭物理不出声；修复「每次开机尖叫」 || 历史 v0.3.26：播报后清 I²S RX+600ms 冷却+800ms 去抖 ~~~ 旧 v0.3.26：修「有时自己突然说停车」——播报后清 I²S RX 积压(约90ms喇叭自身声)+冷却600ms不听+同动作800ms去抖；新增 BLE 命令 TONE <f> <ms> 放纯音分辨底噪来源；语音素材实测峰值仅 -11dBFS(见 tools/analyze_voice_clips.py) || 历史 v0.3.25：主页主按钮改24px粗体等 ~~~ 旧 v0.3.25：主页主按钮「开始/停止巡线」改 24px 雅黑粗体大字（原 18px 常规）；Dock「AI」改 24px 粗体（原 8×16 ASCII 显小）；新增 ui_font_big 字模表(tools/gen_font_big.py，中文9字+大写数字36字，3.2KB Flash)；未收录字退回18px字模不丢字 || 历史 v0.3.24：logo二值化(去灰点毛刺)+右对齐；2S锂电曲线+充电判满100%%；修状态栏刷新；电量±2%%滞回防跳字；电池改回按电量分色(>60绿/25-60黄/<=25红)；充电按峰值电压算只升不降；@@SBAR取证日志；补字库(备/一/不/自等150字)修屏上乱码；返回胶囊改白底深字去黑块；设置页文案通俗化；中文字模改微软雅黑18×18(原黑体16×16)：更圆润现代+字号+2px；ASCII底对齐；返回按钮/电池数字位置修正 */
#endif
#define FW_BUILD_DATE        __DATE__

/* ── I²C ── */
#define I2C_MASTER_FREQ_HZ   400000   /* 主总线：TCA9548A 上限 400k */
#define I2C_FREQ_GRAY_HZ     400000   /* 灰度支持 400k（会拉伸 ≤0.5ms） */
#define I2C_FREQ_MOTOR_HZ    100000   /* PY32 从机保守 100k（D40 §3.7：≤500mm 用 100k） */
#define I2C_FREQ_CAM_HZ      400000   /* 摄像头取图需要带宽（D54 §4） */
#define I2C_TIMEOUT_MS       100
#define I2C_MUX_SETTLE_US    200      /* 通道切换后稳定时间（D54 §11 要求 ≥100µs） */

/* ── 上电时序（D51 §7） ── */
#define T_PWR_HOLD_MS        5        /* 起来第一件事就锁住电源 */
#define T_5V_EN_MS           30       /* 3V3 稳定后再开 5V */
#define BSP_SOFT_OFF_POLL_MS 50       /* 软关机态（USB 在位）轮询 KEY3 的周期 */
#define T_MODULE_BOOT_MS     500      /* 模块上电到能应答 I²C（D54 §11） */
#define T_MUX_READY_MS       50

/* ── 巡线 ── */
#define LF_PERIOD_MS         10       /* 100Hz 控制周期 */
#define LF_BASE_SPEED        45       /* 基础占空比 % */
#define LF_MAX_TURN          35       /* 最大转向差速 % */
#define LF_KP                0.55f
#define LF_KI                0.00f
#define LF_KD                0.12f
#define LF_LOST_TIMEOUT_MS   300      /* 丢线多久算真丢（期间保持上次偏差） */
#define LF_LOST_STOP_MS      1200     /* 丢线超时后停车 */
#define LF_ERR_CLAMP         3.0f     /* 偏差上报时的钳位（±3 个探头位） */
#define LF_LINE_MIN_SUM      200.0f   /* 5 路模拟量之和低于此值 = 没线（全白） */

/* ── ADC（12bit 量程）── */
#define ADC_FULL_SCALE_12B   4095     /* 0~4095，满量程原始值 */

/* ── 电机下发节流 ── */
#define DRIVE_DEADBAND_PCT   2        /* 与上次占空比差 <2% 不重发，省 I²C 带宽 */
#define DRIVE_DUTY_INVALID   (-999)   /* 上电哨兵：表示"还没下发过"，不能用 0（0 是合法值） */

/* ── 手动短动作（语音"后退"/"左转"/"右转"）──
 * 语音说"后退"是一个瞬时指令，说"一直后退"才需要持续；
 * 所以做成一键动作：执行固定时长后自动回 IDLE，避免喊一句车一直跑。
 * 要连续动作就连续喊 —— 每喊一次刷新计时。 */
#define MANUAL_ACTION_MS     900      /* 单次手动动作持续时长（0.9s ≈ 走 27cm） */
#define MANUAL_SPEED_PCT     40       /* 后退/原地转的差速占空比 */
#define SPEED_STEP_PCT       10       /* 语音"加速/减速"每次调整的百分比 */
/* ★ v0.3.35：春哥要求 0~100%（原 20~80 不对）。所有加减速钳位都走这两个宏。 */
#define SPEED_MIN_PCT        0        /* 巡线基础速度下限（0=停） */
#define SPEED_MAX_PCT        100      /* 巡线基础速度上限 */

/* ── 电池（2S，22.1k/10k 分压） ── */
#define VBAT_FULL_MV         8400
#define VBAT_CHG_FULL_MV     8300     /* 充电判定平台：CDET 有效且 ≥此值判"充满"（IP2325 恒压 8.4V） */
#define VBAT_LOW_MV          6600     /* 低电告警 */
#define VBAT_CUTOFF_MV       6300     /* 低电关机（D51 P2：无硬件低压切断，靠固件） */
#define VBAT_DIV_RATIO       3.21f    /* (22.1+10)/10 */
#define VBAT_LOW_CONFIRM_MS  3000     /* 连续低于阈值多久才关 */

/* ── 端口扫描 ── */
#define PORT_SCAN_PERIOD_MS  1000     /* 在线检测周期（热插拔） */
#define PORT_SCAN_RETRY      2
/* 空口退避：没插模块的口按 1s→2s→4s 指数退避，封顶 4s。
 * 道理：一轮全量扫描对空口要打 4 次 I²C 探测（灰度/电机×2/摄像头），
 *      十个口就是 40 次；而空口 NACK 是常态不是故障。
 *       退避后稳态只有 ~2.5 次/秒，且热插拔最迟 4s 仍能被发现。 */
#define PORT_SCAN_BACKOFF_MAX_MS  4000

/* ── I²C 错误上报节流 ──
 * IDF 的 i2c.master tag 对每次 NACK 打 3 行 E 级日志，空板时两秒刷掉整个屏幕。
 * 已在 bsp_i2c_init 里把该 tag 关掉，改由 bsp_i2c 自己按这个间隔上报真实传输错误。 */
#define I2C_ERR_LOG_GAP_MS   2000

/* D48 SIG 地址自动分配开关。
 *   0 = 关（D50 双 mux 每口独立总线，模块用固定地址 0x60 / 0x5D / 0x3C 即可）
 *   1 = 开（上电对十口发 SIG 脉冲编码，模块地址变 0x60+(口-1)；模块固件是旧版才需要）
 * ★ 打开后上电多花 ≈370ms，且十口 SIG 都会被拉低一次。 */
#define PORT_USE_SIG_ADDR_CODE  0

/* ── 按键 ── */
#define KEY_DEBOUNCE_MS      20
#define KEY_LONG_MS          2000   /* ★ 关机：长按 2 秒（春哥 2026-11-12 定） */
#define SOFT_OFF_WAKE_MS     500    /* ★ 开机：短按 0.5 秒（春哥 2026-11-12 定） */

/* ── WS2812 状态灯 ──
 * ★ 2026-11-12：96 仍然偏暗（开关机肉眼看不出来）。提到 200 ≈ 78%，
 *   单颗蓝约 15mA，屏背光 80mA 走独立回路，5VB 余量充足。 */
#define LED_BRIGHT_DEFAULT   200
#define LED_COUNT            1

/* WS2812B 单总线时序（D51：GPIO34，单颗；RMT 发送，禁用软件延时）
 * 真值出处：WS2812B datasheet Rev.2 —— T0H=0.4µs±150ns / T0L=0.85µs±150ns
 *           T1H=0.8µs±150ns / T1L=0.45µs±150ns，周期 1.25µs±600ns
 * 取中值并向下取整到 0.1µs 刻度：T0H=0.3 / T0L=0.9 / T1H=0.9 / T1L=0.3
 * （周期恒为 1.2µs，落在 1.25µs±600ns 内；两段都留 100ns 余量给上升沿） */
#define WS2812_RMT_RES_HZ    10000000   /* RMT 时钟 10MHz → 1 tick = 0.1µs */
#define WS2812_T0H_TICKS     3          /* 0.3µs */
#define WS2812_T0L_TICKS     9          /* 0.9µs */
#define WS2812_T1H_TICKS     9          /* 0.9µs */
#define WS2812_T1L_TICKS     3          /* 0.3µs */
#define WS2812_RMT_SYMBOLS   64         /* 单颗 24bit 足够，留 2 倍余量 */
#define WS2812_RMT_QUEUE     4

/* ── 屏 SPI（ST7789P3 / ZHJ280V-18C-A12，规格书 §6.1）──
 * 模块脚位（18P FPC）：1=GND 2=RESET 3=SCL 4=D/C 5=CSX 6=SDA 7=SDO 8=GND
 *                     9=VDD(2.8~3.3V) 10=LED-A 11~14=LED-K 15~18=NC
 * D56 板：CSX=LCS(GPIO33，R17 10k↑，软件可控)、SDO=LSDO(GPIO18)、
 *         RESET=RST(GPIO44，屏+触摸共用，软件可控) —— 旧板"CS 接地/SDO 悬空/RC 复位"三件全改。
 */
#define LCD_SPI_PCLK_HZ      20000000   /* ★v0.23.6 档位搜索：40MHz 实机黑屏（0.5mm FPC 无串阻
                                         * 走线扛不住）→ 春哥令试中间值，20MHz 时序余量翻倍、
                                         * 整屏 ~85ms（bit-bang 1.45s 的 17 倍）；黑屏再退 10MHz。
                                         * D56 有真 CS 后硬件 SPI 4 线标准时序，通屏后再提速。 */
/* SPI 模式：ST7789 4 线 SPI 支持 mode0/mode3（区别仅 SCL 空闲电平）。
 * 旧板 CS 硬件接地只能用 mode3；D56 有真 CS 两种都行。
 * ★ 保守起见沿用 mode3 —— bit-bang 路径在旧板已按 mode3 实测通过，
 *   首件验证屏通后再评估是否回 mode0（延时最小）。 */
#define LCD_SPI_MODE_DEFAULT 3
#define LCD_SW_RESET_MS      150        /* SWRESET(0x01) 后必须 ≥120ms 才能发下一条命令 */
#define LCD_SELFTEST_MS      1200       /* 开机三色条/白屏各自停留时长 */
#define LCD_SELFTEST_WHITE_MS 500       /* 三色条之后全白停留（判反色是否正确） */
#define LCD_BOOT_BARS_MS     10000      /* 🔴 开机三色条停留：10s，足够肉眼确认
                                         * （要常显就设 0x7FFFFFFF 并在后面不覆盖）*/
#define LCD_SWEEP_HOLD_MS    1500       /* 参数扫描每一档的停留时长 */
#define LCD_DIAG_ON_BOOT     0          /* 🔴 屏诊断：1=开机无限刷色（定位硬件），量产必须改回 0；
                                          * 2026-11-11 23:58 重新打开：BB 填充函数 DC 脚 bug 已修，
                                          * BB 路径首次有效测试（OTA 已验证完，可接受 WDT 噪声） */
#define LCD_DIAG_HOLD_MS     2500       /* 诊断每一色的停留时长 */
/* 🔴 LCD_DIAG_ONLY（2026-11-12）：跳过全部 LCD 初始化/画图/UI 任务，
 * 面板保持上电原始态。诊断序列 PH0/PH1 只切背光不碰屏——
 * PH1 白=常白TN屏+光路通；PH1 黑=常黑屏或背光光没进屏。
 * 量产必须改回 0。 */
#define LCD_DIAG_ONLY        0          /* v0.2.23f：恢复 ui_init（08:36 唯一成功上下文=硬件SPI初始化先跑） */
#define LCD_SWEEP_ON_BOOT    0          /* 1=开机自动扫 SPI 模式/时钟（定位用，量产前关掉）
                                         2026-11-11：屏已实测通过（三色条+全白全 OK），
                                         关掉省 9 秒启动时间。要复测发 BLE 命令 `LCD SWEEP`。 */

/**
 * @brief 分步上电测试（定位"背光亮了又灭"用）
 *
 * ★ 2026-11-11 最终定性：**没接电池，整机没有能量来源**。
 *   本板是「充电器 + 电池 + Q1 开关」的纯电池供电架构：
 *     USB VBUS → U7(IP2325) pin2 VBAT → J14 电池 → Q1 → BAT_P → U10/U11 → 5VB / 3V3
 *   U7 的 **VSYS(pin1) 只挂了 C30/C31 两颗电容，没有任何去向** ⇒ 没有路径管理，
 *   拔掉电池就等于拔掉电源。IP2325 是充电器（CV 8.4V），既带不动系统负载，
 *   还会周期性地判「无电池」→ 停充 → 电压掉 → 重充 → 打嗝，这正是看到的
 *   「背光亮了又灭、一直循环」。所谓 8371 mV 是打嗝周期里的 CV 峰值，不是电池电压。
 *   复位原因 = 1(上电复位)，不是 panic / 看门狗 / brownout，与此完全吻合。
 *   ⇒ 定位开关全部关掉，正式版不保留。
 */

/**
 * @brief 禁用 WS2812 输出（定位用，正式版必须为 0）
 *
 * ★ 2026-11-11 更正：上一轮"WS2812 一亮点就把 VBAT 从 8371 拉到 4327 mV"是**误判**。
 *   第二轮完全禁用 WS2812 之后电压照样塌（掉在"关背光"那一刻），
 *   说明掉压与具体哪一路负载无关，而是 IP2325 带不动任何持续的 BAT_P 电流。
 *   WS2812 电路本身没问题，GPIO34 也正常。
 */
#define WS2812_DISABLE       0          /* ★ 2026-11-12 已恢复为 0：上面那轮"点灯拉垮
                                         * VBAT"是误判（真实原因是没接电池），
                                         * 诊断期临时禁用这条负载的开关必须关掉，
                                         * 否则状态灯永远不亮、开关机没有任何指示。 */
#define LCD_DRAW_ERR_EVERY   50         /* 每累计 N 次绘制失败打一条日志（防刷屏） */

/* ── 背光 PWM（GPIO14）── */
#define LCD_BL_PWM_HZ        22000      /* ★ v0.3.16 5000→22000：
                                         *   5kHz 正落在人耳最敏感的 2~5kHz，背光大电流 PWM
                                         *   在 5VB/GND 上的纹波经功放放大就是喇叭里的「滋」声
                                         *   （与音量无关、降到 10% 还在，正是这个特征）。
                                         *   提到 22kHz 超出可闻段。10bit 下分频 3.55 仍合法。 */
#define LCD_BL_PWM_BITS      10         /* = ledc_timer_bit_t 的 LEDC_TIMER_10_BIT */
#define LCD_BL_DUTY_MAX      1023       /* 2^10 - 1 */
#define LCD_BL_DUTY_BOOT     800        /* 开机默认亮度 ≈78% */

/* ═════════ 音频通路（ES8311 + NS4150B） ═════════
 * D56 硬件：U12.2(MCLK) 由 U1.49(GPIO43) 供时钟 ⇒ 官方标准外部主时钟路径。
 * MCLK/Fs = 256：16kHz 时 MCLK=4.096MHz，ES8311 内部分频；REG01 bit7=0（外部 MCLK）。
 */
#define AUDIO_I2C_ADDR        0x18    /* ES8311（CE 接地） */
#define AUDIO_SAMPLE_RATE_HZ  16000   /* KWS 固定 16k；播放与录音共用同一路时钟 */
#define AUDIO_MCLK_DIV        256     /* 官方默认 MCLK/Fs 比值（esp_codec_dev 的 MCLK_DEFAULT_DIV） */

/* ★★ D56 新板：MCLK 由 GPIO43 实焊供给（旧板 U12.2 悬空只能 BCLK 倍频）。
 *   -1 = 内部倍频（旧板现状）；>=0 = 该 GPIO 输出 MCLK（官方标准路径）。
 *   bsp_audio.c 里按本宏决定 I²S 是否配 mclk 多路复用输出。 */
#define AUDIO_MCLK_GPIO       PIN_I2S_MCLK
#define AUDIO_DMA_DESC_NUM    6       /* I²S DMA 描述符个数 */
#define AUDIO_DMA_FRAME_NUM   240     /* 每描述符帧数：240/16k = 15ms 一块 */
/* ★ v0.13.3 诊断：24 → 42dB（最大档）。A/B 判据：
 *   说话 ln 能量从 ~5.5 升到 ~9+ ⇒ 链路通、只是增益低（再回调到不失真档）；
 *   +18dB 后纹丝不动 ⇒ ADC 听到的不是这路 MIC，查 R79/C66/AV33/麦克风焊接。 */
#define AUDIO_MIC_GAIN_DB     24      /* MIC 增益档（REG16[2:0]，6dB 一档）
                                       * 官方 esp_codec_dev / ESP-ADF 初始化均写 0x24（=24dB），
                                       * 原厂 User Guide 记载 PGA 最大 30dB 且由 REG14[3:0] 控制，
                                       * 故 42dB 档（0x27）属超范围，已回退到官方默认值。 */

/**
 * @brief 回声直通测试（v0.14.0）
 * 1 = 开机不跑 KWS，改为「MIC → 喇叭」实时直通：说话能听到自己 = MIC+Codec 通路活着。
 * 用于判定「麦克风是否真的拾音」，测完改回 0。
 */
#define AUDIO_LOOPBACK_TEST   0     /* ★ v0.14.1：回环已证「左 slot 拾音正常」（安静 rms15/说话 rms262），
                                     * 且本机未接喇叭，回环无意义 ⇒ 关掉，恢复 KWS。
                                     * 回环模式下 KWS 不起 ⇒ 屏上「底0.0 门限-1」全死值、语音页必无绿条。 */
#define AUDIO_VOLUME_PCT      35      /* 默认喇叭音量 0~100（★ v0.3.14 60→35：NS4150B 增益固定，60% 已经吵） */
/* 🔴 v0.3.31 撤销音量下限（春哥 2026-11-27 令：「最小只能调到 20% 不对，最小 0 最大 100，步进 5」）。
 *   v0.3.28 设下限 20% 的前提是"底噪只在低音量占比大"，但春哥实测**任何音量都有噪音**
 *   ⇒ 下限前提不成立，且 20% 下限反而剥夺了 0~15% 的静音/微声档位。恢复完整 0~100。
 *   步进 5（三处调节入口 main.c 已是 5，无需改）。 */
#define AUDIO_VOLUME_MIN_PCT  0    /* 喇叭音量下限 = 0（完整 0~100，步进 5） */
#define AUDIO_BEEP_FREQ_HZ    2000    /* 自检提示音频率 */
#define AUDIO_BEEP_MS         120     /* 自检提示音时长：短促，不拖慢启动 */
#define AUDIO_AMP_SETTLE_MS   20      /* ★ v0.3.17 100→20。原来的 100ms 是为了「盖住」开机尖叫，
                                       *   而尖叫真因是 I²S DMA 里的堆垃圾（见 bsp_audio.c 头注释）。
                                       *   真因修掉后只需 DAC/功放的建立时间（NS4150B 无 BYP 电容，
                                       *   10ms 足够），20ms 留余量。 */
#define AUDIO_MIC_READ_MS     500     /* 单次读麦克风的默认超时 */

/* ── 舵机 PWM（GPIO38，顶部 XH2.54 口）── */
#define SERVO_PWM_HZ         50         /* 标准模拟舵机：20ms 周期 */
#define SERVO_PWM_BITS       14         /* 2^14 = 16384，1 LSB ≈ 1.22µs */
#define SERVO_PULSE_MIN_US   500        /* 0.5ms → 0° */
#define SERVO_PULSE_MAX_US   2500       /* 2.5ms → 180° */
#define SERVO_ANGLE_MAX      180        /* 机械行程上限（度） */
#define SERVO_ANGLE_BOOT     90         /* 上电回中，避免舵机顶死 */
#define SERVO_PERIOD_US      (1000000 / SERVO_PWM_HZ)   /* 20ms = 20000µs */
/* 1 count = 20ms / 2^14 = 1.2207µs。★ 0.5ms 对应 409 counts，不是 500 ——
 *   把微秒直接当 counts 写会让 180° 变成 3.05ms 脉宽，舵机顶死烧线圈。 */

/* ── 文本命令解析 ── */
#define CMD_LINE_MAX         96         /* 单条命令最长字符数（含结尾 0） */
#define CMD_NAME_MAX         8          /* 命令名最长字符数（M1/STOP/SENSOR…） */

/* ── BLE ── */
#define BLE_DEVICE_NAME      "Honzobot-S3"
#define BLE_MTU_PREFERRED    512
#define BLE_FRAME_MAX        1024     /* 0xAA55 帧 LEN 上限（协议 §3.1） */
#define BLE_ATT_DEFAULT_MTU  23       /* BLE 规范默认 ATT_MTU */
#define BLE_NOTIFY_HDR_LEN   3        /* notify 头开销 = ATT_MTU - 3 */

/* ── WiFi 升级通道（★ v0.3.10 关闭，省约 450~600KB）──
 *   关掉的是什么：扫码配网（SoftAP + captive portal）+ HTTPS 拉固件（esp_https_ota）。
 *   为什么能关：BLE OTA（0x8018 服务，ble_ota.c）本来就好用，且是唯一真用过的通道。
 *   关掉后链接器自动剔除 wifi / wpa_supplicant / lwip / mbedtls 的大部分，
 *   固件从 98.3% 直接掉下来，往后加功能不用再算空间。
 *   三个模块（wifi_sta / wifi_ota / wifi_prov）都有桩实现，调用点不用改；
 *   要恢复：改回 1 重编译，再把 ui.c 升级页的「扫码配网」按钮加回来。 */
#define FEATURE_WIFI_OTA     0

/* 临时：返回主页自检（用完删除） */
#ifndef DBG_AUTO_BACK
#define DBG_AUTO_BACK        0
#endif

/* ── 摄像头取图（D54 §11 超时规定） ── */
#define CAM_STATUS_POLL_MS   2000     /* 等 STATUS=2（拍完了）的上限 */
#define CAM_FRAME_TIMEOUT_MS 3000     /* 整帧搬完的上限 */
#define CAM_CHUNK_BYTES      64       /* 单次 I²C 读块（400k 下 ≈1.5ms） */
#define CAM_STATUS_READY     2        /* STATUS 寄存器"帧就绪"值 */

/* ── 上报节奏 ── */
#define REPORT_EVERY_N_CTRL  20       /* 控制环 100Hz → 每 200ms 上报一次 */
#define PCT_MAX              100      /* 百分比上限（协议按 0~100 定点） */

/* ═════════ 语音识别（引擎后端可换，默认走板上自研 KWS） ═════════
 * 方案对比与证据链见 04_项目文档/设计文档/主机/主机_语音识别可行性复核_v1.0_*.md
 *
 * VOICE_ENGINE_SEL:
 *   0 = NONE   关闭，不占任何资源
 *   1 = STUB   文本注入（BLE 发 `VOICE 停`），用于联调与回归，不识别真实语音
 *   2 = ESPSR  ESP-SR MultiNet —— ★ 本板不可用，仅留代码路径（见下）
 *   3 = UART    外挂离线语音模块，串口吐命令词/ID（备选，需外部模块）
 *   4 = KWS     **板上自研命令词识别**：MFCC + DTW，用板载 MIC（★ 默认）
 *
 * ★★ 为什么默认 4（自研 KWS），而不是 ESP-SR：
 *     esp-sr v1.5.0 的 CHANGELOG 写着 `Remove all MultiNet4 models`，
 *     2.1.5 的 esp_mn_handle_from_name() 注册表里只剩 mn5q8 / mn6 / mn7，
 *     官方 PSRAM 占用 2310 / 4100 / 2920 KB —— **全部超本板 2MB**。
 *     唯一装得下的 mn4q8（1009KB）已被删除 ⇒ ESP-SR 在 S3+2MB 上无解。
 *
 * ★★ 为什么不用外挂模块：本板 **MIC1 + ES8311 + NS4150B + 喇叭全部已焊好**，
 *     音频采集（bsp_audio_mic_read）与放音都已实现并验证。缺的只是"识别算法"
 *     这一层，没有理由让用户再买一个自带麦克风的模块，把板上器件闲置。
 *     自研 KWS 的代价：约 2% CPU + 12KB 内部 RAM + 62KB 模板，**零 PSRAM、零新增物料**。
 *
 * ★ 自研 KWS 的能力边界（必须知道，别拿去和外挂模块吹的指标比）：
 *     ✅ 适用于：固定词表（8 个动作）、固定说话人、安静/常规室内环境
 *     ❌ 不擅长：远场（>2m）、强噪声（电机满速时需实测）、换人（要重新训练）
 *     所以模板必须**现场训练**一遍（BLE 发 `KWS TRAIN`，8 个动作约 2 分钟）。
 *     训练数据存 model 分区（预留 1.5MB，只占 64KB）。
 */
#define VOICE_ENGINE_SEL        4        /* 4=板上自研 KWS（MFCC+DTW，默认） */
#define VOICE_TASK_STACK        8192     /* ESPSR 采集+推理任务栈（含 AFE） */
#define VOICE_TASK_PRIO         5        /* 低于控制任务(6)：识别慢一拍也不能抢刹车 */
#define VOICE_SAMPLE_RATE_HZ    16000    /* ESPSR 固定 16kHz 单声道 16bit */
#define VOICE_TEXT_MAX          32       /* 识别文本缓冲（含结尾 0） */
#define VOICE_SR_TIMEOUT_MS     6000     /* 模型超时：一句话说完到静音判定的窗口 */
#define VOICE_SR_STOP_WAIT_N    30       /* 停止时最多等 30 轮 */
#define VOICE_SR_STOP_STEP_MS   50       /* 每轮 50ms → 最长 1.5s 等任务退出 */

/* ── 外挂语音模块（UART 后端）──
 *
 * 接线（RJ11 6P6C，任选一口，默认 J10；一口只用一根信号线）：
 *   Pin3 = 5V   → 模块 VCC
 *   Pin4 = GND  → 模块 GND
 *   Pin2 = SIGn → 模块 TX   （★ 单向：主板只收，不发）
 *
 * 🔴 模块 IO 必须是 3.3V 电平（SU-03T / CI1122 / SU-01T 均是）。
 *    若模块 TX 是 5V 推挽，BAT54S 钳位会把电压放到 5V 轨，
 *    MCU 侧仍有 ~4.7V —— 超过 ESP32-S3 绝对最大 3.6V，会烧脚。
 *
 * VOICE_UART_PORT   挂哪一口（1~10）。该口会被 port_manager 保留：
 *                   不参与 I²C 枚举、不参与 SIG 地址编码 / 烧录态拉低，
 *                   避免主机把模块的 TX 线驱动成输出。
 *
 * VOICE_UART_PROTO  0 = TEXT：模块吐 UTF-8 中文或拼音文本，按行/空闲切分，
 *                           直接交给 voice_inject() 走现有词表匹配（零维护）。
 *                   1 = FRAME：模块吐 `AA 55 ID CHK` 二进制帧，ID = 词表下标+1，
 *                           启动日志会打印 ID↔词对照表，照着配模块即可。
 */
#define VOICE_UART_PORT         10       /* J10（SIG10 = GPIO12，ADC2 段，不占 ADC1） */
#define VOICE_UART_BAUD         115200   /* 与模块串口波特率一致（SU-03T 默认 9600） */
#define VOICE_UART_PROTO        0        /* 0=TEXT 行文本  1=FRAME AA55 二进制帧 */
#define VOICE_UART_BUF          256      /* 组帧缓冲（中文词最长也没几个字节） */
#define VOICE_UART_CHUNK        64       /* 单次 uart_read_bytes 的块大小 */
#define VOICE_UART_IDLE_MS      80       /* 文本模式空闲收割：字节流停这么久就认为一句说完 */
#define VOICE_UART_TASK_STACK   3072     /* 只做字节解析 + 投递，栈需求很小 */

/* FRAME 模式的帧格式（VOICE_UART_PROTO=1 时生效）：
 *   AA 55 ID CHK        CHK = (0xAA + 0x55 + ID) & 0xFF
 *   ID = 词表下标 + 1   （1..N，N=命令词条数；启动日志会打印 ID↔中文对照表）
 * 选 AA55 做帧头：UTF-8 中文首字节落在 0xE4~0xE9，不会误判成帧头。 */
#define VOICE_FRAME_H0          0xAA
#define VOICE_FRAME_H1          0x55

/* 可打印字符边界（TEXT 模式过滤控制字符与 DEL） */
#define VOICE_CHAR_PRINT_MIN    0x20
#define VOICE_CHAR_DEL          0x7F

/* ── 板上自研 KWS（MFCC + DTW，VOICE_ENGINE_SEL=4）──
 *
 * 一句话是怎么被认出来的：
 *   读 PCM → 逐帧 MFCC(26维) → VAD 切句 → DTW 与模板比对 → 距离最小且够小 → 动作
 *
 * ★ 模板必须现场训练。出厂不预置任何模板（换人、换腔调就废），
 *   开机若模板为空，日志会提示，识别任务不启动，行车完全不受影响。
 *
 * ★ 训练单位是「动作」不是「词」：16 条词表里有同义词（停车/停止/停 都是 STOP），
 *   合并成 8 个动作后只需训 8×3 = 24 遍，约 2 分钟，而不是 48 遍。
 */
#define KWS_TASK_STACK          8192     /* 任务栈：DTW 递归改成迭代后 8KB 足够 */
#define KWS_READ_CHUNK          256      /* 每次读 256 点（16ms），正好一个 hop */
#define KWS_TMPL_PER_ACT        3        /* 每个动作训几遍（多模板取最小距离，抗语速差异） */
#define KWS_ACT_MAX             12       /* 动作槽上限（当前用到 8 个，留余量） */

/* VAD：对数能量门限（ln 域，相对自适应噪声底）
 *   静音典型 5~8，说话典型 12~16（取决于 MIC 增益 AUDIO_MIC_GAIN_DB）
 *   ON  2.6 ≈ 22dB 信噪比才触发：宁可漏触发也别被电机噪声骗开
 *   OFF 1.4 ≈ 12dB：低于此认为这句说完了 */
/* ★ v0.3.34：2.6→4.0（22dB→34dB 信噪比才触发）。
 *   静置误命中说明 2.6 太低，电源纹波/触摸扫描的尖峰能骗过 VAD。 */
#define KWS_VAD_ON_DB           4.0f
#define KWS_VAD_OFF_DB          1.4f
#define KWS_VAD_OFF_FRAMES      10       /* 连续 10 帧（160ms）静音 → 判定句子结束 */
/* ★ v0.3.34：8→20 帧。实测铁证：静置 49s 后自己命中停车，距离3（几乎完美），
 *   但只有 8 帧（128ms）—— 正好卡在旧下限。真人说"停车"两个字至少 20 帧(320ms)，
 *   8 帧必是噪声尖峰/电路干扰。把下限抬到 20，这类误命中直接被丢弃。 */
#define KWS_VAD_MIN_FRAMES      20       /* 少于 20 帧（320ms）不算一句话，丢弃 */
#define KWS_VAD_NOISE_ALPHA     0.05f    /* 噪声底滑动平均系数（只在静音段更新） */
#define KWS_VAD_SILENCE_INIT    0.0f     /* 噪声底初值：第一帧能量直接顶替 */

/* DTW 判据：每帧每维平均绝对差（CMN 归一后的 0~255 尺度）
 *
 * ★★ 这个门限**必须现场标定**，默认值只是起点，不要当成定论：
 *      tools/kws_selftest.py 用合成音节实测：
 *        同一个词自己跟自己        0.0 ~ 0.6
 *        不同词之间                3.8 ~ 4.4
 *      但合成信号太"干净"，真实人声同一个词说两遍通常差 5~15，
 *      不同词通常差 30~60。所以 20 是保守的中间起点。
 *
 * 现场怎么定：
 *    ① 训练完，喊每个词 5 遍，看日志里"命中「前进」：距离 N"
 *    ② 再喊词表外的词（如"你好""走"），看"差一点：距离 N"
 *    ③ 门限取「同词最大距离」与「异词最小距离」的中点
 *    ④ 不用重新烧固件：BLE 发 `KWS THR <n>` 即时生效，满意后写回这个宏
 */
#define KWS_ACCEPT_THRESH       20
#define KWS_HIT_DEBOUNCE_MS     800     /* ★ v0.3.26 同动作去抖：一句话被 VAD 切两段时只认第一次 */
#define KWS_THRESH_MIN          1        /* 允许的调节下限（再小就只会误拒） */
#define KWS_THRESH_MAX          120      /* 上限（再大就等于全接受） */

/* 训练与提示音 */
#define KWS_TRAIN_BEEP_MS       80       /* 每个模板开录前的提示音时长 */
#define KWS_TRAIN_GAP_MS        600      /* 提示音后等多久开始录（给人反应时间） */
#define KWS_TRAIN_WAIT_MS       3000     /* 等说话开始的超时 */

/* ★ v0.13.0 语音测试：命中后喇叭回读命令词（TTS 提示音，voice_clips.c）。
 *   1 = 识别到「前进」喇叭就念"前进"，屏上同步高亮——麦克风+识别+功放三链路一次验完。
 *   量产可设 0 关掉（播音期间 KWS 任务不读 MIC，约 1.5s 不听命令）。 */
#define VOICE_ECHO_CLIP         1   /* v0.21.3：语音来源播命令词语音（"暂停"回应"暂停"）；播音在语音任务内，MIC 自动静默 */

/* ★ v0.3.26 播报冷却：喇叭说完之后再静默这么久才重新听。
 *   为什么需要：播放期间没人读麦克风，RX 环形缓冲会积压 ~90ms 喇叭自己的声音，
 *   播放完第一口读到的就是它；再叠上尾音与房间混响，就会被自己念的词二次触发
 *   （春哥：「有时候突然自己跳出来说停车」）。600ms 覆盖音频尾巴 100ms + 混响，
 *   又不至于让人喊完一个词后要等太久。（同一句被切成两段的情况另有去抖兜底） */
#define VOICE_ECHO_MUTE_MS      600

/* 模板存储：model 分区（partitions.csv，4MB 版 0x390000 起 384KB）前 64KB */
#define KWS_STORE_OFFSET        0        /* 分区内偏移 */
#define KWS_STORE_MAGIC         0x3153574BUL   /* 'KWS1' 小端 */
#define KWS_STORE_VERSION       0x0001
#define KWS_STORE_MAX_BYTES     (48 * 1024)    /* v0.27.0 model 分区 56KB，留 8KB 余量（模板实测仅 37KB） */

/* ── 任务栈 / 优先级 ── */
#define TASK_STACK_CTRL      4096
#define TASK_STACK_PORT      4096
#define TASK_STACK_UI        4096
#define TASK_STACK_KEY       3072   /* 按键独立任务：只管消抖计时，栈可小 */
#define TASK_STACK_BLE       6144
#define PRIO_CTRL            6
#define PRIO_PORT            4
#define PRIO_UI              3
#define PRIO_KEY             5      /* 高于 UI：刷屏阻塞时按键照样响应 */

#endif /* APP_CONFIG_H_INCLUDED */
