/**
 * @file  voice_uart.c
 * @brief 离线语音后端 —— 外挂语音模块（串口单向接收）
 *
 * @details 数据流：
 *            [模块麦克风] → 模块内部识别 → 串口 TX
 *                → 本板 RJ11 Pin2(SIG) → UART RX → 字节流组帧
 *                → voice_inject() / voice_post_act()
 *                → app_cmd 命令总线（优先级 VOICE=2）→ ctrl_task → 电机
 *
 *          本文件**不碰电机、不碰 PSRAM、不建模型**，只做协议转换。
 *
 * ★ 两种协议（app_config.h 的 VOICE_UART_PROTO）：
 *      0 = TEXT   按 `\r` / `\n` 或空闲 VOICE_UART_IDLE_MS 切句，
 *                 交给 voice_inject() 走 voice.c 的现有词表 —— 中文、拼音都认。
 *      1 = FRAME  `AA 55 ID CHK`，ID = 词表下标 + 1，直接 voice_post_act()。
 *
 * ★ 为什么要把 VOICE_UART_PORT 从十口管理里摘出来：
 *      UART 一旦接管引脚，任何 gpio_config()（port_sig_release_all 会做）
 *      都会把引脚功能改回普通 GPIO，串口立刻收不到数据。
 *      所以 start 第一件事是 port_manager_reserve()，之后枚举 /
 *      地址编码 / 烧录态请求都会跳过该口（见 port_manager.c）。
 *
 * ★ 收不到数据时的排查顺序（上板照着走）：
 *      ① 日志有没有 `J10 → GPIO12, 115200 bps` —— 没有就是口序号非法
 *      ② VSTAT 里 rx_bytes 是不是 0 —— 是 0 说明线没通（Pin2 应接模块 TX）
 *      ③ rx_bytes 在涨但 sentences 不涨 —— 切句没触发：模块输出没换行，
 *         或者波特率不对导致收到乱码（乱码里没有 \r\n）
 *      ④ sentences 涨但 unknown 涨 —— 词表没命中：模块输出的词不在
 *         voice.c 的 k_words[] 里，加词或改用 FRAME 模式
 *
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#include "voice_uart.h"

#include "app_config.h"
#include "board_pins.h"
#include "port_manager.h"
#include "voice.h"

#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "voice_uart";

/* 用 UART1：UART0 留给控制台（本板控制台虽走 USB-JTAG，但不占白不占） */
static const uart_port_t k_uart = UART_NUM_1;

static bool               s_run;
static bool               s_ready;
static TaskHandle_t       s_task;
static voice_uart_stats_t s_st;

/* TEXT 模式的组句缓冲 */
static char   s_line[VOICE_UART_BUF];
static size_t s_len;

#if (VOICE_UART_PROTO == 1)
/* FRAME 模式的状态机 */
typedef enum {
    FS_HUNT = 0,   /* 找 AA */
    FS_H1,         /* 找 55 */
    FS_ID,         /* 收 ID */
    FS_CHK,        /* 收校验 */
} fs_t;

static fs_t    s_fs;
static uint8_t s_fid;
#endif

/* ───────── TEXT 模式 ───────── */

#if (VOICE_UART_PROTO == 0)

/**
 * @brief 把已攒的字节交付给词表匹配，然后清空缓冲
 * @note  尾部空白会被裁掉（有些模块会在词后补空格）。
 *        用 voice_inject() 而不是直接 app_cmd_submit()：
 *        这样"模块认的词"和"BLE 文本注入认的词"永远是同一张表。
 */
static void text_flush(void)
{
    if (s_len == 0) {
        return;
    }
    s_line[s_len] = '\0';

    while (s_len > 0) {
        const char c = s_line[s_len - 1];
        if (c != ' ' && c != '\t') {
            break;
        }
        s_line[--s_len] = '\0';
    }

    if (s_len > 0) {
        s_st.sentences++;
        if (voice_inject(s_line) == CMD_ACT_NONE) {
            s_st.unknown++;
        }
    }
    s_len = 0;
}

/**
 * @brief 逐字节喂入，遇行尾立即交付，遇缓冲满先交付再续
 * @param d 数据块
 * @param n 字节数
 */
static void text_feed(const uint8_t *d, int n)
{
    for (int i = 0; i < n; i++) {
        const uint8_t c = d[i];

        if (c == '\r' || c == '\n') {
            text_flush();
            continue;
        }
        /* 控制字符与 DEL 丢掉：模块常在帧尾补 0x00 填充，
         * 这些字节若留在句子里会让整词匹配失败。 */
        if (c < VOICE_CHAR_PRINT_MIN || c == VOICE_CHAR_DEL) {
            continue;
        }
        if (s_len >= sizeof(s_line) - 1) {
            text_flush();   /* 缓冲满：先交付已有的，别把整句憋死 */
        }
        s_line[s_len++] = (char)c;
    }
    s_line[s_len] = '\0';
}

/* ───────── FRAME 模式 ───────── */

#elif (VOICE_UART_PROTO == 1)

/**
 * @brief 按 ID 派发到词表
 * @param id 1-based 词表下标
 */
static void frame_dispatch(uint8_t id)
{
    const size_t cnt = voice_word_count();

    if (id == 0 || (size_t)id > cnt) {
        s_st.bad++;
        ESP_LOGW(TAG, "ID=%u 越界（有效 1~%u）", (unsigned)id, (unsigned)cnt);
        return;
    }

    const size_t idx = (size_t)(id - 1);
    cmd_act_t    act = CMD_ACT_NONE;
    voice_word_at(idx, NULL, &act);

    s_st.sentences++;
    voice_post_act(act, voice_word_cn(idx));
}

/**
 * @brief 逐字节跑 AA 55 ID CHK 状态机
 * @param d 数据块
 * @param n 字节数
 * @note  校验错只计数不报错刷屏：波特率不对时会连续错，
 *        每帧打一条日志会把控制台淹掉。
 */
static void frame_feed(const uint8_t *d, int n)
{
    for (int i = 0; i < n; i++) {
        const uint8_t c = d[i];

        switch (s_fs) {
        case FS_HUNT:
            if (c == VOICE_FRAME_H0) {
                s_fs = FS_H1;
            }
            break;

        case FS_H1:
            s_fs = (c == VOICE_FRAME_H1) ? FS_ID : FS_HUNT;
            break;

        case FS_ID:
            s_fid = c;
            s_fs  = FS_CHK;
            break;

        case FS_CHK: {
            const uint8_t sum = (uint8_t)(VOICE_FRAME_H0 + VOICE_FRAME_H1 + s_fid);
            s_fs = FS_HUNT;
            if (c == sum) {
                frame_dispatch(s_fid);
            } else {
                s_st.bad++;
            }
            break;
        }

        default:
            s_fs = FS_HUNT;
            break;
        }
    }
}

/** @brief 启动时打印 ID ↔ 词对照表，方便照着配模块 */
static void print_id_map(void)
{
    const size_t cnt = voice_word_count();
    ESP_LOGI(TAG, "ID ↔ 命令词对照表（ID 为十进制字节值，模块端按此下发）");
    for (size_t i = 0; i < cnt; i++) {
        ESP_LOGI(TAG, "  %2u = %s（%s）", (unsigned)(i + 1),
                 voice_word_cn(i), voice_word_py(i));
    }
}

#else
#error "VOICE_UART_PROTO 取值非法（只允许 0=TEXT / 1=FRAME）"
#endif

/* ───────── 协议无关的胶水 ───────── */

#if (VOICE_UART_PROTO == 0)
static void proto_feed(const uint8_t *d, int n) { text_feed(d, n); }
static void proto_idle(void) { text_flush(); }
#else
static void proto_feed(const uint8_t *d, int n) { frame_feed(d, n); }
static void proto_idle(void) { s_fs = FS_HUNT; }   /* 半帧丢弃，别跨句拼接 */
#endif

/**
 * @brief 接收任务：read 有数据就解析，读超时即认为"一句话结束"
 * @note  优先级 VOICE_TASK_PRIO=5，低于控制环的 6 ——
 *        串口解析慢一拍无所谓，但绝不能抢刹车。
 */
static void uart_task(void *arg)
{
    (void)arg;
    uint8_t chunk[VOICE_UART_CHUNK];

    while (s_run) {
        const int n = uart_read_bytes(k_uart, chunk, sizeof(chunk),
                                      pdMS_TO_TICKS(VOICE_UART_IDLE_MS));
        if (n > 0) {
            s_st.rx_bytes += (uint32_t)n;
            proto_feed(chunk, n);
        } else {
            proto_idle();
        }
    }

    s_task = NULL;
    vTaskDelete(NULL);
}

/* ───────── 对外接口 ───────── */

esp_err_t voice_uart_start(void)
{
    if (s_ready) {
        return ESP_OK;
    }
    if (VOICE_UART_PORT < 1 || VOICE_UART_PORT > PORT_COUNT) {
        ESP_LOGE(TAG, "VOICE_UART_PORT=%d 非法（应为 1~%d）",
                 VOICE_UART_PORT, PORT_COUNT);
        return ESP_ERR_INVALID_ARG;
    }

    const uint8_t rx_gpio = g_board_ports[VOICE_UART_PORT - 1].sig_gpio;

    /* ① 先把这个口从十口管理里摘出来。顺序不能反：
     *    UART 接管引脚之后，port_sig_release_all() 里任何 gpio_config()
     *    都会把引脚改回普通 GPIO，串口就再也收不到数据。 */
    port_manager_reserve(VOICE_UART_PORT, "语音模块 UART RX");

    /* ② 装驱动（只收不发，所以 tx_buffer_size = 0） */
    esp_err_t err = uart_driver_install(k_uart, VOICE_UART_BUF, 0, 0, NULL, 0);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_driver_install 失败（%s）", esp_err_to_name(err));
        return err;
    }

    const uart_config_t cfg = {
        .baud_rate  = VOICE_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,   /* RJ11 只给了 3 根线，没流控 */
        .source_clk = UART_SCLK_DEFAULT,
    };
    err = uart_param_config(k_uart, &cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_param_config 失败（%s）", esp_err_to_name(err));
        uart_driver_delete(k_uart);
        return err;
    }

    /* ③ 只配 RX：TX 保持悬空，既不占脚也不会误驱动模块 */
    err = uart_set_pin(k_uart, UART_PIN_NO_CHANGE, rx_gpio,
                       UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "uart_set_pin(GPIO%d) 失败（%s）", rx_gpio, esp_err_to_name(err));
        uart_driver_delete(k_uart);
        return err;
    }

    /* ④ 丢掉上电瞬间的噪声（模块启动时会吐一串乱码） */
    uart_flush_input(k_uart);

#if (VOICE_UART_PROTO == 1)
    print_id_map();
    ESP_LOGI(TAG, "J%d → GPIO%d，%d bps，FRAME 模式（AA 55 ID CHK）",
             VOICE_UART_PORT, rx_gpio, VOICE_UART_BAUD);
#else
    ESP_LOGI(TAG, "J%d → GPIO%d，%d bps，TEXT 模式（按行/空闲 %dms 切句）",
             VOICE_UART_PORT, rx_gpio, VOICE_UART_BAUD, VOICE_UART_IDLE_MS);
#endif

    /* ⑤ 起任务 */
    s_run = true;
    const BaseType_t ok = xTaskCreatePinnedToCore(uart_task, "voice_uart",
                                                  VOICE_UART_TASK_STACK, NULL,
                                                  VOICE_TASK_PRIO, &s_task, 0);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "接收任务创建失败（栈 %d）", VOICE_UART_TASK_STACK);
        s_run = false;
        uart_driver_delete(k_uart);
        return ESP_ERR_NO_MEM;
    }

    s_ready = true;
    return ESP_OK;
}

void voice_uart_stop(void)
{
    if (!s_ready) {
        return;
    }
    s_run = false;

    /* read 的超时是 VOICE_UART_IDLE_MS，任务最多这么久就会自行退出；
     * 这里按 ESP-SR 同款节奏等（每轮 50ms × 30 = 1.5s 上限）足够。 */
    for (int i = 0; i < VOICE_SR_STOP_WAIT_N && s_task != NULL; i++) {
        vTaskDelay(pdMS_TO_TICKS(VOICE_SR_STOP_STEP_MS));
    }

    uart_driver_delete(k_uart);
    s_ready = false;
}

bool voice_uart_ready(void)
{
    return s_ready;
}

void voice_uart_stats(voice_uart_stats_t *out)
{
    if (out == NULL) {
        return;
    }
    *out = s_st;
}
