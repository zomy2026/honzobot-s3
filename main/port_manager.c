/**
 * @file  port_manager.c
 * @brief 十口设备枚举 / 角色分配 / SIG 编码
 */
#include "port_manager.h"
#include "board_pins.h"
#include "app_config.h"
#include "bsp_i2c.h"
#include "drv_gray.h"
#include "drv_motor.h"
#include "drv_cam.h"

#include "driver/gpio.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <string.h>

static const char *TAG = "port";

#define PROBE_TIMEOUT_MS 5

static port_state_t s_ports[PORT_COUNT];
static uint8_t      s_role_port[ROLE_MAX];
static bool         s_role_locked[ROLE_MAX];   /* 手动指定的角色，自动分配不许覆盖 */
static int          s_scan_round;
static bool         s_force_scan;
static uint16_t     s_reserved_mask;   /* bit n-1 = Jn 被保留（不枚举、不碰 SIG） */
static uint32_t     s_next_scan_ms[PORT_COUNT];   /* 空口退避：下次允许探测的时刻 */
static uint32_t     s_backoff_ms[PORT_COUNT];     /* 当前退避档位，0=未退避 */
static int          s_online_last = -1;           /* 上次上报的在线口数（变化才打印） */

static int64_t now_ms(void) { return esp_timer_get_time() / 1000; }

esp_err_t port_manager_init(void)
{
    memset(s_ports, 0, sizeof(s_ports));
    memset(s_role_port, 0, sizeof(s_role_port));
    memset(s_role_locked, 0, sizeof(s_role_locked));
    for (int i = 0; i < PORT_COUNT; i++) {
        s_ports[i].port = (uint8_t)(i + 1);
        s_ports[i].type = MOD_NONE;
    }
    /* SIG 平时全部释放为输入（模块开漏自己发 ID 帧，主机别硬驱） */
    port_sig_release_all();

#if PORT_USE_SIG_ADDR_CODE
    /* D48 的地址自动分配：只有模块固件还是「靠 SIG 脉冲定址」那一版才需要。
     * D50 双 mux 后每口独立总线，模块用固定地址即可，所以默认关闭（见 app_config.h）。
     * 打开后上电会花 ≈370ms 拉十口 SIG，模块地址变成 0x60+(口-1)。 */
    port_sig_addr_code_all();
#endif

    ESP_LOGI(TAG, "十口管理初始化（J1~J6→0x70 / J7~J10→0x71，SIG 编码=%s）",
             PORT_USE_SIG_ADDR_CODE ? "开" : "关");
    return ESP_OK;
}

esp_err_t port_manager_reserve(uint8_t port, const char *why)
{
    if (port < 1 || port > PORT_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    s_reserved_mask |= (uint16_t)(1u << (port - 1));
    s_ports[port - 1].type = MOD_NONE;
    s_ports[port - 1].online = false;
    s_ports[port - 1].i2c_addr = 0;
    ESP_LOGI(TAG, "J%d 已保留给「%s」：不枚举 I²C、不驱动 SIG", port,
             (why != NULL) ? why : "?");
    return ESP_OK;
}

bool port_manager_is_reserved(uint8_t port)
{
    if (port < 1 || port > PORT_COUNT) {
        return false;
    }
    return (s_reserved_mask & (uint16_t)(1u << (port - 1))) != 0;
}

/* ───────── SIG ───────── */

static void sig_drive_low(uint8_t gpio)
{
    gpio_config_t c = {
        .pin_bit_mask = 1ULL << gpio,
        .mode         = GPIO_MODE_OUTPUT_OD,   /* 开漏：写 0 拉低，写 1 靠板上 10k 上拉 */
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&c);
    gpio_set_level(gpio, 0);
}

static void sig_drive_high(uint8_t gpio)
{
    gpio_set_level(gpio, 1);   /* 开漏输出 1 = 高阻 */
}

static void sig_release(uint8_t gpio)
{
    gpio_config_t c = {
        .pin_bit_mask = 1ULL << gpio,
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type    = GPIO_INTR_DISABLE,
    };
    gpio_config(&c);
}

void port_sig_release_all(void)
{
    for (int i = 0; i < PORT_COUNT; i++) {
        /* 保留口不能碰：它的引脚可能已被 UART 外设接管，
         * 这里一旦 gpio_config() 就会把 UART 功能顶掉。 */
        if (port_manager_is_reserved(g_board_ports[i].port)) {
            continue;
        }
        sig_release(g_board_ports[i].sig_gpio);
    }
}

void port_sig_addr_code_all(void)
{
    /* 并行：十口同时走前导，然后按口序号逐轮拉低，总时长 50+20+10×30 = 370ms */
    ESP_LOGI(TAG, "十口 SIG 地址编码（D48 时序，N=口序号）");

    for (int i = 0; i < PORT_COUNT; i++) {
        if (!port_manager_is_reserved(g_board_ports[i].port)) {
            sig_drive_low(g_board_ports[i].sig_gpio);
        }
    }
    vTaskDelay(pdMS_TO_TICKS(50));                     /* 前导 50ms（<120ms，不触发烧录） */

    for (int i = 0; i < PORT_COUNT; i++) {
        if (!port_manager_is_reserved(g_board_ports[i].port)) {
            sig_drive_high(g_board_ports[i].sig_gpio);
        }
    }
    vTaskDelay(pdMS_TO_TICKS(20));

    for (int n = 0; n < PORT_COUNT; n++) {
        /* 第 n 轮：口 1..n+1 都要拉低一次（第 k 个口共被拉低 k 次） */
        for (int k = 0; k <= n; k++) {
            if (port_manager_is_reserved(g_board_ports[k].port)) {
                continue;
            }
            sig_drive_low(g_board_ports[k].sig_gpio);
        }
        vTaskDelay(pdMS_TO_TICKS(10));
        for (int k = 0; k <= n; k++) {
            if (port_manager_is_reserved(g_board_ports[k].port)) {
                continue;
            }
            sig_drive_high(g_board_ports[k].sig_gpio);
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    port_sig_release_all();
}

void port_sig_addr_code(uint8_t port)
{
    if (port < 1 || port > PORT_COUNT) {
        return;
    }
    if (port_manager_is_reserved(port)) {
        return;   /* 保留口的 SIG 已被外设接管，不能驱动 */
    }
    uint8_t gpio = g_board_ports[port - 1].sig_gpio;
    int n = port;

    sig_drive_low(gpio);
    vTaskDelay(pdMS_TO_TICKS(50));
    sig_drive_high(gpio);
    vTaskDelay(pdMS_TO_TICKS(20));
    for (int i = 0; i < n; i++) {
        sig_drive_low(gpio);
        vTaskDelay(pdMS_TO_TICKS(10));
        sig_drive_high(gpio);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    sig_release(gpio);
}

void port_sig_bootloader(uint8_t port)
{
    if (port < 1 || port > PORT_COUNT) {
        return;
    }
    if (port_manager_is_reserved(port)) {
        /* 保留口挂的是非 I²C 设备（如语音模块），拉低会与模块 TX 打架 */
        ESP_LOGW(TAG, "J%d 是保留口，拒绝烧录态请求", port);
        return;
    }
    uint8_t gpio = g_board_ports[port - 1].sig_gpio;
    ESP_LOGW(TAG, "J%d 请求烧录态（SIG 低 350ms）", port);
    sig_drive_low(gpio);
    vTaskDelay(pdMS_TO_TICKS(350));    /* ≥300ms，与地址编码/重发 ID 区分（D48 §2.2） */
    sig_release(gpio);
}

/* ───────── 探测 ───────── */

static esp_err_t probe_motor_addr(uint8_t port, uint8_t *addr_out)
{
    /* D50 后模块可固定 0x60；兼容 D48 的 0x60+口-1，最多扫到 0x69 */
    uint8_t first = I2C_ADDR_MOTOR_BASE;
    uint8_t second = (uint8_t)(I2C_ADDR_MOTOR_BASE + (port - 1));
    for (int pass = 0; pass < 2; pass++) {
        uint8_t a = (pass == 0) ? first : second;
        if (pass == 1 && a == first) {
            continue;
        }
        if (!bsp_i2c_probe(port, a)) {
            continue;
        }
        if (motor_probe(port, a) == ESP_OK) {
            *addr_out = a;
            return ESP_OK;
        }
    }
    return ESP_ERR_NOT_FOUND;
}

static bool probe_port(port_state_t *st, bool full)
{
    uint8_t fw = 0, hw = 0, addr = 0;

    bsp_i2c_lock();

    /* 1) 灰度 */
    if (gray_probe(st->port, &fw, &hw) == ESP_OK) {
        st->type = MOD_GRAY;
        st->i2c_addr = I2C_ADDR_GRAY;
        st->fw_ver = fw;
        st->hw_ver = hw;
        st->online = true;
        st->fail_cnt = 0;
        st->last_seen_ms = (uint32_t)now_ms();
        bsp_i2c_unlock();
        return true;
    }

    if (!full && st->type == MOD_MOTOR) {
        /* 电机在线轻量校验：读 ID 即可 */
        if (motor_probe(st->port, st->i2c_addr) == ESP_OK) {
            st->online = true;
            st->fail_cnt = 0;
            st->last_seen_ms = (uint32_t)now_ms();
            bsp_i2c_unlock();
            return true;
        }
    }

    /* 2) 电机 / 码盘 */
    if (probe_motor_addr(st->port, &addr) == ESP_OK) {
        st->type = MOD_MOTOR;
        st->i2c_addr = addr;
        st->online = true;
        st->fail_cnt = 0;
        st->last_seen_ms = (uint32_t)now_ms();
        bsp_i2c_unlock();
        return true;
    }

    /* 3) 摄像头 */
    if (cam_probe(st->port) == ESP_OK) {
        st->type = MOD_CAM;
        st->i2c_addr = I2C_ADDR_CAM;
        st->online = true;
        st->fail_cnt = 0;
        st->last_seen_ms = (uint32_t)now_ms();
        bsp_i2c_unlock();
        return true;
    }

    bsp_i2c_unlock();

    /* 本轮没探到 */
    if (st->online) {
        if (++st->fail_cnt >= PORT_SCAN_RETRY) {
            ESP_LOGW(TAG, "J%d 掉线（原 %d）", st->port, st->type);
            st->online = false;
            st->type = MOD_NONE;
            st->i2c_addr = 0;
        }
    } else {
        st->type = MOD_NONE;
        st->i2c_addr = 0;
    }
    return false;
}

/* ───────── 角色分配 ───────── */

/* ★ 手动锁 s_role_locked[] 定义在文件头（init 里要清零） */

static bool role_kind_match(port_role_t role, const port_state_t *st)
{
    if (st == NULL || !st->online) {
        return false;
    }
    if (role >= ROLE_MOTOR_LF && role <= ROLE_MOTOR_RF) {
        return st->type == MOD_MOTOR;
    }
    if (role == ROLE_CAM) {
        return st->type == MOD_CAM;
    }
    return st->type == MOD_GRAY;
}

static void assign_defaults(void)
{
    bool used[PORT_COUNT + 1];
    memset(used, 0, sizeof(used));

    for (int r = 0; r < ROLE_MAX; r++) {
        if (s_role_port[r] != 0 && s_role_port[r] <= PORT_COUNT) {
            used[s_role_port[r]] = true;
        }
    }

    /* 1) 自动角色跟住硬件：口掉了就释放（锁定的不动，哪怕暂时掉线） */
    for (int r = 1; r < ROLE_MAX; r++) {
        uint8_t p = s_role_port[r];
        if (p == 0 || s_role_locked[r]) {
            continue;
        }
        if (!role_kind_match((port_role_t)r, port_manager_get(p))) {
            s_role_port[r] = 0;
            if (p <= PORT_COUNT) {
                used[p] = false;
            }
        }
    }

    /* 2) 电机四角色：按端口号升序补空 */
    static const port_role_t motor_role[4] = {
        ROLE_MOTOR_LF, ROLE_MOTOR_LR, ROLE_MOTOR_RR, ROLE_MOTOR_RF
    };
    for (int k = 0; k < 4; k++) {
        port_role_t r = motor_role[k];
        if (s_role_port[r] != 0) {
            continue;
        }
        for (int i = 1; i <= PORT_COUNT; i++) {
            if (used[i] || !role_kind_match(r, port_manager_get((uint8_t)i))) {
                continue;
            }
            s_role_port[r] = (uint8_t)i;
            used[i] = true;
            break;
        }
    }

    /* 3) 灰度主/辅 + 摄像头 */
    static const port_role_t gray_role[2] = { ROLE_GRAY_MAIN, ROLE_GRAY_AUX };
    for (int k = 0; k < 2; k++) {
        port_role_t r = gray_role[k];
        if (s_role_port[r] != 0) {
            continue;
        }
        for (int i = 1; i <= PORT_COUNT; i++) {
            if (used[i] || !role_kind_match(r, port_manager_get((uint8_t)i))) {
                continue;
            }
            s_role_port[r] = (uint8_t)i;
            used[i] = true;
            break;
        }
    }

    if (s_role_port[ROLE_CAM] == 0) {
        for (int i = 1; i <= PORT_COUNT; i++) {
            if (used[i] || !role_kind_match(ROLE_CAM, port_manager_get((uint8_t)i))) {
                continue;
            }
            s_role_port[ROLE_CAM] = (uint8_t)i;
            used[i] = true;
            break;
        }
    }
}

/* ───────── 对外 ───────── */

void port_manager_tick(void)
{
    s_scan_round++;
    bool full = s_force_scan || (s_scan_round % 5 == 0);
    s_force_scan = false;
    int64_t t = now_ms();

    for (int i = 0; i < PORT_COUNT; i++) {
        port_state_t *st = &s_ports[i];
        /* 保留口不枚举：它挂的不是 I²C 模块，探了只会白等超时 */
        if (port_manager_is_reserved(st->port)) {
            continue;
        }

        if (st->online) {
            /* 在线口：每轮轻量校验，每 5 轮一次全量确认（防类型换了） */
            probe_port(st, full);
            continue;
        }

        /* 空口：指数退避 1s→2s→4s（封顶 PORT_SCAN_BACKOFF_MAX_MS）。
         * 空口 NACK 是常态，每秒扫 4 个地址 × 10 个口纯属浪费总线时间；
         * 退避后热插拔最迟 4s 仍能被发现。 */
        if ((uint32_t)t < s_next_scan_ms[i]) {
            continue;
        }
        if (probe_port(st, true)) {
            s_backoff_ms[i] = 0;
            s_next_scan_ms[i] = 0;
        } else {
            uint32_t b = (s_backoff_ms[i] == 0) ? PORT_SCAN_PERIOD_MS : s_backoff_ms[i] * 2;
            if (b > PORT_SCAN_BACKOFF_MAX_MS) {
                b = PORT_SCAN_BACKOFF_MAX_MS;
            }
            s_backoff_ms[i] = b;
            s_next_scan_ms[i] = (uint32_t)t + b;
        }
    }

    /* 在线口数只在变化时打印一行，替代原来每个口每轮各自刷屏 */
    int online = 0;
    for (int i = 0; i < PORT_COUNT; i++) {
        if (s_ports[i].online) {
            online++;
        }
    }
    if (online != s_online_last) {
        s_online_last = online;
        ESP_LOGI(TAG, "在线口 %d/%d", online, PORT_COUNT);
    }

    /* 角色第一次分配 / 有变化时重算（简单起见每轮重算，成本极低） */
    assign_defaults();
}

void port_manager_rescan(void)
{
    s_force_scan = true;
    /* 清掉在线标记与退避，下一轮全量 */
    for (int i = 0; i < PORT_COUNT; i++) {
        s_ports[i].fail_cnt = 0;
        s_backoff_ms[i] = 0;
        s_next_scan_ms[i] = 0;
    }
    ESP_LOGI(TAG, "收到全量重扫请求");
}

const port_state_t *port_manager_get(uint8_t port)
{
    if (port < 1 || port > PORT_COUNT) {
        return NULL;
    }
    return &s_ports[port - 1];
}

uint8_t port_manager_find_role(port_role_t role)
{
    if (role <= ROLE_NONE || role >= ROLE_MAX) {
        return 0;
    }
    return s_role_port[role];
}

esp_err_t port_manager_set_role(uint8_t port, port_role_t role)
{
    if (port < 1 || port > PORT_COUNT || role >= ROLE_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    /* 一个角色只能绑一个口；先把旧占用清掉 */
    if (s_role_port[role] == port) {
        s_role_locked[role] = true;
        return ESP_OK;
    }
    for (int r = 1; r < ROLE_MAX; r++) {
        if (s_role_port[r] == port) {
            s_role_port[r] = 0;
            s_role_locked[r] = false;
        }
    }
    s_role_port[role] = port;
    s_role_locked[role] = true;      /* ★ 锁住，自动分配不再覆盖 */
    ESP_LOGI(TAG, "J%d → 角色 %d（已锁定，重启前不被自动分配覆盖）", port, role);
    return ESP_OK;
}

void port_manager_roles(uint8_t out_port_of_role[ROLE_MAX])
{
    memcpy(out_port_of_role, s_role_port, sizeof(s_role_port));
}

void port_manager_snapshot(port_state_t out[PORT_COUNT])
{
    if (out) {
        memcpy(out, s_ports, sizeof(s_ports));
    }
}

void port_manager_stats(uint8_t *gray_cnt, uint8_t *motor_cnt, uint8_t *cam_cnt)
{
    uint8_t g = 0, m = 0, c = 0;
    for (int i = 0; i < PORT_COUNT; i++) {
        if (!s_ports[i].online) {
            continue;
        }
        switch (s_ports[i].type) {
        case MOD_GRAY:  g++; break;
        case MOD_MOTOR: m++; break;
        case MOD_CAM:   c++; break;
        default: break;
        }
    }
    if (gray_cnt)  *gray_cnt = g;
    if (motor_cnt) *motor_cnt = m;
    if (cam_cnt)   *cam_cnt = c;
}
