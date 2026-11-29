/**
 * @file  bsp_i2c.c
 * @brief 主 I²C + 双 TCA9548A（U4 0x70 / U16 0x71）
 */
#include "bsp_i2c.h"
#include "board_pins.h"
#include "app_config.h"

#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "rom/ets_sys.h"

static const char *TAG = "i2c";

/* ★ 为什么要把 IDF 的 i2c.master 日志整个关掉（2026-11-11 上板实测）：
 *   `i2c_master_probe()` 每遇到一次 NACK，IDF 就打 3 行 **E 级** 日志。
 *   本板十个口空着时，一轮全量扫描 = 10 口 × 4 个地址 = 40 次 NACK ≈ 120 行，
 *   而扫描周期是 1s —— 日志两秒就被淹掉，真正的错误反而看不见。
 *   空口 NACK 是**正常现象**（没插模块），不是故障。
 *   所以：关掉该 tag，改由本文件按 I2C_ERR_LOG_GAP_MS 节流上报真实传输错误。 */
static void silence_idf_i2c_log(void)
{
    esp_log_level_set("i2c.master", ESP_LOG_NONE);
}

/* 节流上报：同一类传输错误 2s 内只报一次，避免慢速重试时又变成刷屏 */
static void report_xfer_err(const char *what, uint8_t addr7, esp_err_t err)
{
    /* ★ 从机不应答（NACK）是「这个口没插模块」的正常表现，不是故障。
     *   十口轮询扫描时每个空口都会来一次，所以降到 DEBUG（默认日志看不到）；
     *   排查时把日志级别调到 DEBUG 或发 `VSTAT` 看统计即可。
     *   真正的异常（超时 / 参数错 / 总线状态错）才按 I2C_ERR_LOG_GAP_MS 节流报 WARN。 */
    if (err == ESP_ERR_INVALID_RESPONSE) {
        ESP_LOGD(TAG, "%s 0x%02X 无应答（口上没模块，正常）", what, addr7);
        return;
    }

    static int64_t s_last_ms;
    int64_t t = esp_timer_get_time() / 1000;
    if (s_last_ms != 0 && (t - s_last_ms) < I2C_ERR_LOG_GAP_MS) {
        return;
    }
    s_last_ms = t;
    ESP_LOGW(TAG, "%s 0x%02X 失败: %s（%dms 内同类不再重复）",
             what, addr7, esp_err_to_name(err), I2C_ERR_LOG_GAP_MS);
}

static i2c_master_bus_handle_t  s_bus;
static i2c_master_dev_handle_t  s_mux[2];      /* [0]=0x70, [1]=0x71 */
static SemaphoreHandle_t        s_lock;
static int                      s_cur_port = -1;

/* 设备句柄缓存：同地址只建一次（i2c_master_bus 不允许同地址重复 add）
 * 上限算过：2 片 mux(0x70/0x71) + 灰度(0x5D) + 摄像头(0x3C)
 *          + 触摸(0x14) + ES8311(0x18) + 电机 0x60~0x69 十个 = 16，留 4 个余量 */
#define DEV_CACHE_MAX 20
typedef struct {
    uint8_t                addr;
    uint32_t               hz;
    i2c_master_dev_handle_t h;
} dev_cache_t;
static dev_cache_t s_devs[DEV_CACHE_MAX];
static int         s_dev_cnt;

static i2c_master_dev_handle_t get_dev(uint8_t addr7, uint32_t hz)
{
    for (int i = 0; i < s_dev_cnt; i++) {
        if (s_devs[i].addr == addr7) {
            return s_devs[i].h;
        }
    }
    if (s_dev_cnt >= DEV_CACHE_MAX) {
        ESP_LOGE(TAG, "设备句柄缓存已满");
        return NULL;
    }
    i2c_device_config_t cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address  = addr7,
        .scl_speed_hz    = hz,
    };
    i2c_master_dev_handle_t h = NULL;
    esp_err_t err = i2c_master_bus_add_device(s_bus, &cfg, &h);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "add_device 0x%02X 失败: %s", addr7, esp_err_to_name(err));
        return NULL;
    }
    s_devs[s_dev_cnt].addr = addr7;
    s_devs[s_dev_cnt].hz   = hz;
    s_devs[s_dev_cnt].h    = h;
    s_dev_cnt++;
    return h;
}

/* 按地址定速率：电机 PY32 从机保守 100k，GT911 触摸 100k，摄像头 400k，其余 400k */
static uint32_t freq_for(uint8_t addr7)
{
    if (addr7 >= I2C_ADDR_MOTOR_BASE && addr7 <= 0x69) {
        return I2C_FREQ_MOTOR_HZ;
    }
    if (addr7 == I2C_ADDR_CAM) {
        return I2C_FREQ_CAM_HZ;
    }
    /* ★ 2026-11-13 19:05：GT911 走 100k。规格书 §6.1「建议通讯速度 400Kbps 或以下」，
     *   400k 是上限不是推荐值；触摸 FPC 是长排线 + 经过座子，边沿本来就钝，
     *   卡在上限上读 41 字节长时间事务最容易出「传输成功但数据是 0」的软错。
     *   触摸 40Hz 轮询、每次 41 字节，100k 下 ~4ms，完全够用。 */
    if (addr7 == I2C_ADDR_GT911) {
        return 100000;
    }
    return I2C_FREQ_GRAY_HZ;
}

static esp_err_t mux_write(int idx, uint8_t mask)
{
    if (idx < 0 || idx > 1 || s_mux[idx] == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    /* TCA9548A 无寄存器地址：直接写 1 字节控制字，bit n = 通道 n */
    return i2c_master_transmit(s_mux[idx], &mask, 1, I2C_TIMEOUT_MS);
}

esp_err_t bsp_i2c_init(void)
{
    silence_idf_i2c_log();

    s_lock = xSemaphoreCreateMutex();
    configASSERT(s_lock);

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port          = I2C_NUM_0,
        .sda_io_num        = PIN_I2C_SDA,
        .scl_io_num        = PIN_I2C_SCL,
        .clk_source        = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = false,  /* 板上 R42/R43 4.7k 已有 */
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_bus));

    /* 两片 mux 都按 400k 挂上 */
    const uint8_t mux_addr[2] = { MUX_U4_ADDR, MUX_U16_ADDR };
    for (int i = 0; i < 2; i++) {
        s_mux[i] = get_dev(mux_addr[i], I2C_MASTER_FREQ_HZ);
        if (s_mux[i] == NULL) {
            ESP_LOGW(TAG, "mux 0x%02X 未挂上（板上是否贴片？）", mux_addr[i]);
        }
    }

    /* 上电默认全断，显式写一次 */
    mux_write(0, 0x00);
    mux_write(1, 0x00);
    s_cur_port = -1;

    ESP_LOGI(TAG, "I²C 主总线就绪 SCL=GPIO%d SDA=GPIO%d @%dkHz",
             PIN_I2C_SCL, PIN_I2C_SDA, I2C_MASTER_FREQ_HZ / 1000);
    return ESP_OK;
}

esp_err_t bsp_i2c_select_port(uint8_t port)
{
    if (port < 1 || port > PORT_COUNT) {
        return ESP_ERR_INVALID_ARG;
    }
    if (s_cur_port == port) {
        return ESP_OK;
    }

    const board_port_map_t *m = &g_board_ports[port - 1];
    int idx = (m->mux_addr == MUX_U16_ADDR) ? 1 : 0;

    /* 先把两片都关掉：防止另一片残留通道与本口同地址设备同时上线 */
    esp_err_t err = mux_write(1 - idx, 0x00);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "关另一片 mux 失败: %s", esp_err_to_name(err));
    }
    err = mux_write(idx, (uint8_t)(1u << m->mux_ch));
    if (err != ESP_OK) {
        s_cur_port = -1;
        return err;
    }
    ets_delay_us(I2C_MUX_SETTLE_US);
    s_cur_port = port;
    return ESP_OK;
}

esp_err_t bsp_i2c_mux_all_off(void)
{
    mux_write(0, 0x00);
    mux_write(1, 0x00);
    s_cur_port = -1;
    return ESP_OK;
}

bool bsp_i2c_current_port(uint8_t *port_out)
{
    if (s_cur_port < 0) {
        return false;
    }
    if (port_out) {
        *port_out = (uint8_t)s_cur_port;
    }
    return true;
}

bool bsp_i2c_probe(uint8_t port, uint8_t addr7)
{
    if (bsp_i2c_select_port(port) != ESP_OK) {
        return false;
    }
    return i2c_master_probe(s_bus, addr7, I2C_TIMEOUT_MS) == ESP_OK;
}

esp_err_t bsp_i2c_read_reg(uint8_t port, uint8_t addr7, uint8_t reg, uint8_t *buf, uint16_t len)
{
    esp_err_t err = bsp_i2c_select_port(port);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "切到 J%u 失败: %s", (unsigned)port, esp_err_to_name(err));
        return err;
    }
    i2c_master_dev_handle_t dev = get_dev(addr7, freq_for(addr7));
    if (dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    err = i2c_master_transmit_receive(dev, &reg, 1, buf, len, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        report_xfer_err("读寄存器", addr7, err);
    }
    return err;
}

esp_err_t bsp_i2c_write_reg(uint8_t port, uint8_t addr7, uint8_t reg, const uint8_t *buf, uint16_t len)
{
    esp_err_t err = bsp_i2c_select_port(port);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "切到 J%u 失败: %s", (unsigned)port, esp_err_to_name(err));
        return err;
    }
    i2c_master_dev_handle_t dev = get_dev(addr7, freq_for(addr7));
    if (dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t tmp[16];
    if (len + 1 > sizeof(tmp)) {
        return ESP_ERR_INVALID_SIZE;
    }
    tmp[0] = reg;
    for (uint16_t i = 0; i < len; i++) {
        tmp[i + 1] = buf[i];
    }
    err = i2c_master_transmit(dev, tmp, len + 1, I2C_TIMEOUT_MS);
    if (err != ESP_OK) {
        report_xfer_err("写寄存器", addr7, err);
    }
    return err;
}

esp_err_t bsp_i2c_write_byte(uint8_t port, uint8_t addr7, uint8_t reg, uint8_t val)
{
    return bsp_i2c_write_reg(port, addr7, reg, &val, 1);
}

esp_err_t bsp_i2c_read_byte(uint8_t port, uint8_t addr7, uint8_t reg, uint8_t *val)
{
    return bsp_i2c_read_reg(port, addr7, reg, val, 1);
}

esp_err_t bsp_i2c_recover(uint8_t port)
{
    ESP_LOGW(TAG, "J%d 总线恢复", port);
    /* 先选到该口，复位才作用在正确的段上 */
    bsp_i2c_select_port(port);
    esp_err_t err = i2c_master_bus_reset(s_bus);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "bus_reset 失败: %s", esp_err_to_name(err));
    }
    s_cur_port = -1;                 /* 复位后 mux 回到全断 */
    return bsp_i2c_select_port(port);
}

void bsp_i2c_lock(void)
{
    if (s_lock) {
        xSemaphoreTake(s_lock, portMAX_DELAY);
    }
}

void bsp_i2c_unlock(void)
{
    if (s_lock) {
        xSemaphoreGive(s_lock);
    }
}

/* ───────── 主总线直连设备（ES8311 / GT911）─────────
 * 与带 port 的接口的唯一区别：**不切 mux**。
 * TCA9548A 只隔离下游，上游主干上的器件始终可达；
 * 关掉通道反而会让下游模块从主干上脱落，对我们无影响。 */

esp_err_t bsp_i2c_main_write_byte(uint8_t addr7, uint8_t reg, uint8_t val)
{
    i2c_master_dev_handle_t dev = get_dev(addr7, freq_for(addr7));
    if (dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(dev, buf, sizeof(buf), I2C_TIMEOUT_MS);
}

esp_err_t bsp_i2c_main_read_byte(uint8_t addr7, uint8_t reg, uint8_t *val)
{
    if (val == NULL) {
        return ESP_ERR_INVALID_ARG;
    }
    i2c_master_dev_handle_t dev = get_dev(addr7, freq_for(addr7));
    if (dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    return i2c_master_transmit_receive(dev, &reg, 1, val, 1, I2C_TIMEOUT_MS);
}

bool bsp_i2c_main_probe(uint8_t addr7)
{
    if (s_bus == NULL) {
        return false;
    }
    return i2c_master_probe(s_bus, addr7, I2C_TIMEOUT_MS) == ESP_OK;
}

void *bsp_i2c_main_bus_handle(void)
{
    return (void *)s_bus;
}

/* ───────── 16 位寄存器地址（GT911 触摸专用） ─────────
 * GT911 / 多数触摸 IC 的寄存器地址是 16 位（0x8140 产品 ID、0x814E 状态、
 * 0x8150 坐标），上面那两个 8 位接口用不了 —— 地址会被截断成 0x40/0x4E。
 * I²C 时序：START + addr+W + reg_hi + reg_lo + (repeated START + addr+R + data...) */

esp_err_t bsp_i2c_main_read16(uint8_t addr7, uint16_t reg, uint8_t *buf, size_t len)
{
    if (buf == NULL || len == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    i2c_master_dev_handle_t dev = get_dev(addr7, freq_for(addr7));
    if (dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t ra[2] = { (uint8_t)(reg >> 8), (uint8_t)(reg & 0xFF) };
    return i2c_master_transmit_receive(dev, ra, sizeof(ra), buf, len, I2C_TIMEOUT_MS);
}

/* 长块写：GT911 配置表一次要写 186 字节，上面那个 10 字节栈缓冲装不下 */
esp_err_t bsp_i2c_main_write16_long(uint8_t addr7, uint16_t reg,
                                    const uint8_t *buf, size_t len)
{
    if (buf == NULL || len == 0 || len > 200) {
        return ESP_ERR_INVALID_SIZE;
    }
    i2c_master_dev_handle_t dev = get_dev(addr7, freq_for(addr7));
    if (dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    static uint8_t tmp[202];
    tmp[0] = (uint8_t)(reg >> 8);
    tmp[1] = (uint8_t)(reg & 0xFF);
    memcpy(&tmp[2], buf, len);
    return i2c_master_transmit(dev, tmp, 2 + len, I2C_TIMEOUT_MS * 4);
}

esp_err_t bsp_i2c_main_write16(uint8_t addr7, uint16_t reg,
                               const uint8_t *buf, size_t len)
{
    i2c_master_dev_handle_t dev = get_dev(addr7, freq_for(addr7));
    if (dev == NULL) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t tmp[2 + 8];
    if (len > sizeof(tmp) - 2) {
        return ESP_ERR_INVALID_SIZE;
    }
    tmp[0] = (uint8_t)(reg >> 8);
    tmp[1] = (uint8_t)(reg & 0xFF);
    if (buf != NULL && len > 0) {
        memcpy(&tmp[2], buf, len);
    }
    return i2c_master_transmit(dev, tmp, 2 + len, I2C_TIMEOUT_MS);
}
