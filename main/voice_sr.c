/**
 * @file  voice_sr.c
 * @brief ESP-SR MultiNet 中文命令词识别实现
 *
 * @details 数据流：
 *            bsp_audio_mic_read()  →  s_pcm（16k / 单声道 / int16）
 *              →  s_mn->detect()   →  ESP_MN_STATE_DETECTED
 *              →  voice_post_act() →  命令总线 → 控制任务
 *
 *          ★ 为什么不用 AFE（esp_afe_sr）：
 *            AFE 自带 AEC/NS/VAD，效果更好，但单麦最低配也要 739.7KB PSRAM
 *            （官方 benchmark：MR/SR/LOW_COST），本板 2MB 里再叠一个 MultiNet 装不下。
 *            所以这里直接把 PCM 喂给 MultiNet，靠它自身的鲁棒性；
 *            噪声环境下识别率会下降，实测后再决定要不要上 AFE（那时得升 PSRAM 型号）。
 *
 *          ★★ 模型可行性（2026-11-11 实测钉死，别再来一遍）：
 *            esp-sr v1.5.0 的 CHANGELOG 原文「Remove all MultiNet4 models」——
 *            MultiNet4 已整体删除，`esp_mn_handle_from_name()` 的注册表只剩
 *            mn5q8 / mn6 / mn7（已在 libmultinet.a 的 esp_mn_models.c.obj 里逐符号确认）。
 *            官方 PSRAM 占用：mn5q8=2310KB / mn6=4100KB / mn7=2920KB，**全部 > 本板 2MB**。
 *            ⇒ 本板要跑 ESP-SR 只能把 esp-sr 钉到 **v1.4.2**（最后一个带 MultiNet4 的版本），
 *              用 mn4q8_cn（1009KB）。用 v2.x 时下面的 PSRAM 预算检查会直接拦住并报清楚。
 *
 *          ★ 不使用唤醒词：见 voice_sr.h 的说明。命令词常开。
 *
 * @board  寻迹小车主板 (D51, 2026-11-04)
 */

#include "voice_sr.h"

#include "app_config.h"
#include "esp_log.h"

static const char *TAG = "voice_sr";

#if VOICE_SR_AVAILABLE

#include "bsp_audio.h"
#include "voice.h"

#include "esp_heap_caps.h"
#include "esp_mn_iface.h"
#include "esp_mn_models.h"
#include "esp_mn_speech_commands.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "model_path.h"

#include <inttypes.h>
#include <string.h>

/* MultiNet 的命令 id 从 1 开始，0 留空以便"无识别"判断 */
#define SR_ID_BASE      1
#define SR_MAX_WORDS    32

static esp_mn_iface_t     *s_mn;
static model_iface_data_t *s_model;
static int16_t            *s_pcm;
static int                 s_chunk;
static int                 s_id_cnt;
static cmd_act_t           s_id_act[SR_MAX_WORDS + 1];
static volatile bool       s_run;
static TaskHandle_t        s_task;

/* ───────── 模型的 PSRAM 需求表 ─────────
 * 数字全部来自 esp-sr 官方 benchmark（esp32s3 / MultiNet Resource Consumption），
 * 不是估算。建模型前先对一遍账，能提前拦住「create() 返回 NULL 却不知道为啥」。
 * 表里没有的型号按 SR_PSRAM_UNKNOWN_KB 处理（不拦，只提示）。
 */
#define SR_PSRAM_UNKNOWN_KB   0

typedef struct {
    const char *name;      /* 模型名前缀，esp_srmodel_filter 返回的就是这个 */
    uint32_t    psram_kb;  /* 官方 PSRAM 占用 */
} sr_mem_req_t;

static const sr_mem_req_t k_mem_req[] = {
    { "mn7_cn",   2920 },
    { "mn6_cn",   4100 },
    { "mn5q8_cn", 2310 },
    { "mn4q8_cn", 1009 },
    { "mn4_cn",   1866 },
};

/**
 * @brief 按官方数据核对模型能不能装进本板 PSRAM
 * @param name esp_srmodel_filter() 选出来的模型名
 * @return true = 装得下（或查不到数据，交由 create() 决定）
 * @note  只做判断与日志，不改任何状态；失败原因必须能让现场一眼看懂。
 */
static bool check_psram_budget(const char *name)
{
    uint32_t need_kb = SR_PSRAM_UNKNOWN_KB;
    for (size_t i = 0; i < sizeof(k_mem_req) / sizeof(k_mem_req[0]); i++) {
        if (strstr(name, k_mem_req[i].name) != NULL) {
            need_kb = k_mem_req[i].psram_kb;
            break;
        }
    }

    uint32_t free_kb = (uint32_t)(heap_caps_get_free_size(MALLOC_CAP_SPIRAM) / 1024);

    if (need_kb == SR_PSRAM_UNKNOWN_KB) {
        ESP_LOGW(TAG, "模型 %s 不在已知表内，PSRAM 余量 %" PRIu32 "KB 请自行确认", name, free_kb);
        return true;
    }

    ESP_LOGI(TAG, "模型 %s 需要 PSRAM %" PRIu32 "KB，当前可用 %" PRIu32 "KB",
             name, need_kb, free_kb);

    if (free_kb < need_kb) {
        ESP_LOGE(TAG, "PSRAM 不够：差 %" PRIu32 "KB —— 本板 PSRAM 只有 2MB，"
                      "mn5q8/mn6/mn7 都装不下；要跑 ESP-SR 必须把组件钉到 v1.4.2 用 mn4q8_cn",
                 need_kb - free_kb);
        return false;
    }
    return true;
}

/**
 * @brief 把 voice.c 的词表注册进 MultiNet
 * @return 成功注册的条数
 * @note  词表只有一份（voice.c 的 k_words[]），这里遍历注册，
 *        所以"文本注入认识哪些词"和"麦克风认识哪些词"永远一致。
 */
static int register_commands(void)
{
    esp_mn_commands_clear();
    s_id_cnt = 0;

    const size_t n = voice_word_count();
    for (size_t i = 0; i < n && s_id_cnt < SR_MAX_WORDS; i++) {
        const char *py = NULL;
        cmd_act_t   act = CMD_ACT_NONE;
        if (!voice_word_at(i, &py, &act) || py == NULL || act == CMD_ACT_NONE) {
            continue;
        }
        const int id = SR_ID_BASE + s_id_cnt;
        esp_err_t err = esp_mn_commands_add(id, py);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "注册「%s」失败: %s（跳过）", py, esp_err_to_name(err));
            continue;
        }
        s_id_act[id] = act;
        s_id_cnt++;
        ESP_LOGD(TAG, "  命令词 #%d  %-16s → %s", id, py, app_cmd_act_name(act));
    }

    /* update() 返回加不进模型的词（拼音不合法 / 词表太长 / 重复） */
    esp_mn_error_t *errs = esp_mn_commands_update();
    if (errs != NULL && errs->num > 0) {
        ESP_LOGW(TAG, "有 %d 条命令词未能加入模型：", errs->num);
        for (int i = 0; i < errs->num; i++) {
            ESP_LOGW(TAG, "  「%s」", errs->phrases[i]->string);
        }
    }
    return s_id_cnt;
}

/** 识别任务：读 PCM → detect → 命中就回传动作 */
static void sr_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "识别任务启动：每块 %d 点（%.0f ms）",
             s_chunk, 1000.0f * (float)s_chunk / (float)AUDIO_SAMPLE_RATE_HZ);

    while (s_run) {
        esp_err_t err = bsp_audio_mic_read(s_pcm, (size_t)s_chunk, AUDIO_MIC_READ_MS);
        if (err != ESP_OK) {
            /* 读超时是正常的（I²S DMA 偶尔断流），继续等；连续失败由 bsp 层打印 */
            continue;
        }

        esp_mn_state_t st = s_mn->detect(s_model, s_pcm);
        if (st != ESP_MN_STATE_DETECTED) {
            continue;
        }

        esp_mn_results_t *res = s_mn->get_results(s_model);
        if (res != NULL && res->num > 0) {
            const int id = res->command_id[0];
            if (id > 0 && id <= SR_MAX_WORDS && s_id_act[id] != CMD_ACT_NONE) {
                ESP_LOGI(TAG, "识别结果：id=%d prob=%.2f raw=\"%s\"",
                         id, (double)res->prob[0], res->raw_string);
                voice_post_act(s_id_act[id], res->raw_string);
            } else {
                ESP_LOGW(TAG, "识别到未知 id=%d（未注册？）", id);
            }
        }
        /* 清状态：否则同一句话会被重复判定为 DETECTED */
        s_mn->clean(s_model);
    }

    ESP_LOGI(TAG, "识别任务退出");
    s_task = NULL;
    vTaskDelete(NULL);
}

/**
 * @brief 打开模型实例：分区 → 选型号 → 内存账 → create → 校验采样率与块大小
 * @return ESP_OK 成功；其他为具体失败原因
 * @note  成功时 s_mn / s_model / s_chunk 均有效；任何失败路径都保证不留半开实例，
 *        调用方不用再做清理。
 */
static esp_err_t sr_open_model(void)
{
    /* ① 从 model 分区找模型。分区表必须有 model（partitions.csv） */
    srmodel_list_t *models = esp_srmodel_init("model");
    if (models == NULL) {
        ESP_LOGE(TAG, "模型分区 \"model\" 打不开 —— 检查 partitions.csv 是否有 model 分区、"
                      "以及是否把 srmodels.bin 烧进了该分区（tools/make_srmodels.py 产出）");
        return ESP_ERR_NOT_FOUND;
    }

    /* ② 按关键词筛中文命令词模型。★ 不硬编码名字：
     *    分区里放哪个就用哪个，换模型不用改代码。 */
    char *mn_name = esp_srmodel_filter(models, ESP_MN_PREFIX, ESP_MN_CHINESE);
    if (mn_name == NULL) {
        ESP_LOGE(TAG, "model 分区里没有中文 MultiNet 模型");
        return ESP_ERR_NOT_FOUND;
    }

    /* ③ 先算内存账：装不下就别进 create()，否则只会得到一句 NO_MEM 查不出原因 */
    if (!check_psram_budget(mn_name)) {
        return ESP_ERR_NO_MEM;
    }

    /* ④ 建模型实例。超时窗口见 VOICE_SR_TIMEOUT_MS */
    s_mn = esp_mn_handle_from_name(mn_name);
    if (s_mn == NULL) {
        ESP_LOGE(TAG, "esp_mn_handle_from_name(\"%s\") 失败 —— 该型号不在本版 esp-sr 的"
                      "注册表里（v1.5.0 起已删除 MultiNet4）", mn_name);
        return ESP_ERR_NOT_SUPPORTED;
    }
    s_model = s_mn->create(mn_name, VOICE_SR_TIMEOUT_MS);
    if (s_model == NULL) {
        ESP_LOGE(TAG, "模型创建失败 —— 多为 PSRAM 不足，见上一条 PSRAM 预算日志");
        s_mn = NULL;
        return ESP_ERR_NO_MEM;
    }

    /* ⑤ 采样率必须与 I²S 一致，否则识别率归零（这是最容易忽略的坑） */
    const int sr_rate = s_mn->get_samp_rate(s_model);
    s_chunk = s_mn->get_samp_chunksize(s_model);
    if (sr_rate != AUDIO_SAMPLE_RATE_HZ || s_chunk <= 0) {
        ESP_LOGE(TAG, "模型参数不匹配：%dHz / 块 %d 点（音频 %dHz）",
                 sr_rate, s_chunk, AUDIO_SAMPLE_RATE_HZ);
        s_mn->destroy(s_model);
        s_model = NULL;
        s_mn = NULL;
        return ESP_ERR_INVALID_STATE;
    }
    return ESP_OK;
}

/**
 * @brief 释放模型与音频缓冲（幂等，可在任意失败路径调用）
 */
static void sr_close_model(void)
{
    if (s_pcm != NULL) {
        heap_caps_free(s_pcm);
        s_pcm = NULL;
    }
    if (s_model != NULL) {
        s_mn->destroy(s_model);
        s_model = NULL;
    }
    s_mn = NULL;
    s_chunk = 0;
}

esp_err_t voice_sr_start(void)
{
    if (s_model != NULL) {
        return ESP_OK;
    }

    if (!bsp_audio_ready()) {
        ESP_LOGE(TAG, "音频通路未就绪（bsp_audio_init 失败），无法启动识别");
        return ESP_ERR_INVALID_STATE;
    }

    esp_err_t err = sr_open_model();
    if (err != ESP_OK) {
        return err;
    }

    /* ⑥ 音频缓冲放内部 RAM（每块只有 1~2KB，但要求低延迟、不能被 PSRAM 拖慢） */
    s_pcm = (int16_t *)heap_caps_malloc((size_t)s_chunk * sizeof(int16_t), MALLOC_CAP_INTERNAL);
    if (s_pcm == NULL) {
        ESP_LOGE(TAG, "音频缓冲分配失败（%d 点）", s_chunk);
        sr_close_model();
        return ESP_ERR_NO_MEM;
    }

    /* ⑦ 注册命令词（词表来自 voice.c，单一来源） */
    const int cnt = register_commands();
    if (cnt == 0) {
        ESP_LOGE(TAG, "没有成功注册任何命令词，识别无意义，放弃启动");
        sr_close_model();
        return ESP_ERR_INVALID_STATE;
    }
    s_mn->print_active_speech_commands(s_model);

    /* ⑧ 起任务：优先级低于控制任务（5 < 6），识别慢一拍也不能抢刹车 */
    s_run = true;
    BaseType_t ok = xTaskCreatePinnedToCore(sr_task, "voice_sr", VOICE_TASK_STACK,
                                            NULL, VOICE_TASK_PRIO, &s_task, 0);
    if (ok != pdPASS) {
        ESP_LOGE(TAG, "识别任务创建失败（栈 %d）", VOICE_TASK_STACK);
        s_run = false;
        sr_close_model();
        return ESP_ERR_NO_MEM;
    }

    ESP_LOGI(TAG, "ESP-SR 就绪：%d 条命令词，常开不设唤醒词", cnt);
    return ESP_OK;
}

void voice_sr_stop(void)
{
    s_run = false;
    /* 任务在下一次 mic_read 超时后自行退出；这里最多等 VOICE_SR_STOP_WAIT_N 轮 */
    for (int i = 0; i < VOICE_SR_STOP_WAIT_N && s_task != NULL; i++) {
        vTaskDelay(pdMS_TO_TICKS(VOICE_SR_STOP_STEP_MS));
    }
    sr_close_model();
}

bool voice_sr_ready(void)
{
    return s_model != NULL;
}

#else /* ───────── 未安装 esp-sr 组件 ───────── */

esp_err_t voice_sr_start(void)
{
    ESP_LOGW(TAG, "本固件未链接 esp-sr 组件 → 无离线语音识别");
    ESP_LOGW(TAG, "启用方法：idf.py add-dependency \"espressif/esp-sr^2.1.5\" 后重编");
    ESP_LOGW(TAG, "在启用之前，可用 BLE 命令 `VOICE 停` 验证整条控制链");
    return ESP_ERR_NOT_SUPPORTED;
}

void voice_sr_stop(void)
{
}

bool voice_sr_ready(void)
{
    return false;
}

#endif /* VOICE_SR_AVAILABLE */
