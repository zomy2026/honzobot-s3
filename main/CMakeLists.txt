# 语音识别组件 esp-sr 是**可选**的：
#   装了就链接真引擎（voice_sr.c 走 VOICE_SR_AVAILABLE 分支）
#   没装就不链接，voice_sr.h 的 __has_include 自动降级 STUB（BLE 文本注入照常可用）
# 这样一份工程既能做「快速编译验证」，也能做「带模型的全量编译」。
#
# 目录：ESP-IDF 托管组件放在 managed_components/（idf.py add-dependency 的默认位置），
#       PlatformIO 只扫 components/，所以两种都认。
# 名字：托管组件的组件名带 Espressif 前缀（espressif__esp-sr），
#       和 esp-sr 内部引用 espressif__esp-dsp 的写法保持一致。
set(HZB_SR_FOUND FALSE)
foreach(sr_dir "managed_components/espressif__esp-sr" "components/espressif__esp-sr")
    if(EXISTS "${CMAKE_CURRENT_LIST_DIR}/../${sr_dir}")
        set(HZB_SR_FOUND TRUE)
    endif()
endforeach()

set(HZB_REQUIRES
    driver
    esp_lcd
    esp_adc
    esp_timer
    nvs_flash
    bt
    esp_wifi
    esp_netif
    esp_http_client
    esp_https_ota          # ★ 2026-11-24 WiFi OTA：官方 esp_https_ota 组件
    app_update             # ★ esp_https_ota 内部写分区依赖 esp_ota_*
    esp_codec_dev          # ★ 2026-11-22 官方音频组件接管 ES8311（照 xiaozhi-esp32）
)

if(HZB_SR_FOUND)
    list(APPEND HZB_REQUIRES espressif__esp-sr)
    message(STATUS "[hzb] esp-sr found -> speech recognition uses real engine")
else()
    message(STATUS "[hzb] esp-sr not found -> speech recognition falls back to STUB")
endif()

idf_component_register(
    SRCS
        "main.c"
        "ble_ota.c"
        # "ota_update.c"  2026-11-23 恢复 proj8 共存架构，纯 OTA 模式模块不用
        "app_cmd.c"
        "board_pins.c"
        "bsp_power.c"
        "bsp_i2c.c"
        "bsp_io.c"
        "bsp_audio.c"
        "drv_gray.c"
        "drv_motor.c"
        "drv_cam.c"
        "drv_touch.c"
        "ui_gt911_cfg.c"
        "port_manager.c"
        "line_follow.c"
        "voice.c"
        "voice_clips.c"
        "voice_kws.c"
        "kws_dsp.c"
        "voice_sr.c"
        "voice_uart.c"
        "wifi_sta.c"
        "wifi_ota.c"           # ★ 2026-11-24 WiFi OTA（电脑HTTP服务、板子拉取）
        "wifi_prov.c"          # ★ v0.29.0 扫码配网（SoftAP+DNS劫持+手写HTTP，lwip socket省flash）
        "ui.c"
        "ui_prog.c"
        "ui_pages.c"           # ★ v0.3.0 新页面：遥控/摄像头/AI对话
        "ui_boot_logo.c"
        "ui_font.c"
        "ui_font_cn.c"
        "ui_font_big.c"        # ★ v0.3.25 24px 大字粗体（主页主按钮 + Dock「AI」）
        "ui_font_ascii.c"
        "proto.c"
        "ble_link.c"
        "crc16.c"
    INCLUDE_DIRS "."
    REQUIRES ${HZB_REQUIRES}
)
