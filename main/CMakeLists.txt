# H-500 main component CMakeLists.txt
# Layered layout (from h500项目讨论3.md — Five-Tier Architecture Model):
#
#   L5 main.c        — entry point
#   L1 apps/         — h500_app, diag_mgr, ota_mgr, ai_detector
#   L2 services/     — audio_service, rs422_service, device_mgr, aec_processor
#   L3 algo/         — adpcm_codec, h500_volume (resample 改用 ADF esp_resample)
#   L4 hal/          — gpio, adc, i2s, uart HAL (driver abstraction)
#   utils/           — common: log, error, config, watchdog, ringbuf
#   drivers/         — board peripherals: LED, button, power
#   include/         — global headers shared by all layers: h5xx_config.h

set(SOURCES
    "main.c"

    "apps/h500_app.c"
    "apps/diag_mgr.c"
    "apps/ota_mgr.c"
    "apps/wifi_ota_mgr.c"
    "apps/ai_detector.c"
    "apps/ai_feature.c"        # [DSCNN-LAND-0929] 96x40 logmel 冻结 ABI 前端
    "apps/dscnn_engine.cc"     # [DSCNN-LAND-0929] TFLM 1.3.7 INT8 推理引擎
    "apps/dscnn_model.cc"      # [DSCNN-LAND-0929] DS-CNN v0.1 模型嵌入数组
    "apps/dscnn_kat_scream.cc" # [DSCNN-LAND-0929] KAT 尖叫正控特征
    "apps/dscnn_kat_scream_pcm.cc" # [DSCNN-FEATCHECK-0929] B级对拍 PCM fixture
    "apps/sentry_mgr.c"
    "apps/uart_test.c"
    "apps/pdm_rx_test.c"

    "services/audio_service.c"
    "services/local_wav.c"
    "services/rs422_service.c"
    "services/device_mgr.c"
    "services/wifi_service.c"
    "services/aec_processor.c"
    "services/config_mgr.c"
    "services/preroll_ring.c"
    "services/eco_mgr.c"

    "algo/adpcm_codec.c"
    "algo/h500_volume.c"

    "hal/h500_gpio_hal.c"
    "hal/h500_adc_hal.c"
    "hal/h500_i2s_hal.c"
    "hal/h500_uart_hal.c"

    "drivers/h500_led.c"
    "drivers/h500_button.c"
    "drivers/h500_power.c"

    "utils/h500_log.c"
    "utils/h500_error.c"
    "utils/h500_config.c"
    "utils/h500_watchdog.c"
    "utils/h5xx_ringbuf.c"
)

# All subdirectories added as include roots so modules can use plain
# #include "xxx.h" without "../" depth gymnastics.
set(INCLUDE_DIRS
    "."
    "./include"
    "./apps"
    "./services"
    "./algo"
    "./hal"
    "./drivers"
    "./utils"
)

# ---- 黄金向量单元测试（H500-PTI-004 v0.1 S04 第 13 节）----
# [BUILD-GATE-0910] 默认 ON (规格 §13: golden vector 为合并门禁, 不允许可选跳过)
# 覆盖 5 张卡：GV-CRC-01 / GV-FRM-01..03 / GV-AUD-01
# 临时关闭（仅排障）：idf.py -DH500_BUILD_TESTS=OFF reconfigure build
option(H500_BUILD_TESTS "Build H500 golden vector unit tests (REQ-PT-01..06)" ON)
if(H500_BUILD_TESTS)
    list(APPEND SOURCES "test/test_golden_vectors.c")
    list(APPEND SOURCES "test/test_preroll.c")
    list(APPEND SOURCES "test/test_ring_overflow.c")
    list(APPEND INCLUDE_DIRS "./test")
    list(APPEND EXTRA_REQUIRES unity)
endif()

idf_component_register(
    SRCS ${SOURCES}
    EMBED_FILES "wav_assets.bin"
    INCLUDE_DIRS ${INCLUDE_DIRS}
    REQUIRES
        driver
        esp_adc
        esp_driver_tsens
        esp_hw_support
        nvs_flash
        esp_wifi
        esp_netif
        esp_event
        esp_http_client
        app_update
        mbedtls
        # [ECO-E2-0916] esp_pm: ECO 门控态 CPU 降频 (eco_mgr)
        esp_pm
        # ESP-ADF 官方重采样库(libesp_processing.a) — 上行 48k→16k / 下行 16k→48k 统一重采样
        esp_codec
        # ESP-SR (AGC Digital 自动增益, 未来可扩 NS/AEC)
        espressif__esp-sr
        # [DSCNN-LAND-0929] NAI-02 锁版 TFLM 1.3.7 (DS-CNN INT8 推理)
        espressif__esp-tflite-micro
        ${EXTRA_REQUIRES}
    WHOLE_ARCHIVE
)

# H500_BUILD_TESTS 宏必须在 register 之后用 target_compile_definitions 传递
# （requirements 收集阶段 add_definitions 不可用 — ESP-IDF CMake 模式限制）
if(H500_BUILD_TESTS)
    target_compile_definitions(${COMPONENT_LIB} PRIVATE H500_BUILD_TESTS=1)
endif()

# [BUILD-GATE-0910] §13 构建门禁: 本组件警告即错误。
# -Wno-error=cpp: 保留 legacy i2s/adc 驱动的 #warning 弃用提示为警告
# (迁移新 API 是独立任务, 不与门禁启用互相阻塞)。
target_compile_options(${COMPONENT_LIB} PRIVATE -Werror -Wno-error=cpp)
