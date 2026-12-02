/**
 * @file main.c
 * @brief H-500 RS-422 Emergency Call — app_main entry
 */

#include "h500_app.h"
#include "h500_config.h"
#include "h500_log.h"
#include "esp_heap_caps.h"
#include "esp_app_format.h"   /* esp_app_get_description() 取当前运行固件版本 */
#include "esp_app_desc.h"     /* esp_app_desc_t 结构体定义 */

#if H500_BUILD_TESTS
/* 黄金向量单元测试入口（H500-PTI-004 v0.1 S04 第 13 节）
 * 编译：idf.py build flash monitor（CMakeLists.txt 已默认 ON）
 * 一次性跑完 7 个 TEST_CASE，无交互菜单，跑完继续启动 app
 * 通过标准：7 Tests 0 Failures 0 Ignored */
#include "unity.h"
#endif

/* [DEBUG] RS-422 TX 裸发测试：持续发 0x55 0x55 0x55 0x55。
 * 排查主机收不到时打开，确认 TX 物理链路/极性。正常构建保持关闭。 */
#define H500_UART_TEST_ENABLE 0
#if H500_UART_TEST_ENABLE
void h500_uart_test_start(void);
#endif

/* [DEBUG] PDM RX 最小化测试：独立配置 I2S0 PDM RX, 不依赖项目 HAL。
 * 验证 ESP-IDF v5.4.3 PDM RX DMA 是否偶发超时。
 * 正常构建保持关闭。 */
#define H500_PDM_TEST_ENABLE 0
#if H500_PDM_TEST_ENABLE
void h500_pdm_test_start(void);
#endif

void app_main(void)
{
    /* 开机即打印当前运行固件版本, 重启后一眼确认是否已是新版本。
     * version 来自编译时 PROJECT_VER, 编译日期/时间来自构建宏。 */
    const esp_app_desc_t *d = esp_app_get_description();
    H500_LOGI(LOG_INIT, "========================================");
    H500_LOGI(LOG_INIT, " H500 firmware 123 version: %s", d ? d->version : "unknown");
    H500_LOGI(LOG_INIT, " build: %s %s", d ? d->date : "?", d ? d->time : "?");
    H500_LOGI(LOG_INIT, "========================================");

    /* TODO: 临时清除 node_id, 验证 Discovery 后删除此行 */

#if H500_BUILD_TESTS && defined(CONFIG_H500_BOOT_TESTS)
    /* [BOOT-TESTS-0916] 黄金向量/环溢出单元测试——规格定位核查 (S05:38/86/103):
     * 黄金向量是 **host/CI 合并门禁** ("PTI-004 골든 벡터 host test 전부
     * PASS" + CI jobs host-protocol-golden/esp-node-build-test), 规格从未
     * 要求设备每次开机执行; 唯一的开机自检要求是 S11:473 OTA 新固件首启
     * ≤30s **功能性** self-test (ota_mgr 已有)。每次 boot 跑测试系
     * BUILD-GATE-0910 的误读 (合并门禁≠开机自检), 白付 ~0.6s 启动延迟
     * + 开机路径崩溃即 DoS (0916 RING-OVF 栈溢出 boot 循环实证)。
     * 现默认关: 测试仍编译 (H500_BUILD_TESTS, CI/门禁覆盖), 需要上机
     * 跑时 menuconfig 开 CONFIG_H500_BOOT_TESTS。 */
    H500_LOGI(LOG_INIT, "=== Golden Vector Unit Tests (boot-run enabled) ===");
    UNITY_BEGIN();
    unity_run_all_tests();
    UNITY_END();
    H500_LOGI(LOG_INIT, "=== Tests done, starting app ===");
#endif

#if H500_UART_TEST_ENABLE
    h500_uart_test_start();
    H500_LOGI(LOG_INIT, "UART TX test started; app_main halted for test");
    return;
#elif H500_PDM_TEST_ENABLE
    h500_pdm_test_start();
    H500_LOGI(LOG_INIT, "PDM RX test started; app_main halted for test");
    return;
#else
    h500_app_init_all();
    H500_LOGI(LOG_INIT, "app_main returned; all tasks now running");
    /* [HEAP-STAT 0915] 启动完成后报告内存水位 (PSRAM/内部 RAM) */
    {
        size_t pt = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
        size_t pf = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
        size_t pl = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);
        H500_LOGI(LOG_INIT, "heap: PSRAM used=%uK free=%uK largest=%uK / total=%uK",
                  (unsigned)((pt - pf) / 1024), (unsigned)(pf / 1024),
                  (unsigned)(pl / 1024), (unsigned)(pt / 1024));
        H500_LOGI(LOG_INIT, "heap: internal free=%uK largest=%uK",
                  (unsigned)(heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024),
                  (unsigned)(heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL) / 1024));
    }
#endif
}
