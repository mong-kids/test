/**
 * @file h500_uart_hal.c
 */

#include "hal/h500_uart_hal.h"
#include "h500_log.h"
#include "h500_error.h"

#include "driver/uart.h"
#include "driver/uhci.h"
#include "hal/uart_ll.h"
#include "esp_attr.h"
#include "esp_heap_caps.h"
#include "esp_intr_alloc.h"
#include "rom/ets_sys.h"
#include "soc/uart_periph.h"

#include <stdbool.h>
#include <string.h>
#include <stdatomic.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include "freertos/semphr.h"


static int                       g_baud      = 0;
static bool                      g_inited    = false;
static uhci_controller_handle_t  g_uhci      = NULL;

static StreamBufferHandle_t      g_rx_stream = NULL;
static TaskHandle_t              g_rx_consumer = NULL;

/* [AR-25-0928] RX stream buffer 静态化 (internal RAM)。
 * 动态版 xStreamBufferCreate 走 FreeRTOS 堆, 16KB > SPIRAM_MALLOC_ALWAYSINTERNAL(512)
 * → 落 PSRAM; 而 s_uart_tx_done_isr (RX FIFO 直读) 经 xStreamBufferSendFromISR
 * 触达该缓冲。PSRAM 访问依赖 cache, NVS 写 flash 期间 SPI1 互斥短暂屏蔽 cache,
 * ISR 恰在此窗口写入即触发 "Cache disabled but cached memory region accessed"
 * panic 重启 (通话中调音量即触发路径)。静态 BSS 恒在 internal RAM
 * (SPIRAM_ALLOW_BSS_SEG_EXTERNAL_MEMORY 未开), 结构性消除该窗口。
 * 代价: +16KB internal RAM (map 实测余量 ~132KB, 充足)。 */
static uint8_t                   g_rx_stream_storage[H500_UART_RX_STREAM_SIZE + 1];
static StaticStreamBuffer_t      g_rx_stream_sb;

/* [RX-DBUF-0915e] 双缓冲实验已回滚 (0915f): 对 paced FDX 生产路径无益且
 * 未验证——无步调狂灌下的驱动层重复投递与缓冲身份无关 (0915e 实测 rx
 * 计数仍 5 倍线速, 仅改为流缓冲层随机丢字节, 更有害)。已知问题挂账:
 * UHCI RX 在背靠背无间隔流下重复投递 (仅测试路径触发, 生产 FDX paced
 * 流不受影响); 根治方向 = RX 弃用 UHCI 改 FIFO 中断直读, 见 docs/07。 */
static DMA_ATTR uint8_t          g_rx_dma_buf[8192] __attribute__((aligned(32)));
/* ^ [P1-RXIRQ-0915] 仅作 uhci 控制器创建尺寸占位, RX 已不经 UHCI/DMA */
static atomic_bool               g_rx_rearm_pending = false;
static atomic_uint               g_rx_dropped = 0;
static atomic_uint               g_rx_hw_ovf = 0;
static atomic_uint               g_rx_bytes_total = 0;
static atomic_uint               g_rearm_cnt = 0;
static atomic_uint               g_rx_fr_err  = 0;
static atomic_uint               g_rx_parity  = 0;
static atomic_uint               g_rx_glitch  = 0;

static SemaphoreHandle_t      g_tx_idle_sem  = NULL;   /* TX_DONE -> 唤醒等待者 */
static intr_handle_t          g_uart_tx_intr = NULL;   /* UART1 CPU 中断 handle */


/* [P1-RXIRQ-0915] RX 弃用 UHCI idle_eof 停链/重挂循环 (实测三病: rearm
 * ~900 次/s、无步调流下重复投递 700KB/s 超线速 30 倍、长静默后 RTT
 * 4→918ms 惰性)。改为 UART FIFO 阈值(120B)+空闲超时中断直读: 线速
 * 23KB/s 下 ≈300 次中断/s, 每次 ISR 搬 ≤128B 进 stream buffer, 消费端
 * (rs422 rx_task/探针/去重)零改动。UHCI 仅保留 TX (B2 µs 时序/DE 闭环
 * 不动)。串口深度优化文范式: 中断只搬运+通知, 不停链无描述符无重挂。 */
static void IRAM_ATTR s_uart_tx_done_isr(void *arg)
{
    (void)arg;
    uart_dev_t *dev = UART_LL_GET_HW(H500_UART_NUM);
    BaseType_t hp_woken = pdFALSE;
    uint32_t sts = uart_ll_get_intsts_mask(dev);

    if (sts & UART_INTR_TX_DONE) {
        uart_ll_clr_intsts_mask(dev, UART_INTR_TX_DONE);
        xSemaphoreGiveFromISR(g_tx_idle_sem, &hp_woken);
    }

    if (sts & (UART_INTR_RXFIFO_FULL | UART_INTR_RXFIFO_TOUT |
               UART_INTR_RXFIFO_OVF)) {
        uart_ll_clr_intsts_mask(dev, UART_INTR_RXFIFO_FULL |
                                       UART_INTR_RXFIFO_TOUT |
                                       UART_INTR_RXFIFO_OVF);
        if (sts & UART_INTR_RXFIFO_OVF) {
            atomic_fetch_add(&g_rx_hw_ovf, 1);
        }
        uint8_t buf[128];
        uint32_t len = uart_ll_get_rxfifo_len(dev);
        if (len > sizeof(buf)) len = sizeof(buf);
        if (len > 0 && g_rx_stream) {
            uart_ll_read_rxfifo(dev, buf, len);
            atomic_fetch_add(&g_rx_bytes_total, (unsigned)len);
            size_t sent = xStreamBufferSendFromISR(g_rx_stream, buf, len,
                                                   &hp_woken);
            if (sent < len) {
                atomic_fetch_add(&g_rx_dropped, 1);
            }
        }
        if (g_rx_consumer) {
            vTaskNotifyGiveFromISR(g_rx_consumer, &hp_woken);
        }
    }

    {
        uint32_t line_errs = sts & (UART_INTR_FRAM_ERR | UART_INTR_PARITY_ERR |
                                    UART_INTR_GLITCH_DET);
        if (line_errs) {
            uart_ll_clr_intsts_mask(dev, line_errs);
            if (line_errs & UART_INTR_FRAM_ERR) atomic_fetch_add(&g_rx_fr_err, 1);
            if (line_errs & UART_INTR_PARITY_ERR) atomic_fetch_add(&g_rx_parity, 1);
            if (line_errs & UART_INTR_GLITCH_DET) atomic_fetch_add(&g_rx_glitch, 1);
        }
    }

    if (hp_woken == pdTRUE) {
        portYIELD_FROM_ISR();
    }
}

#define UART_TASK_STACK    3072   /* 保留兼容旧代码, 实际不再创建 uart_evt_task */
#define UART_TASK_PRIO     (configMAX_PRIORITIES - 3)

static bool IRAM_ATTR s_uhci_tx_done_cb(uhci_controller_handle_t uhci_ctrl,
                                         const uhci_tx_done_event_data_t *edata,
                                         void *user_ctx)
{
    (void)uhci_ctrl;
    (void)edata;
    (void)user_ctx;
    return false;
}

/* ============================================================
 *  Init
 * ============================================================ */
esp_err_t h500_uart_init(int baud_rate)
{
    H500_LOGI(LOG_HAL, "[INIT] h500_uart_init enter, g_inited=%d DE_PIN=%d",
              g_inited, (int)H500_UART_DE_PIN);
    if (g_inited) return ESP_OK;

    gpio_config_t io_conf = {0};
    io_conf.pin_bit_mask  = (1ULL << H500_UART_DE_PIN);
    io_conf.mode         = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en   = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type    = GPIO_INTR_DISABLE;
    gpio_config(&io_conf);
    h500_uart_de_enable(false);

    uart_config_t cfg = {
        .baud_rate           = baud_rate,
        .data_bits           = UART_DATA_8_BITS,
        .parity              = UART_PARITY_DISABLE,
        .stop_bits           = UART_STOP_BITS_1,
        .flow_ctrl           = UART_HW_FLOWCTRL_DISABLE,
        .source_clk          = UART_SCLK_DEFAULT,
        .rx_flow_ctrl_thresh = 0,
    };
    H500_CHECK_ESP(uart_param_config(H500_UART_NUM, &cfg),
                   LOG_HAL, "uart_param_config");
    H500_CHECK_ESP(uart_set_pin(H500_UART_NUM,
                                H500_UART_TX_PIN, H500_UART_RX_PIN,
                                UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE),
                   LOG_HAL, "uart_set_pin");

    //H500_CHECK_ESP(uart_set_line_inverse(H500_UART_NUM, UART_SIGNAL_TXD_INV),
      //             LOG_HAL, "uart_set_line_inverse");

   //H500_CHECK_ESP(uart_set_line_inverse(H500_UART_NUM, UART_SIGNAL_RXD_INV),
         ///          LOG_HAL, "uart_set_line_inverse");

    uart_set_rx_timeout(H500_UART_NUM, 10);


    /* [AR-25-0928] 静态创建: 存储与控制块均在 internal RAM BSS, ISR cache-safe。
     * +1 字节为 FreeRTOS stream buffer 满/空回绕所需 (官方 API 契约)。 */
    g_rx_stream = xStreamBufferCreateStatic(H500_UART_RX_STREAM_SIZE,
                                            H500_UART_RX_STREAM_TRIGGER,
                                            g_rx_stream_storage,
                                            &g_rx_stream_sb);
    if (!g_rx_stream) {
        H500_LOGE(LOG_HAL, "xStreamBufferCreateStatic failed");
        return ESP_ERR_NO_MEM;
    }

    g_tx_idle_sem = xSemaphoreCreateCounting(1, 0);
    if (g_tx_idle_sem) {
        esp_err_t ir = esp_intr_alloc(uart_periph_signal[H500_UART_NUM].irq,
                                      ESP_INTR_FLAG_IRAM,
                                      s_uart_tx_done_isr, NULL, &g_uart_tx_intr);
        if (ir != ESP_OK) {
            H500_LOGW(LOG_HAL, "TX_DONE intr alloc failed 0x%x, fallback to polling",
                      ir);
            g_uart_tx_intr = NULL;   /* 回退忙轮询 */
        }
    } else {
        H500_LOGW(LOG_HAL, "tx idle sem create failed, fallback to polling");
    }

    uhci_controller_config_t uhci_cfg = {
        .uart_port               = H500_UART_NUM,
        .tx_trans_queue_depth    = 4,
        .max_receive_internal_mem = sizeof(g_rx_dma_buf),   /* 8192, ping-pong 4×2KB */
        .max_transmit_size        = H500_MAX_WIRE,           /* 1042 */
        .dma_burst_size           = 32,
        .rx_eof_flags.idle_eof    = 1,   /* UART idle 触发 EOF, 自动切批 */
        .rx_eof_flags.length_eof  = 0,
        .rx_eof_flags.rx_brk_eof  = 0,
    };
    H500_CHECK_ESP(uhci_new_controller(&uhci_cfg, &g_uhci),
                   LOG_HAL, "uhci_new_controller");

    /* [P1-RXIRQ-0915] 仅注册 TX 完成: RX 不再经 UHCI (FIFO 中断直读) */
    uhci_event_callbacks_t cbs = {
        .on_tx_trans_done   = s_uhci_tx_done_cb,
    };
    H500_CHECK_ESP(uhci_register_event_callbacks(g_uhci, &cbs, NULL),
                   LOG_HAL, "uhci_register_event_callbacks");

    /* [P1-RXIRQ-0915] 不再挂载 UHCI RX; 启用 UART FIFO 阈值+空闲超时+错误中断
     * (与 TX_DONE 同一 UART 中断号, 上方 ISR 已合并处理) */
    uart_dev_t *udev = UART_LL_GET_HW(H500_UART_NUM);
    uart_ll_set_rxfifo_full_thr(udev, 120);
    uart_ll_ena_intr_mask(udev, UART_INTR_RXFIFO_FULL | UART_INTR_RXFIFO_TOUT |
                                UART_INTR_RXFIFO_OVF | UART_INTR_FRAM_ERR |
                                UART_INTR_PARITY_ERR | UART_INTR_GLITCH_DET);

    atomic_store(&g_rx_rearm_pending, false);

    g_baud    = baud_rate;
    g_inited  = true;
    H500_LOGI(LOG_HAL, "UART1+UHCI init @ %d bps (TX=UHCI DMA, RX=FIFO irq thr=120B+tout)",
              baud_rate);
    return ESP_OK;
}

esp_err_t h500_uart_set_baud(int baud_rate)
{
    if (!g_inited) return ESP_ERR_INVALID_STATE;
    esp_err_t r = uart_set_baudrate(H500_UART_NUM, baud_rate);
    if (r == ESP_OK) g_baud = baud_rate;
    return r;
}


static DMA_ATTR uint8_t g_tx_bounce[H500_MAX_WIRE + 4] __attribute__((aligned(32)));

int h500_uart_write(const void *data, int len, int wait_ms)
{
    (void)wait_ms;   /* UHCI 始终非阻塞, 调用方需自己调 tx_wait_done */
    if (!g_inited || !g_uhci) return 0;
    if (!data || len <= 0) return 0;
    if (len > (int)sizeof(g_tx_bounce)) {
        H500_LOGW(LOG_HAL, "[UART-WR] len=%d exceeds bounce %d", len, (int)sizeof(g_tx_bounce));
        return 0;
    }

    if ((((uintptr_t)data) & 3u) == 0 && ((size_t)len & 3u) == 0) {
        if (uhci_transmit(g_uhci, (void *)(uintptr_t)data, (size_t)len) == ESP_OK) {
            return len;
        }
        /* 快路径失败落入 bounce 重试 (不视为错误) */
    }

    size_t aligned_len = (len + 3) & ~3u;   /* 向上对齐到 4 */
    memcpy(g_tx_bounce, data, len);
    /* 把 pad 区域填 0x00 (COBS delimiter, 无害) */
    for (size_t i = len; i < aligned_len; i++) {
        g_tx_bounce[i] = 0x00;
    }

    esp_err_t r = uhci_transmit(g_uhci, g_tx_bounce, aligned_len);
    if (r != ESP_OK) {
        H500_LOGW(LOG_HAL, "[UART-WR] uhci_transmit ret=0x%x (len=%d alen=%d)",
                  r, len, (int)aligned_len);
        return 0;
    }
    return len;
}

esp_err_t h500_uart_tx_wait_done(int wait_ms)
{
    if (!g_inited || !g_uhci) return ESP_ERR_INVALID_STATE;

    esp_err_t r = uhci_wait_all_tx_transaction_done(g_uhci, wait_ms);
    if (r != ESP_OK) return r;

    uart_dev_t *dev = UART_LL_GET_HW(H500_UART_NUM);
    TickType_t timeout = (wait_ms < 0) ? portMAX_DELAY : pdMS_TO_TICKS(wait_ms);

    if (g_uart_tx_intr && g_tx_idle_sem) {
        xSemaphoreTake(g_tx_idle_sem, 0);
        uart_ll_clr_intsts_mask(dev, UART_INTR_TX_DONE);
        uart_ll_ena_intr_mask(dev, UART_INTR_TX_DONE);
        if (!uart_ll_is_tx_idle(dev)) {
            if (xSemaphoreTake(g_tx_idle_sem, timeout) != pdTRUE) {
                uart_ll_disable_intr_mask(dev, UART_INTR_TX_DONE);
                return ESP_ERR_TIMEOUT;
            }
        } else {
            xSemaphoreTake(g_tx_idle_sem, 0);
        }
        uart_ll_disable_intr_mask(dev, UART_INTR_TX_DONE);
        return ESP_OK;
    }

    TickType_t start = xTaskGetTickCount();
    while (!uart_ll_is_tx_idle(dev)) {
        if (timeout != portMAX_DELAY && (xTaskGetTickCount() - start) >= timeout) {
            return ESP_ERR_TIMEOUT;
        }
        ets_delay_us(50);   /* 50µs 粒度, 不用 vTaskDelay 避免 tick 抖动 */
    }
    return ESP_OK;
}


esp_err_t h500_uart_rearm_rx(void)
{
    /* [P1-RXIRQ-0915] RX 为 FIFO 中断直读, 无 DMA 重挂概念; 保留 API 兼容
     * (rs422 rx_task 调用点无害化)。 */
    atomic_store(&g_rx_rearm_pending, false);
    return ESP_OK;
}

void h500_uart_set_rx_consumer(TaskHandle_t th)
{
    g_rx_consumer = th;
}

StreamBufferHandle_t h500_uart_get_rx_stream(void)
{
    return g_rx_stream;
}

int h500_uart_baud(void) { return g_baud; }

void h500_uart_de_enable(bool enable)
{
    gpio_set_level(H500_UART_DE_PIN, enable ? 1 : 0);
}

uint32_t h500_uart_rx_dropped_take(void)
{
    return (uint32_t)atomic_exchange(&g_rx_dropped, 0);
}

bool h500_uart_rx_rearm_pending(void)
{
    return atomic_load(&g_rx_rearm_pending);
}

uint32_t h500_uart_rx_hw_ovf_take(void)
{
    return (uint32_t)atomic_exchange(&g_rx_hw_ovf, 0);
}

uint32_t h500_uart_rx_bytes_total(void)
{
    return (uint32_t)atomic_load(&g_rx_bytes_total);
}

uint32_t h500_uart_rearm_count(void)
{
    return (uint32_t)atomic_load(&g_rearm_cnt);
}

void h500_uart_rx_line_err_count(uint32_t *fr_err, uint32_t *parity, uint32_t *glitch)
{
    if (fr_err)  *fr_err  = (uint32_t)atomic_load(&g_rx_fr_err);
    if (parity)  *parity  = (uint32_t)atomic_load(&g_rx_parity);
    if (glitch)  *glitch  = (uint32_t)atomic_load(&g_rx_glitch);
}
