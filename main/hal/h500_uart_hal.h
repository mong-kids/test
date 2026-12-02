/**
 * @file h500_uart_hal.h
 * @brief H-500 UART HAL — RS-422 via UART1 (4-wire full-duplex) + UHCI DMA
 *
 * [UHCI-DMA-0823] 迁移至 UHCI DMA, 取代旧的 uart_driver_install + event task 模型。
 *
 *   旧模型: UART FIFO → uart_driver ring buf → UART_EVENT_QUEUE → uart_evt_task
 *           → uart_read_bytes → g_cb → h5xx_ringbuf → rs422_rx_task
 *   问题  : 中间层多 + 任务调度抖动 → GRANT 批量到达 (22 grants / 440ms 一批),
 *           grant window 8.3ms 在批量内过期 → 全丢。
 *   新模型: UART FIFO → UHCI DMA (idle_eof 触发) → ISR callback
 *           → xStreamBufferSendFromISR + notify → rs422_rx_task 直接消费
 *   优势  : 消除 uart_driver ring + event task 两层中间, dispatch 延迟 µs 级。
 *
 * L1 REQ-009 受控配置（H500-PTI-004 v0.1 S04 第 0、2 节）：
 *   - UART_NUM_1 @ H500_BAUD_DEFAULT(230400) 默认 / H500_BAUD_SERVICE(115200) 仅 service 降级
 *     921600 禁止 production（LEGACY 禁止清单）
 *   - 格式 8N1（8 数据位 / 无校验 / 1 停止位，每字节 10 bit）
 *   - 4-wire full-duplex：DL pair / UL pair 分离，RS-422 signal compatible
 *   - char time: 43.403µs@230400 / 86.806µs@115200（=10/baud）
 *   - inter-frame gap: ≥130.208µs@230400 / ≥260.417µs@115200（3 char-time idle）
 *   - byte order: little-endian（协议层负责，HAL 不处理字节序）
 *   - frame delimiter: 0x00（COBS delimiter，LNK-04），由 UHCI idle_eof 自动切批
 *   - DE（驱动器使能）grant-only：仅 grant 持有 node 在 UL window 内 enable（REQ-010）
 *     expiry 后 ≤2 char-time DE off，禁止 grant 之外的 UL（LEGACY 禁止清单）
 *
 * GPIO（L2 配置，L1 未否定；待 HOLD-HW-02 固化）：
 *   - TX=GPIO43, RX=GPIO44, DE=GPIO10
 *
 * UHCI DMA 配置：
 *   - rx_eof_flags.idle_eof = 1（UART idle 触发 EOF, 自动切批）
 *   - max_receive_internal_mem = 2KB（ping-pong 双 DMA node, 每个 1KB）
 *   - max_transmit_size = H500_MAX_WIRE(1042)
 *   - dma_burst_size = 32
 *   - tx_trans_queue_depth = 4
 *
 * 数据流（新）:
 *   RX: UHCI DMA → ISR callback → StreamBuffer + notify → rs422_rx_task 消费
 *       EOF 后 DMA 自动 stop, rs422_rx_task 调 h500_uart_rearm_rx() 重新挂载
 *   TX: uhci_transmit (非阻塞) → uhci_wait_all_tx_transaction_done 等待完成
 *       DE 控制: GPIO 软件控制, enable → transmit → wait_done → disable
 */

#ifndef H500_UART_HAL_H
#define H500_UART_HAL_H

#include <stdint.h>
#include <stdbool.h>
#include "h5xx_config.h"
#include "esp_err.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  RX stream buffer 容量
 *    单帧 wire ≤ H500_MAX_WIRE(1042), idle_eof 一次切一批(通常 1 帧)。
 *    [DL-BUF-8K 2026-08-28] 4096→16384, 可容纳 ≥15 帧突发。
 *    启动期间 rs422_rx_task 处理慢时, 4KB 缓冲不够 → 75 帧丢失。
 *    16KB 吸收 ~15 帧 wire 突发, 配合 DMA 8KB ping-pong 双重缓冲。
 * ============================================================ */
#define H500_UART_RX_STREAM_SIZE   16384u
#define H500_UART_RX_STREAM_TRIGGER 1u

/**
 * @brief Initialize UART1 + UHCI DMA for RS-422 (4-wire full-duplex).
 *
 * @param baud_rate   H500_BAUD_DEFAULT(230400) 默认；H500_BAUD_SERVICE(115200) 仅 service 降级。
 *                    921600 禁止 production（L1 LEGACY 禁止清单）。
 * @return ESP_OK on success.
 *
 * 副作用: 创建 RX stream buffer, 首次挂载 UHCI RX DMA。
 *         调用方应在创建 rx_task 后调用 h500_uart_set_rx_consumer() 注册消费者。
 */
esp_err_t h500_uart_init(int baud_rate);

/** Change baud rate at runtime (e.g. switch between production / lab speeds). */
esp_err_t h500_uart_set_baud(int baud_rate);

/**
 * @brief 写字节到 UART (通过 UHCI DMA TX)。
 *
 *   非阻塞: uhci_transmit 把 buffer 挂载到 DMA 后立即返回。
 *   调用方若需等待物理发送完成, 调用 h500_uart_tx_wait_done()。
 *
 * @param data     数据指针 (DMA 要求 4 字节对齐, 静态 buffer 推荐)
 * @param len      字节数 (DMA 要求 4 字节对齐, 否则可能报错或丢字节)
 * @param wait_ms  兼容旧接口, 此版本忽略 (始终非阻塞)。建议传 0。
 * @return 实际挂载到 DMA 的字节数 (= len 成功, 0 失败)
 */
int h500_uart_write(const void *data, int len, int wait_ms);

/**
 * @brief 等待所有挂起的 TX DMA 事务完成 (物理发送完毕)。
 * @param wait_ms  超时, -1 = 永久等待
 * @return ESP_OK 成功; ESP_ERR_TIMEOUT 超时
 */
esp_err_t h500_uart_tx_wait_done(int wait_ms);

/**
 * @brief 重新挂载 RX DMA 缓冲区。
 *
 *   UHCI 在 idle_eof 触发后自动 stop DMA, rs422_rx_task 消费完当前
 *   stream buffer 数据后应调用本函数重新挂载, 否则后续 UART 数据丢失。
 *   安全多次调用: 若 DMA 已在运行, 返回 ESP_ERR_INVALID_STATE (非错误, 调用方可忽略)。
 */
esp_err_t h500_uart_rearm_rx(void);

/** 注册 RX stream buffer 的消费者任务 (rs422_rx_task)。
 *  ISR callback 在收到数据后会 xTaskNotifyGiveFromISR(th) 唤醒消费者。 */
void h500_uart_set_rx_consumer(TaskHandle_t th);

/** 获取 RX stream buffer handle, 供 rs422_rx_task 用 xStreamBufferReceive 消费。 */
StreamBufferHandle_t h500_uart_get_rx_stream(void);

/** Get current configured baud rate */
int h500_uart_baud(void);

/** DE（驱动器使能）控制。L1 grant-only（REQ-010）：
 *  - 默认 off（init 后 DE=0），UL driver 不使能
 *  - 仅在 grant 持有 node 的 UL window 内 enable(true)
 *  - expiry 后 ≤2 char-time（@230400 ≈86.8µs）内 enable(false)
 *  - 禁止 grant 之外的 UL（LEGACY 禁止清单） */
void h500_uart_de_enable(bool enable);

/* ============================================================
 *  诊断接口
 * ============================================================ */

/** 查询是否有挂起的 RX rearm 请求 (EOF 触发后置位, rearm_rx 清除)。
 *  rs422_rx_task 在 notify 唤醒后可调此判断是否需要 rearm。 */
bool h500_uart_rx_rearm_pending(void);

/** 原子读取并清零 RX drop 计数 (stream buffer 满导致的丢字节计数)。 */
uint32_t h500_uart_rx_dropped_take(void);

/* [RX-HW-OVF-0903] 原子读取并清零 UART RX FIFO 硬件溢出计数。
 * DMA rearm 窗口内 FIFO(128B) 溢出会静默丢字节(stream buffer 计数不可见),
 * 此计数是该路径的直接证据。 */
uint32_t h500_uart_rx_hw_ovf_take(void);

/* [RX-BYTES-0903] RX 字节总量只读查询 (与主机发送量对账, 区分字节级丢失位置)。 */
uint32_t h500_uart_rx_bytes_total(void);

/* [REARM-CNT-0903] RX DMA rearm 次数只读查询。正常 ≈ 2×帧率(每超帧 audio+grant
 * 各一次 EOF); 显著超出 = 主机 TX 帧内空洞在触发假 EOF(单字节丢失根因确认指标)。 */
uint32_t h500_uart_rearm_count(void);

/* [RX-LINE-ERR-0903] 线路级错误计数: fr_err=帧错误(停止位打歪→字符被硬件干净丢弃,
 * "恰少1字节"签名) / parity=校验错 / glitch=毛刺。若 fr_err ≈ 损坏帧删除字节数 →
 * 物理层干扰坐实(WiFi EMI / 终端电阻 / 线缆)。 */
void h500_uart_rx_line_err_count(uint32_t *fr_err, uint32_t *parity, uint32_t *glitch);

#ifdef __cplusplus
}
#endif

#endif /* H500_UART_HAL_H */
