/* test_ring_overflow.c — [S05:38 merge 阻断项] "UART DMA/ring overflow fault injection"
 *
 * FAR-D02 (S05:77): RX ISR/GDMA → bounded ring → delimiter scanner …;
 *   "Backpressure: 禁止无界队列, 按优先级固定池"。
 * 本测试对有界环 (RX stream buffer) 注入溢出故障, 验证三件事:
 *   ① 环满后写入被拒/截断 (ISR 侧 drop 检测语义), 不越界不崩溃;
 *   ② 溢出期间数据不损坏 (先入先出的旧数据完好);
 *   ③ 排空后恢复接收 (无粘死)。
 * [RING-OVF-FIX 0916] 初版 RING-OVF-02 在栈上开 2×16KB 数组 → 栈溢出
 * boot 循环 (Guru Meditation StoreProhibited @longjmp, 栈砸烂)。改为
 * 全局序号分段写入/分段校验, 栈占用 ~128B。
 * 运行时防线: h500_uart_hal.c ISR 的 g_rx_dropped 计数 + 上机无步调
 * 灌帧测试 (h500_host speedtest / play --tone 已实测线速封顶不崩)。
 */

#include "unity.h"
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "h500_uart_hal.h"

static StreamBufferHandle_t mk_ring(void)
{
    /* 与 h500_uart_hal.c RX 环同配置 (SIZE=16KB, TRIGGER=1) */
    return xStreamBufferCreate(H500_UART_RX_STREAM_SIZE,
                               H500_UART_RX_STREAM_TRIGGER);
}

TEST_CASE("RING-OVF-01: 满环写入被拒且计数语义成立", "[ring]")
{
    StreamBufferHandle_t sb = mk_ring();
    TEST_ASSERT_NOT_NULL(sb);

    uint8_t chunk[128];
    for (int i = 0; i < (int)sizeof(chunk); i++) chunk[i] = (uint8_t)i;

    /* 灌满 (模拟 ISR 持续推入而消费者停摆) */
    size_t total = 0;
    size_t sent;
    while ((sent = xStreamBufferSend(sb, chunk, sizeof(chunk), 0)) > 0) {
        total += sent;
    }
    TEST_ASSERT_EQUAL(H500_UART_RX_STREAM_SIZE, total);   /* ①恰好满, 不多收 */

    /* 满环再写: 全拒 (ISR 的 sent<len → g_rx_dropped 语义) */
    sent = xStreamBufferSend(sb, chunk, sizeof(chunk), 0);
    TEST_ASSERT_EQUAL(0, sent);                          /* ①拒绝不越界 */

    vStreamBufferDelete(sb);
}

TEST_CASE("RING-OVF-02: 溢出期间旧数据完好 (FIFO 分段校验)", "[ring]")
{
    StreamBufferHandle_t sb = mk_ring();
    TEST_ASSERT_NOT_NULL(sb);

    /* 全局序号: 每字节期望值 = (序号 & 0xFF); 128B 分段写入至满
     * (初版整块 16KB 栈数组导致栈溢出 boot 循环, 已改分段) */
    uint8_t chunk[128];
    uint32_t wr_seq = 0;
    size_t total = 0;
    size_t sent;
    while (1) {
        for (size_t i = 0; i < sizeof(chunk); i++) {
            chunk[i] = (uint8_t)((wr_seq + i) & 0xFF);
        }
        sent = xStreamBufferSend(sb, chunk, sizeof(chunk), 0);
        if (sent == 0) break;
        wr_seq += sent;
        total += sent;
        if (sent < sizeof(chunk)) break;   /* 尾块部分写入 → 恰好满 */
    }
    TEST_ASSERT_EQUAL(H500_UART_RX_STREAM_SIZE, total);

    /* 故障注入: 满环后继续尝试推 4KB (应全拒 — ISR drop 语义) */
    for (int i = 0; i < 32; i++) {
        if (xStreamBufferSend(sb, chunk, 128, 0) == 0) break;
    }

    /* ② 读回全部, 按全局序号逐字节校验 (旧数据未被覆盖/损坏) */
    uint32_t rd_seq = 0;
    size_t got = 0;
    while (got < total) {
        size_t n = xStreamBufferReceive(sb, chunk, sizeof(chunk), 0);
        if (n == 0) break;
        for (size_t i = 0; i < n; i++) {
            if (chunk[i] != (uint8_t)((rd_seq + i) & 0xFF)) {
                TEST_FAIL_MESSAGE("ring data corrupted during overflow");
            }
        }
        rd_seq += n;
        got += n;
    }
    TEST_ASSERT_EQUAL(total, got);

    /* ③ 排空后恢复接收 */
    sent = xStreamBufferSend(sb, chunk, sizeof(chunk), 0);
    TEST_ASSERT_EQUAL(128, sent);
    vStreamBufferDelete(sb);
}

TEST_CASE("RING-OVF-03: 高频小粒度推拉交替无粘死 (ISR 唤醒模式)", "[ring]")
{
    StreamBufferHandle_t sb = mk_ring();
    TEST_ASSERT_NOT_NULL(sb);

    /* 模拟 P1 ISR 模式: 120B 粒度推 + 消费者逐次拉空, 5000 轮 */
    uint8_t chunk[120] = {0};
    for (int i = 0; i < 5000; i++) {
        TEST_ASSERT_EQUAL(120, xStreamBufferSend(sb, chunk, 120, 0));
        uint8_t out[120];
        TEST_ASSERT_EQUAL(120, xStreamBufferReceive(sb, out, 120, 0));
    }
    /* 水位归零 */
    TEST_ASSERT_EQUAL(0, xStreamBufferBytesAvailable(sb));
    vStreamBufferDelete(sb);
}
