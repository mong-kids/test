/**
 * @file preroll_ring.c
 * @brief H-500 Pre-roll 证据环实现 (AAI-006 §10, 设计稿:
 *        debug/08-项目调试/09-v1.4/Pre-roll两段式会话设计方案.md)
 *
 * 并发模型 (零锁拷贝的安全性论证):
 *   - 生产者唯一: audio_input_task (Core1), 每 20ms 写 1 描述符后 wr++;
 *   - 消费者: snapshot(事件上下文, Core0) / 泵(tx_task 拉取)。
 *   - 冻结: 原子读 wr → 拷贝区间 [wr-150, wr-1]。写指针到达区间首端需
 *     走完 160 帧 = 3.2s, 拷贝 ~1ms 完成 — 区间不会被覆盖, 无需逐帧加锁。
 *   - 描述符各自携带编码前 predictor/index → 任意点独立解码, 快照自洽。
 */

#include "preroll_ring.h"

#include <string.h>
#include "esp_err.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "h500_log.h"

/* 描述符布局 (AAI-006 §10: 160B ADPCM + sample_counter + capture_time +
 * predictor/index snapshot + flags + CRC)。定长 184B 便于 PSRAM 连续存放。
 * int64 置首避免对齐填充 (static_assert 兜底)。 */
typedef struct {
    int64_t  capture_time_us;             /* off0  : esp_timer 单调时标 */
    uint32_t sample_counter;              /* off8  : 16k 域, 环自启动自由计数(不随会话复位) */
    int16_t  predictor;                   /* off12 : 编码该帧前 IMA predictor */
    int16_t  step_index;                  /* off14 : 编码该帧前 IMA step_index (0..88) */
    uint8_t  flags;                       /* off16 : 保留 (bit 定义见 AAI §6) */
    uint8_t  reserved[3];
    uint8_t  adpcm[H500_PREROLL_ADPCM_BYTES]; /* off20 */
    uint32_t crc;                         /* off180: CRC32 覆盖 off0..179 */
} h500_preroll_desc_t;                    /* 184B */

_Static_assert(sizeof(h500_preroll_desc_t) == H500_PREROLL_DESC_BYTES,
               "preroll desc ABI");
_Static_assert(H500_PREROLL_SNAP_FRAMES <= H500_PREROLL_RING_DESCS - 1,
               "snapshot must leave >=1 slot behind writer");

static h500_preroll_desc_t *s_ring     = NULL; /* [160] PSRAM */
static h500_preroll_desc_t *s_snap     = NULL; /* [150] PSRAM 不可变快照区 */
static uint32_t s_wr        = 0;       /* 下一写入槽 */
static uint32_t s_counter   = 0;       /* 环域 16k 采样计数 (自由运行) */
static portMUX_TYPE s_lock  = portMUX_INITIALIZER_UNLOCKED;

/* 快照态 */
static bool     s_snap_valid = false;
static uint16_t s_snap_event = 0;

/* 会话 P 泵态 */
static bool     s_pump_active  = false;
static uint16_t s_pump_session = 0;
static int      s_pump_cursor  = 0;    /* 快照内绝对下标 (SNAP-SLICE .. SNAP-1) */
static int      s_pump_sent    = 0;
static bool     s_done_logged  = false; /* T4 片完成日志一次性 */

esp_err_t h500_preroll_ring_init(void)
{
    static bool s_inited = false;
    if (s_inited) return ESP_OK;
    s_ring = (h500_preroll_desc_t *)heap_caps_calloc(
        H500_PREROLL_RING_DESCS, sizeof(h500_preroll_desc_t), MALLOC_CAP_SPIRAM);
    s_snap = (h500_preroll_desc_t *)heap_caps_calloc(
        H500_PREROLL_SNAP_FRAMES, sizeof(h500_preroll_desc_t), MALLOC_CAP_SPIRAM);
    /* [PSRAM-FAIL] 任一分配失败 → 模块降级 unavailable: 写入/snapshot 静默
     * no-op, 事件照发 (AAI-006 §10 audio_evidence=unavailable 语义)。 */
    if (s_ring == NULL || s_snap == NULL) {
        H500_LOGW(LOG_AUDIO, "[PREROLL] PSRAM alloc failed (ring=%p snap=%p) — "
                  "evidence unavailable, events still sent", s_ring, s_snap);
        return ESP_ERR_NO_MEM;
    }
    s_inited = true;
    H500_LOGI(LOG_AUDIO, "[PREROLL] ring ready: %u descs x %uB + snap %u x %uB (PSRAM)",
              (unsigned)H500_PREROLL_RING_DESCS, (unsigned)sizeof(h500_preroll_desc_t),
              (unsigned)H500_PREROLL_SNAP_FRAMES, (unsigned)sizeof(h500_preroll_desc_t));
    return ESP_OK;
}

void h500_preroll_ring_write(const uint8_t *adpcm, int len,
                             int16_t pre_predictor, int16_t pre_step_index)
{
    if (s_ring == NULL || adpcm == NULL || len <= 0) return;
    if (len > H500_PREROLL_ADPCM_BYTES) len = H500_PREROLL_ADPCM_BYTES;

    h500_preroll_desc_t *d = &s_ring[s_wr];
    d->sample_counter   = s_counter;
    d->capture_time_us  = (int64_t)esp_timer_get_time();
    d->predictor        = pre_predictor;
    d->step_index       = pre_step_index;
    d->flags            = 0;
    memset(d->reserved, 0, sizeof(d->reserved));
    memcpy(d->adpcm, adpcm, (size_t)len);
    if (len < H500_PREROLL_ADPCM_BYTES) {
        memset(d->adpcm + len, 0, (size_t)(H500_PREROLL_ADPCM_BYTES - len));
    }
    /* [CRC-FIX-0911b] CRC 只覆盖 off0..179 (排除 crc 字段自身) — 写/验证
     * 同式对称。此前算 184B 含 crc 字段: 写时字段=0、验证时字段=已存值,
     * 输入差 4B 导致全帧校验必挂 (上机 5/5 FAIL 复现, 宿主机最小用例定位)。 */
    d->crc = 0;
    d->crc = esp_rom_crc32_le(0, (const uint8_t *)d,
                              H500_PREROLL_DESC_BYTES - sizeof(uint32_t));

    s_counter += 320;   /* 16k 域 20ms/帧 */
    s_wr = (s_wr + 1u) % H500_PREROLL_RING_DESCS;
}

bool h500_preroll_ring_snapshot(uint16_t event_id)
{
    if (s_ring == NULL || s_snap == NULL) return false;   /* 降级: unavailable */

    portENTER_CRITICAL(&s_lock);
    if (s_pump_active) {
        /* 并发触发: P 会话在使用快照 — 复用, 不破坏 (AAI-006 §10) */
        portEXIT_CRITICAL(&s_lock);
        s_snap_event = event_id;
        H500_LOGI(LOG_AUDIO, "[PREROLL] snapshot REUSED for event=%u (P session live)",
                  event_id);
        return true;
    }
    /* 冻结写指针: 拷贝区间 [wr-150, wr-1] 与写入点相距 ≥10 槽, 拷贝期无覆盖 */
    uint32_t wr = s_wr;
    portEXIT_CRITICAL(&s_lock);

    for (int i = 0; i < H500_PREROLL_SNAP_FRAMES; i++) {
        uint32_t idx = (wr + (uint32_t)H500_PREROLL_RING_DESCS -
                        (uint32_t)H500_PREROLL_SNAP_FRAMES + (uint32_t)i) %
                       H500_PREROLL_RING_DESCS;
        s_snap[i] = s_ring[idx];   /* 结构体整体拷贝 (含 CRC) */
    }
    s_snap_valid = true;
    s_snap_event = event_id;
    /* 注: newlib nano printf 无 %lld (工程铁律), 时标取低 32 位 µs 打印 */
    H500_LOGI(LOG_AUDIO, "[PREROLL] snapshot FROZEN event=%u t0_counter=%u "
              "t0_us=%lu (3s evidence, %uB)",
              event_id, (unsigned)s_snap[0].sample_counter,
              (unsigned long)((uint32_t)s_snap[0].capture_time_us),
              (unsigned)(H500_PREROLL_SNAP_FRAMES * H500_PREROLL_DESC_BYTES));
    return true;
}

void h500_preroll_ring_close(void)
{
    s_snap_valid = false;
}

bool h500_preroll_ring_have_snapshot(void)
{
    return s_snap_valid;
}

/* ---- 会话 P ---- */

esp_err_t h500_preroll_session_begin(uint16_t session_id)
{
    if (s_ring == NULL || s_snap == NULL) return ESP_ERR_NO_MEM;

    /* 无有效快照 → 自动补冻结 (debug 通道无事件触发的兜底; 正常 AI 流程
     * T0 在事件发送前已冻结, 此处命中 REUSED 分支) */
    if (!s_snap_valid) {
        (void)h500_preroll_ring_snapshot(session_id);
        if (!s_snap_valid) return ESP_ERR_INVALID_STATE;
    }

    s_pump_active  = true;
    s_pump_session = session_id;
    s_pump_cursor  = H500_PREROLL_SNAP_FRAMES - H500_PREROLL_SLICE_FRAMES;
    s_pump_sent    = 0;
    s_done_logged  = false;
    H500_LOGI(LOG_AUDIO, "[PREROLL] session P begin: sess=0x%04x slice=%u frames "
              "(0.96s, counter %u..%u)",
              session_id, (unsigned)H500_PREROLL_SLICE_FRAMES,
              (unsigned)s_snap[s_pump_cursor].sample_counter,
              (unsigned)s_snap[H500_PREROLL_SNAP_FRAMES - 1].sample_counter);
    return ESP_OK;
}

void h500_preroll_session_end(void)
{
    if (s_pump_active) {
        H500_LOGI(LOG_AUDIO, "[PREROLL] session P end: sess=0x%04x sent=%d/%u",
                  s_pump_session, s_pump_sent, (unsigned)H500_PREROLL_SLICE_FRAMES);
    }
    /* [SNAP-LIFE-0911b] 只解绑泵, 不关快照 — 真实时序 set_session(先 end)
     * → begin 若重冻结会把 T0(按钮)证据窗口后移 1-2s, 丢最关键音频。
     * 快照生命周期: 被下一次冻结覆盖 / h500_preroll_ring_close 显式释放。 */
    s_pump_active  = false;
    s_pump_session = 0;
}

bool h500_preroll_session_active(uint16_t session_id)
{
    /* [DSCNN-EVIDFIX-0929] 泵尽后返回 false → audio_service live 抑制解除
     * + rs422 tx 切回 live FIFO — 优先片发完后 (T2→T4 间) live 帧继续
     * 到达主机, CRNN T=3 才有完整 1.92s 证据。
     * 原实现泵尽后仍 true → live 全程抑制 → 证据恒 0.96s (板测 47 帧)。 */
    return s_pump_active && s_pump_session == session_id &&
           s_pump_cursor < H500_PREROLL_SNAP_FRAMES;
}

bool h500_preroll_session_next(uint16_t session_id, uint32_t *out_counter,
                               const uint8_t **out_adpcm, int *out_len)
{
    if (!s_pump_active || s_pump_session != session_id) return false;
    if (s_pump_cursor >= H500_PREROLL_SNAP_FRAMES) {
        /* [T4] 片已发完: 打一条完成日志 (硬限关闭是主机义务, 节点仅提示;
         * 之后 grant 空转到 CLOSE, no_frame 计数照常) */
        if (!s_done_logged) {
            s_done_logged = true;
            H500_LOGI(LOG_AUDIO, "[PREROLL] slice complete %d/%u (0.96s) — "
                      "awaiting CLOSE (T4: host 1.92s hard limit)",
                      s_pump_sent, (unsigned)H500_PREROLL_SLICE_FRAMES);
        }
        return false;
    }

    const h500_preroll_desc_t *d = &s_snap[s_pump_cursor];
    uint32_t crc = esp_rom_crc32_le(0, (const uint8_t *)d,
                                    H500_PREROLL_DESC_BYTES - sizeof(uint32_t));
    if (crc != d->crc) {
        /* 快照撕裂/损坏: 跳过该帧继续 (证据片允许缺口, 主机 PLC 兜底) */
        H500_LOGW(LOG_AUDIO, "[PREROLL] slice[%d] CRC err (cnt=%lu) — skip",
                  s_pump_cursor, (unsigned long)d->sample_counter);
        s_pump_cursor++;
        return h500_preroll_session_next(session_id, out_counter, out_adpcm, out_len);
    }
    if (out_counter) *out_counter = d->sample_counter;
    if (out_adpcm)  *out_adpcm    = d->adpcm;
    if (out_len)    *out_len      = H500_PREROLL_ADPCM_BYTES;
    s_pump_cursor++;
    s_pump_sent++;
    return true;
}

bool h500_preroll_session_encoder_state(uint16_t session_id, uint32_t *out_counter,
                                        int16_t *out_prev, int16_t *out_step)
{
    if (!s_pump_active || s_pump_session != session_id) return false;
    /* STATE_SYNC 锚点 = 片内尚未发送的首帧 (断点重同步语义:
     * 若已发出 N 帧, 主机下次 sync 应从第 N+1 帧续解) */
    int idx = (s_pump_cursor < H500_PREROLL_SNAP_FRAMES)
              ? s_pump_cursor : (H500_PREROLL_SNAP_FRAMES - 1);
    const h500_preroll_desc_t *d = &s_snap[idx];
    if (out_counter) *out_counter = d->sample_counter;
    if (out_prev)    *out_prev    = d->predictor;
    if (out_step)    *out_step    = d->step_index;
    return true;
}

int h500_preroll_session_sent(void)
{
    return s_pump_sent;
}
