/**
 * @file rs422_service.c
 * @brief H-500 RS-422 Service Layer — L1 H500-PTI-004 v0.1 实现
 *
 */

#include "rs422_service.h"
#include "h500_log.h"
#include "h500_watchdog.h"   /* [SUPV-S1-0916] heartbeat touch */
#include "h500_error.h"
#include "hal/h500_uart_hal.h"
#include "device_mgr.h"      /* h500_device_get_id() 取本机 SRC 地址 */
#include "audio_service.h"    /* h500_audio_grant_stale() for grant window check */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/stream_buffer.h"

#include "esp_timer.h"
#include "esp_random.h"
#include "esp_rom_sys.h"   /* ets_delay_us() — ESP-IDF v5 规范头, B2 busy_wait */
#include <stdio.h>         /* snprintf — [LOG-DEFER] 延迟打印格式化 */
#include <string.h>


static StreamBufferHandle_t     g_rx_stream   = NULL;

static h500_rs422_dispatch_cb_t g_dispatch    = NULL;
static void                    *g_dispatch_ud = NULL;

/* ---- [IDEM-0910] 传输级幂等缓存 (S04 §4 传输重复抑制) ----
 * 键 = SRC+SEQ+TYPE+SUBTYPE, 保留最近 16 条, 60s 有效。
 * 请求帧命中 → 不再投递执行 (防 RESET/OPEN/SET 类副作用重复), 改为重放
 * 已缓存的响应帧。响应捕获: h500_rs422_send 遇 dst=MAIN 且 FLAGS.RESPONSE
 * 时回填匹配槽位 (seq/type/sub 三字段即可唯一定位, src 恒=MAIN)。 */
#define IDEM_MAX      16
#define IDEM_TTL_MS   60000u
#define IDEM_RSP_MAX  128u
typedef struct {
    bool     used;
    bool     has_rsp;      /* 响应已捕获 (未捕获的命中走原投递路径) */
    uint32_t recv_ms;
    uint16_t seq;
    uint8_t  src;
    uint8_t  type;
    uint8_t  subtype;
    uint8_t  rsp_flags;
    uint16_t rsp_len;
    uint8_t  rsp[IDEM_RSP_MAX];
} idem_ent_t;
static idem_ent_t   s_idem[IDEM_MAX];
static int          s_idem_next = 0;
static portMUX_TYPE s_idem_lock = portMUX_INITIALIZER_UNLOCKED;

/* 有响应、有副作用的请求类型才进缓存 (DATA/EVENT/GRANT/DISCOVERY 排除:
 * DATA 高速率、EVENT.CONFIRM/GRANT 天然幂等、DISCOVER 重发是枚举协议本体) */
static bool idem_type_interesting(uint8_t type, uint8_t sub)
{
    if (type == H500_TYPE_STATUS || type == H500_TYPE_CONTROL ||
        type == H500_TYPE_CONFIG || type == H500_TYPE_OTA) return true;
    if (type == H500_TYPE_AUDIO &&
        (sub == H500_SUB_AUDIO_OPEN || sub == H500_SUB_AUDIO_CLOSE || sub == H500_SUB_AUDIO_LOCAL_WAV)) return true;
    return false;
}

/* 命中重复且已缓存响应 → 重放并返回 true (调用方跳过投递) */
static bool idem_on_request(const h500_cmd_t *c)
{
    if (c->dst == H500_ADDR_BROADCAST) return false;      /* 广播走 0906e 忽略路径 */
    if (!idem_type_interesting(c->type, c->subtype)) return false;

    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    uint8_t  rsp[IDEM_RSP_MAX];
    uint8_t  rsp_flags = 0;
    uint16_t rsp_len   = 0;
    bool     replay    = false;
    int      hit = -1, slot;

    portENTER_CRITICAL(&s_idem_lock);
    for (int i = 0; i < IDEM_MAX; i++) {
        if (!s_idem[i].used) continue;
        if (s_idem[i].src == c->src && s_idem[i].seq == c->seq &&
            s_idem[i].type == c->type && s_idem[i].subtype == c->subtype) {
            hit = i;
            break;
        }
    }
    if (hit >= 0 && (uint32_t)(now - s_idem[hit].recv_ms) < IDEM_TTL_MS &&
        s_idem[hit].has_rsp) {
        rsp_flags = s_idem[hit].rsp_flags;
        rsp_len   = s_idem[hit].rsp_len;
        memcpy(rsp, s_idem[hit].rsp, rsp_len);
        replay = true;
    } else if (hit >= 0 && (uint32_t)(now - s_idem[hit].recv_ms) < IDEM_TTL_MS) {
        portEXIT_CRITICAL(&s_idem_lock);
        // WAV retries can arrive while the first command is queued/executing.
        // Keep exactly one execution; its response will be cached for subsequent retries.
        if(c->type==H500_TYPE_AUDIO && c->subtype==H500_SUB_AUDIO_LOCAL_WAV)return true;
        return false;   /* Other legacy commands retain their existing policy. */
    } else {
        slot         = (hit >= 0) ? hit : s_idem_next;
        s_idem_next  = (s_idem_next + 1) % IDEM_MAX;
        s_idem[slot].used    = true;
        s_idem[slot].has_rsp = false;
        s_idem[slot].recv_ms = now;
        s_idem[slot].src     = c->src;
        s_idem[slot].seq     = c->seq;
        s_idem[slot].type    = c->type;
        s_idem[slot].subtype = c->subtype;
    }
    portEXIT_CRITICAL(&s_idem_lock);

    if (replay) {
        H500_LOGI(LOG_RS422, "[IDEM] dup SEQ=0x%04x type=0x%02x/%02x -> replay cached rsp",
                  c->seq, c->type, c->subtype);
        h500_rs422_send(H500_ADDR_MAIN, rsp_flags, c->type, c->subtype,
                        c->seq, rsp, rsp_len);
        return true;
    }
    return false;
}

/* [IDEM-CLOSE-FLUSH-0911c] 会话生命周期边界: CLOSE 后清 TYPE_AUDIO 缓存条目。
 * AUDIO.OPEN 是有状态命令 (建立会话): CLOSE 之后的同键 OPEN 是新语义请求而
 * 非重发 —— 不清则 60s 内同 SEQ 重开会话被缓存 OK 回放, set_session 实际未
 * 执行 (实测: h500_host 每次进程 SEQ 从固定值重启, 两次 play 间隔 25s<60s,
 * 第二次 OPEN 回放 ACK 后节点静默, UL/DL 全断)。OPEN/CLOSE 自身的真实重发
 * 去重不受影响 (flush 只发生在 CLOSE 处理之后)。 */
void h500_rs422_idem_flush_audio(void)
{
    portENTER_CRITICAL(&s_idem_lock);
    for (int i = 0; i < IDEM_MAX; i++) {
        if (s_idem[i].used && s_idem[i].type == H500_TYPE_AUDIO) {
            s_idem[i].used    = false;
            s_idem[i].has_rsp = false;
        }
    }
    portEXIT_CRITICAL(&s_idem_lock);
}

/* 响应捕获 (h500_rs422_send 内调用, 任意任务上下文) */
static void idem_on_response(uint8_t type, uint8_t subtype, uint16_t seq,
                             uint8_t flags, const uint8_t *payload, uint16_t len)
{
    portENTER_CRITICAL(&s_idem_lock);
    for (int i = 0; i < IDEM_MAX; i++) {
        if (s_idem[i].used && !s_idem[i].has_rsp &&
            s_idem[i].seq == seq && s_idem[i].type == type &&
            s_idem[i].subtype == subtype) {
            s_idem[i].rsp_len =
                (len > IDEM_RSP_MAX) ? IDEM_RSP_MAX : len;
            memcpy(s_idem[i].rsp, payload, s_idem[i].rsp_len);
            s_idem[i].rsp_flags = flags;
            s_idem[i].has_rsp   = true;
            break;
        }
    }
    portEXIT_CRITICAL(&s_idem_lock);
}
static TaskHandle_t             g_tx_th       = NULL;
static TaskHandle_t             g_rx_th       = NULL;
static bool                     g_started     = false;
static volatile uint32_t g_stat_count_ok      = 0;   /* CRC+VERSION+LEN 全过, 合法帧 */
static volatile uint32_t g_stat_count_crc     = 0;   /* CRC 错误 */
static volatile uint32_t g_stat_count_short   = 0;   /* decoded < 12B (cobs_len 太短) */
static volatile uint32_t g_stat_count_length  = 0;   /* LEN 越界 / decoded 长度不符 */
static volatile uint32_t g_stat_count_version = 0;   /* VERSION/FLAGS 保留位不匹配 */

/* [UL-FIFO-0915] 4 帧小 FIFO 取代单 slot:
 * 实测 (10-v1.5/02) AEC 开启后产帧耗时加长, "grant 早于下一帧产出"的相位
 * 边缘浪费升至 no_frame=9.6~20% (会话间随起始相位随机, 0~20%), 主机侧表现
 * 为 UL loss 25%。FIFO 缓冲"已产帧未 grant"的帧, grant 到时取最旧:
 *   - REQ-010 语义不变: 1 grant = 1 帧(不重发/不 carryover 旧 grant)
 *   - 深度 4 → 满时丢最旧 (与单槽覆盖语义一致), 最大附加延迟 80ms
 *   - grant 停发时 FIFO 停在满位, 恢复后先清积压 (同样丢最旧) */
#define H500_UL_FIFO_DEPTH 4
#define H500_UL_FIFO_MASK  (H500_UL_FIFO_DEPTH - 1)
static h500_adpcm_frame_t       g_frame_fifo[H500_UL_FIFO_DEPTH];
static volatile uint32_t        g_fifo_wr = 0, g_fifo_rd = 0;  /* 线性递增计数 */
static portMUX_TYPE            g_frame_lock  = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t        s_uplink_drop = 0;   /* 音频丢帧计数(诊断) */
static volatile uint32_t        s_uplink_drop_no_frame = 0;
static volatile uint32_t        s_uplink_drop_reject   = 0;
static volatile uint32_t        s_ul_fifo_drop_oldest  = 0;   /* [FDX-SNAP-0927] UL FIFO 满丢最旧计数 (原盲区: 生产侧静默丢弃, 无任何出口) */
static volatile uint64_t        s_ul_tx_end_us = 0;

/* ---- [UL-BEAT-DIAG 0912] no_frame 侧节拍探针 ----
 * 统计 "grant 到达取空时, 距上次产帧过了多久" (桶宽 4ms)。
 * 若直方图呈 16ms 整数倍簇 → 证实 16ms 产帧节拍 vs 20ms grant 节拍失配,
 *   修复方向 = 单 slot 改小 FIFO (深度 2~3) 吸收节拍差。 */
static volatile uint32_t        s_nf_cnt          = 0;
static volatile uint64_t        s_nf_gap_min_us   = 0;
static volatile uint64_t        s_nf_gap_max_us   = 0;
static volatile uint64_t        s_nf_gap_sum_us   = 0;
static volatile uint32_t        s_nf_gap_hist[10] = {0};  /* [0,4) [4,8) ... [36,∞) */

static SemaphoreHandle_t        g_uart_tx_mux = NULL;
static uint16_t                 g_seq_counter = 0;

typedef h500_diag_rec_t diag_rec_t;
#define DIAG_Q_LEN   32
static QueueHandle_t            s_diag_q = NULL;

static void diag_log_task(void *arg)
{
    (void)arg;
    diag_rec_t r;
    char line[192];
    while (1) {
        if (xQueueReceive(s_diag_q, &r, portMAX_DELAY) != pdPASS) continue;
        if (r.kind == 0) {
            /* [TX-OK] #cnt seq=... b2dly=..us de_on=..us flush_w=..us total=..us */
            snprintf(line, sizeof(line),
                     "[TX-OK] #%lu seq=%u b2dly=%luus de_on=%luus flush_w=%luus total=%luus%s%s%s",
                     (unsigned long)r.a, (unsigned)r.seq,
                     (unsigned long)r.b, (unsigned long)r.c,
                     (unsigned long)r.d, (unsigned long)r.e,
                     (r.flags & 0x1) ? "" : " drain=TIMEOUT",
                     (r.flags & 0x2) ? "" : " flush=TIMEOUT",
                     (r.flags & 0x4) ? "" : " w!=n");
            H500_LOGI(LOG_RS422, "%s", line);
        } else if (r.kind == 1) {
            /* [DL-CORRUPT] r=.. cobs=.. | t-grant=.. t-ultx=.. drop=.. ovf=.. rearm=.. rx=.. */
            snprintf(line, sizeof(line),
                     "[DL-CORRUPT] r=0x%x cobs=%u | t-grant=%ld t-ultx=%ld drop=%lu ovf=%lu rearm=%lu rx=%lu",
                     (unsigned)r.a, (unsigned)r.b,
                     (long)r.c, (long)r.d,
                     (unsigned long)r.e, (unsigned long)r.f,
                     (unsigned long)r.g, (unsigned long)r.h);
            H500_LOGW(LOG_RS422, "%s", line);
        } else if (r.kind == 2) {
            /* [LOG-DEFER] PLC 行(audio_service output_task 投递): seq 复用为 session。
             * 字段与 audio_service 原 [DL-LOSS-SRC2] 判读注释一致。 */
            snprintf(line, sizeof(line),
                     "PLC: lost %u samples (counter %u→%u, session=0x%04x) "
                     "[src: qfull=%lu late=%lu reord=%lu crc=%lu short=%lu len=%lu ver=%lu]",
                     (unsigned)r.a, (unsigned)r.b, (unsigned)r.c, (unsigned)r.seq,
                     (unsigned long)r.d, (unsigned long)r.e, (unsigned long)r.f,
                     (unsigned long)r.g, (unsigned long)r.h,
                     (unsigned long)r.i, (unsigned long)r.j);
            H500_LOGW(LOG_AUDIO, "%s", line);
        }
    }
}

void h500_rs422_diag_post(const h500_diag_rec_t *rec)
{
    if (s_diag_q && rec) (void)xQueueSend(s_diag_q, rec, 0);
}

#define RS422_RX_SOFT_TIMEOUT_MS  200

size_t IRAM_ATTR h500_cobs_encode(const uint8_t *in, size_t n, uint8_t *out, size_t cap)
{
    if (!in || !out || n == 0) return 0;
    /* 上限校验: n + ceil(n/254) + 1(余量), 与 H500_MAX_COBS 一致 */
    size_t need = n + (n / 254) + 1;
    if (cap < need) return 0;

    size_t  code_idx = 0;     /* 当前 code byte 在 out 的位置 */
    size_t  out_idx  = 1;     /* 数据从 out[1] 起, out[0] 留给首个 code */
    uint8_t code     = 1;     /* 距离计数, 1..255 */

    for (size_t i = 0; i < n; i++) {
        if (in[i] == 0x00) {
            /* 遇 0x00: 写回当前 code, 开新块 */
            out[code_idx] = code;
            code_idx = out_idx;
            code = 1;
            out_idx++;
        } else {
            out[out_idx++] = in[i];
            code++;
            if (code == 0xFF) {   /* 块满 254 字节无 0x00, 强制写 code */
                out[code_idx] = code;
                code_idx = out_idx;
                code = 1;
                out_idx++;
            }
        }
    }
    out[code_idx] = code;     /* 最后一个 code byte */
    return out_idx;
}

size_t IRAM_ATTR h500_cobs_decode(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap)
{
    if (!in || !out || in_len == 0) return 0;
    size_t out_idx = 0;
    size_t i = 0;
    while (i < in_len) {
        uint8_t code = in[i];
        if (code == 0) return 0;                  /* COBS body 不应含 0x00, malformed */
        if (i + code > in_len) return 0;          /* 跨界, malformed */
        /* [COBS-MEMCPY-0903] 块拷贝替代逐字节循环 (RX 热路径: 50fps × 184B) */
        size_t cnt = (size_t)(code - 1);
        if (out_idx + cnt > out_cap) return 0;    /* 输出溢出 */
        if (cnt) memcpy(&out[out_idx], &in[i + 1], cnt);
        out_idx += cnt;
        i += code;
        /* 非最后块且 code < 255 → 补一个隐含 0x00 (code==255 表示无 0x00) */
        if (i < in_len && code < 0xFF) {
            if (out_idx >= out_cap) return 0;
            out[out_idx++] = 0x00;
        }
    }
    return out_idx;
}

/* [IRAM-0915] 热路径进 IRAM (调度文: flash SPI 访问 ~100ns vs SRAM ~10ns;
 * grant 窗余量 77µs 级, cache miss 抖动有感)。crc16 每帧最多 1KB 逐字节,
 * frame_decode 含 COBS 解码, 均在 bus_rx/tx 快路径上 */
IRAM_ATTR uint16_t h500_crc16_ccitt_false(const uint8_t *p, size_t n)
{
    if (!p || n == 0) return 0xFFFF;
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)p[i] << 8;
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000) crc = (uint16_t)((crc << 1) ^ 0x1021);
            else              crc = (uint16_t)(crc << 1);
        }
    }
    return crc;
}


int h500_frame_encode(uint8_t flags, uint8_t dst, uint8_t src,
                      uint16_t seq, uint8_t type, uint8_t subtype,
                      const uint8_t *payload, uint16_t len,
                      uint8_t *wire_out, size_t wire_cap)
{
    if (!wire_out)                        return -1;
    if (len > 0 && !payload)              return -1;
    if (len > H500_MAX_PAYLOAD)           return -1;

    /* decoded 帧: header(10) + payload(len) + CRC(2), 上限 H500_MAX_DECODED(1036) */
    uint8_t  decoded[H500_MAX_DECODED];
    size_t   decoded_len = (size_t)H500_HEADER_BYTES + len + H500_CRC_BYTES;


    size_t   need_wire  = decoded_len + (decoded_len + 253) / 254 + 1;
    if (wire_cap < need_wire)             return -1;   /* 调用方缓冲不够 */

    /* 显式 LE 序列化 header (REQ-004: 禁止 packed struct 当 wire ABI) */
    decoded[0] = H500_PROTO_VERSION;                 /* off0 VERSION, 必须 0x01 */
    decoded[1] = flags;                              /* off1 FLAGS */
    decoded[2] = dst;                                /* off2 DST */
    decoded[3] = src;                                /* off3 SRC */
    decoded[4] = (uint8_t)(seq & 0xFF);              /* off4 SEQ low byte */
    decoded[5] = (uint8_t)((seq >> 8) & 0xFF);       /* off5 SEQ high byte */
    decoded[6] = type;                               /* off6 TYPE */
    decoded[7] = subtype;                            /* off7 SUBTYPE */
    decoded[8] = (uint8_t)(len & 0xFF);              /* off8 LEN low byte */
    decoded[9] = (uint8_t)((len >> 8) & 0xFF);       /* off9 LEN high byte */

    if (len > 0) memcpy(&decoded[H500_HEADER_BYTES], payload, len);

    /* CRC 范围 = offset 0..9+LEN (header + payload), 不含 CRC 自身 */
    uint16_t crc = h500_crc16_ccitt_false(decoded, H500_HEADER_BYTES + len);
    decoded[H500_HEADER_BYTES + len]     = (uint8_t)(crc & 0xFF);        /* LE low byte first */
    decoded[H500_HEADER_BYTES + len + 1] = (uint8_t)((crc >> 8) & 0xFF); /* LE high byte */

    /* COBS encode → 追加 0x00 delimiter */
    size_t cobs_n = h500_cobs_encode(decoded, decoded_len,
                                     wire_out, wire_cap - 1);
    if (cobs_n == 0) return -1;
    wire_out[cobs_n] = 0x00;
    return (int)(cobs_n + 1);
}

IRAM_ATTR esp_err_t h500_frame_decode(const uint8_t *cobs_body, size_t cobs_len,
                            h500_cmd_t *out_cmd, uint8_t *decoded_buf,
                            size_t decoded_cap)
{
    if (!cobs_body || !out_cmd || !decoded_buf)  return ESP_ERR_INVALID_ARG;
    if (cobs_len == 0)                           return ESP_ERR_INVALID_SIZE;
    if (decoded_cap < H500_HEADER_BYTES + H500_CRC_BYTES)
                                                  return ESP_ERR_INVALID_SIZE;

    size_t decoded_n = h500_cobs_decode(cobs_body, cobs_len,
                                       decoded_buf, decoded_cap);
    if (decoded_n < H500_HEADER_BYTES + H500_CRC_BYTES)
        return ESP_ERR_INVALID_SIZE;   /* 最小帧 = header(10) + CRC(2), LEN=0 */

    /* 显式 deserialize (LE read) */
    out_cmd->version = decoded_buf[0];
    out_cmd->flags    = decoded_buf[1];
    out_cmd->dst      = decoded_buf[2];
    out_cmd->src      = decoded_buf[3];
    out_cmd->seq      = (uint16_t)decoded_buf[4]
                      | ((uint16_t)decoded_buf[5] << 8);
    out_cmd->type     = decoded_buf[6];
    out_cmd->subtype  = decoded_buf[7];
    out_cmd->len      = (uint16_t)decoded_buf[8]
                      | ((uint16_t)decoded_buf[9] << 8);


    if (out_cmd->version != H500_PROTO_VERSION)
        return ESP_ERR_INVALID_STATE;

    /* FLAGS b4..b7 reserved must=0, 否则 BAD_VERSION (REQ-001) */
    if (out_cmd->flags & 0xF0)
        return ESP_ERR_INVALID_STATE;

    /* LEN 校验 */
    if (out_cmd->len > H500_MAX_PAYLOAD)
        return ESP_ERR_INVALID_SIZE;
    if (decoded_n != H500_HEADER_BYTES + out_cmd->len + H500_CRC_BYTES)
        return ESP_ERR_INVALID_SIZE;

    uint16_t calc = h500_crc16_ccitt_false(decoded_buf,
                                          H500_HEADER_BYTES + out_cmd->len);
    uint16_t stored = (uint16_t)decoded_buf[H500_HEADER_BYTES + out_cmd->len]
                    | ((uint16_t)decoded_buf[H500_HEADER_BYTES + out_cmd->len + 1] << 8);
    if (calc != stored)
        return ESP_ERR_INVALID_CRC;

    out_cmd->payload = (const uint8_t *)&decoded_buf[H500_HEADER_BYTES];
    return ESP_OK;
}

uint16_t h500_rs422_allocate_seq(void)
{
    uint16_t s = g_seq_counter;
    g_seq_counter = (uint16_t)(g_seq_counter + 1);   /* 自然 wrap @ 65536 */
    return s;
}

/* [SPEEDTEST-0826] 获取协议帧接收统计快照 (volatile 读, 32-bit MCU 原子, 无需锁) */
void h500_rs422_get_stats(h500_rs422_stats_t *out)
{
    if (!out) return;
    out->ok      = g_stat_count_ok;
    out->crc     = g_stat_count_crc;
    out->short_  = g_stat_count_short;
    out->length  = g_stat_count_length;
    out->version = g_stat_count_version;
}


void h500_rs422_get_uplink_drops(uint32_t *no_frame, uint32_t *reject)
{
    if (no_frame) *no_frame = s_uplink_drop_no_frame;
    if (reject)   *reject   = s_uplink_drop_reject;
}

/* [FDX-SNAP-0927] UL FIFO 满丢最旧计数 (只读, 32-bit volatile 原子) */
uint32_t h500_rs422_get_ul_fifo_drops(void)
{
    return s_ul_fifo_drop_oldest;
}

/* [UL-BEAT-DIAG 0912] 打印 no_frame 侧节拍统计 (桶宽 4ms)。
 * 判读:
 *   n=0                 → 产帧/取帧节拍匹配, 不存在取空
 *   gap 集中在 [0,4)     → 帧刚被取走下一帧还没产(纯节拍差, 加 FIFO 可解)
 *   gap 呈 16ms 整数倍簇 → 16ms 产帧块 vs 20ms grant 不整除 (根因坐实)
 *   gap 大且分散(>36ms)  → 产帧侧被长时间抢占 (CPU/优先级问题, 非节拍差) */
void h500_rs422_ul_beat_dump(void)
{
    char hb[96];
    int  hn = 0, i;

    if (s_nf_cnt == 0) {
        H500_LOGI(LOG_RS422, "[UL-BEAT] no_frame n=0 (无取空, 节拍匹配良好)");
        return;
    }

    for (i = 0; i < 10; i++) {
        int remain = (int)sizeof(hb) - hn;
        int r;
        if (remain <= 1) break;
        r = snprintf(hb + hn, (size_t)remain, "%lu%s",
                     (unsigned long)s_nf_gap_hist[i], (i == 9) ? "" : ",");
        if (r > 0) hn += r;
    }
    H500_LOGI(LOG_RS422,
              "[UL-BEAT] no_frame n=%lu gap_us min/avg/max=%lu/%lu/%lu hist4ms=[%s]",
              (unsigned long)s_nf_cnt,
              (unsigned long)s_nf_gap_min_us,
              (unsigned long)(s_nf_gap_sum_us / s_nf_cnt),
              (unsigned long)s_nf_gap_max_us, hb);
}

/* [FDX-DIAG 2026-09-02] 会话级清零: AUDIO.OPEN (set_session) 时调用 */
void h500_rs422_reset_uplink_drops(void)
{
    s_uplink_drop_no_frame = 0;
    s_uplink_drop_reject   = 0;
    s_ul_fifo_drop_oldest  = 0;   /* [FDX-SNAP-0927] 会话级口径统一 */
    /* [UL-FIFO-0915] 会话开启: 清空跨会话残留帧 */
    portENTER_CRITICAL(&g_frame_lock);
    g_fifo_wr = g_fifo_rd = 0;
    portEXIT_CRITICAL(&g_frame_lock);
    /* [UL-BEAT-DIAG 0912] 节拍探针随会话清零, 避免跨会话串数据 */
    s_nf_cnt        = 0;
    s_nf_gap_min_us = 0;
    s_nf_gap_max_us = 0;
    s_nf_gap_sum_us = 0;
    memset((void *)s_nf_gap_hist, 0, sizeof(s_nf_gap_hist));
}


/* [DEDUP-RESET-0916] RX-DEDUP 水位提升为文件级 + 会话边界重置 API。
 * 上机实证: 跨 h500_host 进程实例 SEQ 回退 ~349 帧 (< 重同步阈值 512)
 * 被单调门全拦 → 新会话 DL 7 秒黑洞, 爬过旧水位才恢复。新会话 = SEQ 域
 * 重开, AUDIO.OPEN 时重置水位重新学习 (语义同 IDEM-CLOSE-FLUSH)。 */
static uint16_t s_data_seq_last     = 0;
static bool     s_data_seq_valid    = false;
static uint16_t s_data_seq_back_cnt = 0;
static uint32_t s_dedup_drop        = 0;
static uint32_t s_rp_data = 0, s_rp_evt = 0;
static uint32_t *s_rp_bytes_p = NULL;   /* [RX-PROBE-0915] 关闭时恒 NULL, 增量点判空自灭 */

void h500_rs422_dedup_reset(void)
{
    s_data_seq_valid = false;      /* 水位失效, 下一帧重新锚定 */
    s_data_seq_back_cnt = 0;
}

static void rs422_rx_task(void *arg)
{
    (void)arg;
    /* [RX-DEDUP-0915d] AUDIO.DATA 单调 SEQ 门: UHCI rearm 在背靠背无间隔
     * 流下会重复投递同一 DMA 缓冲 (0915 实测 450~760KB/s 重复帧风暴, 重放
     * 窗口 ~8KB≈40 帧, 8 深度环形窗口接不住——0915d 首验 dedup_drop≈0 实证)。
     * DL DATA 为 fire-and-forget 无重传, 主机 SEQ 递增 → 大幅回退即重放。
     * 容忍小步回退 (合法跨线程乱序), 见 RX_DEDUP_REORDER_TOL。不改变 IDEM
     * 的 DATA 豁免语义 (S04 §4)。 */
#define RX_DEDUP_REORDER_TOL 16u   /* ≤16 帧回退视为发送侧乱序, 放行 */
    static uint8_t cobs_buf[H500_MAX_COBS];   /* COBS body 累积缓冲 */
    static uint8_t decoded[H500_MAX_DECODED]; /* decode 输出缓冲 */
    static uint8_t chunk[256];               /* [BATCH-0823] 批量读缓冲, 一次取多字节 */
    size_t   cobs_len = 0;
    TickType_t last_byte_tick = 0;

    while (1) {
        h500_hb_touch(H500_HB_RS422_RX);   /* [SUPV-S1-0916] 50ms 超时阻塞, 周期醒 */
        /* [RX-PROBE-0915] 接收侧节拍探针 (排查 DL-STALL): 每秒打印
         * 排空字节/成功帧/不同帧型 dispatch 计数。[QUIET-0915] 挂总开关
         * CONFIG_H500_LOG_PROBES (默认关); 关闭时 s_rp_bytes_p 为 NULL,
         * 各增量点判空自灭, 零开销。 */
#ifdef CONFIG_H500_LOG_PROBES
        {
            static int64_t rp_sec_us = 0;
            static uint32_t rp_bytes = 0, rp_ok0 = 0, rp_data0 = 0, rp_evt0 = 0, rp_dup0 = 0;
            int64_t now_us = esp_timer_get_time();
            if (rp_sec_us == 0) {
                rp_sec_us = now_us;
                rp_ok0 = g_stat_count_ok; rp_data0 = s_rp_data; rp_evt0 = s_rp_evt; rp_dup0 = s_dedup_drop;
            }
            if (now_us - rp_sec_us >= 1000000) {
                /* [RX-PROBE-0915] 空闲静默 (无字节不打印); 32 位打印避免
                 * newlib nano %lld 参数错位 (项目已知坑) */
                if (rp_bytes > 0) {
                    H500_LOGI(LOG_RS422,
                              "[RX-PROBE] drained=%uB ok+%u audata+%u dedup_drop+%u auevt+%u",
                              (unsigned)rp_bytes,
                              (unsigned)(g_stat_count_ok - rp_ok0),
                              (unsigned)(s_rp_data - rp_data0),
                              (unsigned)(s_dedup_drop - rp_dup0),
                              (unsigned)(s_rp_evt - rp_evt0));
                }
                rp_bytes = 0; rp_sec_us = now_us;
                rp_ok0 = g_stat_count_ok; rp_data0 = s_rp_data; rp_evt0 = s_rp_evt; rp_dup0 = s_dedup_drop;
            }
            s_rp_bytes_p = &rp_bytes;
        }
#endif /* CONFIG_H500_LOG_PROBES */
        if (h500_uart_rx_rearm_pending()) {
            h500_uart_rearm_rx();
        }

        size_t got = xStreamBufferReceive(g_rx_stream, chunk, sizeof(chunk),
                                          pdMS_TO_TICKS(50));
        if (got == 0) {
            if (cobs_len > 0 &&
                (xTaskGetTickCount() - last_byte_tick) >
                    pdMS_TO_TICKS(RS422_RX_SOFT_TIMEOUT_MS)) {
                h500_error_report(H500_SEV_WARN, H500_ERR_RS422_TIMEOUT,
                                  (uint32_t)cobs_len);
                cobs_len = 0;
            }
            ulTaskNotifyTake(pdTRUE, 0);
            continue;
        }
        ulTaskNotifyTake(pdTRUE, 0);
        last_byte_tick = xTaskGetTickCount();
        if (s_rp_bytes_p) *s_rp_bytes_p += (uint32_t)got;   /* [RX-PROBE-0915] */

        for (size_t i = 0; i < got; i++) {
            uint8_t b = chunk[i];
            if (b == 0x00) {
                /* COBS frame delimiter: 切帧送 decode */
                if (cobs_len == 0) continue;   /* 连续 0x00 / 帧间空闲, 忽略 */

                h500_cmd_t cmd;
                esp_err_t r = h500_frame_decode(cobs_buf, cobs_len,
                                                &cmd, decoded, sizeof(decoded));
                if (r == ESP_OK) {
                    g_stat_count_ok++;
                    if (cmd.type == H500_TYPE_AUDIO && cmd.subtype == H500_SUB_AUDIO_DATA) s_rp_data++;   /* [RX-PROBE-0915] */
                    if (cmd.type == H500_TYPE_EVENT) s_rp_evt++;                                        /* [RX-PROBE-0915] */
                    /* [RX-DEDUP-0915d2] DATA 单调 SEQ 门 (容忍小乱序):
                     * 丢弃条件 ①精确重复 (delta==0) ②大幅回退 (>RX_DEDUP_REORDER_TOL,
                     * 驱动重放窗口 ~8KB≈40 帧)。RK 传输层 nextSeq() 分配与 tx_mutex
                     * 上线顺序存在跨线程竞态 (对讲 upLoop+grantLoop+PING 并发), 合法
                     * 帧可回退 1~3 — 小步回退放行, 否则误杀对讲 DL (0915 SoundRecorder
                     * intercom 无声事故)。连续大幅回退 ≥512 判主机 SEQ 重播种, 重同步。 */
                    bool dup = false;
                    if (cmd.type == H500_TYPE_AUDIO && cmd.subtype == H500_SUB_AUDIO_DATA) {
                        if (s_data_seq_valid) {
                            uint16_t delta = (uint16_t)(cmd.seq - s_data_seq_last);
                            bool big_back = (delta > 32768u) &&
                                            ((uint16_t)(0u - delta) > RX_DEDUP_REORDER_TOL);
                            if (delta == 0 || big_back) {
                                dup = true;
                                s_dedup_drop++;
                                if (++s_data_seq_back_cnt >= 512u) {
                                    /* 连续回退过多: 主机 SEQ 重播种 (重启), 重同步 */
                                    s_data_seq_valid = false;
                                    s_data_seq_back_cnt = 0;
                                }
                            } else {
                                s_data_seq_back_cnt = 0;
                            }
                        }
                        if (!dup) {
                            s_data_seq_last  = cmd.seq;
                            s_data_seq_valid = true;
                        }
                    }
                    /* [IDEM-0910] 重复请求: 已重放缓存响应 → 跳过投递执行 */
                    if (!dup && !idem_on_request(&cmd) && g_dispatch) {
                        g_dispatch(&cmd, g_dispatch_ud);
                    }
                } else if (r == ESP_ERR_INVALID_STATE) {
                    g_stat_count_version++;
                    h500_error_report(H500_SEV_INFO, H500_ERR_RS422_FRAMING,
                                      (uint32_t)r);
                } else if (r == ESP_ERR_INVALID_CRC) {
                    g_stat_count_crc++;
                    h500_error_report(H500_SEV_WARN, H500_ERR_RS422_CRC,
                                      (uint32_t)cobs_len);
                } else if (r == ESP_ERR_INVALID_SIZE) {
                    if (cobs_len < H500_HEADER_BYTES + H500_CRC_BYTES)
                        g_stat_count_short++;
                    else
                        g_stat_count_length++;
                    h500_error_report(H500_SEV_WARN, H500_ERR_RS422_FRAMING,
                                      (uint32_t)r);
                } else {
                    g_stat_count_short++;
                    h500_error_report(H500_SEV_WARN, H500_ERR_RS422_FRAMING,
                                      (uint32_t)r);
                }

                if (r != ESP_OK) {
                    if (h500_uart_rx_rearm_pending()) {
                        h500_uart_rearm_rx();   /* 打印路径前先把 DMA 挂回去 */
                    }
                    static uint32_t corr_log_cnt = 0;
                    if (corr_log_cnt < 50) {
                        corr_log_cnt++;
                        int64_t now = esp_timer_get_time();
                        uint64_t ga = h500_audio_grant_last_arrival_us();
                        diag_rec_t dr = {
                            .kind = 1,
                            .a    = (uint32_t)r,
                            .b    = (uint32_t)cobs_len,
                            .c    = (ga != 0) ? (uint32_t)(now - (int64_t)ga) : 0xFFFFFFFFu,
                            .d    = (s_ul_tx_end_us != 0)
                                      ? (uint32_t)(now - (int64_t)s_ul_tx_end_us) : 0xFFFFFFFFu,
                            .e    = h500_uart_rx_dropped_take(),
                            .f    = h500_uart_rx_hw_ovf_take(),
                            .g    = h500_uart_rearm_count(),
                            .h    = h500_uart_rx_bytes_total(),
                        };
                        if (s_diag_q) xQueueSend(s_diag_q, &dr, 0);
                    }
                }
                cobs_len = 0;
            } else {
                if (cobs_len >= H500_MAX_COBS) {
                    h500_error_report(H500_SEV_WARN, H500_ERR_RS422_OVERFLOW,
                                      (uint32_t)cobs_len);
                    cobs_len = 0;
                    continue;
                }
                cobs_buf[cobs_len++] = b;
            }
        }
    }
}

static void rs422_tx_task(void *arg)
{
    (void)arg;
    static uint8_t wire[H500_AUDIO_MAX_WIRE + 32] __attribute__((aligned(4)));

    while (1) {

        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);   /* 等 grant 到达唤醒, 清零 */
        h500_rs422_txloop_note();
        uint64_t grant_arrival = 0;
        uint32_t grant_soff    = 0, grant_win = 0;
        uint16_t grant_sess    = 0;
        uint8_t  grant_flags   = 0;
        if (!h500_audio_grant_consume_ex(&grant_arrival, &grant_soff,
                                         &grant_win, &grant_sess,
                                         &grant_flags)) {
            s_uplink_drop++;
            s_uplink_drop_reject++;
            continue;
        }

        uint8_t src = h500_device_get_id();   /* 本机 node_id 或 0xFE */

        /* [GRANT-B0-0915] S04:161: grant 仅两型 — regular=0 (DATA×1,
         * STATE_SYNC 禁止) 与 SYNC_ONLY=b0+b1=0x03 (STATE_SYNC×2, DATA
         * 禁止)。b0/b1 单独置位 (0x01/0x02) 无定义 → 拒绝该 grant
         * (消费即弃, 不 carryover), 主机下个 SF 重发正确型。 */
        uint32_t gmode = grant_flags & 0x03u;
        if (gmode != 0x00u && gmode != 0x03u) {
            s_uplink_drop++;
            s_uplink_drop_reject++;
            H500_LOGW(LOG_RS422, "grant flags=0x%02x undefined (b0/b1 solo) -> drop",
                      grant_flags);
            continue;
        }
        if (gmode == 0x03u) {
            /* [CODEC-ICD-0911] codec_state 10B 按 ICD S04:142 布局组帧:
             * off0-1 SESSION_ID16, off2-5 APPLIES_SAMPLE_COUNTER32 (时间锚点),
             * off6-7 PREDICTOR16, off8 STEP_INDEX8, off9 DIRECTION8(1=UL)。 */
            uint16_t enc_sess = 0;
            uint32_t enc_cnt  = 0;
            int16_t enc_prev = 0, enc_step = 0;
            h500_audio_get_encoder_state(&enc_sess, &enc_cnt, &enc_prev, &enc_step);
            uint8_t cs[10] = {0};
            cs[0] = (uint8_t)(enc_sess & 0xFF);
            cs[1] = (uint8_t)((enc_sess >> 8) & 0xFF);
            cs[2] = (uint8_t)(enc_cnt & 0xFF);
            cs[3] = (uint8_t)((enc_cnt >> 8) & 0xFF);
            cs[4] = (uint8_t)((enc_cnt >> 16) & 0xFF);
            cs[5] = (uint8_t)((enc_cnt >> 24) & 0xFF);
            cs[6] = (uint8_t)((uint16_t)enc_prev & 0xFF);
            cs[7] = (uint8_t)(((uint16_t)enc_prev >> 8) & 0xFF);
            cs[8] = (uint8_t)((uint16_t)enc_step & 0xFF);
            cs[9] = 1;   /* DIRECTION: 1=UL */
            for (int rep = 0; rep < 2; rep++) {
                uint16_t sseq = h500_rs422_allocate_seq();
                int n = h500_frame_encode(0, H500_ADDR_MAIN, src, sseq,
                                          H500_TYPE_AUDIO,
                                          H500_SUB_AUDIO_STATE_SYNC,
                                          cs, sizeof(cs), wire, sizeof(wire));
                if (n <= 0) break;
                if (grant_soff != 0 && grant_arrival != 0) {
                    uint64_t earliest = grant_arrival + (uint64_t)grant_soff;
                    uint64_t nowv = (uint64_t)esp_timer_get_time();
                    if (nowv < earliest) {
                        uint32_t dly = (uint32_t)(earliest - nowv);
                        if (dly > 2000U) dly = 2000U;
                        esp_rom_delay_us(dly);
                    }
                }
                xSemaphoreTake(g_uart_tx_mux, portMAX_DELAY);
                (void)h500_uart_tx_wait_done(20);
                h500_uart_de_enable(true);
                (void)h500_uart_write(wire, n, 0);
                (void)h500_uart_tx_wait_done(100);
                h500_uart_de_enable(false);
                xSemaphoreGive(g_uart_tx_mux);
            }
            h500_rs422_txloop_note_sync();
            continue;   /* SYNC_ONLY 超帧到此为止, 不发 DATA */
        }

        h500_adpcm_frame_t f;
        bool has_frame = false;
        portENTER_CRITICAL(&g_frame_lock);
        if ((uint32_t)(g_fifo_wr - g_fifo_rd) > 0) {
            f         = g_frame_fifo[g_fifo_rd & H500_UL_FIFO_MASK];
            g_fifo_rd++;
            has_frame = true;
        }
        portEXIT_CRITICAL(&g_frame_lock);

        /* [PREROLL-0911] 会话 P (AUDIO.OPEN PRE_ROLL_MS=3000): 实时产帧路径
         * 已停, grant 驱动优先片泵 — 单 slot 空时从 3s 冻结快照取下一帧
         * (PRE_ROLL flag, counter 时间序, STATE_SYNC×2 已由 SYNC_ONLY grant
         * 机制先行)。丢 grant 不丢片: 下一 grant 补发下一帧, 48 帧在 1.92s
         * 硬限内发完 (AAI-006 §10 T2/T4)。 */
        if (!has_frame && h500_audio_preroll_fill_frame(&f)) {
            has_frame = true;
        }

        if (!has_frame) {
            /* [UL-BEAT-DIAG 0912] 统计"距上次产帧"间隔, 每 50 次汇总打印一次
             * (避免每秒 ~12 次刷屏)。同时带出编码侧产帧间隔直方图作对照。 */
            {
                uint64_t lu = h500_audio_last_enc_us();
                if (lu != 0) {
                    uint64_t now = (uint64_t)esp_timer_get_time();
                    uint64_t gap = now - lu;
                    uint32_t b   = (uint32_t)(gap / 4000ULL);   /* 桶宽 4ms */
                    if (b > 9) b = 9;
                    s_nf_gap_hist[b]++;
                    if (s_nf_gap_min_us == 0 || gap < s_nf_gap_min_us)
                        s_nf_gap_min_us = gap;
                    if (gap > s_nf_gap_max_us)
                        s_nf_gap_max_us = gap;
                    s_nf_gap_sum_us += gap;
                }
                s_nf_cnt++;
                if ((s_nf_cnt % 50U) == 0U) {
                    h500_rs422_ul_beat_dump();
                    h500_audio_enc_beat_dump();
                }
            }
            s_uplink_drop++;
            s_uplink_drop_no_frame++;
            continue;
        }
        if (f.bytes <= 0 || f.bytes > (int)sizeof(f.data)) continue;

        uint16_t seq  = h500_rs422_allocate_seq();
        /* [AUDIO-STATS-OFF 2026-09-02] 1 grant = 1 UL DATA, 无 STATS 顶帧 */
        int n = h500_frame_encode(0,                /* flags */
                                  H500_ADDR_MAIN,  /* dst: 主机 */
                                  src,              /* src: 本机 */
                                  seq,
                                  H500_TYPE_AUDIO, H500_SUB_AUDIO_DATA,
                                  f.data, (uint16_t)f.bytes,
                                  wire, sizeof(wire));
        if (n <= 0) continue;

        int64_t t0 = esp_timer_get_time();
        xSemaphoreTake(g_uart_tx_mux, portMAX_DELAY);
        esp_err_t drain_st = h500_uart_tx_wait_done(20);
        /* [B2] start_offset 下限 busy_wait。仅当 grant_soff 非零 (协议 regular=150/SYNC_ONLY=150 均非零)
         *   且 arrival 为有效值 (consume_ex 会写) 时执行; 极端情况下 dly>2ms 钳位防死等。 */
        uint64_t earliest_de_on = grant_arrival + (uint64_t)grant_soff;
        uint64_t now_pre_guard  = (uint64_t)esp_timer_get_time();
        uint32_t b2_dly_us = 0;
        if (grant_soff != 0 && grant_arrival != 0 && now_pre_guard < earliest_de_on) {
            b2_dly_us = (uint32_t)(earliest_de_on - now_pre_guard);
            if (b2_dly_us > 2000U) b2_dly_us = 2000U;   /* 防等过头 (理论仅 ~150µs) */
            esp_rom_delay_us(b2_dly_us);
        }
        int64_t t_pre_de = esp_timer_get_time();
        h500_uart_de_enable(true);
        int w = h500_uart_write(wire, n, 0);   /* wait_ms=0: uhci_transmit 非阻塞 */
        int64_t t_wr = esp_timer_get_time();
        esp_err_t flush_st = h500_uart_tx_wait_done(50);
        int64_t t_flush = esp_timer_get_time();
        h500_uart_de_enable(false);
        int64_t t_de_off = esp_timer_get_time();
        s_ul_tx_end_us = (uint64_t)t_de_off;   /* [DL-CORRUPT-0903] 损坏帧定位参考点 */
        xSemaphoreGive(g_uart_tx_mux);
        static uint32_t sent_cnt = 0;
        sent_cnt++;
        bool has_err = (drain_st != ESP_OK || flush_st != ESP_OK || w != n);
        if (has_err || (sent_cnt % 1000) == 1) {
            diag_rec_t dr = {
                .kind  = 0,
                .flags = (uint8_t)(((drain_st == ESP_OK) ? 1u : 0u) |
                                   ((flush_st == ESP_OK) ? 2u : 0u) |
                                   ((w == n) ? 4u : 0u)),
                .seq   = seq,
                .a     = sent_cnt,
                .b     = (uint32_t)b2_dly_us,
                .c     = (uint32_t)(t_pre_de - t0),
                .d     = (uint32_t)(t_flush - t_wr),
                .e     = (uint32_t)(t_de_off - t0),
            };
            if (s_diag_q) xQueueSend(s_diag_q, &dr, 0);
        }
        if (w != n) {
            h500_error_report(H500_SEV_WARN, H500_ERR_RS422_FRAMING, (uint32_t)w);
        }
        /* [AUDIO-STATS] 仅统计成功发出的 UL DATA 帧 */
        if (w == n) {
            h500_audio_stats_note_tx();
        }
    }
}


esp_err_t h500_rs422_service_init(void)
{

    g_seq_counter = (uint16_t)(esp_random() & 0xFFFF);
    g_uart_tx_mux = xSemaphoreCreateMutex();
    if (!g_uart_tx_mux) return ESP_ERR_NO_MEM;

    s_uplink_drop        = 0;
    return ESP_OK;
}

esp_err_t h500_rs422_service_start(void)
{
    if (g_started) return ESP_OK;

    if (!s_diag_q) {
        s_diag_q = xQueueCreate(DIAG_Q_LEN, sizeof(diag_rec_t));
        if (!s_diag_q) return ESP_ERR_NO_MEM;
        TaskHandle_t th = NULL;
        /* [STACK-ALIGN-0916] 3072→2560: 实测峰值 1620B (FDX-STATS 大行
         * 格式化路径), 2560 余 37% — hwm 探针 close 场景数据。 */
        xTaskCreatePinnedToCore(diag_log_task, "diag_log", 2560,
                                NULL, 1, &th, 0);
        if (!th) return ESP_ERR_NO_MEM;
    }

    esp_err_t r = h500_uart_init(H500_UART_DEF_BAUD);
    if (r != ESP_OK) return r;

    g_rx_stream = h500_uart_get_rx_stream();
    if (!g_rx_stream) {
        H500_LOGE(LOG_RS422, "h500_uart_get_rx_stream returned NULL");
        return ESP_FAIL;
    }

    xTaskCreatePinnedToCore(rs422_tx_task, "rs422_tx", CONFIG_H500_RS422_TX_STACK,
                            NULL, H500_TASK_PRIO_RS422_TX, &g_tx_th, 0);
    xTaskCreatePinnedToCore(rs422_rx_task, "rs422_rx", CONFIG_H500_RS422_RX_STACK,
                            NULL, H500_TASK_PRIO_RS422_RX, &g_rx_th, 0);

    h500_uart_set_rx_consumer(g_rx_th);

    g_started = true;
    H500_LOGI(LOG_RS422, "L1 service started (UHCI-DMA, baud=%d, COBS+0x00, CRC-CCITT-FALSE LE, DE grant-only)",
              H500_UART_DEF_BAUD);
    return ESP_OK;
}

void h500_rs422_set_dispatch(h500_rs422_dispatch_cb_t cb, void *user)
{
    g_dispatch    = cb;
    g_dispatch_ud = user;
}


esp_err_t h500_rs422_send(uint8_t dst, uint8_t flags, uint8_t type, uint8_t subtype,
                          uint16_t seq, const uint8_t *payload, uint16_t len)
{
    if (h500_device_modify_active() &&
        !(type==H500_TYPE_DISCOVERY && (subtype==H500_SUB_MODIFY || subtype==H500_SUB_ANNOUNCE))) return ESP_ERR_INVALID_STATE;
    if (len > H500_MAX_PAYLOAD) return ESP_ERR_INVALID_SIZE;
    if (len > 0 && !payload)    return ESP_ERR_INVALID_ARG;
    /* broadcast 帧 SRC 禁止 (REQ-005): 仅 MAIN 可发 broadcast, 终端不发 broadcast */
    if (dst == H500_ADDR_BROADCAST) return ESP_ERR_INVALID_ARG;
    /* FLAGS b4-7 reserved must=0 */
    if (flags & 0xF0) return ESP_ERR_INVALID_ARG;

    /* [IDEM-0910] 响应捕获: 回填传输幂等缓存 (仅发往 MAIN 的响应帧) */
    if (dst == H500_ADDR_MAIN && (flags & H500_FLAG_RESPONSE)) {
        idem_on_response(type, subtype, seq, flags, payload, len);
    }


    uint8_t wire[H500_MAX_WIRE] __attribute__((aligned(4)));
    uint8_t src = h500_device_get_id();   /* 本机 node_id 或 0xFE */

    int n = h500_frame_encode(flags, dst, src, seq, type, subtype,
                              payload, len, wire, sizeof(wire));
    if (n <= 0) return ESP_FAIL;

    /* [N1-FIX-0928] 已删除原 [UL-FIFO-0915] "send 前清空 UL FIFO" —
     * 单槽时代清 1 帧防陈旧帧越序, FIFO 化后同代码变为静默丢最多 4 帧(80ms)
     * 新鲜 UL 音频: 任意本地发送(PING 应答/STATUS/CONFIG rsp/EVENT)均触发,
     * 通话中主机每次轮询都在丢帧。陈旧残留已有专门清理点
     * (h500_rs422_reset_uplink_drops, AUDIO.OPEN 会话开启时), 此处清空
     * 纯危害无收益。grant-only 下 tx_task 不主动发, 控制帧竞争窗口仅为
     * tx_task 持 mux 的当前帧(≤1 帧时间), 与 FIFO 内容无关。 */
    xSemaphoreTake(g_uart_tx_mux, portMAX_DELAY);
    (void)h500_uart_tx_wait_done(50);   /* 发送前排空残留（结果不消费, 超时也继续） */
    h500_uart_de_enable(true);
    int w = h500_uart_write(wire, n, 0);
    (void)h500_uart_tx_wait_done(100);  /* 发送后等 TX 完全空闲再撤 DE（防截尾） */
    h500_uart_de_enable(false);
    xSemaphoreGive(g_uart_tx_mux);

    return (w == n) ? ESP_OK : ESP_FAIL;
}

/* ---- [TXLOOP-STATS 0911c] 取帧循环节拍审计 ----
 * 对账 grant_rx(接收数)与循环迭代数: 令牌积累(两次 grant 挤进一次唤醒)
 * 或 SYNC_ONLY 超帧都会现形。实测劣化例: grant_rx=1137/15.1s=75/s,
 * UL-TX=349, no_frame=347 —— 迭代与 SYNC 分解后即可定位。 */
static uint32_t s_txl_iters  = 0;   /* 循环迭代总数 (=令牌消耗) */
static uint32_t s_txl_sync   = 0;   /* 其中 SYNC_ONLY 分支迭代 */
static int64_t  s_txl_dt_min = -1;  /* 相邻迭代间隔 min/max µs */
static int64_t  s_txl_dt_max = -1;
static int64_t  s_txl_last   = 0;

void h500_rs422_txloop_note(void)
{
    int64_t now = (int64_t)esp_timer_get_time();
    if (s_txl_last != 0) {
        int64_t dt = now - s_txl_last;
        if (s_txl_dt_min < 0 || dt < s_txl_dt_min) s_txl_dt_min = dt;
        if (s_txl_dt_max < 0 || dt > s_txl_dt_max) s_txl_dt_max = dt;
    }
    s_txl_last = now;
    s_txl_iters++;
}

void h500_rs422_txloop_note_sync(void)
{
    s_txl_sync++;
}

void h500_rs422_txloop_reset(void)
{
    s_txl_iters = 0; s_txl_sync = 0;
    s_txl_dt_min = -1; s_txl_dt_max = -1; s_txl_last = 0;
}

void h500_rs422_txloop_stats(uint32_t *iters, uint32_t *sync,
                             int32_t *dt_min_us, int32_t *dt_max_us)
{
    if (iters)     *iters     = s_txl_iters;
    if (sync)      *sync      = s_txl_sync;
    if (dt_min_us) *dt_min_us = (s_txl_dt_min < 0) ? -1 : (int32_t)s_txl_dt_min;
    if (dt_max_us) *dt_max_us = (s_txl_dt_max < 0) ? -1 : (int32_t)s_txl_dt_max;
}

esp_err_t h500_rs422_post_audio(const h500_adpcm_frame_t *f)
{
    if (!f || f->bytes <= 0) return ESP_ERR_INVALID_ARG;
    if (f->bytes > (int)sizeof(f->data)) return ESP_ERR_INVALID_SIZE;

    /* [GRANT-STALE-0920] S04 §10 IN_CALL watchdog "grant gap500ms closes UL":
     * grant 间断超 500ms 期间 UL 关闭 — 不再接收新 UL 帧 (FIFO 不积旧账,
     * 恢复后仅剩新帧)。新 grant 到达即自动解除 (stale() 基于 g_last_grant_tick,
     * 无会话时恒 false)。接线前该函数为死代码 (评估 P1-4)。 */
    if (h500_audio_grant_stale()) {
        static uint32_t stale_drop_cnt = 0;
        stale_drop_cnt++;
        if (stale_drop_cnt <= 3 || (stale_drop_cnt % 100) == 0) {
            H500_LOGW(LOG_RS422, "[GRANT-STALE] grant gap>500ms → UL closed, "
                              "drop UL frame (cnt=%lu)",
                      (unsigned long)stale_drop_cnt);
        }
        return ESP_OK;   /* 静默丢弃: 会话语义上 UL 已关, 非调用方错误 */
    }

    portENTER_CRITICAL(&g_frame_lock);
    g_frame_fifo[g_fifo_wr & H500_UL_FIFO_MASK] = *f;
    g_fifo_wr++;
    if ((uint32_t)(g_fifo_wr - g_fifo_rd) > H500_UL_FIFO_DEPTH) {
        g_fifo_rd = g_fifo_wr - H500_UL_FIFO_DEPTH;   /* 满: 丢最旧 */
        s_ul_fifo_drop_oldest++;   /* [FDX-SNAP-0927] 计数入 FDX-STATS fifo 字段 */
    }
    portEXIT_CRITICAL(&g_frame_lock);

    /* [DIAG-0823] 确认 post_audio 正常执行 */
    static uint32_t post_cnt = 0;
    post_cnt++;
    /* [POST-AUDIO] 打印已关闭: 调通通讯后再开 */
    (void)post_cnt;
    return ESP_OK;
}

void h500_rs422_wakeup_tx_task(void)
{
    if (g_tx_th) {
        xTaskNotifyGive(g_tx_th);
    }
}
