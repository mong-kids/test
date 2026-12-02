/**
 * @file rs422_service.h
 * @brief H-500 RS-422 Service Layer（L1 H500-PTI-004 v0.1）
 *
 * 职责：
 *   - L1 帧编解码：COBS+0x00 定界 / CRC-16/CCITT-FALSE(LE) / 10B header 显式序列化（REQ-001~004）
 *   - rs422_rx_task：0x00 delimiter 切帧 → COBS decode → 显式反序列化 → CRC verify → dispatch（REQ-002 pipeline）
 *   - rs422_tx_task：frame_encode → DE grant 控制 → UART write（REQ-010 grant-only）
 *   - SEQ 分配：boot random seed + +1 mod 65536（REQ-006）
 *
 * ⚠️ LEGACY 禁止（S04 第 0、17 节）：STX/ETX/DLE parser、8-bit SEQ、native struct cast、
 *    packed struct 当 wire ABI、CRC-16/Modbus、grant 之外 UL 均不实现。
 */

#ifndef H500_RS422_SERVICE_H
#define H500_RS422_SERVICE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "esp_err.h"
#include "h5xx_config.h"      /* H500_* 协议常量、地址常量（L1 受控值） */
#include "audio_service.h"    /* h500_adpcm_frame_t（TODO 音频层改 170B payload 后对齐） */

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  L1 命令注册表 TYPE/SUBTYPE（REQ-007，S04 第 5 节）
 *  TYPE 范围 0x01..0x06, 0x08, 0x09
 * ============================================================ */
#define H500_TYPE_CONTROL        0x01
  #define H500_SUB_SET_OUTPUT        0x01   /* M→N, 6B output_req */
  #define H500_SUB_SET_VOLUME        0x02   /* M→N, 5B volume_req */
  #define H500_SUB_RESET_NODE        0x03   /* M→N, 5B reset_req, ACK 后复位 */
  #define H500_SUB_LOOPBACK_START    0x04   /* M→N, 5B loop_req */
  #define H500_SUB_LOOPBACK_STOP      0x05   /* M→N, 2B TXN_ID */
  #define H500_SUB_RS422_MODE       0x08   /* M->ALL, mode8, no ACK */
  #define H500_SUB_BUTTON_SOUND      0x07   /* M->ALL, enabled8, no ACK */
  #define H500_SUB_AI_CALL_PAUSE     0x06   /* M->ALL, 2B lease_ms LE, no ACK */
#define H500_TYPE_EVENT          0x02
  #define H500_SUB_EVENT_BUTTON       0x01   /* N→M, 10B */
  #define H500_SUB_EVENT_SCREAM       0x02   /* N→M, 13B: common(8B)+CONF_PERMILLE16
                                                * +CLASS_ID8+MODEL_REV8+RESERVED8
                                                * [SCREAM-ABI-0929] AR-02 根修回规格 */
  #define H500_SUB_EVENT_TAMPER       0x03   /* N→M, 10B */
  #define H500_SUB_EVENT_POWER        0x04   /* N→M, 13B */
  #define H500_SUB_EVENT_LINK         0x05   /* N→M, 12B */
  #define H500_SUB_EVENT_CONFIRM      0x7F   /* M→N, 2B EVENT_ID */
#define H500_TYPE_AUDIO          0x03
  #define H500_SUB_AUDIO_OPEN         0x01   /* M→N, 10B audio_open */
  #define H500_SUB_AUDIO_CLOSE        0x02   /* M→N, 3B session+reason */
  #define H500_SUB_AUDIO_DATA         0x03   /* BI-DIR, 170B audio_data */
  #define H500_SUB_AUDIO_STATE_SYNC   0x04   /* BI-DIR, 10B codec_state */
  #define H500_SUB_AUDIO_LOCAL_WAV    0x06   /* session16, asset8, gain8, flags8 */
  #define H500_SUB_AUDIO_STATS        0x05   /* N→M, 12B audio_stats
                                              * [AUDIO-STATS-OFF 2026-09-02] 帧类型
                                              * 保留为协议定义, 从机不主动发送 —
                                              * grant 顶帧违反客户 "1 grant = 1 UL
                                              * DATA" 合同; 诊断走 STATUS.COUNTERS
                                              * page 1 (主机拉取)。 */
#define H500_TYPE_STATUS         0x04
  #define H500_SUB_STATUS_PING            0x00   /* M→N, none → ACK */
  #define H500_SUB_STATUS_HEALTH          0x01   /* M→N → 22B health_rsp */
  #define H500_SUB_STATUS_CAPABILITIES    0x02   /* M→N → 18B caps_rsp */
  #define H500_SUB_STATUS_SELFTEST_START  0x10   /* M→N, 3B */
  #define H500_SUB_STATUS_SELFTEST_RESULT 0x11   /* M→N → 10B */
  #define H500_SUB_STATUS_COUNTERS        0x12   /* M→N, 1B page → ≤64B */
#define H500_TYPE_CONFIG         0x05
  #define H500_SUB_CONFIG_GET           0x01   /* M→N, 2B KEY_ID → ≤128B */
  #define H500_SUB_CONFIG_SET           0x02   /* M→N, 7+N value */
  #define H500_SUB_CONFIG_COMMIT        0x03   /* M→N, 6B txn+crc32 */
  #define H500_SUB_CONFIG_TIME_SET      0x04   /* M→N, 12B unix_ms+mono */
  #define H500_SUB_CONFIG_BAUD_PREPARE  0x05   /* M→N, 10B txn+baud+epoch */
  #define H500_SUB_CONFIG_BAUD_COMMIT   0x06   /* M→ALL, 8B baud+epoch */
#define H500_TYPE_OTA            0x06
  #define H500_SUB_OTA_BEGIN      0x01   /* M→N, 44B manifest */
  #define H500_SUB_OTA_DATA       0x02   /* M→N, 10+N, N≤256 */
  #define H500_SUB_OTA_END        0x03   /* M→N, 36B txn+sha256 */
  #define H500_SUB_OTA_ACTIVATE    0x04   /* M→N, 4B txn+delay_s */
  #define H500_SUB_OTA_ABORT       0x05   /* M→N, 3B txn+reason */
  #define H500_SUB_OTA_STATUS      0x06   /* M→N → 12B */
#define H500_TYPE_DISCOVERY      0x08
  #define H500_SUB_DISCOVER       0x01   /* M→ALL, 7B nonce+slots */
  #define H500_SUB_ANNOUNCE        0x02   /* U→M, 19B identity, SRC=0xFE */
  #define H500_SUB_ASSIGN_ID      0x03   /* M→U, 13B uid+addr+slot */
  #define H500_SUB_UNASSIGN        0x04   /* M→N, 10B txn+uid */
#define H500_TYPE_GRANT          0x09
  #define H500_SUB_GRANT_EVENT     0x01   /* M→ALL, 9B, event slot 分配 */
  #define H500_SUB_GRANT_AUDIO_UL  0x02   /* M→N, 9B, 上行音频授权 */

/* ============================================================
 *  FLAGS 位定义（REQ-001，b4..b7 reserved must=0）
 * ============================================================ */
#define H500_FLAG_ACK_REQ        0x01   /* b0: 请求方要求 ACK response */
#define H500_FLAG_RESPONSE       0x02   /* b1: 本帧为 response */
#define H500_FLAG_ERROR          0x04   /* b2: 错误响应 */
#define H500_FLAG_PRIORITY       0x08   /* b3: 优先级 */

/* ============================================================
 *  STATUS 错误码（REQ-006，response prefix off0 STATUS / off1 DETAIL）
 * ============================================================ */
#define H500_STATUS_OK            0x00
#define H500_STATUS_ERR_VERSION   0x01
#define H500_STATUS_ERR_LENGTH    0x02
#define H500_STATUS_ERR_COMMAND   0x03
#define H500_STATUS_ERR_STATE     0x04
#define H500_STATUS_ERR_BUSY      0x05
#define H500_STATUS_ERR_RANGE     0x06
#define H500_STATUS_ERR_DUP_TXN   0x07
#define H500_STATUS_ERR_FLASH     0x08
#define H500_STATUS_ERR_AUTH       0x09
#define H500_STATUS_ERR_INTERNAL  0x0A

/* ============================================================
 *  L1 解析后命令描述符（显式序列化结果，非 wire ABI）
 *  payload 指针指向 decoded 帧内 off10..，生命周期至下次 decode（不拷贝）
 * ============================================================ */
typedef struct {
    uint8_t       version;    /* off0, 必须=H500_PROTO_VERSION */
    uint8_t       flags;      /* off1 */
    uint8_t       dst;        /* off2 */
    uint8_t       src;        /* off3 */
    uint16_t      seq;        /* off4-5 LE */
    uint8_t       type;       /* off6 */
    uint8_t       subtype;    /* off7 */
    uint16_t      len;        /* off8-9 LE, payload 长度 */
    const uint8_t *payload;   /* off10.., 指向 decoded_buf 内, 不拷贝 */
} h500_cmd_t;

/* ---- dispatch callback: rx 解析成功后通知上层 ---- */
typedef void (*h500_rs422_dispatch_cb_t)(const h500_cmd_t *cmd, void *user);

/* ============================================================
 *  [LOG-DEFER-0903] 延迟诊断记录: 实时任务(tx/rx/output)只做非阻塞入队,
 *  diag_log 低优先级任务(prio1)慢速格式化打印 —— 控制台 115200 下一行
 *  日志阻塞 ~11ms, 不再影响总线实时性。kind: 0=TX-OK, 1=DL-CORRUPT,
 *  2=PLC(audio_service 投递, seq 复用为 session)。
 * ============================================================ */
typedef struct {
    uint8_t  kind;
    uint8_t  flags;
    uint16_t seq;
    uint32_t a, b, c, d, e, f, g, h, i, j;
} h500_diag_rec_t;

/* 非阻塞投递延迟诊断记录 (队列满即丢, 实时路径安全; diag 服务未起时静默忽略) */
void h500_rs422_diag_post(const h500_diag_rec_t *rec);

/* ============================================================
 *  Service lifecycle
 * ============================================================ */
esp_err_t h500_rs422_service_init(void);
esp_err_t h500_rs422_service_start(void);
void      h500_rs422_set_dispatch(h500_rs422_dispatch_cb_t cb, void *user);

/* ============================================================
 *  L1 帧编解码（REQ-001~004，显式序列化，禁止 struct packing 当 wire）
 *
 *  frame_encode: 10B header 逐字段 serialize + payload + CRC16(LE)
 *                → COBS encode → 追加 0x00 delimiter
 *  frame_decode: 输入 COBS body（不含 0x00）→ COBS decode
 *                → 显式 deserialize + LEN/CRC/version/flags 校验
 * ============================================================ */

/**
 * @brief 编码 L1 wire 帧（COBS+0x00）。
 * @param flags    FLAGS 字节
 * @param dst      DST 地址
 * @param src      SRC 地址（broadcast 帧 SRC 禁止）
 * @param seq      SEQ（16-bit，response echo request）
 * @param type     TYPE
 * @param subtype  SUBTYPE
 * @param payload  payload（可为 NULL 当 len==0）
 * @param len      payload 长度（≤H500_MAX_PAYLOAD）
 * @param wire_out 输出缓冲（≥H500_MAX_WIRE=1042）
 * @param wire_cap 缓冲容量
 * @return wire 总字节数（含 0x00，>0 成功）；<=0 失败
 */
int h500_frame_encode(uint8_t flags, uint8_t dst, uint8_t src,
                      uint16_t seq, uint8_t type, uint8_t subtype,
                      const uint8_t *payload, uint16_t len,
                      uint8_t *wire_out, size_t wire_cap);

/**
 * @brief 解码 L1 帧（输入 COBS body，不含 0x00 delimiter）。
 *        COBS decode → 显式 deserialize → LEN/CRC/version/flags 校验。
 * @param cobs_body    COBS body（0x00 之前的字节）
 * @param cobs_len     COBS body 长度
 * @param out_cmd      解析结果（payload 指向 decoded_buf）
 * @param decoded_buf  decode 输出缓冲（≥H500_MAX_DECODED=1036）
 * @param decoded_cap  缓冲容量
 * @return ESP_OK 成功；ESP_ERR_INVALID_SIZE/STATE/CRC 失败
 */
esp_err_t h500_frame_decode(const uint8_t *cobs_body, size_t cobs_len,
                            h500_cmd_t *out_cmd, uint8_t *decoded_buf,
                            size_t decoded_cap);

/* ---- COBS / CRC 原语（REQ-002/003，S04 第 12 节算法权威）---- */

/** COBS encode：输出不含 0x00，长度 = n + ceil(n/254) ≤ H500_MAX_COBS */
size_t    h500_cobs_encode(const uint8_t *in, size_t n, uint8_t *out, size_t cap);

/** COBS decode：返回 decoded 长度；0 = malformed/capacity failure */
size_t    h500_cobs_decode(const uint8_t *in, size_t in_len, uint8_t *out, size_t out_cap);

/** CRC-16/CCITT-FALSE：poly 0x1021, init 0xFFFF, refin/refout=false, xorout=0 */
uint16_t  h500_crc16_ccitt_false(const uint8_t *p, size_t n);

/* ============================================================
 *  SEQ 分配（REQ-006：16-bit, boot random seed, +1 mod 65536）
 * ============================================================ */
uint16_t  h500_rs422_allocate_seq(void);

/* ============================================================
 *  [SPEEDTEST-0826] 协议帧接收统计 (STATUS.COUNTERS page 0 数据源)
 *    rs422_rx_task 每完成一次 h500_frame_decode 按返回值分类累加。
 *    diag_mgr build_counters page 0 调用此接口填入真实数据。
 *  字段:
 *    ok      : CRC+VERSION+LEN 全过, 合法帧
 *    crc     : CRC 错误
 *    short   : decoded < 12B (cobs_len 太短)
 *    length  : LEN 越界 / decoded 长度不符
 *    version : VERSION/FLAGS 保留位不匹配
 * ============================================================ */
typedef struct {
    uint32_t ok;
    uint32_t crc;
    uint32_t short_;
    uint32_t length;
    uint32_t version;
} h500_rs422_stats_t;
void h500_rs422_get_stats(h500_rs422_stats_t *out);

/* [FDX-DIAG 2026-09-02] 上行 grant 浪费分类计数 (大音量段落 UL loss 冲 18% 定位用):
 *   no_frame: grant 到达但产帧侧 (audio_input_task) 未产出新帧
 *   reject  : grant 消费预检失败 (E1 session/B1 窗口/B3 完成时刻, 唤醒→消费延迟过大)
 * 两计数之和即 grant 浪费总数。volatile 读, 32-bit MCU 原子, 无需锁。 */
void h500_rs422_get_uplink_drops(uint32_t *no_frame, uint32_t *reject);
/* [FDX-SNAP-0927] UL FIFO 满丢最旧计数 (生产侧丢弃, 原 FDX-STATS 无出口的盲区) */
uint32_t h500_rs422_get_ul_fifo_drops(void);
/* 会话级清零: h500_audio_set_session (AUDIO.OPEN) 时调用, 与 audio stats 生命周期一致 */
void h500_rs422_reset_uplink_drops(void);

/* [UL-BEAT-DIAG 0912] 打印 no_frame 侧节拍统计 (距上次产帧间隔直方图, 桶宽 4ms)。
 * 与 h500_audio_enc_beat_dump() (编码侧产帧间隔, 桶宽 8ms) 配对使用。 */
void h500_rs422_ul_beat_dump(void);

/* ============================================================
 *  通用发送（L1 TYPE/SUBTYPE + payload）
 *
 *  ⚠️ grant-only（REQ-010）：UL 发送前 DE enable→write→wait tx_done→DE disable。
 *     T0 临时方案：简化 DE 控制，无 grant window 检查；T1 阶段由 h500_sched 接管。
 *     response grant（ACK_REQ=1 的 unicast request）也走此路径。
 * ============================================================ */
esp_err_t h500_rs422_send(uint8_t dst, uint8_t flags, uint8_t type, uint8_t subtype,
                          uint16_t seq, const uint8_t *payload, uint16_t len);

/* ============================================================
 *  上行音频：单 slot 最新帧模型（GRANT-MODEL-0823）
 *
 *  [翻转触发模型] 旧: 帧到达→检查grant→发/丢（grant 8.3ms window 在 20ms DMA 周期
 *    到来前就过期 → 永远丢帧）。新: grant 到达→唤醒 tx_task→取最新已缓冲帧→立即发。
 *
 *  - h500_rs422_post_audio: 编码后存最新帧到单 slot（覆盖旧帧, 无队列积压）
 *  - h500_rs422_wakeup_tx_task: grant 到达时唤醒 tx_task（由 audio_service 调用）
 *  - rs422_tx_task: 等 grant 通知 → 取最新帧 → grant_consume → 立即发送
 * ============================================================ */
esp_err_t h500_rs422_post_audio(const h500_adpcm_frame_t *f);

/* GRANT 到达时唤醒 tx_task 立即取帧发送（grant 驱动模型核心 API） */
void h500_rs422_wakeup_tx_task(void);

/* [IDEM-CLOSE-FLUSH-0911c] AUDIO.CLOSE 处理后调用: 清 TYPE_AUDIO 幂等缓存,
 * 保证 CLOSE 之后的同 SEQ 新 OPEN 会真正重新执行 set_session。 */
void h500_rs422_idem_flush_audio(void);

/* [DEDUP-RESET-0916] AUDIO.OPEN 处理后调用: 清 RX-DEDUP 单调 SEQ 水位。
 * 新会话 = SEQ 域重开 (跨主机进程实例 SEQ 回退 <512 帧重同步阈值时,
 * 单调门会把整个新会话 DL 拦成"重放"——上机实证 7 秒黑洞)。 */
void h500_rs422_dedup_reset(void);

/* [TXLOOP-STATS 0911c] 取帧循环节拍审计 (FDX-STATS 对账用) */
void h500_rs422_txloop_note(void);
void h500_rs422_txloop_note_sync(void);
void h500_rs422_txloop_reset(void);
void h500_rs422_txloop_stats(uint32_t *iters, uint32_t *sync,
                             int32_t *dt_min_us, int32_t *dt_max_us);

#ifdef __cplusplus
}
#endif

#endif /* H500_RS422_SERVICE_H */

// Private extension; both host and nodes must use this version.
#define H500_SUB_UID_FORCE_ID 0x70
#define H500_SUB_UID_QUERY 0x71
#define H500_SUB_UID_FIRMWARE 0x72
#define H500_SUB_MODIFY 0x73 /* phase8 epoch32 uid64 id8; response21B */
