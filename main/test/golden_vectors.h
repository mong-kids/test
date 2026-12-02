/**
 * @file golden_vectors.h
 * @brief H500-PTI-004 v0.1 黄金测试向量（S04 第 13 节，CI byte-for-byte 校验）
 *
 * 5 张卡（权威来源：H500-MASTER-017 v1.4.4 S04 第 13 节）：
 *   GV-CRC-01  ASCII "123456789" → CRC 0x29B1（CRC-16/CCITT-FALSE 标准题）
 *   GV-FRM-01  STATUS.PING 请求   12B decoded → 14B wire
 *   GV-FRM-02  STATUS.PING 响应   14B decoded → 16B wire
 *   GV-FRM-03  CONTROL.SET_OUTPUT 18B decoded → 20B wire
 *   GV-AUD-01  全零 AUDIO.DATA    182B decoded → 184B wire（wire 上限边界）
 *
 * 字段拆解（decoded offset 0..9 = 10B header，全 little-endian）：
 *   off0 VERSION   = 0x01
 *   off1 FLAGS     = ACK_REQ=0x01 / RESPONSE=0x02 / 0
 *   off2 DST       = 0x01 node_1 / 0x00 MAIN
 *   off3 SRC       = 0x00 MAIN   / 0x01 node_1
 *   off4 SEQ lo    ┐ 16-bit LE
 *   off5 SEQ hi    ┘
 *   off6 TYPE      = 0x01..0x09
 *   off7 SUBTYPE
 *   off8 LEN lo    ┐ 16-bit LE，payload 字节数
 *   off9 LEN hi    ┘
 *   off10.. payload + off(10+LEN).. CRC16 LE (low byte first)
 *
 * 关键约束：
 *   - CRC 范围 = offset 0..(9+LEN)，不含 CRC 自身
 *   - wire = COBS(decoded) + 0x00 delimiter
 *   - 黄金向量必须 byte-for-byte 匹配，错 1 字节即 FAIL
 */
#ifndef H500_GOLDEN_VECTORS_H
#define H500_GOLDEN_VECTORS_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  GV-CRC-01: ASCII "123456789" → 0x29B1
 *  CRC-16/CCITT-FALSE 算法标准题（任何正确实现都必须输出此值）
 * ============================================================ */
#define GV_CRC01_INPUT   "123456789"
#define GV_CRC01_LEN      9u
#define GV_CRC01_EXPECT  0x29B1u

/* ============================================================
 *  GV-FRM-01: STATUS.PING 请求
 *  decoded 12B = header(10) + CRC(2), LEN=0
 *  wire 14B = COBS(decoded) + 0x00
 *
 *  decoded: 01 01 01 00 34 12 04 00 00 00 89 81
 *           VER  FLAGS=ACK_REQ
 *                DST=01 SRC=00(MAIN)
 *                      SEQ=0x1234(LE: 34 12)
 *                            TYPE=04 SUB=00(PING)
 *                                  LEN=0(LE: 00 00)
 *                                        CRC=0x8189(LE: 89 81)
 *  wire:    04 01 01 01 04 34 12 04 01 01 03 89 81 00
 * ============================================================ */
#define GV_FRM01_FLAGS       0x01   /* ACK_REQ */
#define GV_FRM01_DST         0x01   /* node_1 */
#define GV_FRM01_SRC         0x00   /* MAIN */
#define GV_FRM01_SEQ         0x1234
#define GV_FRM01_TYPE        0x04   /* STATUS */
#define GV_FRM01_SUB         0x00   /* PING */
#define GV_FRM01_LEN         0      /* payload empty */
#define GV_FRM01_CRC         0x8189
#define GV_FRM01_WIRE_LEN    14

static const uint8_t gv_frm01_wire[GV_FRM01_WIRE_LEN] = {
    0x04, 0x01, 0x01, 0x01, 0x04, 0x34, 0x12, 0x04,
    0x01, 0x01, 0x03, 0x89, 0x81, 0x00
};

/* ============================================================
 *  GV-FRM-02: STATUS.PING 响应 OK
 *  decoded 14B = header(10) + payload(2) + CRC(2), LEN=2
 *  wire 16B = COBS(decoded) + 0x00
 *
 *  decoded: 01 02 00 01 34 12 04 00 02 00 00 00 FC 39
 *           VER  FLAGS=RESPONSE
 *                DST=00(MAIN) SRC=01(node_1)
 *                              SEQ=0x1234 echo
 *                                    TYPE=04 SUB=00
 *                                          LEN=2(LE: 02 00)
 *                                                payload: STATUS=00 OK, DETAIL=00
 *                                                          CRC=0x39FC(LE: FC 39)
 *  wire:    03 01 02 05 01 34 12 04 02 02 01 01 03 FC 39 00
 * ============================================================ */
#define GV_FRM02_FLAGS       0x02   /* RESPONSE */
#define GV_FRM02_DST         0x00   /* MAIN */
#define GV_FRM02_SRC         0x01   /* node_1 */
#define GV_FRM02_SEQ         0x1234
#define GV_FRM02_TYPE        0x04
#define GV_FRM02_SUB         0x00
#define GV_FRM02_LEN         2
#define GV_FRM02_CRC         0x39FC
#define GV_FRM02_WIRE_LEN    16

static const uint8_t gv_frm02_payload[GV_FRM02_LEN] = {
    0x00, 0x00   /* STATUS=OK, DETAIL=0 */
};

static const uint8_t gv_frm02_wire[GV_FRM02_WIRE_LEN] = {
    0x03, 0x01, 0x02, 0x05, 0x01, 0x34, 0x12, 0x04,
    0x02, 0x02, 0x01, 0x01, 0x03, 0xFC, 0x39, 0x00
};

/* ============================================================
 *  GV-FRM-03: CONTROL.SET_OUTPUT 请求
 *  decoded 18B = header(10) + payload(6) + CRC(2), LEN=6
 *  wire 20B = COBS(decoded) + 0x00
 *
 *  decoded: 01 01 01 00 35 12 01 01 06 00 7B 00 01 01 88 13 18 C6
 *           VER  FLAGS=ACK_REQ
 *                DST=01 SRC=00
 *                      SEQ=0x1235
 *                            TYPE=01(CONTROL) SUB=01(SET_OUTPUT)
 *                                          LEN=6(LE: 06 00)
 *                                                payload:
 *                                                  TXN_ID=0x007B(LE: 7B 00)
 *                                                         OUTPUT_ID=01
 *                                                                  VALUE=01
 *                                                                       DURATION_MS=0x1388(LE: 88 13)=5000ms
 *                                                                                  CRC=0xC618(LE: 18 C6)
 *  wire:    04 01 01 01 06 35 12 01 01 06 02 7B 07 01 01 88 13 18 C6 00
 * ============================================================ */
#define GV_FRM03_FLAGS       0x01   /* ACK_REQ */
#define GV_FRM03_DST         0x01
#define GV_FRM03_SRC         0x00
#define GV_FRM03_SEQ         0x1235
#define GV_FRM03_TYPE        0x01   /* CONTROL */
#define GV_FRM03_SUB         0x01   /* SET_OUTPUT */
#define GV_FRM03_LEN         6
#define GV_FRM03_CRC         0xC618
#define GV_FRM03_WIRE_LEN    20

static const uint8_t gv_frm03_payload[GV_FRM03_LEN] = {
    0x7B, 0x00,   /* TXN_ID = 0x007B (LE) */
    0x01,         /* OUTPUT_ID = 1 (lamp) */
    0x01,         /* VALUE = 1 (on) */
    0x88, 0x13    /* DURATION_MS = 0x1388 = 5000ms (LE) */
};

static const uint8_t gv_frm03_wire[GV_FRM03_WIRE_LEN] = {
    0x04, 0x01, 0x01, 0x01, 0x06, 0x35, 0x12, 0x01,
    0x01, 0x06, 0x02, 0x7B, 0x07, 0x01, 0x01, 0x88,
    0x13, 0x18, 0xC6, 0x00
};

/* ============================================================
 *  GV-AUD-01: 全零 AUDIO.DATA（wire 上限边界 184B）
 *
 *  decoded 182B = header(10) + payload(170) + CRC(2), LEN=170
 *    VER=01, FLAGS=0, DST=01, SRC=00(MAIN), SEQ=0x0100(LE: 00 01),
 *    TYPE=03(AUDIO), SUB=03(AUDIO.DATA), LEN=0x00AA(LE: AA 00)=170
 *
 *    payload (170B):
 *      off0..1  SESSION_ID = 0x002A (LE: 2A 00)
 *      off2..5  SAMPLE_COUNTER = 0 (4 字节零)
 *      off6..7  SAMPLE_COUNT = 0x0140 (LE: 40 01) = 320
 *      off8     CODEC = 1 (IMA-ADPCM4)
 *      off9     AUDIO_FLAGS = 0
 *      off10..169 ADPCM_NIBBLES = 160 字节全零
 *
 *    CRC = 0xEBC1 (LE: C1 EB)
 *
 *  wire 184B = COBS(decoded) + 0x00
 *    特征：decoded 内 160 个连续 0x00 在 wire 中表现为连续 160 个 0x01
 *          （COBS code=01 表示"copy 0 bytes, append 0x00"）
 *    末 4 字节 03 C1 EB 00：code=03 表示 copy 2 bytes (C1 EB)，无追加
 *
 *  用途：验证 184B wire 上限边界 + COBS 对大块连续 0x00 的正确处理
 * ============================================================ */
#define GV_AUD01_FLAGS       0x00
#define GV_AUD01_DST         0x01
#define GV_AUD01_SRC         0x00
#define GV_AUD01_SEQ         0x0100
#define GV_AUD01_TYPE        0x03   /* AUDIO */
#define GV_AUD01_SUB         0x03   /* AUDIO.DATA */
#define GV_AUD01_LEN         170
#define GV_AUD01_CRC         0xEBC1
#define GV_AUD01_WIRE_LEN    184
#define GV_AUD01_SESSION_ID  0x002A
#define GV_AUD01_SAMPLE_CNT  0x0140   /* 320 */

/* payload (170B): SESSION_ID(2) + SAMPLE_COUNTER(4) + SAMPLE_COUNT(2)
 *                + CODEC(1) + AUDIO_FLAGS(1) + ADPCM_NIBBLES(160) */
static const uint8_t gv_aud01_payload[GV_AUD01_LEN] = {
    /* 0..1:   SESSION_ID = 0x002A (LE) */
    0x2A, 0x00,
    /* 2..5:   SAMPLE_COUNTER = 0 */
    0x00, 0x00, 0x00, 0x00,
    /* 6..7:   SAMPLE_COUNT = 0x0140 = 320 (LE) */
    0x40, 0x01,
    /* 8:      CODEC = 1 (IMA-ADPCM4) */
    0x01,
    /* 9:      AUDIO_FLAGS = 0 */
    0x00,
    /* 10..169: ADPCM_NIBBLES = 160 字节全零（zero audio block）*/
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0,
    0,0,0,0, 0,0,0,0, 0,0,0,0, 0,0,0,0
};

/* wire 184B = COBS(decoded) + 0x00
 * 手工 encode 验证：
 *   1) decoded[0..9]   含 0x00 → COBS 输出 02 01 02 01 01 05 01 03 03 AA（10B）
 *   2) decoded[10..11] 含 0x00 → COBS 输出 02 2A（2B）
 *   3) decoded[12..15] 4 个 0x00 → COBS 输出 01 01 01 01（4B）
 *   4) decoded[16..19] 含 0x00 → COBS 输出 04 40 01 01（4B）
 *   5) decoded[20..179] 160 个 0x00 → COBS 输出 160 个 0x01（160B）
 *   6) decoded[180..181] = C1 EB 无 0x00 → COBS 输出 03 C1 EB（3B）
 *   7) 追加 0x00 delimiter（1B）
 *   总 wire = 10 + 2 + 4 + 4 + 160 + 3 + 1 = 184 ✓ */
static const uint8_t gv_aud01_wire[GV_AUD01_WIRE_LEN] = {
    /* 0..19:    编码 decoded[0..19] (header + payload 前 10 字节) */
    0x02, 0x01, 0x02, 0x01, 0x01, 0x05, 0x01, 0x03, 0x03, 0xAA,
    0x02, 0x2A, 0x01, 0x01, 0x01, 0x01, 0x04, 0x40, 0x01, 0x01,
    /* 20..179:  160 字节全 0x01（编码 decoded[20..179] 的 160 个 0x00）*/
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01, 0x01,
    /* 180..183: 编码 decoded[180..181] = CRC(0xEBC1 LE: C1 EB)
     *           code=03 表示 copy 2 bytes (C1 EB)，无 append；追加 0x00 */
    0x03, 0xC1, 0xEB, 0x00
};

#ifdef __cplusplus
}
#endif

#endif /* H500_GOLDEN_VECTORS_H */