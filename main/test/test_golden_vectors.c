/**
 * @file test_golden_vectors.c
 * @brief H500-PTI-004 v0.1 黄金测试向量单元测试（S04 第 13 节，CI byte-for-byte 校验）
 *
 * 7 个 TEST_CASE 覆盖 5 张黄金向量卡：
 *   1. GV-CRC-01   CRC-16/CCITT-FALSE 标准题
 *   2. GV-FRM-01   STATUS.PING 请求 encode
 *   3. GV-FRM-01   STATUS.PING 请求 decode
 *   4. GV-FRM-02   STATUS.PING 响应 encode + decode
 *   5. GV-FRM-03   CONTROL.SET_OUTPUT encode + decode
 *   6. GV-AUD-01   全零 AUDIO.DATA encode（验证 184B wire 上限 + COBS 大块 0x00）
 *   7. GV-AUD-01   全零 AUDIO.DATA decode（验证 COBS 大块 0x01 还原）
 *
 * 运行方式（ESP-IDF 5.x unity）：
 *   idf.py -DTEST_COMPONENTS=h500_main build test
 *   或烧录后串口监控自动打印 unity 结果：
 *   idf.py -p COM5 flash monitor
 *
 * 任何 1 字节不匹配即 FAIL，CI 阻止合并。
 */

#include "unity.h"
#include "golden_vectors.h"
#include "rs422_service.h"   /* h500_frame_encode/decode, h500_cmd_t, h500_crc16_ccitt_false */
#include "h5xx_config.h"    /* H500_PROTO_VERSION, H500_HEADER_BYTES, H500_CRC_BYTES, H500_AUDIO_MAX_WIRE, H500_MAX_DECODED */
#include "esp_err.h"        /* ESP_OK */

#include <string.h>

/* ============================================================
 *  GV-CRC-01: ASCII "123456789" → 0x29B1
 *  CRC-16/CCITT-FALSE 算法标准题（任何正确实现都必须输出 0x29B1）
 *  测试的是协议实际使用的 h500_crc16_ccitt_false 函数
 *  错 1 bit 即代表 CRC 实现写错（poly/init/ref/xor 配置错误）
 * ============================================================ */
TEST_CASE("GV-CRC-01: ASCII \"123456789\" → CRC 0x29B1", "[proto][crc]")
{
    uint16_t got = h500_crc16_ccitt_false((const uint8_t *)GV_CRC01_INPUT, GV_CRC01_LEN);
    TEST_ASSERT_EQUAL_HEX16(GV_CRC01_EXPECT, got);
}

/* ============================================================
 *  GV-FRM-01 encode: STATUS.PING 请求
 *  从 header 字段构造 wire，必须 byte-for-byte 匹配黄金向量
 *  测试范围：显式 LE 序列化 + COBS encode + 0x00 追加
 * ============================================================ */
TEST_CASE("GV-FRM-01: STATUS.PING request encode byte-exact", "[proto][frame][encode]")
{
    uint8_t wire[32] = {0};   /* 实际 ≤20B, 精确检查后只需 ≥实际长度, 留余量到 32 */

    int n = h500_frame_encode(
        GV_FRM01_FLAGS,           /* ACK_REQ */
        GV_FRM01_DST,             /* 0x01 node_1 */
        GV_FRM01_SRC,             /* 0x00 MAIN */
        GV_FRM01_SEQ,             /* 0x1234 */
        GV_FRM01_TYPE,            /* 0x04 STATUS */
        GV_FRM01_SUB,             /* 0x00 PING */
        NULL, GV_FRM01_LEN,       /* 空 payload */
        wire, sizeof(wire));

    TEST_ASSERT_EQUAL_INT(GV_FRM01_WIRE_LEN, n);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(gv_frm01_wire, wire, GV_FRM01_WIRE_LEN);
}

/* ============================================================
 *  GV-FRM-01 decode: STATUS.PING 请求
 *  从 wire 解出 header 字段，必须正确还原
 *  测试范围：COBS decode + 显式 LE 反序列化 + VERSION/LEN/CRC 校验
 *  注意：decode 输入是 COBS body（不含末尾 0x00 delimiter）
 * ============================================================ */
TEST_CASE("GV-FRM-01: STATUS.PING request decode fields", "[proto][frame][decode]")
{
    h500_cmd_t cmd;
    uint8_t decoded[64];

    esp_err_t r = h500_frame_decode(
        gv_frm01_wire,            /* COBS body 起始 = wire[0] */
        GV_FRM01_WIRE_LEN - 1,   /* 长度不含末尾 0x00 */
        &cmd, decoded, sizeof(decoded));

    TEST_ASSERT_EQUAL(ESP_OK, r);
    TEST_ASSERT_EQUAL_HEX8(GV_FRM01_FLAGS,    cmd.flags);
    TEST_ASSERT_EQUAL_HEX8(GV_FRM01_DST,      cmd.dst);
    TEST_ASSERT_EQUAL_HEX8(GV_FRM01_SRC,      cmd.src);
    TEST_ASSERT_EQUAL_HEX16(GV_FRM01_SEQ,     cmd.seq);
    TEST_ASSERT_EQUAL_HEX8(GV_FRM01_TYPE,    cmd.type);
    TEST_ASSERT_EQUAL_HEX8(GV_FRM01_SUB,     cmd.subtype);
    TEST_ASSERT_EQUAL_HEX16(GV_FRM01_LEN,     cmd.len);
    /* CRC 已通过 h500_frame_decode 内部校验（calc == stored），
     * 若失败会返回 ESP_ERR_INVALID_CRC 而非 ESP_OK */
}

/* ============================================================
 *  GV-FRM-02 encode + decode: STATUS.PING 响应 OK
 *  验证 RESPONSE 标志位 + SEQ echo + STATUS=0 payload
 * ============================================================ */
TEST_CASE("GV-FRM-02: STATUS.PING response encode + decode", "[proto][frame][response]")
{
    /* ---- encode ---- */
    uint8_t wire[32] = {0};   /* 实际 ≤20B, 精确检查后只需 ≥实际长度, 留余量到 32 */
    int n = h500_frame_encode(
        GV_FRM02_FLAGS,                 /* RESPONSE */
        GV_FRM02_DST,                   /* MAIN */
        GV_FRM02_SRC,                   /* node_1 */
        GV_FRM02_SEQ,                   /* echo 0x1234 */
        GV_FRM02_TYPE, GV_FRM02_SUB,
        gv_frm02_payload, GV_FRM02_LEN, /* STATUS=0, DETAIL=0 */
        wire, sizeof(wire));

    TEST_ASSERT_EQUAL_INT(GV_FRM02_WIRE_LEN, n);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(gv_frm02_wire, wire, GV_FRM02_WIRE_LEN);

    /* ---- decode ---- */
    h500_cmd_t cmd;
    uint8_t decoded[64];
    esp_err_t r = h500_frame_decode(
        gv_frm02_wire, GV_FRM02_WIRE_LEN - 1,
        &cmd, decoded, sizeof(decoded));

    TEST_ASSERT_EQUAL(ESP_OK, r);
    TEST_ASSERT_EQUAL_HEX8(GV_FRM02_FLAGS, cmd.flags);   /* RESPONSE bit */
    TEST_ASSERT_EQUAL_HEX8(GV_FRM02_DST,   cmd.dst);
    TEST_ASSERT_EQUAL_HEX8(GV_FRM02_SRC,   cmd.src);
    TEST_ASSERT_EQUAL_HEX16(GV_FRM02_SEQ,  cmd.seq);
    TEST_ASSERT_EQUAL_HEX16(GV_FRM02_LEN,  cmd.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(gv_frm02_payload, cmd.payload, GV_FRM02_LEN);
}

/* ============================================================
 *  GV-FRM-03 encode + decode: CONTROL.SET_OUTPUT 请求
 *  验证带 6B payload 的 offset 顺序：
 *    TXN_ID(2) + OUTPUT_ID(1) + VALUE(1) + DURATION_MS(2) 全 LE
 * ============================================================ */
TEST_CASE("GV-FRM-03: CONTROL.SET_OUTPUT encode + decode", "[proto][frame][control]")
{
    /* ---- encode ---- */
    uint8_t wire[32] = {0};   /* 实际 ≤20B, 精确检查后只需 ≥实际长度, 留余量到 32 */
    int n = h500_frame_encode(
        GV_FRM03_FLAGS, GV_FRM03_DST, GV_FRM03_SRC, GV_FRM03_SEQ,
        GV_FRM03_TYPE, GV_FRM03_SUB,
        gv_frm03_payload, GV_FRM03_LEN,
        wire, sizeof(wire));

    TEST_ASSERT_EQUAL_INT(GV_FRM03_WIRE_LEN, n);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(gv_frm03_wire, wire, GV_FRM03_WIRE_LEN);

    /* ---- decode ---- */
    h500_cmd_t cmd;
    uint8_t decoded[64];
    esp_err_t r = h500_frame_decode(
        gv_frm03_wire, GV_FRM03_WIRE_LEN - 1,
        &cmd, decoded, sizeof(decoded));

    TEST_ASSERT_EQUAL(ESP_OK, r);
    TEST_ASSERT_EQUAL_HEX8(GV_FRM03_TYPE, cmd.type);     /* CONTROL */
    TEST_ASSERT_EQUAL_HEX8(GV_FRM03_SUB,  cmd.subtype);  /* SET_OUTPUT */
    TEST_ASSERT_EQUAL_HEX16(GV_FRM03_LEN, cmd.len);      /* 6 */
    TEST_ASSERT_EQUAL_UINT8_ARRAY(gv_frm03_payload, cmd.payload, GV_FRM03_LEN);

    /* payload 字段拆解（LE 解读）*/
    uint16_t txn_id    = (uint16_t)cmd.payload[0] | ((uint16_t)cmd.payload[1] << 8);
    uint8_t  output_id = cmd.payload[2];
    uint8_t  value     = cmd.payload[3];
    uint16_t duration  = (uint16_t)cmd.payload[4] | ((uint16_t)cmd.payload[5] << 8);
    TEST_ASSERT_EQUAL_HEX16(0x007B,  txn_id);
    TEST_ASSERT_EQUAL_HEX8(0x01,     output_id);
    TEST_ASSERT_EQUAL_HEX8(0x01,    value);
    TEST_ASSERT_EQUAL_HEX16(0x1388,  duration);   /* 5000ms */
}

/* ============================================================
 *  GV-AUD-01 encode: 全零 AUDIO.DATA → 184B wire
 *  验证点：
 *    - 170B payload 全零的 COBS encode 正确（输出 160 个 0x01）
 *    - wire 上限 184B 边界（H500_AUDIO_MAX_WIRE）
 *    - CRC 范围 = header + payload（不含 CRC 自身）
 *    - wire 末尾 03 C1 EB 00（COBS code=03 + CRC LE + 0x00 delimiter）
 * ============================================================ */
TEST_CASE("GV-AUD-01: zero AUDIO.DATA encode to 184B wire", "[proto][audio][encode]")
{
    uint8_t wire[H500_AUDIO_MAX_WIRE + 8] = {0};   /* 实际 184B, 精确检查后只需 ≥184B */

    int n = h500_frame_encode(
        GV_AUD01_FLAGS, GV_AUD01_DST, GV_AUD01_SRC, GV_AUD01_SEQ,
        GV_AUD01_TYPE, GV_AUD01_SUB,
        gv_aud01_payload, GV_AUD01_LEN,
        wire, sizeof(wire));

    TEST_ASSERT_EQUAL_INT(GV_AUD01_WIRE_LEN, n);
    TEST_ASSERT_EQUAL_INT(H500_AUDIO_MAX_WIRE, n);   /* 必须正好等于上限 */
    TEST_ASSERT_EQUAL_UINT8_ARRAY(gv_aud01_wire, wire, GV_AUD01_WIRE_LEN);

    /* 末尾 4 字节特征校验（不依赖整段 memcmp，定位失败原因）*/
    TEST_ASSERT_EQUAL_HEX8(0x03, wire[n - 4]);   /* COBS code=03 */
    TEST_ASSERT_EQUAL_HEX8(0xC1, wire[n - 3]);   /* CRC low byte */
    TEST_ASSERT_EQUAL_HEX8(0xEB, wire[n - 2]);   /* CRC high byte */
    TEST_ASSERT_EQUAL_HEX8(0x00, wire[n - 1]);   /* 0x00 delimiter */
}

/* ============================================================
 *  GV-AUD-01 decode: 184B wire → 182B decoded → 字段还原
 *  验证点：
 *    - COBS decode 对 160 个连续 0x01 正确还原为 160 个 0x00
 *    - decoded_len = header(10) + payload(170) + CRC(2) = 182
 *    - CRC 校验通过（calc == stored）
 *    - payload 字段拆解正确
 * ============================================================ */
TEST_CASE("GV-AUD-01: 184B wire decode to zero audio block", "[proto][audio][decode]")
{
    h500_cmd_t cmd;
    uint8_t decoded[H500_MAX_DECODED];

    esp_err_t r = h500_frame_decode(
        gv_aud01_wire, GV_AUD01_WIRE_LEN - 1,   /* COBS body 183B */
        &cmd, decoded, sizeof(decoded));

    TEST_ASSERT_EQUAL(ESP_OK, r);
    TEST_ASSERT_EQUAL_HEX8(GV_AUD01_FLAGS, cmd.flags);    /* 0 */
    TEST_ASSERT_EQUAL_HEX8(GV_AUD01_DST,   cmd.dst);
    TEST_ASSERT_EQUAL_HEX8(GV_AUD01_SRC,   cmd.src);
    TEST_ASSERT_EQUAL_HEX16(GV_AUD01_SEQ, cmd.seq);        /* 0x0100 */
    TEST_ASSERT_EQUAL_HEX8(GV_AUD01_TYPE, cmd.type);       /* AUDIO */
    TEST_ASSERT_EQUAL_HEX8(GV_AUD01_SUB,  cmd.subtype);   /* AUDIO.DATA */
    TEST_ASSERT_EQUAL_HEX16(GV_AUD01_LEN, cmd.len);        /* 170 */
    TEST_ASSERT_EQUAL_UINT8_ARRAY(gv_aud01_payload, cmd.payload, GV_AUD01_LEN);

    /* payload 字段拆解（LE 解读）*/
    uint16_t session_id = (uint16_t)cmd.payload[0] | ((uint16_t)cmd.payload[1] << 8);
    uint32_t sample_cnt_lo = (uint32_t)cmd.payload[2]
                           | ((uint32_t)cmd.payload[3] << 8)
                           | ((uint32_t)cmd.payload[4] << 16)
                           | ((uint32_t)cmd.payload[5] << 24);
    uint16_t sample_n = (uint16_t)cmd.payload[6] | ((uint16_t)cmd.payload[7] << 8);
    uint8_t  codec    = cmd.payload[8];
    uint8_t  flags    = cmd.payload[9];
    TEST_ASSERT_EQUAL_HEX16(GV_AUD01_SESSION_ID, session_id);   /* 0x002A */
    TEST_ASSERT_EQUAL_HEX32(0u, sample_cnt_lo);                 /* SAMPLE_COUNTER=0 */
    TEST_ASSERT_EQUAL_HEX16(GV_AUD01_SAMPLE_CNT, sample_n);      /* 320 */
    TEST_ASSERT_EQUAL_HEX8(0x01, codec);                        /* IMA-ADPCM4 */
    TEST_ASSERT_EQUAL_HEX8(0x00, flags);                        /* AUDIO_FLAGS=0 */

    /* ADPCM_NIBBLES = 160 字节全零（payload[10..169]）*/
    for (int i = 10; i < 10 + 160; i++) {
        TEST_ASSERT_EQUAL_HEX8(0x00, cmd.payload[i]);
    }
}
