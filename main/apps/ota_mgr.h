/**
 * @file ota_mgr.h
 * @brief H-500 OTA Manager — L1 H500-PTI-004 v0.1 Dual-Bank OTA
 *
 * L1 命令注册表（S04 第 5 节）：
 *   06/01 OTA.BEGIN     M→N  44B manifest        → ota_begin_rsp (6B)
 *   06/02 OTA.DATA      M→N  10+N (N≤256)         → ota_status (12B)
 *   06/03 OTA.END       M→N  36B txn+sha256       → ota_status (12B, pending→verify)
 *   06/04 OTA.ACTIVATE  M→N  4B txn+delay_s      → ota_status (12B, →restart)
 *   06/05 OTA.ABORT     M→N  3B txn+reason       → ota_status (12B)
 *   06/06 OTA.STATUS    M→N  none (query)        → ota_status (12B)
 *
 * 响应规则：
 *   - 响应帧 FLAGS.b1=RESPONSE, SEQ echo 请求方 SEQ
 *   - 响应 SUBTYPE = 请求 SUBTYPE（非 0x06 STATUS，除非是 STATUS 查询）
 *   - BEGIN 响应 payload = ota_begin_rsp (6B)
 *   - DATA/END/ACTIVATE/ABORT/STATUS 响应 payload = ota_status (12B)
 *
 * 字节序：所有 payload 字段 little-endian（LE），显式序列化，禁止 packed struct 当 wire ABI。
 */

#ifndef OTA_MGR_H
#define OTA_MGR_H

#include "esp_err.h"
#include "rs422_service.h"   /* h500_cmd_t */
#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  L1 OTA state（ota_status.state 字段值，S04 第 6.4 节）
 * ============================================================ */
typedef enum {
    H500_OTA_STATE_IDLE    = 0,   /* 无会话 */
    H500_OTA_STATE_RX      = 1,   /* 接收 DATA 中 */
    H500_OTA_STATE_VERIFY  = 2,   /* END 收到，SHA-256 校验中 */
    H500_OTA_STATE_READY   = 3,   /* 校验通过，待 ACTIVATE */
    H500_OTA_STATE_ERROR   = 4,   /* 失败 */
} h500_ota_state_t;

/* ============================================================
 *  L1 payload 解析后结构（显式序列化结果，非 wire ABI）
 *
 *  字段 offset 与 S04 第 6.4 节 payload ABI 一致，全部 LE。
 * ============================================================ */

/* ota_begin (44B manifest) 解析后 */
typedef struct {
    uint16_t txn_id;            /* off0-1 */
    uint32_t image_size;        /* off2-5 */
    uint8_t  image_sha256[32];  /* off6-37 */
    uint16_t chunk_size;        /* off38-39 */
    uint16_t flags;             /* off40-41, b0=VERIFY_BEFORE_COMMIT */
    uint16_t target_hw_rev;    /* off42-43 */
} h500_ota_begin_t;

/* ota_data (10+N) 解析后 */
typedef struct {
    uint16_t txn_id;            /* off0-1 */
    uint16_t image_id;          /* off2-3 */
    uint32_t offset;            /* off4-7 */
    uint16_t data_len;          /* off8-9 */
    const uint8_t *data;        /* off10.., 指向 cmd->payload+10 */
} h500_ota_data_t;

/* ota_end (36B) 解析后 */
typedef struct {
    uint16_t txn_id;            /* off0-1 */
    uint16_t image_id;          /* off2-3 */
    uint8_t  final_sha256[32];  /* off4-35 */
} h500_ota_end_t;

/* ota_activate (4B) 解析后 */
typedef struct {
    uint16_t txn_id;            /* off0-1 */
    uint16_t delay_s;           /* off2-3, 1..60s */
} h500_ota_activate_t;

/* ota_abort (3B) 解析后 */
typedef struct {
    uint16_t txn_id;            /* off0-1 */
    uint8_t  reason;            /* off2 */
} h500_ota_abort_t;

/* ============================================================
 *  Lifecycle
 * ============================================================ */
esp_err_t        h500_ota_init(void);
h500_ota_state_t h500_ota_get_state(void);
bool             h500_ota_in_progress(void);
uint32_t         h500_ota_written_blocks(void);
void             h500_ota_check_timeout(void);

/* ============================================================
 *  L1 handlers — 接收完整 cmd，内部解析 payload (LE) + 发送响应
 *
 *  响应规则：
 *    - FLAGS = H500_FLAG_RESPONSE (0x02)
 *    - SEQ = cmd->seq (echo 请求方)
 *    - SUBTYPE = cmd->subtype (echo 请求方)
 *    - BEGIN 响应 = ota_begin_rsp (6B)
 *    - DATA/END/ACTIVATE/ABORT 响应 = ota_status (12B)
 * ============================================================ */
esp_err_t h500_ota_handle_begin    (const h500_cmd_t *cmd);
esp_err_t h500_ota_handle_data     (const h500_cmd_t *cmd);
esp_err_t h500_ota_handle_end      (const h500_cmd_t *cmd);
esp_err_t h500_ota_handle_activate (const h500_cmd_t *cmd);
esp_err_t h500_ota_handle_abort    (const h500_cmd_t *cmd);

/* OTA.STATUS (06/06) 查询响应 */
esp_err_t h500_ota_handle_status_query(const h500_cmd_t *cmd);

#ifdef __cplusplus
}
#endif
#endif /* OTA_MGR_H */
