/**
 * @file ota_mgr.c
 * @brief H-500 OTA Manager — L1 H500-PTI-004 v0.1 实现
 *
 * 实现要点（对应 docs/02-REQUIREMENTS.md REQ-007 命令注册表 + S04 第 6.4 节 payload ABI）：
 *   - 所有 payload 字段 little-endian（LE），显式序列化，禁止 packed struct 当 wire ABI
 *   - 响应帧 FLAGS=RESPONSE, SEQ echo 请求方, SUBTYPE echo 请求方
 *   - BEGIN 响应 = ota_begin_rsp (6B): STATUS + DETAIL + IMAGE_ID + ACCEPTED_CHUNK
 *   - DATA/END/ACTIVATE/ABORT/STATUS 响应 = ota_status (12B):
 *     status + detail + image_id + next_offset + state + progress_pct + last_error
 *   - 流式 SHA-256 校验（mbedtls），END 帧携带 FINAL_SHA256 对比
 *   - ACTIVATE 后延时 delay_s 秒 esp_restart() 切换到新固件
 *
 * ⚠️ LEGACY 禁止（S04 第 0、17 节）：BE 字节序、h5xx_ota_start_t packed struct、
 *    480B chunk、8B/3B/5B legacy 上报格式、allocate_seq 用于响应。
 */

#include "ota_mgr.h"
#include "h500_log.h"
#include "h500_error.h"
#include "rs422_service.h"   /* h500_rs422_send, H500_ADDR_MAIN, H500_FLAG_RESPONSE */
#include "h5xx_config.h"     /* H500_ADDR_MAIN */
#include "config_mgr.h"      /* h500_config_mgr_service_baud (§6.8 service 波特率禁 OTA) */
#include "device_mgr.h"      /* h500_device_get_state (IN_CALL 禁 OTA, §9.2 矩阵) */
#include "diag_mgr.h"        /* [RAIL-GATE 0911] h500_diag_get_rail_mv (轨压门禁) */

#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_timer.h"
#include "mbedtls/sha256.h"

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include <string.h>

/* ============================================================
 *  内部状态
 * ============================================================ */

/* 会话超时：进入 RX 后若超过该时间(ms)无新块到达, 自动 abort,
 * 避免主机异常退出导致设备永久卡在 busy 状态。 */
#define H500_OTA_SESSION_TIMEOUT_MS  30000

/* L1 chunk 上限（S04 第 5 节：N≤256） */
#define H500_OTA_MAX_CHUNK  256

static h500_ota_state_t g_state = H500_OTA_STATE_IDLE;
static const esp_partition_t *g_target = NULL;
static esp_ota_handle_t g_handle = 0;

/* 会话参数 */
static uint32_t g_total_size = 0;       /* BEGIN manifest IMAGE_SIZE */
static uint32_t g_written = 0;          /* 已写入字节数 */
static uint32_t g_next_offset = 0;      /* 期望下一块 offset（=已写入） */
static uint16_t g_image_id = 0;         /* 本会话分配的 IMAGE_ID（nonzero） */
static uint16_t g_txn_id = 0;           /* 会话 TXN_ID */
static uint16_t g_chunk_size = H500_OTA_MAX_CHUNK;  /* 接受的 chunk 大小 */
static uint32_t g_last_block_ms = 0;   /* 最近一次收到 DATA 的时间戳 */

/* [OTA-ALIGN-0922] END 异步校验的最终摘要（ota_vfy 任务读取）+
 * STATUS last_error 承载（S04 §6.4 ota_status.last_error16, esp_err 低 16 位） */
static uint8_t  s_final_sha[32];
static uint16_t s_last_error = 0;

/* [TXN-CACHE-0911] BEGIN 幂等缓存 (S09 Mandatory): 同 TXN+同 body 10min 内
 * 重放缓存的响应, 不重复擦写。仅缓存成功 (STATUS=OK) 的 BEGIN 收据。 */
#define H500_OTA_BEGIN_TXN_TTL_MS 600000u
static struct {
    bool     used;
    uint32_t ms;
    uint16_t txn;
    uint16_t body_len;
    uint8_t  body[44];
    uint8_t  rsp[6];
} s_begin_txn;

/* ---- [RAIL-GATE 0911] OTA 前电源轨门禁 (S08 §19 E5) ----
 * 要求: BEGIN 时供电轨 ≥20V 且已连续稳定 5s (OTA 写 flash 数分钟不可中断)。
 * 数据源: h500_diag_get_rail_mv(12V rail 通道), 由主循环 1Hz 采样经
 * h500_diag_update 喂入; 本函数在 h500_ota_check_timeout (主循环每次唤醒)
 * 中累计"达标连续时长"。
 * 台架兼容: 轨压自启动以来恒为 0 = 采样未实装 → 门禁旁路(告警一次),
 * EVT 实装后读数变真 → 自动执法, 无需再改代码。 */
/* [PWR-24V-0920b] 默认 20000 (DC24V 母线); 12V 台架调试经 sdkconfig 临时下调, 转产回默认 */
#define H500_OTA_RAIL_MIN_MV     CONFIG_H500_OTA_RAIL_MIN_MV
#define H500_OTA_RAIL_STABLE_MS  5000u
static bool     s_rail_seen    = false; /* 自启动以来读到过非零轨压 */
static uint32_t s_rail_ok_ms   = 0;      /* 连续达标累计 (ms) */
static uint32_t s_rail_last_ms = 0;      /* 上次采样时刻 */

static void ota_rail_poll(void)
{
    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    /* [PWR-24V-0920] 母线门槛(RAIL_MIN_MV=20V)语义为 24V 母线 — 旧代码误读 12V 轨
     * (v24 代理), 12V<20V 恒假 → BEGIN 门禁(s_rail_ok_ms 累计)实机永不满足;
     * 改读真实 24V 轨后门禁恢复设计语义。 */
    uint16_t mv  = h500_diag_get_rail_mv(H500_RAIL_24V);
    if (mv > 0) s_rail_seen = true;
    if (s_rail_last_ms != 0) {
        uint32_t dt = now - s_rail_last_ms;
        if (mv >= H500_OTA_RAIL_MIN_MV) s_rail_ok_ms += dt;
        else                            s_rail_ok_ms = 0;
    }
    s_rail_last_ms = now;
}

/* 流式 SHA-256（mbedtls 3.x _ret API） */
static mbedtls_sha256_context g_sha_ctx;

/* IMAGE_ID 分配计数器（每次 BEGIN +1，session 内 nonzero） */
static uint16_t g_image_id_counter = 0;

/* ============================================================
 *  LE 反序列化辅助（显式序列化，禁止 packed struct cast）
 * ============================================================ */
static inline uint16_t rd_le16(const uint8_t *p)
{
    return (uint16_t)p[0] | ((uint16_t)p[1] << 8);
}

static inline uint32_t rd_le32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) |
           ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

/* 常量时间比较两个 32 字节摘要 */
static bool sha256_match(const uint8_t a[32], const uint8_t b[32])
{
    uint8_t diff = 0;
    for (int i = 0; i < 32; i++) diff |= (a[i] ^ b[i]);
    return diff == 0;
}

/* ============================================================
 *  响应发送辅助
 *
 *  规则（S04 第 5 节 ACK 列）：
 *    FLAGS = H500_FLAG_RESPONSE (0x02)
 *    SEQ = 请求方 SEQ（echo，非 allocate_seq）
 *    SUBTYPE = 请求方 SUBTYPE（echo）
 *    DST = H500_ADDR_MAIN (0x00, 回主机)
 *
 *  SRC 由 h500_rs422_send 内部填本机地址。
 * ============================================================ */

/* 发送 ota_begin_rsp (6B) — 响应 OTA.BEGIN */
static void send_begin_rsp(uint16_t seq, uint8_t status, uint8_t detail,
                           uint16_t image_id, uint16_t accepted_chunk)
{
    uint8_t payload[6];
    payload[0] = status;                              /* STATUS8 */
    payload[1] = detail;                              /* DETAIL8 */
    payload[2] = (uint8_t)(image_id & 0xff);          /* IMAGE_ID16 LE */
    payload[3] = (uint8_t)((image_id >> 8) & 0xff);
    payload[4] = (uint8_t)(accepted_chunk & 0xff);     /* ACCEPTED_CHUNK16 LE */
    payload[5] = (uint8_t)((accepted_chunk >> 8) & 0xff);
    /* [FLAGS-ERROR-0910] status≠0 时置 ERROR 位 (S04 响应通用契约) */
    h500_rs422_send(H500_ADDR_MAIN,
                    H500_FLAG_RESPONSE |
                        (status != H500_STATUS_OK ? H500_FLAG_ERROR : 0),
                    H500_TYPE_OTA, H500_SUB_OTA_BEGIN,
                    seq, payload, sizeof(payload));
}

/* 发送 ota_status (12B) — 响应 DATA/END/ACTIVATE/ABORT/STATUS 查询 */
static void send_status_rsp(uint8_t subtype, uint16_t seq,
                            uint8_t status, uint8_t detail,
                            uint16_t image_id, uint32_t next_offset,
                            uint8_t state, uint8_t progress_pct,
                            uint16_t last_error)
{
    uint8_t payload[12];
    payload[0]  = status;                                   /* status8 */
    payload[1]  = detail;                                   /* detail8 */
    payload[2]  = (uint8_t)(image_id & 0xff);               /* image_id16 LE */
    payload[3]  = (uint8_t)((image_id >> 8) & 0xff);
    payload[4]  = (uint8_t)(next_offset & 0xff);             /* next_offset32 LE */
    payload[5]  = (uint8_t)((next_offset >> 8) & 0xff);
    payload[6]  = (uint8_t)((next_offset >> 16) & 0xff);
    payload[7]  = (uint8_t)((next_offset >> 24) & 0xff);
    payload[8]  = state;                                    /* state8 */
    payload[9]  = progress_pct;                             /* progress_pct8 */
    payload[10] = (uint8_t)(last_error & 0xff);             /* last_error16 LE */
    payload[11] = (uint8_t)((last_error >> 8) & 0xff);
    /* [FLAGS-ERROR-0910] status≠0 时置 ERROR 位 (S04 响应通用契约) */
    h500_rs422_send(H500_ADDR_MAIN,
                    H500_FLAG_RESPONSE |
                        (status != H500_STATUS_OK ? H500_FLAG_ERROR : 0),
                    H500_TYPE_OTA, subtype,
                    seq, payload, sizeof(payload));
}

/* ============================================================
 *  Lifecycle
 * ============================================================ */

/* [OTA-VALID-0910] 30s 自检窗到期: 全栈初始化 + main_loop/看门狗已稳定运行
 * 30s 无崩溃 → 标记本镜像 valid (FAR OTA-I07"首启 ≤30s self-test 后 valid")。
 * 窗内崩溃/复位 → 镜像保持 PENDING_VERIFY → bootloader 自动回滚旧版。 */
static void ota_selftest_mark_valid(void *arg)
{
    (void)arg;
    esp_ota_mark_app_valid_cancel_rollback();
    H500_LOGI(LOG_OTA, "[OTA-VALID] 30s self-test passed -> image marked VALID");
}

esp_err_t h500_ota_init(void)
{
    g_state = H500_OTA_STATE_IDLE;
    g_last_block_ms = 0;
    g_image_id_counter = 0;

    /* [OTA-VALID-0910] 新固件首启: 运行分区处于 PENDING_VERIFY 时启动 30s
     * 自检窗 (S11 §37 / FAR OTA-I07)。窗内 main_loop 看门狗在喂 = 栈存活;
     * 到期标记 valid; 窗内崩溃 → bootloader 自动回滚。 */
    const esp_partition_t *run = esp_ota_get_running_partition();
    esp_ota_img_states_t img_state = ESP_OTA_IMG_UNDEFINED;
    if (run && esp_ota_get_state_partition(run, &img_state) == ESP_OK &&
        img_state == ESP_OTA_IMG_PENDING_VERIFY) {
        H500_LOGW(LOG_OTA, "[OTA-VALID] image PENDING_VERIFY: 30s self-test window armed");
        const esp_timer_create_args_t targs = {
            .callback = &ota_selftest_mark_valid,
            .name = "ota_valid",
        };
        esp_timer_handle_t th = NULL;
        if (esp_timer_create(&targs, &th) == ESP_OK &&
            esp_timer_start_once(th, 30ULL * 1000000ULL) == ESP_OK) {
            /* 到期回调里标记 */
        } else {
            /* 计时器创建失败(降级): 立即标记, 宁可放弃回滚保护也不误回滚好固件 */
            H500_LOGE(LOG_OTA, "[OTA-VALID] timer create failed -> mark valid NOW (degraded)");
            esp_ota_mark_app_valid_cancel_rollback();
        }
    }

    H500_LOGI(LOG_OTA, "ota init done (L1), dual-bank rollback via Kconfig");
    return ESP_OK;
}

void h500_ota_check_timeout(void)
{
    ota_rail_poll();   /* [RAIL-GATE 0911] 轨压稳定性累计 (BEGIN 门禁数据源) */
    if (g_state != H500_OTA_STATE_RX) return;
    if (g_last_block_ms == 0) return;
    uint32_t now = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    if (now - g_last_block_ms > H500_OTA_SESSION_TIMEOUT_MS) {
        H500_LOGW(LOG_OTA, "ota session timeout (%u ms) -> abort & reset to IDLE",
                  (unsigned)(now - g_last_block_ms));
        h500_error_report(H500_SEV_WARN, H500_ERR_OTA_TIMEOUT,
                          now - g_last_block_ms);
        if (g_handle != 0) {
            esp_ota_abort(g_handle);
            g_handle = 0;
        }
        g_state = H500_OTA_STATE_IDLE;
        g_last_block_ms = 0;
        g_image_id = 0;
    }
}

h500_ota_state_t h500_ota_get_state(void) { return g_state; }

bool h500_ota_in_progress(void)
{
    return g_state == H500_OTA_STATE_RX ||
           g_state == H500_OTA_STATE_VERIFY ||
           g_state == H500_OTA_STATE_READY;
}

uint32_t h500_ota_written_blocks(void)
{
    return (g_chunk_size > 0) ? (g_written / g_chunk_size) : 0;
}

/* ============================================================
 *  内部清理
 * ============================================================ */
static void abort_session(void)
{
    if (g_handle != 0) {
        esp_ota_abort(g_handle);
        g_handle = 0;
    }
    mbedtls_sha256_free(&g_sha_ctx);
    g_state = H500_OTA_STATE_IDLE;
    g_image_id = 0;
    g_last_block_ms = 0;
}

/* ============================================================
 *  OTA.BEGIN (06/01): 44B manifest → ota_begin_rsp (6B)
 *
 *  payload ABI（S04 第 6.4 节，全 LE）：
 *    off0-1:  TXN_ID16
 *    off2-5:  IMAGE_SIZE32
 *    off6-37: IMAGE_SHA256[32]
 *    off38-39: CHUNK_SIZE16
 *    off40-41: FLAGS16 (b0=VERIFY_BEFORE_COMMIT)
 *    off42-43: TARGET_HW_REV16
 * ============================================================ */
esp_err_t h500_ota_handle_begin(const h500_cmd_t *cmd)
{
    /* 长度校验：manifest 必须 44B（提前到 abort 之前: 残帧不应当会话） */
    if (cmd->len < 44) {
        H500_LOGE(LOG_OTA, "BEGIN dropped: len=%u < 44", (unsigned)cmd->len);
        send_begin_rsp(cmd->seq, H500_STATUS_ERR_LENGTH, 0, 0, 0);
        return ESP_ERR_INVALID_SIZE;
    }

    /* [TXN-CACHE-0911] BEGIN 幂等 (S09 Mandatory / S04:228 duplicate suppression):
     * 同 TXN+同 body 10min 内 → 不重复擦写, 重放缓存的 BEGIN 响应。
     * 注意此检查必须在会话 abort 之前——重发场景下 abort 会把进行中的
     * 会话连根拆掉。缓存仅存成功 BEGIN 的收据。 */
    if (s_begin_txn.used &&
        s_begin_txn.txn == rd_le16(cmd->payload + 0) &&
        s_begin_txn.body_len == cmd->len &&
        memcmp(s_begin_txn.body, cmd->payload, cmd->len) == 0 &&
        (uint32_t)((uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS) -
                   s_begin_txn.ms) < H500_OTA_BEGIN_TXN_TTL_MS) {
        H500_LOGI(LOG_OTA, "[TXN-CACHE] dup BEGIN txn=0x%04x -> replay cached rsp",
                  s_begin_txn.txn);
        h500_rs422_send(H500_ADDR_MAIN, H500_FLAG_RESPONSE,
                        H500_TYPE_OTA, H500_SUB_OTA_BEGIN,
                        cmd->seq, s_begin_txn.rsp, sizeof(s_begin_txn.rsp));
        return ESP_OK;
    }

    /* [OTA-ALIGN-0922] VERIFY 态: 校验任务持有 SHA ctx/OTA handle, 不可中断重擦
     * → ERR_BUSY (S04 §12.4 ERR_BUSY=资源占用); 校验秒级完成, 主机稍后重试。 */
    if (g_state == H500_OTA_STATE_VERIFY) {
        H500_LOGW(LOG_OTA, "BEGIN rejected: verify in progress -> ERR_BUSY");
        send_begin_rsp(cmd->seq, H500_STATUS_ERR_BUSY, 0, g_image_id, 0);
        return ESP_ERR_INVALID_STATE;
    }

    /* 幂等：若已有会话（主机异常退出后重发 BEGIN），先清理旧会话 */
    if (g_state != H500_OTA_STATE_IDLE) {
        H500_LOGW(LOG_OTA, "BEGIN: previous session state=%d, aborting before restart",
                  (int)g_state);
        abort_session();
    }

    /* [CONFIG §6.8] service 波特率 (115200) 禁 OTA 传输 */
    if (h500_config_mgr_service_baud()) {
        H500_LOGW(LOG_OTA, "BEGIN rejected: service baud active");
        send_begin_rsp(cmd->seq, H500_STATUS_ERR_STATE, 0, 0, 0);
        return ESP_ERR_INVALID_STATE;
    }

    /* [RAIL-GATE 0911] S08 §19 E5: OTA 前供电轨 ≥20V 连续稳定 5s。
     * 采样未实装(恒 0, 台架)→旁路; 已实装且不稳定→拒绝, 主机稍后重试。 */
    if (s_rail_seen && s_rail_ok_ms < H500_OTA_RAIL_STABLE_MS) {
        H500_LOGW(LOG_OTA, "BEGIN rejected: rail not stable >=%umV/%ums "
                  "(ok_ms=%lu) - wait for stable power",
                  H500_OTA_RAIL_MIN_MV, H500_OTA_RAIL_STABLE_MS,
                  (unsigned long)s_rail_ok_ms);
        send_begin_rsp(cmd->seq, H500_STATUS_ERR_STATE, 0x02, 0, 0);
        return ESP_ERR_INVALID_STATE;
    }

    /* [OTA-ALIGN-0922] BEGIN 许可态白名单 (S04 §5 命令表 BEGIN=IDLE; §10 状态矩阵:
     * UNASSIGNED/IN_CALL/TEST/FAULT 均禁 OTA; §11 前置条件 = ONLINE_IDLE+无音频)。
     * 替换旧"仅查 ACTIVE_CALL": 未分配/自检/故障态发 OTA 一并拒绝。 */
    if (h500_device_get_state() != H500_STATE_IDLE) {
        H500_LOGW(LOG_OTA, "BEGIN rejected: device state=%d (permit IDLE only)",
                  (int)h500_device_get_state());
        send_begin_rsp(cmd->seq, H500_STATUS_ERR_STATE, 0, 0, 0);
        return ESP_ERR_INVALID_STATE;
    }

    /* 显式 LE 反序列化 */
    h500_ota_begin_t b;
    b.txn_id        = rd_le16(cmd->payload + 0);
    b.image_size    = rd_le32(cmd->payload + 2);
    memcpy(b.image_sha256, cmd->payload + 6, 32);
    b.chunk_size    = rd_le16(cmd->payload + 38);
    b.flags         = rd_le16(cmd->payload + 40);
    b.target_hw_rev = rd_le16(cmd->payload + 42);

    /* chunk_size 校验：L1 上限 256 */
    if (b.chunk_size == 0 || b.chunk_size > H500_OTA_MAX_CHUNK) {
        H500_LOGE(LOG_OTA, "BEGIN: chunk_size=%u invalid (max %d)",
                  b.chunk_size, H500_OTA_MAX_CHUNK);
        send_begin_rsp(cmd->seq, H500_STATUS_ERR_RANGE, 0, 0, H500_OTA_MAX_CHUNK);
        return ESP_ERR_INVALID_ARG;
    }

    H500_LOGI(LOG_OTA, "BEGIN: txn=0x%04x size=%u chunk=%u flags=0x%04x",
              b.txn_id, (unsigned)b.image_size, b.chunk_size, b.flags);

    /* 获取 OTA 分区 */
    g_target = esp_ota_get_next_update_partition(NULL);
    if (!g_target) {
        H500_LOGE(LOG_OTA, "BEGIN: no OTA partition available");
        send_begin_rsp(cmd->seq, H500_STATUS_ERR_INTERNAL, 0, 0, 0);
        g_state = H500_OTA_STATE_ERROR;
        return ESP_ERR_NOT_FOUND;
    }

    /* 开始 OTA 写入 */
    esp_err_t r = esp_ota_begin(g_target, OTA_SIZE_UNKNOWN, &g_handle);
    if (r != ESP_OK) {
        h500_error_report(H500_SEV_CRIT, H500_ERR_OTA_START_FAIL, (uint32_t)r);
        send_begin_rsp(cmd->seq, H500_STATUS_ERR_FLASH, 0, 0, 0);
        g_state = H500_OTA_STATE_ERROR;
        return r;
    }

    /* [OTA-VALID-0910] 此处不再 mark_valid! 旧实现在 BEGIN(旧固件上下文)把
     * 当前固件标 valid → 新镜像写入即视为 valid → 新固件若坏, bootloader
     * 永不回滚 = 回滚机制实际失效。改由 h500_ota_init() 在新固件首启检测
     * PENDING_VERIFY 并跑 30s 自检窗后标记 (FAR OTA-I07 / S11 §37)。 */

    /* 初始化流式 SHA-256 */
    mbedtls_sha256_init(&g_sha_ctx);
    mbedtls_sha256_starts(&g_sha_ctx, 0);

    /* 分配 IMAGE_ID（nonzero） */
    g_image_id_counter++;
    if (g_image_id_counter == 0) g_image_id_counter = 1;

    /* 保存会话参数 */
    g_txn_id      = b.txn_id;
    s_last_error  = 0;   /* 新会话清空 last_error (STATUS 查询承载) */
    g_image_id    = g_image_id_counter;
    g_total_size  = b.image_size;
    g_chunk_size  = b.chunk_size;
    g_written     = 0;
    g_next_offset = 0;
    g_last_block_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    g_state       = H500_OTA_STATE_RX;

    /* 响应 ota_begin_rsp (6B) + [TXN-CACHE-0911] 登记成功收据 */
    {
        uint8_t ok_rsp[6] = { H500_STATUS_OK, 0,
                              (uint8_t)(g_image_id & 0xFF),
                              (uint8_t)(g_image_id >> 8),
                              (uint8_t)(g_chunk_size & 0xFF),
                              (uint8_t)(g_chunk_size >> 8) };
        s_begin_txn.used     = true;
        s_begin_txn.ms       = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
        s_begin_txn.txn      = b.txn_id;
        s_begin_txn.body_len = (cmd->len > 44) ? 44 : (uint16_t)cmd->len;
        memcpy(s_begin_txn.body, cmd->payload, s_begin_txn.body_len);
        memcpy(s_begin_txn.rsp, ok_rsp, 6);
        send_begin_rsp(cmd->seq, H500_STATUS_OK, 0, g_image_id, g_chunk_size);
    }

    H500_LOGI(LOG_OTA, "BEGIN acked: image_id=%u chunk=%u state=RX",
              g_image_id, g_chunk_size);
    return ESP_OK;
}

/* ============================================================
 *  OTA.DATA (06/02): 10+N → ota_status (12B)
 *
 *  payload ABI（S04 第 6.4 节，全 LE）：
 *    off0-1:  TXN_ID16
 *    off2-3:  IMAGE_ID16
 *    off4-7:  OFFSET32
 *    off8-9:  DATA_LEN16
 *    off10..: data[N], N≤256
 * ============================================================ */
esp_err_t h500_ota_handle_data(const h500_cmd_t *cmd)
{
    /* 状态校验 */
    if (g_state != H500_OTA_STATE_RX) {
        H500_LOGW(LOG_OTA, "DATA: wrong state=%d (expect RX)", (int)g_state);
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_STATE, 0,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 0, 0);
        return ESP_ERR_INVALID_STATE;
    }

    /* 长度校验：最小 10B header */
    if (cmd->len < 10) {
        H500_LOGE(LOG_OTA, "DATA dropped: len=%u < 10", (unsigned)cmd->len);
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_LENGTH, 0,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 0, 0);
        return ESP_ERR_INVALID_SIZE;
    }

    /* 显式 LE 反序列化 */
    h500_ota_data_t d;
    d.txn_id   = rd_le16(cmd->payload + 0);
    d.image_id = rd_le16(cmd->payload + 2);
    d.offset   = rd_le32(cmd->payload + 4);
    d.data_len = rd_le16(cmd->payload + 8);
    d.data     = cmd->payload + 10;

    /* data_len 一致性检查：cmd->len 必须 = 10 + data_len */
    if ((uint16_t)cmd->len < 10 + d.data_len) {
        H500_LOGE(LOG_OTA, "DATA: len=%u < 10+data_len=%u", cmd->len, 10 + d.data_len);
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_LENGTH, 1,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 0, 0);
        return ESP_ERR_INVALID_SIZE;
    }

    /* chunk 大小校验 */
    if (d.data_len > g_chunk_size) {
        H500_LOGE(LOG_OTA, "DATA: data_len=%u > chunk_size=%u",
                  d.data_len, g_chunk_size);
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_RANGE, 0,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 0, 0);
        return ESP_ERR_INVALID_SIZE;
    }

    /* offset 连续性检查
     * [OTA-DUP-ACK 0911] 分两类:
     *   ① offset < g_next_offset = 已写区间的重发（主机 ACK 丢失后重试）→
     *      幂等处理: 丢弃数据, 按当前进度重发 OK 收据（等效"重放收据"）。
     *      实测场景: 块1 ACK 回程丢失 → 主机重发同帧 → 旧代码 ERR_RANGE
     *      打断 OTA（h500_host 遇 status≠0 直接 abort）。
     *   ② offset > g_next_offset = 向前跳跃（真丢帧/主机错乱）→ resync 拒绝,
     *      回期望 offset 让主机重发正确块。 */
    if (d.offset != g_next_offset) {
        if (d.offset < g_next_offset) {
            H500_LOGW(LOG_OTA, "DATA: dup offset=%u (next=%u) -> re-ACK",
                      (unsigned)d.offset, (unsigned)g_next_offset);
            send_status_rsp(cmd->subtype, cmd->seq,
                            H500_STATUS_OK, 1,
                            g_image_id, g_next_offset,
                            (uint8_t)g_state, 0, 0);
            return ESP_OK;
        }
        H500_LOGW(LOG_OTA, "DATA: offset=%u != expected=%u (resync)",
                  (unsigned)d.offset, (unsigned)g_next_offset);
        /* 返回期望 offset 让主机重发正确块 */
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_RANGE, 1,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 0, 0);
        return ESP_ERR_INVALID_ARG;
    }

    /* 写入 flash */
    g_last_block_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    esp_err_t r = esp_ota_write(g_handle, d.data, d.data_len);
    if (r != ESP_OK) {
        h500_error_report(H500_SEV_CRIT, H500_ERR_OTA_WRITE_FAIL, (uint32_t)r);
        s_last_error = (uint16_t)r;
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_FLASH, 0,
                        g_image_id, g_next_offset,
                        (uint8_t)H500_OTA_STATE_ERROR, 0, (uint16_t)r);
        g_state = H500_OTA_STATE_ERROR;
        return r;
    }

    /* 流式 SHA-256 更新 */
    mbedtls_sha256_update(&g_sha_ctx, d.data, d.data_len);

    /* 更新进度 */
    g_written += d.data_len;
    g_next_offset = g_written;
    uint8_t progress = (g_total_size > 0)
                      ? (uint8_t)(g_written * 100 / g_total_size) : 0;

    /* 响应 ota_status (12B): next_offset 告诉主机下一块从哪开始
     * [OTA-QUIET-0922] 逐块 DATA LOGI 已删 (2251 块/次刷屏), 进度由
     * ota_status.progress_pct 承载, 里程碑见 BEGIN/END/VERIFY 日志 */
    send_status_rsp(cmd->subtype, cmd->seq,
                    H500_STATUS_OK, 0,
                    g_image_id, g_next_offset,
                    (uint8_t)g_state, progress, 0);
    return ESP_OK;
}

/* ============================================================
 *  [OTA-ALIGN-0922] END 异步校验（S04 §5 命令表 06/03 "ACK pending" +
 *  §6.4 payload 注 "immediate ACK pending, verify async" + REQ-017 L1）
 *
 *  END 仅登记摘要并立即回 ACK(state=VERIFY)；SHA finalize → 摘要对比 →
 *  esp_ota_end（镜像结构校验）→ set_boot_partition 在 ota_vfy 任务内完成，
 *  成功转 READY / 失败转 ERROR。主机按 §11 序列轮询 OTA.STATUS 至
 *  ready/error 后才 ACTIVATE（ota_status state 由 STATUS 查询承载）。
 * ============================================================ */
static void ota_verify_finish(void)
{
    uint8_t actual_sha[32];
    mbedtls_sha256_finish(&g_sha_ctx, actual_sha);
    mbedtls_sha256_free(&g_sha_ctx);

    if (!sha256_match(actual_sha, s_final_sha)) {
        H500_LOGE(LOG_OTA, "END: SHA-256 mismatch! -> state=ERROR");
        if (g_handle != 0) {
            esp_ota_abort(g_handle);
            g_handle = 0;
        }
        h500_error_report(H500_SEV_CRIT, H500_ERR_OTA_CRC_FAIL, 0);
        g_state = H500_OTA_STATE_ERROR;
        return;
    }

    esp_err_t r = esp_ota_end(g_handle);   /* app 镜像结构校验 */
    g_handle = 0;
    if (r == ESP_OK) {
        r = esp_ota_set_boot_partition(g_target);
    }
    if (r != ESP_OK) {
        H500_LOGE(LOG_OTA, "END: ota_end/set_boot failed 0x%x -> state=ERROR", r);
        h500_error_report(H500_SEV_CRIT, H500_ERR_OTA_VERIFY_FAIL, (uint32_t)r);
        s_last_error = (uint16_t)r;
        g_state = H500_OTA_STATE_ERROR;
        return;
    }

    g_state = H500_OTA_STATE_READY;
    H500_LOGI(LOG_OTA, "========================================");
    H500_LOGI(LOG_OTA, " OTA VERIFY OK: %u bytes, SHA-256 verified", (unsigned)g_written);
    H500_LOGI(LOG_OTA, "   -> state=READY (host polls OTA.STATUS, then ACTIVATE)");
    H500_LOGI(LOG_OTA, "========================================");
}

static void ota_verify_task(void *arg)
{
    (void)arg;
    ota_verify_finish();
    vTaskDelete(NULL);
    /* never returns */
}

/* ============================================================
 *  OTA.END (06/03): 36B → ota_status (12B, pending→verify)
 *
 *  payload ABI（S04 第 6.4 节，全 LE）：
 *    off0-1:  TXN_ID16
 *    off2-3:  IMAGE_ID16
 *    off4-35: FINAL_SHA256[32]
 * ============================================================ */
esp_err_t h500_ota_handle_end(const h500_cmd_t *cmd)
{
    if (g_state != H500_OTA_STATE_RX) {
        H500_LOGW(LOG_OTA, "END: wrong state=%d (expect RX)", (int)g_state);
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_STATE, 0,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 0, 0);
        return ESP_ERR_INVALID_STATE;
    }

    if (cmd->len < 36) {
        H500_LOGE(LOG_OTA, "END dropped: len=%u < 36", (unsigned)cmd->len);
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_LENGTH, 0,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 0, 0);
        return ESP_ERR_INVALID_SIZE;
    }

    /* 显式 LE 反序列化 */
    h500_ota_end_t e;
    e.txn_id = rd_le16(cmd->payload + 0);
    e.image_id = rd_le16(cmd->payload + 2);
    memcpy(e.final_sha256, cmd->payload + 4, 32);

    /* [OTA-ALIGN-0922] 立即 ACK pending（S04 §6.4 "immediate ACK pending"）,
     * 校验移交 ota_vfy 任务; 主机轮询 OTA.STATUS 至 ready/error。 */
    memcpy(s_final_sha, e.final_sha256, 32);
    g_state = H500_OTA_STATE_VERIFY;
    g_last_block_ms = 0;   /* VERIFY 不参与 30s RX 看门狗（check_timeout 仅 RX 生效） */

    send_status_rsp(cmd->subtype, cmd->seq,
                    H500_STATUS_OK, 0,
                    g_image_id, g_next_offset,
                    (uint8_t)H500_OTA_STATE_VERIFY, 100, 0);

    H500_LOGI(LOG_OTA, "END acked (pending): image_id=%u written=%u -> verify async",
              g_image_id, (unsigned)g_written);

    if (xTaskCreate(ota_verify_task, "ota_vfy", 4096, NULL, 5, NULL) != pdPASS) {
        /* 任务创建失败（降级）: 在本调用线程同步完成, 宁可延迟也不悬挂会话 */
        H500_LOGE(LOG_OTA, "verify task create failed -> sync fallback");
        ota_verify_finish();
    }
    return ESP_OK;
}

/* ============================================================
 *  OTA.ACTIVATE (06/04): 4B → ota_status (12B, →restart)
 *
 *  payload ABI（S04 第 6.4 节，全 LE）：
 *    off0-1: TXN_ID16
 *    off2-3: DELAY_S16 (1..60s)
 * ============================================================ */

/* ACTIVATE 延时重启任务 */
static void ota_activate_task(void *arg)
{
    uint16_t delay_s = (uint16_t)(uintptr_t)arg;
    H500_LOGI(LOG_OTA, "ACTIVATE: restarting in %u seconds...", delay_s);
    if (delay_s > 0) {
        vTaskDelay(pdMS_TO_TICKS((uint32_t)delay_s * 1000));
    }
    esp_restart();
    /* never returns */
}

esp_err_t h500_ota_handle_activate(const h500_cmd_t *cmd)
{
    if (g_state != H500_OTA_STATE_READY) {
        H500_LOGW(LOG_OTA, "ACTIVATE: wrong state=%d (expect READY)", (int)g_state);
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_STATE, 0,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 100, 0);
        return ESP_ERR_INVALID_STATE;
    }

    if (cmd->len < 4) {
        H500_LOGE(LOG_OTA, "ACTIVATE dropped: len=%u < 4", (unsigned)cmd->len);
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_LENGTH, 0,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 100, 0);
        return ESP_ERR_INVALID_SIZE;
    }

    /* 显式 LE 反序列化 */
    h500_ota_activate_t a;
    a.txn_id  = rd_le16(cmd->payload + 0);
    a.delay_s = rd_le16(cmd->payload + 2);

    /* [OTA-ALIGN-0922] S04 §6.4 ota_activate: "delay 1..60s"; 超范围回
     * ERR_RANGE (§12.4 ERR_RANGE=值/单位超范围)。旧实现 delay_s=0 立即重启、
     * >60 也接受, 均超规格。 */
    if (a.delay_s < 1 || a.delay_s > 60) {
        H500_LOGW(LOG_OTA, "ACTIVATE: delay_s=%u out of range 1..60 -> ERR_RANGE",
                  a.delay_s);
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_RANGE, 0,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 100, 0);
        return ESP_ERR_INVALID_ARG;
    }

    H500_LOGI(LOG_OTA, "ACTIVATE: txn=0x%04x delay=%us",
              a.txn_id, a.delay_s);

    /* 响应 ota_status (12B): OK, state=READY, progress=100 */
    send_status_rsp(cmd->subtype, cmd->seq,
                    H500_STATUS_OK, 0,
                    g_image_id, g_next_offset,
                    (uint8_t)g_state, 100, 0);

    /* 创建延时重启任务 */
    xTaskCreate(ota_activate_task, "ota_act", 2048,
                (void *)(uintptr_t)a.delay_s, 5, NULL);
    return ESP_OK;
}

/* ============================================================
 *  OTA.ABORT (06/05): 3B → ota_status (12B)
 *
 *  payload ABI（S04 第 6.4 节，全 LE）：
 *    off0-1: TXN_ID16
 *    off2:   REASON8
 * ============================================================ */
esp_err_t h500_ota_handle_abort(const h500_cmd_t *cmd)
{
    uint8_t reason = 0;
    if (cmd->len >= 3) {
        h500_ota_abort_t ab;
        ab.txn_id = rd_le16(cmd->payload + 0);
        ab.reason = cmd->payload[2];
        reason = ab.reason;
    }

    /* [OTA-ALIGN-0922] VERIFY 态: 校验任务持有 SHA ctx/OTA handle,
     * abort_session() 会释放其正在使用的资源 → ERR_BUSY (§12.4 资源占用)。 */
    if (g_state == H500_OTA_STATE_VERIFY) {
        H500_LOGW(LOG_OTA, "ABORT: verify in progress -> ERR_BUSY");
        send_status_rsp(cmd->subtype, cmd->seq,
                        H500_STATUS_ERR_BUSY, 0,
                        g_image_id, g_next_offset,
                        (uint8_t)g_state, 100, 0);
        return ESP_ERR_INVALID_STATE;
    }

    H500_LOGW(LOG_OTA, "ABORT: reason=%u, cleaning up session", reason);
    abort_session();

    /* 响应 ota_status (12B): OK, state=IDLE */
    send_status_rsp(cmd->subtype, cmd->seq,
                    H500_STATUS_OK, 0,
                    0, 0,
                    (uint8_t)H500_OTA_STATE_IDLE, 0, 0);
    return ESP_OK;
}

/* ============================================================
 *  OTA.STATUS (06/06): 查询 → ota_status (12B)
 *  主机发空 payload 查询当前 OTA 状态，终端回 12B ota_status。
 * ============================================================ */
esp_err_t h500_ota_handle_status_query(const h500_cmd_t *cmd)
{
    uint8_t progress = (g_total_size > 0)
                      ? (uint8_t)(g_written * 100 / g_total_size) : 0;

    send_status_rsp(H500_SUB_OTA_STATUS, cmd->seq,
                    H500_STATUS_OK, 0,
                    g_image_id, g_next_offset,
                    (uint8_t)g_state, progress, s_last_error);
    return ESP_OK;
}
