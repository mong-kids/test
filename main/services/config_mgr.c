/**
 * @file config_mgr.c
 * @brief H-500 CONFIG Manager — TYPE 0x05 六命令实现（v1.4.4 S04 §6.8 配置管理）
 *
 * 帧级 ABI（协议蒸馏版 §7.4，全 LE）：
 *   config_get_rsp : 0 STATUS8, 1 DETAIL8, 2 KEY_ID16, 4 VALUE_TYPE8, 5 VALUE_LEN16, 7 VALUE
 *   config_set     : 0 TXN_ID16, 2 KEY_ID16, 4 VALUE_TYPE8, 5 VALUE_LEN16, 7 VALUE (N≤96)
 *   config_commit  : 0 TXN_ID16, 2 CONFIG_CRC32
 *   time_set       : 0 UNIX_MS64, 8 MAIN_MONO_MS32
 *   baud_prepare   : 0 TXN_ID16, 2 BAUD32, 6 SWITCH_EPOCH_MS32
 *   baud_commit    : 0 BAUD32, 4 SWITCH_EPOCH_MS32（广播×3，无 ACK）
 *
 * 掉电安全（双 bank）：
 *   NVS blob "cfg_a"/"cfg_b"，每 bank = {generation u32, volume u8, aec u8, ai u8,
 *   rsv u8, crc32 u32(前8B)}。boot 取 CRC 有效且 generation 更高者；
 *   COMMIT 写非活动 bank(gen+1) → nvs_commit → readback CRC 校验 → 换 active。
 *
 * 波特率两阶段：
 *   PREPARE 验证 baud∈{115200,230400} 后 ACK 并 arm；COMMIT(baud/epoch 匹配)
 *   起 100ms 一次性定时器（吸收广播×3 的尾帧）后切 UART 波特率。
 *   节点与主机无公共时钟基准，epoch 仅作 PREPARE/COMMIT 配对校验，
 *   实际切换时刻 = 最后一次 COMMIT 后 100ms（主机保证 epoch ≥ now+500ms，
 *   其自身切换晚于广播完成，节点 100ms 延迟覆盖 ×3 广播间隔）。
 *   115200 服务态 10min 无 CONFIG 活动自动回退 230400；波特率不落盘，
 *   boot 恒 230400（现场节点永不因波特率搁浅）。
 */

#include "config_mgr.h"
#include "h5xx_config.h"
#include "h500_log.h"
#include "h500_config.h"
#include "device_mgr.h"
#include "audio_service.h"
#include "aec_processor.h"       /* [ALIGN2-0920] h500_aec_set_ref_delay_samples */
#include "hal/h500_uart_hal.h"

#include "esp_timer.h"
#include "nvs.h"
#include "freertos/FreeRTOS.h"
#include "freertos/timers.h"
#include <string.h>

/* ============================================================
 *  KEY 注册表（typed value 描述符）
 * ============================================================ */
typedef enum {
    VT_U8 = 1, VT_U16 = 2, VT_U32 = 3, VT_I32 = 4, VT_BOOL = 5,
} cfg_val_type_t;

typedef struct {
    uint16_t      key_id;
    cfg_val_type_t type;
    bool          writable;
} cfg_key_desc_t;

static const cfg_key_desc_t g_key_desc[] = {
    { H500_CFG_KEY_VOLUME_PCT, VT_U8,   true  },
    { H500_CFG_KEY_AEC_ENABLE, VT_BOOL, true  },
    { H500_CFG_KEY_AI_ENABLE,  VT_BOOL, true  },
    { H500_CFG_KEY_REF_DELAY,  VT_I32,  true  },  /* [ALIGN2-0920] S06:311 样本 */
    { H500_CFG_KEY_BAUD,       VT_U32,  false },  /* RO: BAUD_PREPARE/COMMIT 专用 */
};
#define KEY_COUNT (sizeof(g_key_desc) / sizeof(g_key_desc[0]))

static const cfg_key_desc_t *key_find(uint16_t key_id)
{
    for (size_t i = 0; i < KEY_COUNT; i++) {
        if (g_key_desc[i].key_id == key_id) return &g_key_desc[i];
    }
    return NULL;
}

/* ============================================================
 *  RAM 配置（active / staging 两级）
 * ============================================================ */
typedef struct {
    uint32_t generation;
    uint8_t  volume_pct;   /* 0..100 */
    uint8_t  aec_en;       /* 0/1 */
    uint8_t  ai_en;        /* 0/1 */
    uint8_t  ref_delay_ms; /* [ALIGN2-0920] AEC 参考延迟 ms (0=用 CONFIG 默认; bank off7 原保留位) */
} cfg_img_t;

static cfg_img_t s_active;
static cfg_img_t s_staging;
static bool      s_staged = false;    /* staging 有未 COMMIT 改动 */
static char      s_active_bank = 'A'; /* active bank 标记（COMMIT 轮换） */

/* ---- bank blob 序列化（显式 LE，16B 固定）----
 * off0..3 generation u32 | off4 volume u8 | off5 aec u8 | off6 ai u8
 * off7 reserved u8=0     | off8..11 CRC32 u32（覆盖 off0..7） */
#define BANK_BLOB_LEN 12

static uint32_t crc32_ieee(const uint8_t *p, size_t n)
{
    uint32_t crc = 0xFFFFFFFFu;
    for (size_t i = 0; i < n; i++) {
        crc ^= p[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc >> 1) ^ (0xEDB88320u & (uint32_t)(-(int32_t)(crc & 1)));
        }
    }
    return crc ^ 0xFFFFFFFFu;
}

static void bank_pack(const cfg_img_t *img, uint8_t out[BANK_BLOB_LEN])
{
    out[0] = (uint8_t)(img->generation & 0xFF);
    out[1] = (uint8_t)((img->generation >> 8) & 0xFF);
    out[2] = (uint8_t)((img->generation >> 16) & 0xFF);
    out[3] = (uint8_t)((img->generation >> 24) & 0xFF);
    out[4] = img->volume_pct;
    out[5] = img->aec_en;
    out[6] = img->ai_en;
    out[7] = img->ref_delay_ms;   /* [ALIGN2-0920] 原 reserved 位启用 (CRC 覆盖含此字节) */
    uint32_t crc = crc32_ieee(out, 8);
    out[8]  = (uint8_t)(crc & 0xFF);
    out[9]  = (uint8_t)((crc >> 8) & 0xFF);
    out[10] = (uint8_t)((crc >> 16) & 0xFF);
    out[11] = (uint8_t)((crc >> 24) & 0xFF);
}

static bool bank_unpack(const uint8_t in[BANK_BLOB_LEN], cfg_img_t *img)
{
    if (crc32_ieee(in, 8) != (uint32_t)(in[8] | (in[9] << 8) |
                                       ((uint32_t)in[10] << 16) |
                                       ((uint32_t)in[11] << 24))) {
        return false;
    }
    img->generation = (uint32_t)in[0] | ((uint32_t)in[1] << 8) |
                      ((uint32_t)in[2] << 16) | ((uint32_t)in[3] << 24);
    img->volume_pct = in[4];
    img->aec_en     = in[5] ? 1 : 0;
    img->ai_en      = in[6] ? 1 : 0;
    img->ref_delay_ms = in[7];   /* [ALIGN2-0920] 0=用 CONFIG 默认 */
    /* 范围校验：损坏数据不进 active */
    if (img->volume_pct > 100) return false;
    return true;
}

/* ---- NVS ---- */
static nvs_handle_t s_nvs;
static bool         s_nvs_ok = false;

static bool bank_load(const char *key, cfg_img_t *img)
{
    uint8_t buf[BANK_BLOB_LEN];
    size_t len = sizeof(buf);
    if (nvs_get_blob(s_nvs, key, buf, &len) != ESP_OK || len != BANK_BLOB_LEN) {
        return false;
    }
    return bank_unpack(buf, img);
}

static bool bank_store(const char *key, const cfg_img_t *img)
{
    uint8_t buf[BANK_BLOB_LEN];
    bank_pack(img, buf);
    if (nvs_set_blob(s_nvs, key, buf, BANK_BLOB_LEN) != ESP_OK) return false;
    if (nvs_commit(s_nvs) != ESP_OK) return false;
    /* readback 校验（规范: response after readback） */
    uint8_t rb[BANK_BLOB_LEN];
    size_t len = sizeof(rb);
    if (nvs_get_blob(s_nvs, key, rb, &len) != ESP_OK || len != BANK_BLOB_LEN) {
        return false;
    }
    return memcmp(rb, buf, BANK_BLOB_LEN) == 0;
}

/* ============================================================
 *  波特率服务态
 * ============================================================ */
static int  s_baud = H500_BAUD_DEFAULT;

/* PREPARE arm 的待切换参数 */
static bool     s_baud_armed = false;
static uint32_t s_baud_pending = 0;
static uint32_t s_baud_epoch   = 0;

static TimerHandle_t s_commit_timer;      /* COMMIT→100ms 后切波特率 */
static TimerHandle_t s_service_timer;     /* 115200 服务态 10min 回退 */

static void uart_apply_baud(int baud)
{
    if (h500_uart_set_baud(baud) == ESP_OK) {
        s_baud = baud;
        H500_LOGW(LOG_CFG, "baud switched to %d", baud);
    } else {
        H500_LOGE(LOG_CFG, "baud switch to %d FAILED", baud);
    }
}

static void commit_timer_cb(TimerHandle_t t)
{
    (void)t;
    if (!s_baud_armed) return;
    s_baud_armed = false;
    uart_apply_baud((int)s_baud_pending);
    if (s_baud_pending == H500_BAUD_SERVICE) {
        /* 进入服务态：起 10min 无操作回退定时器 */
        xTimerStart(s_service_timer, 0);
        H500_LOGW(LOG_CFG, "service baud %d, auto-revert in %umin",
                  H500_BAUD_SERVICE, H500_CFG_SERVICE_TIMEOUT_MS / 60000u);
    } else {
        xTimerStop(s_service_timer, 0);
    }
}

static void service_timer_cb(TimerHandle_t t)
{
    (void)t;
    if (s_baud == H500_BAUD_SERVICE) {
        H500_LOGW(LOG_CFG, "service timeout, revert to %d", H500_BAUD_DEFAULT);
        uart_apply_baud(H500_BAUD_DEFAULT);
    }
}

int  h500_config_mgr_baud(void)       { return s_baud; }
bool h500_config_mgr_service_baud(void) { return s_baud != H500_BAUD_DEFAULT; }

/* ============================================================
 *  TIME_SET 墙钟映射（单调钟为主，墙钟仅映射）
 * ============================================================ */
static bool     s_time_valid = false;
static uint64_t s_unix_base_ms = 0;      /* 接收时刻对应的墙钟 ms */
static int64_t  s_recv_us = 0;           /* 接收时刻 esp_timer µs */

uint64_t h500_config_mgr_unix_ms(void)
{
    if (!s_time_valid) return 0;
    return s_unix_base_ms +
           (uint64_t)((esp_timer_get_time() - s_recv_us) / 1000);
}

/* ============================================================
 *  状态校验（规范许可矩阵）
 * ============================================================ */
static bool state_idle(void)
{
    return h500_device_get_state() == H500_STATE_IDLE;
}

static bool state_online(void)
{
    /* any online = 已分配地址且非 BOOT/UNASSIGNED */
    return h500_device_get_state() >= H500_STATE_ID_READY;
}

/* ============================================================
 *  命令处理
 * ============================================================ */
static void send_rsp(const h500_cmd_t *cmd, const uint8_t *pl, uint16_t len)
{
    /* [FLAGS-ERROR-0910] status≠0 时置 ERROR 位 (S04 响应通用契约) */
    h500_rs422_send(cmd->src,
                    H500_FLAG_RESPONSE |
                        (len > 0 && pl[0] != H500_STATUS_OK ? H500_FLAG_ERROR
                                                            : 0),
                    H500_TYPE_CONFIG, cmd->subtype, cmd->seq, pl, len);
}

/* 读 active（staged 值优先展示？规范 GET 读已提交配置——读 active） */
static bool key_read(uint16_t key_id, cfg_val_type_t *type,
                     uint8_t val[4], uint8_t *vlen)
{
    switch (key_id) {
        case H500_CFG_KEY_VOLUME_PCT:
            /* HJ-20261027-NODE-VOLUME: CONTROL.SET_VOLUME also changes this value. */
            *type = VT_U8; val[0] = h500_audio_get_volume(); *vlen = 1; return true;
        case H500_CFG_KEY_AEC_ENABLE:
            *type = VT_BOOL; val[0] = s_active.aec_en; *vlen = 1; return true;
        case H500_CFG_KEY_AI_ENABLE:
            *type = VT_BOOL; val[0] = s_active.ai_en; *vlen = 1; return true;
        case H500_CFG_KEY_REF_DELAY: {   /* [ALIGN2-0920] 返回样本 (内部 ms×16) */
            int32_t ms = s_active.ref_delay_ms ? s_active.ref_delay_ms
                                              : CONFIG_H500_AEC_REF_DELAY_MS;
            int32_t smp = ms * 16;
            *type = VT_I32;
            val[0] = (uint8_t)(smp & 0xFF); val[1] = (uint8_t)((smp >> 8) & 0xFF);
            val[2] = (uint8_t)((smp >> 16) & 0xFF); val[3] = (uint8_t)((smp >> 24) & 0xFF);
            *vlen = 4; return true;
        }
        case H500_CFG_KEY_BAUD: {
            uint32_t b = (uint32_t)s_baud;
            *type = VT_U32;
            val[0] = (uint8_t)(b & 0xFF); val[1] = (uint8_t)(b >> 8);
            val[2] = (uint8_t)(b >> 16);  val[3] = (uint8_t)(b >> 24);
            *vlen = 4; return true;
        }
        default: return false;
    }
}

/* 05/01 CONFIG.GET: 2B KEY_ID → config_get_rsp(7+N) */
static void handle_get(const h500_cmd_t *cmd)
{
    uint8_t rsp[7 + 4];
    if (cmd->len < 2) {
        rsp[0] = H500_STATUS_ERR_LENGTH; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    if (!state_idle()) {
        rsp[0] = H500_STATUS_ERR_STATE; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    uint16_t key_id = (uint16_t)(cmd->payload[0] | ((uint16_t)cmd->payload[1] << 8));
    cfg_val_type_t type;
    uint8_t val[4], vlen;
    if (!key_read(key_id, &type, val, &vlen)) {
        /* unknown KEY → ERR_COMMAND (§7.7) */
        rsp[0] = H500_STATUS_ERR_COMMAND; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    rsp[0] = H500_STATUS_OK;
    rsp[1] = 0;
    rsp[2] = (uint8_t)(key_id & 0xFF);
    rsp[3] = (uint8_t)(key_id >> 8);
    rsp[4] = (uint8_t)type;
    rsp[5] = vlen;
    rsp[6] = 0;
    memcpy(rsp + 7, val, vlen);
    send_rsp(cmd, rsp, (uint16_t)(7 + vlen));
}

/* 05/02 CONFIG.SET: 7+N → staging（不落盘不生效） */
static void handle_set(const h500_cmd_t *cmd)
{
    uint8_t rsp[2];
    if (cmd->len < 7 || (size_t)(cmd->len - 7) > 96) {
        rsp[0] = H500_STATUS_ERR_LENGTH; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    if (!state_idle()) {
        rsp[0] = H500_STATUS_ERR_STATE; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    uint16_t key_id = (uint16_t)(cmd->payload[2] | ((uint16_t)cmd->payload[3] << 8));
    uint8_t  vtype  = cmd->payload[4];
    uint16_t vlen   = (uint16_t)(cmd->payload[5] | ((uint16_t)cmd->payload[6] << 8));
    const uint8_t *val = cmd->payload + 7;

    if ((size_t)(cmd->len - 7) != vlen) {
        rsp[0] = H500_STATUS_ERR_LENGTH; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    const cfg_key_desc_t *kd = key_find(key_id);
    if (kd == NULL) {
        rsp[0] = H500_STATUS_ERR_COMMAND; rsp[1] = 0;   /* unknown KEY */
        send_rsp(cmd, rsp, 2);
        return;
    }
    if (!kd->writable) {
        rsp[0] = H500_STATUS_ERR_RANGE; rsp[1] = 0;     /* BAUD 只读 */
        send_rsp(cmd, rsp, 2);
        return;
    }
    if ((cfg_val_type_t)vtype != kd->type) {
        rsp[0] = H500_STATUS_ERR_RANGE; rsp[1] = 0;     /* 类型不符 */
        send_rsp(cmd, rsp, 2);
        return;
    }

    /* 首次 SET 时从 active 拷贝 staging */
    if (!s_staged) {
        s_staging = s_active;
    }

    bool ok = false;
    switch (key_id) {
        case H500_CFG_KEY_VOLUME_PCT:
            if (vlen == 1 && val[0] <= 100) { s_staging.volume_pct = val[0]; ok = true; }
            break;
        case H500_CFG_KEY_AEC_ENABLE:
            if (vlen == 1 && val[0] <= 1) { s_staging.aec_en = val[0]; ok = true; }
            break;
        case H500_CFG_KEY_AI_ENABLE:
            if (vlen == 1 && val[0] <= 1) { s_staging.ai_en = val[0]; ok = true; }
            break;
        case H500_CFG_KEY_REF_DELAY: {   /* [ALIGN2-0920] i32 样本, 规格 ±640..+640;
                                          * 内部存 ms u8, apply clamp ≥0 (负值暂不支持) */
            if (vlen == 4) {
                int32_t smp = (int32_t)((uint32_t)val[0] | ((uint32_t)val[1] << 8) |
                                        ((uint32_t)val[2] << 16) | ((uint32_t)val[3] << 24));
                if (smp >= -640 && smp <= 640) {
                    int32_t ms = (smp + 8) / 16;         /* 样本→ms 四舍五入 */
                    if (ms < 0) ms = 0;
                    if (ms > 255) ms = 255;
                    s_staging.ref_delay_ms = (uint8_t)ms;
                    ok = true;
                }
            }
            break;
        }
        default: break;
    }
    if (!ok) {
        rsp[0] = H500_STATUS_ERR_RANGE; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    s_staged = true;
    rsp[0] = H500_STATUS_OK; rsp[1] = 0;
    send_rsp(cmd, rsp, 2);
    H500_LOGI(LOG_CFG, "SET key=0x%04x staged (gen pending)", key_id);
}

/* 05/03 CONFIG.COMMIT: 6B txn+crc32 → 双 bank 写 + readback → ACK */
static void handle_commit(const h500_cmd_t *cmd)
{
    uint8_t rsp[2];
    if (cmd->len < 6 || !s_staged) {
        rsp[0] = H500_STATUS_ERR_LENGTH; rsp[1] = s_staged ? 0 : 1; /* detail 1: 无 staged 改动 */
        send_rsp(cmd, rsp, 2);
        return;
    }
    if (!state_idle()) {
        rsp[0] = H500_STATUS_ERR_STATE; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    uint32_t host_crc = (uint32_t)(cmd->payload[2] | ((uint32_t)cmd->payload[3] << 8) |
                                   ((uint32_t)cmd->payload[4] << 16) |
                                   ((uint32_t)cmd->payload[5] << 24));

    /* 组包（generation+1）并计算节点侧 CRC（与 bank blob 前 8B 相同口径） */
    cfg_img_t next = s_staging;
    next.generation = s_active.generation + 1;
    uint8_t buf[BANK_BLOB_LEN];
    bank_pack(&next, buf);
    uint32_t node_crc = crc32_ieee(buf, 8);

    /* 主机 CRC 非零时须与节点序列化口径一致（staging 漂移防护）；
     * 0 = 跳过校验（主机未计算）。 */
    if (host_crc != 0 && host_crc != node_crc) {
        rsp[0] = H500_STATUS_ERR_RANGE; rsp[1] = 2;   /* detail 2: CRC 不匹配 */
        send_rsp(cmd, rsp, 2);
        H500_LOGW(LOG_CFG, "COMMIT crc mismatch host=0x%08x node=0x%08x",
                  host_crc, node_crc);
        return;
    }

    /* 写非活动 bank（轮换：active 源 bank 之外的那个）→ readback */
    const char *dst_key = (s_active_bank == 'A') ? H500_NVS_KEY_CFG_B
                                                 : H500_NVS_KEY_CFG_A;
    if (!bank_store(dst_key, &next)) {
        rsp[0] = H500_STATUS_ERR_FLASH; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        H500_LOGE(LOG_CFG, "COMMIT bank '%c' store/readback FAILED", dst_key[3]);
        return;
    }
    /* dst 恒为非活动 bank，写成功后活动 bank 即 dst（BANKFIX-0924：
     * 原写法 (dst_key[3]=='A') 对小写键名恒 false → 恒置 'B'，
     * 第 2 次 COMMIT 起轮换退化为恒写 cfg_a，见 docs/07 台账） */
    s_active_bank = (s_active_bank == 'A') ? 'B' : 'A';

    /* 换 active + 生效（音量实时应用；aec/ai 标志由消费方读取） */
    s_active  = next;
    s_staging = next;
    s_staged  = false;
    h500_audio_set_volume(s_active.volume_pct);
    /* 镜像写 legacy 键（device_mgr 等 boot 路径兼容） */
    h500_config_set_volume(s_active.volume_pct);
    h500_config_set_aec(s_active.aec_en != 0);
    h500_config_set_ai(s_active.ai_en != 0);
#ifdef CONFIG_H500_ENABLE_AEC
    /* [ALIGN2-0920] 参考延迟生效 (0=CONFIG 默认; setter clamp ≥0) */
    h500_aec_set_ref_delay_samples(
        (int)s_active.ref_delay_ms * 16);
#endif

    rsp[0] = H500_STATUS_OK; rsp[1] = 0;
    send_rsp(cmd, rsp, 2);
    H500_LOGI(LOG_CFG, "COMMIT gen=%lu bank=%c vol=%u aec=%u ai=%u",
              (unsigned long)s_active.generation, s_active_bank,
              s_active.volume_pct, s_active.aec_en, s_active.ai_en);
}

/* 05/04 CONFIG.TIME_SET: 12B unix_ms64+mono_ms32 → ACK */
static void handle_time_set(const h500_cmd_t *cmd)
{
    uint8_t rsp[2];
    if (cmd->len < 12) {
        rsp[0] = H500_STATUS_ERR_LENGTH; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    if (!state_online()) {
        rsp[0] = H500_STATUS_ERR_STATE; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    uint64_t unix_ms = 0;
    for (int i = 7; i >= 0; i--) {
        unix_ms = (unix_ms << 8) | cmd->payload[i];
    }
    /* MAIN_MONO_MS32（off8..11）: 主机单调钟采样点，节点无公共基准，
     * 记为接收时刻近似（传输延迟 ~ms 级，事件时间戳容差内）。 */
    s_unix_base_ms = unix_ms;
    s_recv_us      = esp_timer_get_time();
    s_time_valid   = true;
    rsp[0] = H500_STATUS_OK; rsp[1] = 0;
    send_rsp(cmd, rsp, 2);
    /* newlib nano printf 不支持 %llu → 拆 32 位打印（防参数槽错位崩溃） */
    H500_LOGI(LOG_CFG, "TIME_SET unix_ms=%u%09u mapped",
              (uint32_t)(unix_ms / 1000000000ULL),
              (uint32_t)(unix_ms % 1000000000ULL));
}

/* 05/05 CONFIG.BAUD_PREPARE: 10B txn+baud+epoch → ACK */
static void handle_baud_prepare(const h500_cmd_t *cmd)
{
    uint8_t rsp[2];
    if (cmd->len < 10) {
        rsp[0] = H500_STATUS_ERR_LENGTH; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    if (!state_idle()) {
        rsp[0] = H500_STATUS_ERR_STATE; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    uint32_t baud = (uint32_t)(cmd->payload[2] | ((uint32_t)cmd->payload[3] << 8) |
                               ((uint32_t)cmd->payload[4] << 16) |
                               ((uint32_t)cmd->payload[5] << 24));
    uint32_t epoch = (uint32_t)(cmd->payload[6] | ((uint32_t)cmd->payload[7] << 8) |
                                ((uint32_t)cmd->payload[8] << 16) |
                                ((uint32_t)cmd->payload[9] << 24));

    /* baud 仅 115200/230400（§7.4）；epoch 非零（主机侧保证 ≥ now+500ms，
     * 节点无公共时钟，仅作 COMMIT 配对令牌） */
    if ((baud != H500_BAUD_DEFAULT && baud != H500_BAUD_SERVICE) || epoch == 0) {
        rsp[0] = H500_STATUS_ERR_RANGE; rsp[1] = 0;
        send_rsp(cmd, rsp, 2);
        return;
    }
    s_baud_armed   = true;
    s_baud_pending = baud;
    s_baud_epoch   = epoch;
    /* 服务活动刷新（PREPARE 也计入 service 活动） */
    if (s_baud == H500_BAUD_SERVICE) xTimerStart(s_service_timer, 0);

    rsp[0] = H500_STATUS_OK; rsp[1] = 0;
    send_rsp(cmd, rsp, 2);
    H500_LOGW(LOG_CFG, "BAUD_PREPARE baud=%lu epoch=%lu armed",
              (unsigned long)baud, (unsigned long)epoch);
}

/* 05/06 CONFIG.BAUD_COMMIT: 8B baud+epoch，广播无 ACK。
 * ×3 广播每次重置 100ms 定时器 → 最后一次广播后 100ms 切换。 */
static void handle_baud_commit(const h500_cmd_t *cmd)
{
    if (cmd->len < 8 || !s_baud_armed) return;
    uint32_t baud = (uint32_t)(cmd->payload[0] | ((uint32_t)cmd->payload[1] << 8) |
                               ((uint32_t)cmd->payload[2] << 16) |
                               ((uint32_t)cmd->payload[3] << 24));
    uint32_t epoch = (uint32_t)(cmd->payload[4] | ((uint32_t)cmd->payload[5] << 8) |
                                ((uint32_t)cmd->payload[6] << 16) |
                                ((uint32_t)cmd->payload[7] << 24));
    if (baud != s_baud_pending || epoch != s_baud_epoch) return;  /* 与 PREPARE 不配对 → 忽略 */

    /* 重置 100ms 切换定时器（吸收 ×3 广播尾帧，无 ACK 不冲突） */
    xTimerStop(s_commit_timer, 0);
    xTimerStart(s_commit_timer, 0);
}

void h500_config_mgr_handle(const h500_cmd_t *cmd)
{
    /* 服务活动刷新：115200 态任何 CONFIG 命令都视为活动 */
    if (s_baud == H500_BAUD_SERVICE) {
        xTimerStart(s_service_timer, 0);
    }
    switch (cmd->subtype) {
        case H500_SUB_CONFIG_GET:          handle_get(cmd);        break;
        case H500_SUB_CONFIG_SET:          handle_set(cmd);        break;
        case H500_SUB_CONFIG_COMMIT:       handle_commit(cmd);     break;
        case H500_SUB_CONFIG_TIME_SET:     handle_time_set(cmd);   break;
        case H500_SUB_CONFIG_BAUD_PREPARE: handle_baud_prepare(cmd); break;
        case H500_SUB_CONFIG_BAUD_COMMIT:  handle_baud_commit(cmd);  break;
        default:
            H500_LOGW(LOG_CFG, "CONFIG subtype=0x%02x unhandled", cmd->subtype);
            break;
    }
}

/* ============================================================
 *  Init
 * ============================================================ */
esp_err_t h500_config_mgr_init(void)
{
    memset(&s_active, 0, sizeof(s_active));

    if (nvs_open(H500_NVS_NS, NVS_READWRITE, &s_nvs) == ESP_OK) {
        s_nvs_ok = true;
    }

    cfg_img_t a, b;
    bool va = s_nvs_ok && bank_load(H500_NVS_KEY_CFG_A, &a);
    bool vb = s_nvs_ok && bank_load(H500_NVS_KEY_CFG_B, &b);
    if (va && vb) {
        if (b.generation > a.generation) { s_active = b; s_active_bank = 'B'; }
        else                             { s_active = a; s_active_bank = 'A'; }
    } else if (va) {
        s_active = a; s_active_bank = 'A';
    } else if (vb) {
        s_active = b; s_active_bank = 'B';
    } else {
        /* 无有效 bank：从 legacy 键播种（gen=0，首次 COMMIT 落 bank） */
        s_active.generation = 0;
        s_active.volume_pct = h500_config_get_volume();
        s_active.aec_en     = h500_config_get_aec() ? 1 : 0;
        s_active.ai_en      = h500_config_get_ai() ? 1 : 0;
        if (s_active.volume_pct == 0) s_active.volume_pct = H500_DEFAULT_VOLUME;
    }
    s_staging = s_active;
    s_staged  = false;

    s_commit_timer = xTimerCreate("cfg_baud", pdMS_TO_TICKS(100),
                                  pdFALSE, NULL, commit_timer_cb);
    s_service_timer = xTimerCreate("cfg_svc", pdMS_TO_TICKS(H500_CFG_SERVICE_TIMEOUT_MS),
                                   pdFALSE, NULL, service_timer_cb);
    if (!s_commit_timer || !s_service_timer) return ESP_ERR_NO_MEM;

    /* bank 配置生效（音量覆盖 legacy 值——bank 为权威源） */
    h500_audio_set_volume(s_active.volume_pct);
#ifdef CONFIG_H500_ENABLE_AEC
    /* [ALIGN2-0920] 参考延迟: bank 值 (ms, 0=CONFIG 默认) → 运行时变量 */
    h500_aec_set_ref_delay_samples(
        (int)(s_active.ref_delay_ms ? s_active.ref_delay_ms
                                    : CONFIG_H500_AEC_REF_DELAY_MS) * 16);
#endif

    H500_LOGI(LOG_CFG, "config_mgr init: bank=%c gen=%lu vol=%u aec=%u ai=%u",
              s_active_bank, (unsigned long)s_active.generation,
              s_active.volume_pct, s_active.aec_en, s_active.ai_en);
    return ESP_OK;
}
