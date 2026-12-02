#include "h500_config.h"
#include "h5xx_config.h"
#include "h500_log.h"
#include "nvs.h"
#include <string.h>

static nvs_handle_t g_h;
static bool g_init = false;

esp_err_t h500_config_init(void)
{
    if (g_init) return ESP_OK;
    esp_err_t r = nvs_open(H500_NVS_NS, NVS_READWRITE, &g_h);
    if (r != ESP_OK) return r;
    g_init = true;
    H500_LOGI(LOG_CFG, "nvs ns='%s' ok", H500_NVS_NS);
    return ESP_OK;
}

static uint8_t get_u8(const char *k, uint8_t def)
{
    uint8_t v = def;
    nvs_get_u8(g_h, k, &v);
    return v;
}
/* [AR27-0928] 读-比-跳: 值未变则不 set 不 commit。
 * 动机: critical 受理路径 nvs_save() 连写 7 key, 按键场景仅 call_count 变化,
 * 其余 6 key 原样重写重提交 → 一次受理 8 次 nvs_commit (含 evtq_persist),
 * 全部落在通话可并发窗口 (时延抖动 + flash 磨损 + cache 屏蔽窗口叠加)。
 * 读为 page-cache 命中时 µs 级, 远小于 commit 的 flash 页写; key 不存在时
 * get 返回非 OK → 正常写入, 语义不变。 */
static void set_u8(const char *k, uint8_t v)
{
    uint8_t cur;
    if (nvs_get_u8(g_h, k, &cur) == ESP_OK && cur == v) return;
    nvs_set_u8(g_h, k, v);
    nvs_commit(g_h);
}
static uint32_t get_u32(const char *k)
{
    uint32_t v = 0;
    nvs_get_u32(g_h, k, &v);
    return v;
}
static void set_u32(const char *k, uint32_t v)
{
    uint32_t cur;
    if (nvs_get_u32(g_h, k, &cur) == ESP_OK && cur == v) return;
    nvs_set_u32(g_h, k, v);
    nvs_commit(g_h);
}
static uint16_t get_u16(const char *k)          /* [LOC-ID-0915] location_id16 */
{
    uint16_t v = 0;
    nvs_get_u16(g_h, k, &v);
    return v;
}
static void set_u16(const char *k, uint16_t v)
{
    uint16_t cur;
    if (nvs_get_u16(g_h, k, &cur) == ESP_OK && cur == v) return;
    nvs_set_u16(g_h, k, v);
    nvs_commit(g_h);
}

/* String helpers — reuse the single global handle g_h (READWRITE). */
esp_err_t h500_config_get_str(const char *k, char *buf, size_t *len)
{
    if (!g_init) return ESP_ERR_INVALID_STATE;
    return nvs_get_str(g_h, k, buf, len);
}
esp_err_t h500_config_set_str(const char *k, const char *v)
{
    if (!g_init) return ESP_ERR_INVALID_STATE;
    esp_err_t r = nvs_set_str(g_h, k, v);
    if (r == ESP_OK) r = nvs_commit(g_h);
    return r;
}

esp_err_t h500_config_get_blob(const char *k, void *buf, size_t *len)
{
    if (!g_init) return ESP_ERR_INVALID_STATE;
    return nvs_get_blob(g_h, k, buf, len);
}

esp_err_t h500_config_set_blob(const char *k, const void *buf, size_t len)
{
    if (!g_init) return ESP_ERR_INVALID_STATE;
    esp_err_t r = nvs_set_blob(g_h, k, buf, len);
    if (r == ESP_OK) r = nvs_commit(g_h);
    return r;
}

uint8_t h500_config_get_volume(void)           { return get_u8(H500_NVS_KEY_VOLUME, H500_DEFAULT_VOLUME); }
void    h500_config_set_volume(uint8_t pct)    { if (pct > 100) pct = 100; set_u8(H500_NVS_KEY_VOLUME, pct); }
bool    h500_config_get_aec(void)              { return !!get_u8(H500_NVS_KEY_AEC_EN, H500_DEFAULT_AEC_EN); }
void    h500_config_set_aec(bool on)           { set_u8(H500_NVS_KEY_AEC_EN, on ? 1 : 0); }
bool    h500_config_get_ai(void)               { return !!get_u8(H500_NVS_KEY_AI_EN, H500_DEFAULT_AI_EN); }
void    h500_config_set_ai(bool on)            { set_u8(H500_NVS_KEY_AI_EN, on ? 1 : 0); }

/* ---- node_id dual-copy + CRC-8 (协议 §12.4 "NVS dual-copy+CRC") ----
 * 每份拷贝存为 blob: { uint8_t node_id; uint8_t crc8; }
 * CRC-8/SMBus: poly=0x07, init=0x00
 * 读取: A 有效 → 用 A; A 损坏 → 尝试 B, B 有效 → 用 B 并修复 A; 都损坏 → legacy 回退 */
static uint8_t crc8_smbus(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            if (crc & 0x80) crc = (uint8_t)((crc << 1) ^ 0x07);
            else           crc = (uint8_t)(crc << 1);
        }
    }
    return crc;
}

typedef struct { uint8_t node_id; uint8_t crc8; } node_id_rec_t;

uint8_t h500_config_get_node_id(void)
{
    node_id_rec_t rec;
    size_t len;

    /* Try copy A */
    len = sizeof(rec);
    if (nvs_get_blob(g_h, H500_NVS_KEY_NODE_ID_A, &rec, &len) == ESP_OK
        && len == sizeof(rec)
        && rec.crc8 == crc8_smbus(&rec.node_id, 1)) {
        return rec.node_id;
    }

    /* A failed → try B */
    len = sizeof(rec);
    if (nvs_get_blob(g_h, H500_NVS_KEY_NODE_ID_B, &rec, &len) == ESP_OK
        && len == sizeof(rec)
        && rec.crc8 == crc8_smbus(&rec.node_id, 1)) {
        /* Repair copy A from valid B */
        nvs_set_blob(g_h, H500_NVS_KEY_NODE_ID_A, &rec, sizeof(rec));
        nvs_commit(g_h);
        H500_LOGW(LOG_CFG, "node_id: copy A repaired from B (id=0x%02x)", rec.node_id);
        return rec.node_id;
    }

    /* Both corrupted/missing → legacy single-copy fallback (migration) */
    uint8_t legacy = H500_NODE_ID_INVALID;
    nvs_get_u8(g_h, H500_NVS_KEY_NODE_ID, &legacy);
    if (legacy != H500_NODE_ID_INVALID) {
        H500_LOGW(LOG_CFG, "node_id: migrating legacy id=0x%02x to dual-copy", legacy);
        h500_config_set_node_id(legacy);
    }
    return legacy;
}

void h500_config_set_node_id(uint8_t id)
{
    node_id_rec_t rec = { .node_id = id, .crc8 = crc8_smbus(&id, 1) };
    /* [AR27-0928] 双拷贝均 CRC 有效且同值 → 跳过 (受理路径 nvs_save 每 7 键
     * 都重写 node_id, 修复后按键场景不再触发双 set_blob + commit)。 */
    node_id_rec_t cur_a, cur_b;
    size_t la = sizeof(cur_a), lb = sizeof(cur_b);
    if (nvs_get_blob(g_h, H500_NVS_KEY_NODE_ID_A, &cur_a, &la) == ESP_OK
        && la == sizeof(rec) && 0 == memcmp(&cur_a, &rec, sizeof(rec))
        && nvs_get_blob(g_h, H500_NVS_KEY_NODE_ID_B, &cur_b, &lb) == ESP_OK
        && lb == sizeof(rec) && 0 == memcmp(&cur_b, &rec, sizeof(rec))) {
        return;
    }
    nvs_set_blob(g_h, H500_NVS_KEY_NODE_ID_A, &rec, sizeof(rec));
    nvs_set_blob(g_h, H500_NVS_KEY_NODE_ID_B, &rec, sizeof(rec));
    nvs_commit(g_h);
}
uint32_t h500_config_get_call_count(void)      { return get_u32(H500_NVS_KEY_CALL_CNT); }
void     h500_config_inc_call_count(void)      { set_u32(H500_NVS_KEY_CALL_CNT, get_u32(H500_NVS_KEY_CALL_CNT) + 1); }
void     h500_config_set_call_count(uint32_t v){ set_u32(H500_NVS_KEY_CALL_CNT, v); }
uint32_t h500_config_get_err_count(void)       { return get_u32(H500_NVS_KEY_ERR_CNT); }
void     h500_config_inc_err_count(void)       { set_u32(H500_NVS_KEY_ERR_CNT, get_u32(H500_NVS_KEY_ERR_CNT) + 1); }
void     h500_config_set_err_count(uint32_t v) { set_u32(H500_NVS_KEY_ERR_CNT, v); }

/* [LOC-ID-0915] S04:164 assign_id 的 location_id16 持久化 */
uint16_t h500_config_get_location_id(void)      { return get_u16(H500_NVS_KEY_LOCATION); }
void     h500_config_set_location_id(uint16_t v){ set_u16(H500_NVS_KEY_LOCATION, v); }


static esp_err_t store_identity(uint8_t id, uint16_t location)
{
    if (!g_init || ((id < 1 || id > 16) && id != 0xFE)) return ESP_ERR_INVALID_ARG;
    node_id_rec_t rec = { .node_id = id, .crc8 = crc8_smbus(&id, 1) };
    esp_err_t r = nvs_set_blob(g_h, H500_NVS_KEY_NODE_ID_A, &rec, sizeof(rec));
    if (r == ESP_OK) r = nvs_set_blob(g_h, H500_NVS_KEY_NODE_ID_B, &rec, sizeof(rec));
    if (r == ESP_OK) r = nvs_set_u16(g_h, H500_NVS_KEY_LOCATION, location);
    if (r == ESP_OK) r = nvs_commit(g_h);
    if (r != ESP_OK) return r;
    return h500_config_get_node_id() == id && h500_config_get_location_id() == location
        ? ESP_OK : ESP_FAIL;
}

esp_err_t h500_config_force_identity(uint8_t id, uint16_t location) {
    if (id < 1 || id > 16) return ESP_ERR_INVALID_ARG;
    return store_identity(id, location);
}
esp_err_t h500_config_modify_clear_identity(void) { return store_identity(0xFE, 0); }
