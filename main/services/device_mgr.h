/**
 * @file device_mgr.h
 * @brief H-500 Device Manager — F1 Zero-config ID, F2 Auto-Terminator, State
 *
 * Responsibilities:
 *   - Daisy-chain ID assignment state machine (F1)
 *   - Auto 120Ω terminator detect & switch (F2)
 *   - Device runtime state (idle / calling / error)
 *   - Button → call request dispatch
 *   - Heartbeat response formation
 */

#ifndef H500_DEVICE_MGR_H
#define H500_DEVICE_MGR_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "h5xx_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ---------- System State Machine ---------- */
typedef enum {
    H500_STATE_INIT       = 0,   /* Boot / bring-up */
    H500_STATE_ID_WAIT    = 1,   /* Waiting for daisy-chain ID */
    H500_STATE_ID_READY   = 2,   /* ID assigned, waiting for Master */
    H500_STATE_IDLE        = 3,   /* Standby, heartbeat (ECO_LISTEN §3.1) */
    H500_STATE_ECO_PENDING = 4,  /* Button pressed, waiting AUDIO.OPEN (§3.1 ACTIVE_REQUEST/ECO_PENDING) */
    H500_STATE_OTA        = 5,   /* In OTA upgrade */
    H500_STATE_DIAG       = 6,   /* Running diagnostics (§3.1 SELF_DIAG) */
    H500_STATE_ERROR      = 7,   /* Fatal or recoverable error */
    H500_STATE_ACTIVE_CALL = 8,  /* AUDIO.OPEN granted, in-call (§3.1 ACTIVE_CALL) */
    H500_STATE_FAULT       = 9,  /* [SUPV-S3-0920] supervisor 判定/复位前瞬时态
                                   * (v1.5.4 §3.1 power_state_machine 明文含 FAULT;
                                   * 迁入即动作链, 数百 ms 内复位) */
} h500_state_t;

/* ---------- EVENT.LINK_FAULT ERROR_KIND 值表 (02/05 off8, 项目定义待客户确认) ---------- */
#define H500_LINK_ERR_KIND_BUS      1   /* RS422 帧错误率超限 */
#define H500_LINK_ERR_KIND_AUDIO    2   /* audio session loss (S04 §9, [LOSS-25-0920]) */
#define H500_LINK_ERR_KIND_SUPV     3   /* [SUPV-S3-0920] supervisor watchdog 判定
                                         * (新增 kind 值须 CCB 登记并同 commit 更新
                                         * golden vectors — [LINK-ABI-0920] 先例) */

/* ---------- Persistent Device Info ---------- */
typedef struct {
    uint8_t  node_id;            /* 0x01..0x10, 0xFF if unassigned */
    uint16_t location_id;        /* [LOC-ID-0915] S04:164 assign_id 携带, NVS 持久化 */
    uint16_t bus_mv;             /* Last voltage sample */
    uint32_t call_count;         /* Cumulative call count */
    uint32_t err_count;          /* Cumulative frame errors */
    bool     terminator_on;      /* True = 120Ω inserted */
    bool     aec_enabled;
    bool     ai_enabled;
    uint8_t  volume;
    h500_state_t state;
} h500_device_info_t;

/* ===== Public API ===== */

esp_err_t   h500_device_init(void);

/* --- ID management (F1) --- */
uint8_t     h500_device_get_id(void);                  /* 0xFF if not assigned */
void        h500_device_set_id(uint8_t id);            /* Daisy-chain assignment (requires ID_IN trigger) */
void        h500_device_set_id_forced(uint8_t id);     /* Manual override (no trigger needed, e.g. diagnostics) */
bool        h500_device_is_id_assigned(void);
bool        h500_device_is_id_triggered(void);         /* True if ID_IN rising edge has been seen */

/* --- Terminator (F2) --- */
void        h500_device_on_heartbeat_from_downstream(void);  /* called by rs422_service */
bool        h500_device_get_terminator_state(void);

/* [S05 §4] 总线 DISCOVERY 帧观察: RX 任务在 DST 过滤前调用 (h500_app)。
 *   用于 "downstream discovery timeout" 判定——commissioning 会话
 *   进行中 (静默 < CONFIG_H500_DISCOVERY_QUIET_MS) 不得合终端。 */
void        h500_device_note_discovery(void);

/* --- State machine --- */
h500_state_t h500_device_get_state(void);
void         h500_device_set_state(h500_state_t s);
const char*  h500_device_state_str(void);

/* --- Runtime info (populates heartbeat) --- */
void         h500_device_get_info(h500_device_info_t *out);

/* --- L1 STATUS.CAPABILITIES (04/02): 18B caps_rsp payload 构建 ---
 *   off0:  STATUS8        off1:  DETAIL8
 *   off2:  PROTO_MAJOR8   off3:  PROTO_MINOR8
 *   off4:  CAP_BITMAP32   off8:  MAX_PAYLOAD16
 *   off10: FW_VERSION32   off14: HW_REV16
 *   off16: RESERVED16
 *
 * 返回 payload 字节数 (18), -1 表示 buffer 不足。
 * 调用方负责附加帧头并通过 h500_rs422_send 发送。 */
int h500_device_build_caps_rsp(uint8_t *out, size_t cap,
                               uint8_t status, uint8_t detail);

/* ============================================================
 *  L1 Discovery 协议 (TYPE_DISCOVERY 0x08, §12.4 + REQ-008)
 *
 *    DISCOVER   (08/01, M→ALL, 7B):  off0 nonce32, off4 slot_count8, off5 slot_us16
 *    ANNOUNCE   (08/02, U→M, 19B):  off0 uid64, off8 hw_rev16, off10 fw_version32,
 *                                    off14 capability32, off18 reset_reason8
 *    ASSIGN_ID  (08/03, M→U, 13B):  off0 uid64, off8 node_addr8,
 *                                    off9 location_id16, off11 reply_slot_us16
 *    UNASSIGN   (08/04, M→N, 10B):  off0 txn16, off2 uid64
 *
 *  Power Gating (§2.4 COMMENT-006):
 *    ASSIGN_ID 接受后启用 24V_OUT 透传给下游, 配合 Master 顺序 Discovery。
 * ============================================================ */

/* 取本机 64-bit UID (eFuse MAC 派生, 上电读一次缓存, 0 = 读取失败) */
uint64_t    h500_device_get_uid(void);

/* 处理 DISCOVER (08/01): 计算 slot, 延时后发 ANNOUNCE。
 *   仅在 UNASSIGNED 状态响应; 已分配节点静默忽略。
 *   payload 长度须 >= 7B。 */
void        h500_device_handle_discover(const uint8_t *payload, uint16_t len);

/* 处理 ASSIGN_ID (08/03): UID 匹配 → 保存 NVS → 启用 24V_OUT 透传
 *   → 从新地址回 ACK → 排程 reboot。
 *   返回 true = 接受 (UID 匹配); false = 拒绝 (UID 不匹配 / 范围错 / 长度错)。
 *   拒绝时调用方应回 NACK (ERR_COMMAND)。 */
bool        h500_device_handle_assign_id(const uint8_t *payload, uint16_t len);

/* 处理 UNASSIGN (08/04): UID 匹配 → 立即回 ACK → 清 NVS node_id
 *   → 关闭 24V_OUT → 排程 reboot。
 *   返回 true = 接受; false = 拒绝 (UID 不匹配)。 */
bool        h500_device_handle_unassign(const uint8_t *payload, uint16_t len);

/* --- Request from user side: Button / AI detected emergency --- */
void         h500_device_request_emergency_call(bool from_ai);

/* [BTN-RELEASE 2026-08-27] 按钮松开事件上报 (协议 §6.1 EVENT.BUTTON STATE=0 PRESSED=0)
 * 仅上报松开, 不改 CALLING 状态, 不停 LED (Incident 生命周期由 AUDIO.CLOSE 控制) */
void         h500_device_button_released(void);

/* --- EVENT 上报 (N→M, S04 命令注册表) ---
 * event_common (8B): EVENT_ID16 LE + STATE8 + SEVERITY8 + NODE_TIME_MS32 LE
 * 各子命令特有字段附加在 event_common 之后。 */
void         h500_device_event_scream(float score, uint16_t duration_ms,
                                      uint8_t class_id, uint8_t model_rev);   /* 02/02, 13B [SCREAM-ABI-0929] */
void         h500_device_event_tamper(uint8_t tamper_id, uint8_t state);                    /* 02/03, 10B */
void         h500_device_event_power(uint8_t rail_id, uint16_t voltage_mv, uint8_t fault_type); /* 02/04, 13B */
/* 02/05, 12B, 规格字面 payload [LINK-ABI-0920] (DEV-003, v1.4.4 S04):
 * common(8B, STATE off2: 1=assert/0=clear) + ERROR_KIND(off8) + COUNT24(off9-11,
 * 24-bit LE 饱和)。
 * ERROR_KIND 值表(项目定义, 待客户 CCB 确认): 1=RS422 帧错误率
 * 2=audio session loss [LOSS-25-0920] (S04 §9 5연속 loss → degraded) */
void         h500_device_event_link(uint8_t error_kind, uint8_t state_assert, uint32_t error_count); /* 02/05, 12B */

/* [EVENT-CONFIRM 2026-08-31] §12.1 at-least-once: 紧急事件 (BUTTON/SCREAM/
 * TAMPER/POWER/LINK assert) 发送后进 pending 表, 80ms 重试直至主机
 * EVENT.CONFIRM (02/7F, 2B EVENT_ID) 确认; [ZERLOSS-0910] 20 次重试耗尽后
 * 不再丢弃, 转 5s 降频挂起重试, 且队列落 NVS 双区 (重启恢复, v1.5.4 §3/§7.1)。
 * 未知 EVENT_ID 静默忽略 (重复确认幂等)。 */
void         h500_device_event_confirm(uint16_t event_id);

/* [ZERLOSS-0910] 事件队列溢出计数 (表满拒绝事件累计, 供诊断/STATUS 上报) */
uint32_t     h500_device_evt_overflow_count(void);

/* [EVT-BOUND-0924] 快速(20×80ms)+挂起(12×5s)重试均耗尽转 dormant
 * (停发保留 pending, 待 CONFIRM/链路恢复/boot 重挂) 事件累计, 供诊断。 */
uint32_t     h500_device_evt_dormant_count(void);

/* [ECO-TMO-0910] ECO_PENDING 超时回退 (v1.5.4 S08 状态 timeout 要求):
 * 主循环每 1s 调用; ECO_PENDING 停留超 15s 且无 AUDIO.OPEN → 回 IDLE。
 * LED 闪烁与事件队列不受影响 (Incident 未确认前按纪律保持闪烁)。 */
void         h500_device_periodic_1s(void);

/* [GRANT.EVENT 2026-08-31] §8.1/§8.4 slot 化事件上行: 收到 09/01
 * grant_event 广播后, 若 bitmap 含本节点, 在 base_offset+idx×slot_us
 * 的 µs 时刻发送 pending 队首事件 (esp_timer one-shot)。所有事件先入
 * 队等待 slot (§8.1 不得自发上行); >1s 未见 grant_event 自动降级直发
 * (兼容未实现 sweep 的旧主机)。 */
void         h500_device_event_grant(uint16_t node_bitmap, uint8_t slot_count,
                                     uint16_t slot_us, uint16_t base_offset_us);

/* HJ-20261027-RS422-LED-EVENTS: steady ON for mode ON + ID1..16; events blink. */
void         h500_device_set_rs422_mode(bool enabled);
void         h500_device_start_led_blink(void); /* Original event/call 0.5s blinking. */
void         h500_device_end_call(void);        /* Stop event blinking; return to steady ON when eligible. */

bool h500_device_force_identity(uint8_t id);
bool h500_device_modify_active(void);
bool h500_device_modify(const uint8_t *pl, uint16_t len, uint8_t *rsp);

#ifdef __cplusplus
}
#endif

#endif /* H500_DEVICE_MGR_H */


/* Call-busy lease shared by all physical buttons; expires after link loss. */
void h500_device_call_busy_lease(uint16_t lease_ms);
