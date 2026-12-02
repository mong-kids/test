/**
 * @file config_mgr.h
 * @brief H-500 CONFIG Manager — TYPE 0x05 运行时配置管理（v1.4.4 S04 §6.8）
 *
 * 6 条命令（帧级 ABI 见协议蒸馏版 §7.4）：
 *   05/01 CONFIG.GET        M→N, 2B KEY_ID → config_get_rsp(7+N)    允许 IDLE
 *   05/02 CONFIG.SET        M→N, 7+N staged → ACK                   允许 IDLE
 *   05/03 CONFIG.COMMIT     M→N, 6B txn+crc32 → ACK(readback后)     允许 IDLE
 *   05/04 CONFIG.TIME_SET   M→N, 12B unix_ms+mono_ms → ACK          允许 any online
 *   05/05 CONFIG.BAUD_PREPARE M→N, 10B txn+baud+epoch → ACK         允许 IDLE(映射 SERVICE)
 *   05/06 CONFIG.BAUD_COMMIT  M→ALL, 8B baud+epoch, 广播无 ACK       允许 IDLE(映射 SERVICE)
 *
 * 两级提交模型（规范 §6.8）：
 *   SET 只改 RAM staging → COMMIT schema/range 校验 → 写非活动 cfg bank
 *   (generation+1/CRC32) → readback 校验 → 换 active → ACK。
 *
 * ⚠️ 状态机偏差说明：规范要求 BAUD_* 在 SERVICE 态，本项目状态机
 *   （device_mgr）无 SERVICE 细分，映射为 IDLE（通话/OTA 期间 ERR_STATE 拒绝）。
 *   波特率切换为 RAM 态（不落盘），boot 恒 230400——配合 10min 服务超时
 *   自动回退，保证现场节点永不因波特率搁浅。
 */

#ifndef H500_CONFIG_MGR_H
#define H500_CONFIG_MGR_H

#include "esp_err.h"
#include <stdint.h>
#include <stdbool.h>
#include "rs422_service.h"   /* h500_cmd_t */

#ifdef __cplusplus
extern "C" {
#endif

/* ---- CONFIG KEY_ID 注册表（typed value，§7.7: 1=u8 2=u16 3=u32 4=i32 5=bool 6=utf8 7=bytes）
 * 规范未冻结具体 KEY 编号（仅 "unknown KEY → ERR_COMMAND"），以下为本项目注册项，
 * 扩展新 KEY：config_mgr.c 内 g_key_desc[] 加一行 + bank 序列化布局同步。 */
#define H500_CFG_KEY_VOLUME_PCT   0x0001  /* u8   0..100  扬声器音量（与 SET_VOLUME 同源） */
#define H500_CFG_KEY_AEC_ENABLE   0x0002  /* bool 0/1    AEC 开关 */
#define H500_CFG_KEY_AI_ENABLE    0x0003  /* bool 0/1    AI 尖叫检测开关 */
#define H500_CFG_KEY_BAUD         0x0004  /* u32  RO     运行时波特率（写→ERR_RANGE，须走 BAUD_PREPARE/COMMIT） */
#define H500_CFG_KEY_REF_DELAY    0x0005  /* i32  样本   AEC 参考延迟 (S06:311 audio/ref_delay_samples, ±640..+640;
                                          *   [ALIGN2-0920] 内部存 ms u8, apply clamp ≥0; 生效于下次会话) */

/* Service 模式（115200）无操作自动回退时间 */
#define H500_CFG_SERVICE_TIMEOUT_MS  (10u * 60u * 1000u)

/* 初始化：加载 NVS 双 bank（generation/CRC32）→ RAM active 配置。
 * 须在 h500_config_init 之后、rs422_service_start 之前调用。 */
esp_err_t h500_config_mgr_init(void);

/* TYPE 0x05 命令分发入口（h500_app.c main_loop 慢路径调用） */
void h500_config_mgr_handle(const h500_cmd_t *cmd);

/* 运行时波特率（boot=230400；BAUD_COMMIT 切换后变更）。
 * AUDIO.OPEN / OTA.BEGIN 在非默认波特率下须拒绝（规范 §6.8: 115200 禁音频/OTA）。 */
int h500_config_mgr_baud(void);

/* 是否处于 service 波特率（115200）——用于音频/OTA 激活门控 */
bool h500_config_mgr_service_baud(void);

/* TIME_SET 维护的墙钟映射（单调钟为主，墙钟仅映射）。
 * 未对时返回 0。事件时间戳可在此基础取毫秒。 */
uint64_t h500_config_mgr_unix_ms(void);

#ifdef __cplusplus
}
#endif

#endif /* H500_CONFIG_MGR_H */
