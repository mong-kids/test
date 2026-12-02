/**
 * @file audio_service.h
 * @brief H-500 Audio Service (L2) — Audio In / Out tasks, ADPCM, volume
 *
 * Pipeline:
 *   INPUT:  PDM mic (I2S0) 16kHz Stereo 16-bit (dual mic, single DATA line)
 *                                 → split L/R
 *                                 → AEC/NS (optional, per-channel)
 *                                 → IMA-ADPCM 4:1 encode (separate L & R frames)
 *                                 → push to rs422_tx queue (SUB 0x04=L / 0x05=R)
 *   OUTPUT: RS422 RX AUDIO_DATA payload → IMA-ADPCM decode
 *                                         → volume apply → upsample 1:3 → 48kHz 16-bit Mono → I2S DMA
 *                                         (speaker is mono: downmix/select one channel only)
 */

#ifndef H500_AUDIO_SERVICE_H
#define H500_AUDIO_SERVICE_H

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"
#include "h5xx_config.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Audio frame descriptor (16kHz / 16-bit / mono PCM block) */
typedef struct {
    uint16_t  samples;           /* number of 16-bit mono samples */
    int16_t   data[H500_ADPCM_FRAME_SAMPLES];
} h500_pcm_frame_t;

/* ADPCM-encoded frame: L1 v1.4.4 AUDIO.DATA payload = 10B header + 160B nibbles = 170B */
typedef struct {
    uint16_t  bytes;
    uint8_t   data[H500_AUDIO_PAYLOAD];   /* 170B, 容纳 L1 AUDIO.DATA payload */
    /* [DL-LATE-0903] DL 帧入 RX 队列时刻 (esp_timer µs), 规格 "late >100ms 丢弃" 依据。
     * 仅下行路径写/读 (feed_downlink 打戳, output_task 消费时校验); UL 不使用。 */
    int64_t   arrival_us;
} h500_adpcm_frame_t;

/* ---- Upstream/downstream hooks ---- */
typedef void (*h500_audio_encoded_cb_t)(const h500_adpcm_frame_t *frame, void *user);
typedef void (*h500_audio_decoded_cb_t)(const h500_pcm_frame_t   *frame, void *user);

esp_err_t h500_audio_service_init(void);
esp_err_t h500_audio_service_start(void);
esp_err_t h500_audio_service_stop(void);

/* ---- Set hooks ---- */
void h500_audio_set_encoded_cb(h500_audio_encoded_cb_t cb, void *user); /* uplink */
/* Downlink: decoded PCM (for loopback/AEC reference), default just plays */

/* ---- Feed an ADPCM frame coming from the RS-422 bus (to speaker) */
esp_err_t h500_audio_feed_downlink_adpcm(const uint8_t *adpcm_bytes, int len);

/* [L1-AUDIO] 会话管理: AUDIO.OPEN 时设置 session_id + direction_mask 并重置 sample_counter
 *   AUDIO.CLOSE 时清除会话。
 *   direction_mask (PTI-004 §6.4 audio_open off2): bit0 DL, bit1 UL, 0x03 FDX。
 *   用于按方向启停 UL 采集/编码 与 DL 解码/播放, 避免 DL-only 时启动上行浪费 CPU/带宽,
 *   UL-only 时启动下行空等数据。 */
void h500_audio_set_session(uint16_t session_id, uint8_t direction_mask);
void h500_audio_clear_session(void);

/* [WAKE-0926j] ECO 门控功放挂起: 规格 §6.1 关断序节点化 (零帧→MUTE→SD 低),
 * 并同步 audio_service 的 s_amp_on 影子 — eco 序1 必须走此入口而非直落 SD,
 * 否则唤醒后首会话误判热路径, 冷使能失去静音覆盖。 */
void h500_audio_amp_suspend(void);

/* [L1-STATE_SYNC] AUDIO.STATE_SYNC 帧 (§7.3, SYNC_ONLY 超帧专用, 10B codec_state)
 *   协议要求: 会话开始或 gap recovery 时, 主机在 SYNC_ONLY 超帧发 STATE_SYNC×2,
 *   显式同步 ADPCM 解码器状态(predictor + step_index), 避免长时间丢帧后
 *   predictor drift 导致杂音。该超帧禁止发 DATA。
 *   本函数: 解析 10B codec_state (假设 ABI: off0-1 predictor int16 LE,
 *   off2-3 step_index int16 LE, off4-9 reserved), 存全局, output_task 检测
 *   dirty 后应用到 adpcm_state。 */
void h500_audio_set_decoder_sync(const uint8_t *codec_state, int len);

esp_err_t h500_audio_play_test_tone(uint32_t tone_hz, uint32_t sec);

/* [L1-GRANT] GRANT.AUDIO_UL 上行音频授权 (M→N, 9B grant_audio, REQ-010, S04 §7.1)。
 *   每个 grant 仅对应 1 个 UL DATA, 不得 carryover。
 *   T1(严格 grant-only): on_audio_encoded 无 grant 丢弃帧不入队,
 *     rs422_tx_task 队列空即不发 → UL driver 仅在 grant window 内 enable。
 *   grant_audio ABI: off0 session_id16, off2 superframe_id16,
 *   off4 start_offset_us16, off6 window_us16, off8 flags8
 *   flags: b0 STATE_REQUIRED, b1 SYNC_ONLY; regular=0, recovery=0x03 */
void h500_audio_on_grant_ul(uint16_t session_id, uint16_t superframe_id,
                             uint16_t start_offset_us, uint16_t window_us, uint8_t flags);

/* [L1-GRANT] 消费一个 pending grant (REQ-010)。
 *   每个 grant 仅对应 1 个 UL DATA, 不得 carryover。
 *   返回 true: 有 grant 已消费, 允许发送 1 帧。
 *   返回 false: 无 grant → on_audio_encoded 丢弃帧(T1 严格 grant-only)。 */
bool h500_audio_grant_consume(void);

/**
 * [L1-GRANT v2 REQ-010 §E1/B3] 消费一个 pending grant, 并回传 64-bit 时戳快照
 *   供 tx_task 在 DE on 前独立执行 B2 start_offset 下限 busy_wait。
 *   相比 grant_consume() 新增 3 道门:
 *     E1 : session_id 必须与当前 g_audio_session 匹配 (否则路由污染丢弃)
 *     B1 : elapsed ≤ window_us (原 window 上限检查, 保留)
 *     B3 : now + H500_GRANT_WIRE_BUDGET_USEC ≤ arrival + window_us
 *          (完成时刻预检: 发不完则提前丢弃, 避免越出 window DE-off 未完成)
 *   满足: 1 grant → 1 frame; 消费即清零 (无论有效/过期/session_mismatch)。
 *
 * @param out_arrival_us        非 NULL: 返回 grant delimiter 本地接收时刻 (µs)
 * @param out_start_offset_us   非 NULL: 返回协议允许的最早发送偏移 (µs, 典型 150)
 * @param out_window_us         非 NULL: 返回发送窗口上限 (µs, 典型 8300 / 3000 SYNC_ONLY)
 * @param out_session           非 NULL: 返回 grant 绑定的 session_id
 * @param out_flags             非 NULL: 返回 grant flags (b0 STATE_REQ, b1 SYNC_ONLY)
 * @return true  grant 合法, 已消费, 快照写入输出参数
 *         false grant 不存在/已过期/session 不匹配/窗口太紧发不完, 已清零 */
bool h500_audio_grant_consume_ex(uint64_t *out_arrival_us,
                                 uint32_t *out_start_offset_us,
                                 uint32_t *out_window_us,
                                 uint16_t *out_session,
                                 uint8_t *out_flags);

/* [UL-SYNC-0906a/CODEC-ICD-0911] 导出上行编码器快照 (SYNC_ONLY grant 时组
 * STATE_SYNC 帧, ICD S04:142 codec_state 10B ABI 的数据源):
 * session_id + 采样计数锚点 (APPLIES_SAMPLE_COUNTER) + predictor + step_index。 */
void h500_audio_get_encoder_state(uint16_t *out_session, uint32_t *out_counter,
                                  int16_t *out_prev, int16_t *out_step);

/* ---- [PREROLL-0911] 会话 P (优先片, AAI-006 §10 两段式 T0-T6) ----
 * AUDIO.OPEN PRE_ROLL_MS=3000 (dir=UL 单工) 应答成功后 begin: 绑定 3s 冻结
 * 快照的末尾 48 帧 (0.96s) 为优先片; rs422 tx_task 按 grant 逐帧拉取发送
 * (PRE_ROLL flag, counter 时间序); CLOSE 或换会话时 end。
 * 严格按规格只发 0.96s 片 — 3s 全量同流回放为 DEL-07 明令禁止模式。 */
esp_err_t h500_audio_preroll_session_begin(uint16_t session_id);
void      h500_audio_preroll_session_end(void);
/* rs422 tx_task 专用: 单 slot 空 (或 P 期间恒空) 时拉取下一优先片帧。
 * 返回 false = 非 P 会话 / 片已发完。 */
bool h500_audio_preroll_fill_frame(h500_adpcm_frame_t *out);

/* [DIAG-0823] 只读检查 grant 有效性, 不消费。用于 tx_task 诊断打印。 */
bool h500_audio_grant_peek(void);

/* [L1-GRANT-GAP] IN_CALL 状态 grant gap 500ms 关闭 UL (S04 §9.2)。
 *   连续 500ms 无 GRANT.AUDIO_UL → 主机异常/链路断 → 关闭上行避免占用总线。
 *   返回 true: grant 已过期(stale), 应停止上行。
 *   返回 false: grant 未过期或 OPEN 宽限期内(等首个 grant)。 */
bool h500_audio_grant_stale(void);
/* [DL-CORRUPT-0903] 只读查询最近 GRANT.AUDIO_UL 到达时刻 (µs, 0=从未收到)。
 * 损坏帧时间窗定位用 (rs422_rx_task)。 */
uint64_t h500_audio_grant_last_arrival_us(void);

/* [GRANT-COMPLIANCE-0823] 诊断计数器 getter。
 *   - drop_session_count: E1 session 不匹配导致 grant 消费丢弃次数 (路由污染防护)
 *   - drop_too_tight_count: B3 窗口太紧 (elapsed+8100 > window_us) 预检丢弃次数 */
uint32_t h500_audio_grant_drop_session_count(void);
uint32_t h500_audio_grant_drop_too_tight_count(void);
/* [GRANT-RX 2026-09-08] grant 到达数 (on_grant_ul 调用次数), 供 FDX-STATS
 * 与 master 侧发送数对账, 定界 grant 静默丢失发生在途中还是节点内。
 * [GRANT-RX-FIX 0912] 口径改为"会话内": 原为跨会话累加 (第二次会话报
 * 1107 = 485+622), 与 DL-RX / txloop(iters) 的会话内口径不一致。
 * 现在应有: grant_rx ≈ DL-RX ≈ txloop iters, 差额 = grant 静默丢失数。 */
uint32_t h500_audio_grant_rx_count(void);

/* ---- [UL-BEAT-DIAG 0912] 上行"产帧/取帧节拍"探针 ----
 * 定位 no_frame (grant 到达但单 slot 为空) 根因:
 *   AEC chunk=256(16ms@16k) 与 UL 帧=320(20ms) 不整除 → 产帧时刻不均匀,
 *   单 slot 无缓冲 → 约 1/4 的 grant 取空 (实测 24.9%)。
 * last_enc_us : 最近一次产帧时刻(µs), tx_task 算 no_frame 的 gap 用
 * enc_beat_dump: 打印产帧间隔直方图(桶宽 8ms), 判据见 .c 内注释 */
uint64_t h500_audio_last_enc_us(void);
void     h500_audio_enc_beat_dump(void);

/* [L1-SESSION] 当前已绑定的音频会话 (0xFFFF = 已 CLOSE, 0 = 未 OPEN)。
 *   用于 E1 session 匹配失败时的 "want session" 诊断打印。 */
uint16_t h500_audio_get_session(void);

/* [AMPDIR-0927e] 当前会话方向掩码 (bit0 DL / bit1 UL; 无会话=0)。
 *   eco_exit 功放恢复判据用: 仅 DL 会话才需要恢复功放 (纯录音 UL-only
 *   会话开功放 = 无音频可放白耗电 + 功放/电源轨噪声耦合 PDM mic
 *   = 录音莎莎, 见 [AMP-DATA-0921] 判定实验)。 */
uint8_t h500_audio_get_direction(void);

/* [AUDIO-STATS 2026-08-31] 音频会话统计结构。
 *   [AUDIO-STATS-OFF 2026-09-02] 不再通过 AUDIO.STATS(03/05) grant 顶帧上报
 *   (违反客户 "1 grant = 1 UL DATA" 合同), 改由 STATUS.COUNTERS page 1
 *   主机拉取 (diag_mgr h500_diag_build_counters)。
 *   字段 (原帧级 ABI, 现 COUNTERS page 1 载荷):
 *     session_id        当前会话
 *     rx_frames         本会话收到的 DL DATA 帧数
 *     tx_frames         本会话成功发送的 UL DATA 帧数
 *     lost_frames       DL 丢帧数 (SAMPLE_COUNTER 跳变检测)
 *     jitter_peak_ms    DL 帧到达间隔偏离 20ms 标称的峰值 (ms)
 *     plc_frames        PLC 间隙填充次数 (T0 静音填充, 与 LOST 等值)
 *   计数器在 AUDIO.OPEN (set_session) 时清零, 会话内累积。
 *   [ALIGN2-0920] 16bit→32bit: 原 65535 饱和使 >21.8min 会话 (T4 长稳) 计数失明。 */
typedef struct {
    uint16_t session_id;
    uint32_t rx_frames;
    uint32_t tx_frames;
    uint32_t lost_frames;
    uint16_t jitter_peak_ms;
    uint32_t plc_frames;
} h500_audio_stats_t;

/* 填充当前会话统计快照 (任一时刻可调, 值为会话累积值) */
void h500_audio_get_stats(h500_audio_stats_t *out);
/* [UNDERRUN-GET 0903] 播放 ringbuf underrun 计数 (诊断"忽大忽小") */
int h500_audio_get_underrun_count(void);

/* tx_task 每成功发送 1 个 UL DATA 帧后调用 (TX_FRAMES 计数) */
void h500_audio_stats_note_tx(void);

/* [LOOPBACK-DIAG] 本地录音回放(不走串口): MIC(16k) → 升采样48k → 喇叭,
 * 用于验证录音通路。默认关闭; 与下行解码共用 g_pcm_rb/I2S1 播放链路,
 * 但与 h500_audio_play_test_tone(s_test_playing 独占) 互斥。 */
void h500_audio_enable_loopback(bool on); /* mono 混音后 L/R 已合并, 无需选路 */

/* [STEREO-DIAG] 取最近一帧 stereo 块 L/R 各自能量(dBFS), 供双 mic 采集自检。
 * valid 表示已有采集快照(音频任务跑过至少一帧)。 */
void h500_audio_get_stereo_levels(int16_t *rms_l_dbfs, int16_t *rms_r_dbfs, bool *valid);
bool h500_audio_loopback_enabled(void);
/* [TMP-DIAG] 用主机 dump 的 ADPCM 字节验证解码-播放链路(验证完即删) */
esp_err_t h500_audio_play_adpcm_dump(uint32_t loops);

/* 开机喇叭自检: 播放两声短促"嘀-嘀" (1kHz, 每声 150ms, 间隔 100ms),
 * 用来判断喇叭通路是否正常。调用时机同测试音 (service_start 之后)。 */
esp_err_t h500_audio_play_boot_beep(void);

/* ---- Volume ---- */
void      h500_audio_set_volume(uint8_t pct); /* 0..100, 瞬时(ramp=0) */
/* [VOL-RAMP-0903] 规约 volume_req RAMP_MS(0..5000ms): 线性渐变到目标, 持久化目标值。
 * 渐变按下行帧节拍(20ms)步进, output_task 消费时生效。 */
void      h500_audio_set_volume_ramp(uint8_t pct, uint16_t ramp_ms);
uint8_t   h500_audio_get_volume(void);

/* ---- Mute ---- */
void      h500_audio_set_mic_mute(bool mute);
void      h500_audio_set_spk_mute(bool mute);

/* ---- Test tone: synthesize a sine wave and play it via I2S1 to verify
 *      the "ESP32 -> HT517 -> speaker" playback path. tone_hz/sec must be
 *      non-zero; sec is clamped to <= 10s. */

/* ---- AEC ---- */
void      h500_audio_set_wav_diagnostic(bool enabled);
#ifdef CONFIG_H500_ENABLE_AEC
void      h500_audio_set_aec_enabled(bool on);
bool      h500_audio_get_aec_enabled(void);
#endif

/* ============================================================
 *  Audio Self-Diagnosis (协议 §6.5 + COMMENT-016)
 *
 * 完整音频自诊断流程:
 *   1. h500_audio_diag_capture_start() 开启 stereo 样本捕获
 *   2. h500_audio_play_multi_tone() 播放 Multi-tone(1k/4k/8k) 到 Speaker
 *      (input_task 在播放期间持续采集 Mic 并填入捕获缓冲区)
 *   3. h500_audio_diag_capture_stop() 停止捕获
 *   4. diag_mgr 对捕获样本做 Goertzel/FFT 分析
 *
 * 捕获的样本为 16kHz stereo (resample 后, mono mix 前),
 * 每帧 320 pairs, diag_mgr 按需采集 N 帧。
 * ============================================================ */

/* [DIAG-SPEC-0916] 自诊断多音调频率 — S06:148/DIA-03: 1kHz + 3kHz
 * (旧 1k+4k+8k 自造音废除: 频分不符规格; 8k 贴 16k 采集奈奎斯特边缘精度差) */
#define H500_DIAG_TONE_F1   1000u    /* 基频 (S06:148) */
#define H500_DIAG_TONE_F2   3000u    /* 基频 (S06:148) */

/* 开启 stereo 样本捕获: input_task 将 L/R 样本填入 buf_l/buf_r
 * samples: 目标样本数 (每路), 达到后自动停止
 * 返回 ESP_OK 表示成功启动
 * 注: 本函数为兼容包装 (arm + 立即 trigger); 推荐用 arm/trigger 分离调用
 *     以保证 capture 窗口与 Multi-tone 播放时段对齐 */
esp_err_t h500_audio_diag_capture_start(int16_t *buf_l, int16_t *buf_r, int samples);

/* arm: 仅准备缓冲区+目标+清零计数, 不激活采集
 * 配合 h500_audio_play_multi_tone() 内部 I2S1 起播瞬间调用 trigger,
 * 保证 capture 窗口对齐 Multi-tone 播放时段, 避免采到 pre-roll 底噪 */
esp_err_t h500_audio_diag_capture_arm(int16_t *buf_l, int16_t *buf_r, int samples);

/* trigger: 在 play_multi_tone I2S1 首次成功写入后调用,
 * 把 armed 转为 active, 让 input_task 开始填充 capture 缓冲区 */
void h500_audio_diag_capture_trigger(void);

/* 停止捕获并返回实际采集的样本数 */
int h500_audio_diag_capture_stop(void);

/* 播放 Multi-tone (1k+4k+8k 叠加, 低音量 0.3 振幅)
 * sec: 持续秒数 (1-10)
 * 播放期间 s_test_playing=true, output_task 让出 I2S1 */
void h500_audio_set_diag_volume(uint8_t pct);
esp_err_t h500_audio_play_multi_tone(uint32_t sec);

/* [SPKFB-SELFTEST-0921] 最近一次诊断双音播放期的喇叭包络峰值 (mV)。
 * -1 = 自 boot 未播放过; diag mode2 以 ≥200mV 判喇叭输出链路 OK。 */
int h500_audio_tone_spkfb_max_mv(void);

#ifdef __cplusplus
}
#endif

#endif /* H500_AUDIO_SERVICE_H */

/* Embedded bsound.ogg feedback, played only by the audio output task. */
void h500_audio_button_sound_enable(bool enabled);
void h500_audio_button_sound_level(uint8_t level);
void h500_audio_button_sound_request(void);
