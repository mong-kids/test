/**
 * @file audio_service.c
 */

#include "sdkconfig.h"
#include "audio_service.h"
#include "button_sound_pcm.h"
#ifdef CONFIG_H500_MIC_FIR_PHONE_TEST
#include "mic_test_fir.h"
#if CONFIG_H500_AUDIO_INPUT_SAMPLE_RATE != 48000 || CONFIG_H500_AUDIO_CODEC_SAMPLE_RATE != 16000
#error "MIC_FIR_PHONE_TEST requires 48000Hz input and 16000Hz codec"
#endif
#endif
#include "rs422_service.h"      /* h500_rs422_wakeup_tx_task (GRANT-MODEL-0823) */
#include "device_mgr.h"         /* [LOSS-25-0920] h500_device_event_link / end_call */
#include "h500_app.h"           /* [FDX-SNAP-0927] h500_app_dump_fdx_stats (LOSS-CLOSE 留档) */
#include "h500_log.h"
#include "h500_watchdog.h"   /* [SUPV-S1-0916] heartbeat touch */
#include "h500_error.h"
#include "h500_config.h"      /* NVS: h500_config_get/set_volume */
#include "hal/h500_i2s_hal.h"
#include "hal/h500_gpio_hal.h"
#include "hal/h500_adc_hal.h"   /* [SPKFB-SELFTEST-0921] h500_adc_spkfb_mv (双音播放期包络采样) */
#include "adpcm_codec.h"
#include "h500_volume.h"
#include "local_wav.h"
#include "h5xx_ringbuf.h"
#include "processing/esp_resample.h" /* ADF 官方 libesp_processing.a: esp_resample_* 重采样 */
#include "aec_processor.h"            /* [AGC-0823] ESP-SR WebRTC Digital AGC */
#include "preroll_ring.h"             /* [PREROLL-0911] 3s 证据环 + 会话 P 优先片泵 */
#include "ai_detector.h"              /* [WW-BRIDGE-0922] 唤醒桥喂帧 (h500_ai_feed) */
#include "sentry_mgr.h"              /* [SENTRY-0928] 音频哨兵喂帧 (h500_sentry_feed) */

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"

#include <string.h>
#include <math.h>

static TaskHandle_t g_audio_in  = NULL;
static TaskHandle_t g_audio_out = NULL;
static QueueHandle_t g_adpcm_tx_q = NULL;  /* uplink: adpcm frames → rs422 */
static QueueHandle_t g_adpcm_rx_q = NULL;  /* downlink: adpcm frames from rs422 → decode */
static h500_audio_encoded_cb_t g_enc_cb = NULL;
static void *g_enc_ud = NULL;
static volatile bool s_wav_diagnostic = false; /* Raw acoustic loopback only, reset per session. */
static volatile int32_t g_vol_target_q8 = ((int32_t)H500_DEFAULT_VOLUME) << 8;
static volatile int32_t g_vol_cur_q8    = ((int32_t)H500_DEFAULT_VOLUME) << 8;
static volatile int32_t g_vol_step_q8   = 0;
static volatile bool     g_mic_mute = false;
static volatile bool     g_spk_mute = false;
static volatile bool     g_started = false;
static volatile bool     g_loopback = false;
static uint16_t g_audio_session  = 0;   /* 0 = 无会话 */
static uint32_t g_sample_counter = 0;  /* 每次新会话重置 */
static uint8_t g_direction_mask = 0;
static volatile bool     g_draining = false;
static uint16_t          g_closed_session = 0xFFFF;
static void            *g_rs_down_h = NULL;
static unsigned char   *g_rs_down_in = NULL;
static unsigned char   *g_rs_down_out = NULL;
static resample_info_t  g_rs_down_info;   /* set_session 时填充, output_task 用 */
static volatile bool    g_rs_down_dirty = false;   /* true: 需 destroy+recreate */
static volatile bool    g_dec_sync_dirty = false;
static int16_t          g_dec_sync_prev_sample = 0;
static int16_t          g_dec_sync_step_index = 0;


#define H500_GRANT_WIRE_BUDGET_USEC   8100U   /* wire 7986µs + DE-off 87µs + margin 27µs */
static volatile bool       g_grant_valid       = false;   /* 当前是否有未消费的有效 grant (单 slot) */
static volatile uint64_t   g_grant_arrival_us  = 0;       /* grant delimiter 接收时刻 (esp_timer_get_time, µs) */
static volatile uint32_t   g_grant_start_offset_us = 0;   /* 协议 start_offset_us (典型 150µs, B2 下限) */
static volatile uint32_t   g_grant_window_us   = 0;       /* 该 grant 的有效窗口 (协议值 8300µs regular / 3000µs SYNC_ONLY) */
static volatile uint8_t    g_grant_flags       = 0;       /* b0 STATE_REQUIRED, b1 SYNC_ONLY; regular=0, recovery=0x03 */
static volatile uint16_t   g_grant_session     = 0;      /* grant 携带的 session_id */
static volatile uint32_t   g_grant_count       = 0;      /* [GRANT-RX-FIX 0912] 本会话收到 grant 数 (OPEN 时清零) */
static volatile uint32_t   g_drop_session      = 0;      /* [E1] session 不匹配丢弃计数 */
static volatile uint32_t   g_drop_too_tight    = 0;      /* [B3] 窗口太紧发不完丢弃计数 */
static volatile TickType_t g_last_grant_tick   = 0;      /* 最近一次 grant 接收 tick (grant gap 检测) */
static portMUX_TYPE        g_grant_lock        = portMUX_INITIALIZER_UNLOCKED;  /* 保护 64-bit arrival_us 原子读写 */
#define H500_GRANT_GAP_TIMEOUT_MS  500   /* IN_CALL 状态 grant gap 500ms 关闭 UL (S04 §10 状态机 watchdog; 原 §9.2 误标已订正) */


static adpcm_enc_t g_adpcm_enc_state;

static uint32_t s_expected_counter  = 0;
static uint32_t s_last_counter       = 0;
static int16_t s_prev_last_sample    = 0;
static bool    s_prev_valid          = false;
#define PLC_SYNTH_MAX_SAMPLES        640   /* 2 帧 @16k/20ms */
static uint32_t s_drop_wrong_session = 0;
static uint32_t s_drop_lost_frame    = 0;
static uint32_t s_drop_reordered     = 0;
static uint32_t s_rx_frames          = 0;   /* [ALIGN2-0920] 32bit (原 16bit 65535 饱和) */

/* [LOSS-25-0920] S04 §9 会话契约: "5연속 loss 시 session degraded event,
 * 25연속 loss(500ms) 시 session close"。连续计数单位=丢帧数(1 帧=320 样本
 * @16k/20ms)。degraded 事件载体=02/05 EVENT.LINK
 * 规格字面 payload ([LINK-ABI-0920]): ERROR_KIND=2 audio session loss +
 * common.STATE=assert (规格未定义专用子类型; v0.x 新增子类型亦须登记 CCB
 * 并同 commit 更新 golden vectors — 见 docs/02 附录 I DEV-003)。
 * [LOSS-25-BUG-0920] CLOSE 阈值 25(500ms)→75(1500ms) 缓解真 master 启动间隙;
 * [LOSS-DIREXEMPT-0920] 根治: 无 DL 方向会话豁免 (二次实证 75 帧版仍拆
 * SoundRecorder 录音会话 0x0005 — UL-only 无 DL 流是协议设计, 任何阈值必拆)。 */
#define H500_LOSS_DEGRADED_FRAMES 75   /* [DEGRD-1500-0920] 临时 1500ms: 规格字面 5 帧(100ms)会在播放收尾间隙
                                        * (末帧→master CLOSE ≈200ms 静默) 触发 EVENT.LINK_FAULT 观感报错;
                                        * 75>25(=CLOSE) ⇒ degraded 事件等效临时禁用, 待客户沟通 S04 §9
                                        * degraded 语义 (收尾/启动期豁免? 门槛值?) 后定稿 */
#define H500_LOSS_CLOSE_FRAMES    25   /* 25 帧 × 20ms = 500ms (S04 §9 字面, 保持不动)。[LOSS-回规格-0920]
                                        * 曾临时改 75(1500ms) 缓解 UL-only 误拆, 方向豁免根治后回归规格 */
static uint16_t s_loss_consec        = 0;   /* 连续丢帧计数(帧): 入序帧清零 */
static bool     s_loss_degraded_sent = false;   /* 每会话 degraded 事件只发一次 */
static bool     s_loss_close_req     = false;   /* 阈值触发, DL 任务循环尾统一执行 close */
static bool     s_loss_armed         = false;   /* [LOSS-ARMED-0920] 首帧武装: 收到首个
                                                * 有效 DL 帧后才计数 — "loss"语义=流建立
                                                * 后的中断; master OPEN→首帧的启动期 (音频
                                                * 源准备/HAL 起流, 实测 >500ms) 不是丢帧。
                                                * set_session 复位, counter 处理块末尾置位 */

/* 连续丢帧推进 + §9 两级触发 (gap 分支与 DL 静默超时共用) */
static void s_loss_consec_bump(uint16_t frames_lost)
{
    /* [LOSS-DIREXEMPT-0920] 无 DL 方向 (dir&0x01)==0 的会话 (SoundRecorder
     * 录音=纯 UL, H500Manager recordOpen pl[2]=0x02) 按定义无 DL 流, 计数
     * 只增不减 → 必然误拆。S04 §9 本意 = "有 DL 的会话丢帧"看守, 纯 UL
     * 会话无帧可丢 — 直接豁免, 不武装。 */
    if ((g_direction_mask & 0x01u) == 0) return;

    /* [LOSS-ARMED-0920] 首帧未到不计数 (启动期) — DL-only 播放会话 0x0003
     * 实测 OPEN→首帧 >500ms 被队列超时误拆; 武装后 S04 §9 500ms 字面值对流
     * 中断完全保留 */
    if (!s_loss_armed) return;

    s_loss_consec = (uint16_t)(s_loss_consec + frames_lost);
    if (s_loss_consec >= H500_LOSS_CLOSE_FRAMES) {
        s_loss_close_req = true;   /* DL 任务循环尾执行 close, 避免在解码中途拆会话 */
        return;
    }
    if (s_loss_consec >= H500_LOSS_DEGRADED_FRAMES && !s_loss_degraded_sent) {
        s_loss_degraded_sent = true;
        /* [LINK-ABI-0920] ERROR_KIND=2 audio session loss, STATE=assert */
        h500_device_event_link(2, 1 /* assert degraded */, s_drop_lost_frame);
        H500_LOGW(LOG_AUDIO, "[LOSS-DEGRADED] %d 连续丢帧 → EVENT.LINK degraded (S04 §9), "
                          "consec=%u 帧 lost_total=%lu",
                  H500_LOSS_DEGRADED_FRAMES, s_loss_consec,
                  (unsigned long)s_drop_lost_frame);
    }
}
static uint32_t s_tx_frames          = 0;   /* [ALIGN2-0920] 32bit (原 16bit 饱和) */
static uint16_t s_plc_frames         = 0;
static uint16_t s_jitter_peak_ms     = 0;
static int64_t  s_last_dl_arrival_us = 0;

/* ---- [UL-BEAT-DIAG 0912] 上行"产帧节拍"探针 ----
 * 目的: 定位 no_frame (grant 到达但 g_latest_frame 单 slot 为空) 的根因。
 * 假设: AEC chunk=256(16ms@16k) 与 UL 帧=320(20ms) 不整除 → 每 5 个 16ms
 *       编码块才产出 4 帧, 产帧时刻不均匀 (5块: 0,1,1,1,1 帧);
 *       单 slot 无缓冲 + 主机/从机晶振相位漂移 → 约 1/4 的 grant 取空
 *       (实测 no_frame/grant = 121/485 = 155/622 ≈ 24.9%, 与 1/4 理论值吻合)。
 * 判据: 产帧间隔直方图(桶宽 8ms)若呈 16ms 与 32ms 两簇(约 4:1) → 假设成立;
 *       若集中在单一 20ms 桶 → 产帧节拍正常, 需另查 no_frame 成因。 */
static volatile uint64_t s_last_enc_us    = 0;   /* 上次产帧时刻 (µs), 0=尚未产帧 */
static volatile uint32_t s_enc_dt_hist[8] = {0}; /* 间隔直方图: [0,8) [8,16) ... [56,∞) */
static volatile uint32_t s_enc_cnt        = 0;   /* 产帧总数 */
static int16_t  s_stereo_rms_l = 0;
static int16_t  s_stereo_rms_r = 0;
static bool     s_stereo_levels_valid = false;
#if defined(AUDIO_DL_DIAG)
static int                g_dl_diag_cnt = 0;   /* 下行诊断计数(限 20 帧), 仅调试开启 */
#endif
static int                s_feed_drop = 0;       /* 下行帧因队列满被丢弃计数 */
static int                s_drop_late  = 0;      /* [DL-LATE-0903] 入队超 100ms 被丢弃计数(规格 late>100ms) */
static int                s_i2s_stall_drop = 0;  /* [I2S-STALL-0927d] 播放写连续零进展超限丢块计数 */
/* Test-tone playback holds the I2S1 TX exclusively; output task yields while set */
static volatile bool     s_test_playing = false;
static volatile bool s_button_sound_enabled=false;
static volatile bool s_button_sound_pending=false;
#define H500_BUTTON_SOUND_DIVISOR 10 /* 10% of original PCM amplitude. */
static volatile uint8_t s_button_sound_level=3;
void h500_audio_button_sound_level(uint8_t level) {
    s_button_sound_level=level>5?5:level;
    if(!s_button_sound_level)s_button_sound_pending=false;
}
void h500_audio_button_sound_enable(bool enabled) {
    if(s_button_sound_enabled!=enabled)H500_LOGI(LOG_AUDIO,"BUTTON SOUND setting enabled=%u level=%u",(unsigned)enabled,(unsigned)s_button_sound_level);
    s_button_sound_enabled=enabled;
    if(!enabled)s_button_sound_pending=false;
}
void h500_audio_button_sound_request(void) {
    H500_LOGI(LOG_AUDIO,"BUTTON SOUND request enabled=%u level=%u pending=%u",(unsigned)s_button_sound_enabled,(unsigned)s_button_sound_level,(unsigned)s_button_sound_pending);
    if(s_button_sound_enabled && s_button_sound_level>0)s_button_sound_pending=true;
}

static int16_t          *s_cap_l = NULL;      /* 捕获 L 通道缓冲区 (外部传入) */
static int16_t          *s_cap_r = NULL;      /* 捕获 R 通道缓冲区 (外部传入) */
static volatile int      s_cap_target = 0;     /* 目标样本数 (每路) */
static volatile int      s_cap_count  = 0;     /* 已采集样本数 (每路) */
static volatile bool     s_cap_active = false; /* 捕获进行中 */
static volatile bool     s_cap_armed  = false; /* armed: 缓冲区已就绪, 等 trigger (play_multi_tone 起播瞬间激活) */
static volatile int      s_tone_spkfb_max = -1; /* [SPKFB-SELFTEST-0921] 诊断双音播放期喇叭包络峰值 (mV); -1=未采样 */
static bool              s_amp_on = false;       /* [AMP-DATA-0921] boot 静默, aud_out 首块数据才使能 (原 true=常开底噪) */
static uint32_t          s_ul_open_ms = 0;      /* [UL-MUTE-0926] UL 会话开启时刻(tick ms), 起始直流瞬态静音门 */
static uint32_t          s_amp_hold_until_ms = 0; /* [SDHOLD-0926] DL 会话开启后功放使能保持期: SD 释放晚于输入稳定 (TPA3116 DC-detect 要求) */
static bool              s_mute_asserted  = true; /* [MUTE-GATE-0926d] MUTE 状态影子 (true=hi-Z 静音); init 默认静音与 gpio_hal 一致 */
static uint32_t          s_mute_release_ms = 0;  /* [MUTE-GATE-0926d] 静音释放时刻(非阻塞), 0=无待释放 */
static bool              s_mute_cold_pending = false; /* [MUTE-GATE-0926h] 冷启动静音窗未满期: 禁用热释放捷径, 窗由时间戳到点解除 */
static uint32_t          s_idle_ms = 0;         /* [AMP-DATA-0921b] 最后播放/活跃时刻 (tick ms); 判定 now-s_idle_ms>=AMP_IDLE_MUTE_MS。原 +=3 计数假设循环 3ms 周期, 实际空闲轮被 20ms 队列超时拉长 ~6.7x → 300ms 实跑 ~2.4s (0921 1kHz 实测) */

#define DL_RX_QUEUE_FRAMES   8
#define DL_LATE_DROP_MS      100
#define PCM_RB_MS            120            /* 环形缓冲容量: 120ms @输出率 */
#define PCM_RB_SAMPLES       (H500_I2S_OUTPUT_RATE * PCM_RB_MS / 1000)
#define PCM_START_MS         80             /* [POP-EXP-0926] 实验后回退 0→80: 立即播有起步 underrun 风险, 且对 pop 无效 (pop=功放 EN 瞬态, 与时序无关, 见 [POPTIX-0926b]) */
#define PCM_START_SAMPLES    (H500_I2S_OUTPUT_RATE * PCM_START_MS / 1000)   /* 48000*80/1000 = 3840 */
#define PCM_PLAY_CHUNK       480
#define PCM_DRAIN_MAX_CHUNKS 2
#define AMP_IDLE_MUTE_MS     30000          /* [MUTE-GATE-0926d] 会话结束后功放保持"开+静音(MUTE hi-Z)"30s: 热会话间零使能咔哒, 空闲期底噪被 hi-Z 抑制; 30s 无活动才真关断进 ECO。回退=300 */
#define AMP_MUTE_HOLD_MS     8              /* [SPEC8MS-0927] 冷使能后 MUTE 保持窗 = v1.4.4 S06:366 启动序 "wait 8 ms" 字面值 (原 [WAKE-0926j] 取 100ms=7.7τ 掩蔽窗, 属未登记偏离, 用户拍板回规格字面)。解除检查在 output_task 播放块内 → 实际窗 ≥ max(8ms, 首帧+80ms 预填), 常规时序下与 100ms 版行为几乎一致; 若台架 pop 复现 = 回 CCB 谈 8ms→Nms 偏离 (量证探针已按用户要求移除 [SPKFCAP-RM-0927b], 届时听感描述或临时回加) */
static h5xx_ringbuf_t      g_pcm_rb;
static uint8_t            *g_pcm_rb_mem = NULL;
static bool                g_pcm_playing = false;
static int                 g_underrun_cnt = 0;  /* 缓冲抽空次数(诊断) */

#define I2S_INPUT_BLOCK_BYTES  (H500_I2S_INPUT_DMA_FRAME_NUM * 2 * 2)  /* stereo 16-bit: 2ch × 2B */
#define I2S_INPUT_BLOCK_WORDS  (I2S_INPUT_BLOCK_BYTES / 2)
#define PCM_16K_SAMPLES       H500_ADPCM_FRAME_SAMPLES
#ifdef CONFIG_H500_MIC_FIR_PHONE_TEST
#if H500_I2S_INPUT_DMA_FRAME_NUM != 960 || H500_ADPCM_FRAME_SAMPLES != 320
#error "MIC_FIR_PHONE_TEST requires 960 input pairs and a 320-sample codec frame"
#endif
#endif
#define ADPCM_BYTES           H500_ADPCM_FRAME_BYTES
#define PCM_48K_SAMPLES       (PCM_16K_SAMPLES * 3)

static int16_t h500_audio_rms_to_dbfs(int rms)
{
    if (rms <= 0) return -90;
    float dbfs = 20.0f * log10f((float)rms / 32768.0f);
    if (dbfs < -90.0f) dbfs = -90.0f;
    return (int16_t)(dbfs + 0.5f);
}

#define H500_PCM_GAIN          8
#define H500_LOOPBACK_GAIN     4
#define H500_LOOPBACK_GATE_THR 2100

/* ===== input task: MIC(48k stereo) → SILK 48k→16k (L/R) → Mono Mix → ADPCM(mono) → send ===== */
/* [AEC-DLY-0916] B2 回路延时探针 — 量化 AEC 参考领先实际声音量
 * (aec_processor 头注自认 ~100ms 嫌疑数; ERLE 修复链第一步)。
 * 机制: ref 侧(feed_dl_pcm 数字参考)与 mic 侧(input mono 帧)各自做
 * 能量上升沿检测, ref 沿时刻 → mic 沿时刻之差 = feed 点到 mic 收到
 * 同一声音的总延时 (含 ringbuf 预填+DMA+DAC+amp+声学+mic+ADC+resample)。
 * 边沿条件: 帧 RMS² > 8 帧平滑均值×64 (=8 倍幅度) 且超侧别绝对门限;
 * 配对窗 500ms (超窗=mic 沿非本 ref 配对, 弃); 2s 节流打印。
 * [AEC-DLY2-0917] mic 探针在 h500_aec_process 之前(原始 mic): 相对条件
 * (64×均值)是主判据, 绝对门限仅防数字静音伪沿。mic 侧 raw 无链路增益,
 * 门限取增益无关的保守低值 (RMS 20); ref 侧 DL 参考千倍余量, 维持
 * RMS 300≈-40.8dBFS (旧注 -30dBFS 系笔误)。 */
#define H500_AEC_DLY_FLOOR_REF  90000.0f   /* ref: post-volume 数字参考 */
#define H500_AEC_DLY_FLOOR_MIC  400.0f     /* mic: raw, 仅防数字静音伪沿 (RMS 20≈-64dBFS)。
                                           * [BUG-FLOOR-0917] 0917r 首验: 5625(=90000/16,
                                           * 锚定 4x 增益假设) 全会话零读数 — 实际链路增益
                                           * 4x(固定)/8x(MODE_3 18dB) 不定, 旧位置等效 raw
                                           * 门限 RMS 37.5~75, 5625 恰卡上界。改为增益无关
                                           * 的保守低门限: 64×相对条件才是主判据, 绝对门限
                                           * 只需排除 avg≈0 的数字静音场景。 */
static volatile int64_t s_dly_t_ref_us = 0;   /* [FIX2-0918] volatile: 跨任务 (output 写/input 读清) */
static int64_t s_dly_last_log   = 0;
static float   s_dly_ref_avg    = 0.0f;
static float   s_dly_mic_avg    = 0.0f;
/* [DLY-STAT-0918] 会话级 [AEC-DLY] 有效配对统计 — Z 取值的闭环护栏 (替代
 * "2s 节流 + 肉眼挑样本")。CLOSE 打印 n/min/avg/max, min<Z 即告警非因果风险。
 * 口径: 读数含探针整帧打点的 ~+20ms 均值偏差, 供趋势/护栏用, 非绝对 N
 * [DLY-STAT2-0918] 告警口径修正 (二轮评审 §5): min 是含噪样本的极小值,
 * 统计上随 n 向下偏, 与探针 +20ms 偏差叠加后 min<Z 行为不可预测 → 改
 * "连续 ≥3 次 < Z+25ms"(偏差补偿+连续计数); 加 16ms×32 桶直方图 */
static volatile uint32_t s_dly_cnt    = 0;
static volatile int32_t  s_dly_min_us = 0;
static volatile int32_t  s_dly_max_us = 0;
static volatile int64_t  s_dly_sum_us = 0;
static volatile uint32_t s_dly_low_run = 0;   /* 连续低于 Z+25ms 的读数串长 */
#define H500_DLY_HIST_BUCKETS 32              /* 16ms/桶, 覆盖至 512ms */
static volatile uint32_t s_dly_hist[H500_DLY_HIST_BUCKETS] = {0};

static bool aec_dly_edge(int16_t *p, int n, float *avg, float floor_sq)
{
    double sq = 0;
    for (int i = 0; i < n; i++) sq += (double)p[i] * p[i];
    float cur = (float)(sq / n);
    bool edge = (*avg > 1.0f) && (cur > *avg * 64.0f) && (cur > floor_sq);
    *avg = *avg * 0.875f + cur * 0.125f;
    return edge;
}

static void audio_input_task(void *arg)
{
    (void)arg;

    uint8_t *i2s_buf = (uint8_t *)malloc(I2S_INPUT_BLOCK_BYTES);
    int16_t *work = (int16_t *)malloc(PCM_16K_SAMPLES * sizeof(int16_t));
    uint8_t *adpcm_buf = (uint8_t *)malloc(ADPCM_BYTES);

    H500_ASSERT(i2s_buf != NULL && work != NULL && adpcm_buf != NULL);

#ifndef CONFIG_H500_MIC_FIR_PHONE_TEST
    resample_info_t rs_up_info = {
        .src_rate      = H500_I2S_INPUT_RATE,   /* 32000 */
        .src_ch        = 2,                      /* stereo */
        .dest_rate     = H500_ADPCM_SAMPLE_RATE, /* 16000 */
        .dest_bits     = 16,
        .dest_ch       = 2,                      /* stereo 保留(后续混音) */
        .src_bits      = 16,
        .mode          = RESAMPLE_DECODE_MODE,
        .max_indata_bytes = I2S_INPUT_BLOCK_BYTES,
        .out_len_bytes = 0,                      /* DECODE 模式不强制, 库内部按比率分配 */
        .type          = ESP_RESAMPLE_TYPE_DECIMATE,
        .complexity    = 5,                      /* 最高质量 FIR 抗混叠, 降低降采样噪声 */
        .down_ch_idx   = 0,
        .prefer_flag   = ESP_RSP_PREFER_TYPE_SPEED,  /* 优先速度(高 complexity 已保证质量) */
    };
    unsigned char *rs_up_in = NULL, *rs_up_out = NULL;
    void *rs_up_h = esp_resample_create(&rs_up_info, &rs_up_in, &rs_up_out);
    H500_ASSERT(rs_up_h != NULL && rs_up_in != NULL && rs_up_out != NULL);
#else
    static h500_mic_test_fir_t mic_test_state;
    static int16_t mic_test_output[PCM_16K_SAMPLES * 2];
    unsigned char *rs_up_out = (unsigned char *)mic_test_output;
    H500_LOGW(LOG_AUDIO, "[MIC-AB] B: 48k stereo -> test FIR -> 16k; normal NS/AGC/codec retained");
#endif
#ifndef CONFIG_H500_MIC_FIR_PHONE_TEST
    H500_LOGI(LOG_AUDIO, "[MIC-AB] A: %uHz stereo -> Espressif resampler -> 16k",
              (unsigned)H500_I2S_INPUT_RATE);
#endif

    adpcm_enc_init(&g_adpcm_enc_state);

    vTaskDelay(pdMS_TO_TICKS(10));

    uint32_t dma_err_cnt = 0;

    /* [UL-FPS-ON 0911c] 产帧率探针启用: 定位 no_frame=232 (UL 锁死 25fps)
     * 是产帧侧减半还是发布门控丢失 — fps=编码产帧率(含空闲), skip=各门控跳过 */
    uint32_t   fps_frames = 0, fps_skip_dir = 0, fps_skip_sess = 0, fps_skip_pump = 0;
    TickType_t fps_last   = xTaskGetTickCount();

    while (1) {
        h500_hb_touch(H500_HB_AUD_IN);     /* [SUPV-S1-0916] I2S DMA 20ms 周期 */
        {
            TickType_t now = xTaskGetTickCount();
            if (now - fps_last >= pdMS_TO_TICKS(1000)) {
                /* [UL-FPS-0915] 空闲期静默 + [QUIET-0915] 探针总开关
                 * (CONFIG_H500_LOG_PROBES, 默认关): 要常开走 menuconfig。 */
#ifdef CONFIG_H500_LOG_PROBES
                if (fps_frames > 0 ||
                    (g_audio_session != 0xFFFF && g_audio_session != 0)) {
                    H500_LOGI(LOG_AUDIO,
                              "[UL-FPS] fps=%u skip_dir=%u skip_sess=%u skip_pump=%u "
                              "sess=0x%04x dir=0x%02x",
                              (unsigned)fps_frames, (unsigned)fps_skip_dir,
                              (unsigned)fps_skip_sess, (unsigned)fps_skip_pump,
                              g_audio_session, g_direction_mask);
                }
#endif
                fps_frames = 0;
                fps_skip_dir = 0;
                fps_skip_sess = 0;
                fps_skip_pump = 0;
                fps_last = now;
            }
        }
        int n = h500_i2s_input_read(i2s_buf, I2S_INPUT_BLOCK_BYTES, 50);
        if (n <= 0) {
            dma_err_cnt++;
            if (dma_err_cnt == 50) {
                H500_LOGW(LOG_AUDIO, "[DMA-RECOVERY] 50 timeouts, restarting RX channel");
                h500_i2s_input_stop();
                vTaskDelay(pdMS_TO_TICKS(10));
                h500_i2s_input_start();
                vTaskDelay(pdMS_TO_TICKS(10));
                dma_err_cnt = 0;   /* 重启后重新计数, 若仍卡死则 50 次后再重启 */
                continue;
            }
            vTaskDelay(1);   /* 1 tick=10ms (CONFIG_FREERTOS_HZ=100, pdMS_TO_TICKS(1)=0 无效!) */
            continue;
        }

        dma_err_cnt = 0;
        if (n < I2S_INPUT_BLOCK_BYTES) {
            continue;
        }

        int total = 0;   /* 16k mono int16 数 (本帧应为 320) */
        {
            int out_len = 0;
#ifdef CONFIG_H500_MIC_FIR_PHONE_TEST
            size_t pairs = h500_mic_test_decimate(&mic_test_state,
                (const int16_t *)i2s_buf, I2S_INPUT_BLOCK_BYTES / 4, mic_test_output);
            out_len = (int)pairs * 4;
            esp_resp_err_t r = (esp_resp_err_t)I2S_INPUT_BLOCK_BYTES;
#else
            memcpy(rs_up_in, i2s_buf, I2S_INPUT_BLOCK_BYTES);
            esp_resp_err_t r = esp_resample_run(rs_up_h, &rs_up_info,
                                rs_up_in, rs_up_out, I2S_INPUT_BLOCK_BYTES, &out_len);
#endif
            if (r <= 0 || out_len <= 0) {
                static uint32_t rs_err_cnt = 0;
                if ((rs_err_cnt++ % 50) == 0) {
                    H500_LOGE(LOG_AUDIO, "[RESAMPLE-ERR] r=%d out_len=%d in_bytes=%d (cnt=%lu)",
                              (int)r, out_len, I2S_INPUT_BLOCK_BYTES, (unsigned long)rs_err_cnt);
                }
                continue;   /* 异常, 丢本帧等下次 */
            }
            int out_pairs = out_len / (int)sizeof(int16_t) / 2;  /* 16k stereo 帧数 */
            int16_t *stereo_out = (int16_t *)rs_up_out;
            for (int i = 0; i < out_pairs; i++) {
                int32_t l = (int32_t)stereo_out[i * 2];
                int32_t r = (int32_t)stereo_out[i * 2 + 1];
                if (s_cap_active && s_cap_l && s_cap_r) {
                    int idx = s_cap_count;
                    if (idx < s_cap_target) {
                        int remain = s_cap_target - idx;
                        int copy_n = (out_pairs - i < remain) ? (out_pairs - i) : remain;
                        for (int k = 0; k < copy_n; k++) {
                            s_cap_l[idx + k] = stereo_out[(i + k) * 2];
                            s_cap_r[idx + k] = stereo_out[(i + k) * 2 + 1];
                        }
                        s_cap_count = idx + copy_n;
                        i += copy_n - 1;  /* 主循环跳过已复制样本 */
                        if (s_cap_count >= s_cap_target) {
                            s_cap_active = false;  /* 目标达成, 自动停止 */
                        }
                        if (i >= out_pairs) break;
                        l = (int32_t)stereo_out[i * 2];
                        r = (int32_t)stereo_out[i * 2 + 1];
                    }
                }
                work[i] = (int16_t)((l + r) >> 1);   /* Restore normal stereo-to-mono mix. */
            }
            total = out_pairs;   /* work 现为 16k mono int16 数 */
        }

        if (g_mic_mute) { continue; }   /* [无拼接-0820] 无残留需清, 直接 continue */

        const int ST = PCM_16K_SAMPLES;         /* 一个 mono 块的 int16 数 */
        int off = 0;
        while (total - off >= ST) {
            int16_t *frame = work + off;   /* 就地放大后供 RMS/编码使用(含 L+R) */

            if (g_loopback) {
                /* [AEC-CONSERVE-0918] loopback 直写 g_pcm_rb 不喂参考 = 不守恒
                 * 的被允许例外: 台架模式且 AEC 不激活 (会话方向门控)。勿当范例。 */
                for (int i = 0; i < PCM_16K_SAMPLES; i++) {
                    frame[i] = frame[i] >> 4;   /* 1/16 = 0.0625x */
                }

                static void         *lb_rs_h    = NULL;
                static resample_info_t lb_rs_info;
                static unsigned char *lb_rs_in  = NULL;
                static unsigned char *lb_rs_out = NULL;
                static bool           lb_rs_init = false;
                static int16_t        lb_48k[PCM_48K_SAMPLES];
                int16_t             *lb_play = NULL;
                int                  lb_play_samples = 0;
                int                  lb_out     = 0;
                if (!lb_rs_init) {
                    memset(&lb_rs_info, 0, sizeof(lb_rs_info));
                    lb_rs_info.src_rate        = 16000;
                    lb_rs_info.src_ch          = 1;
                    lb_rs_info.dest_rate       = 48000;
                    lb_rs_info.dest_bits       = 16;
                    lb_rs_info.dest_ch         = 1;
                    lb_rs_info.src_bits        = 16;
                    lb_rs_info.mode            = RESAMPLE_DECODE_MODE;
                    lb_rs_info.max_indata_bytes = 1024;  /* ADF FIR 要求 ≥ 阈值, 取官方惯用 1024 */
                    lb_rs_info.type            = ESP_RESAMPLE_TYPE_INTERP; /* 整数倍升采样 */
                    lb_rs_info.complexity      = 3;   /* [L1-FIX] 与下行升采样一致, 降低镜像噪声 */
                    lb_rs_info.prefer_flag     = ESP_RSP_PREFER_TYPE_SPEED;
                    lb_rs_h = esp_resample_create(&lb_rs_info, &lb_rs_in, &lb_rs_out);
                    lb_rs_init = (lb_rs_h != NULL);
                }
                if (lb_rs_h) {
                    int in_bytes = PCM_16K_SAMPLES * sizeof(int16_t);
                    memcpy(lb_rs_in, frame, (size_t)in_bytes);
                    int lb_out_len = 0;   /* run 实际产出字节数, 独立变量 */
                    int ret = esp_resample_run(lb_rs_h, &lb_rs_info, lb_rs_in,
                                               lb_rs_out, in_bytes, &lb_out_len);
                    if (ret == in_bytes && lb_out_len > 0) {
                        memcpy(lb_48k, lb_rs_out, (size_t)lb_out_len);
                        lb_out = lb_out_len / (int)sizeof(int16_t);
                    }
                }
                if (lb_out <= 0) { off += ST; continue; }
                lb_play = lb_48k; lb_play_samples = lb_out;
                if (h5xx_ringbuf_write(&g_pcm_rb, lb_play,
                                       (size_t)lb_play_samples * sizeof(int16_t))) {

                    s_amp_on = true;
                    s_idle_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);   /* [AMP-DATA-0921b] */
                    if (!g_pcm_playing &&
                        (int)h5xx_ringbuf_count(&g_pcm_rb) >=
                            (int)(PCM_START_SAMPLES * sizeof(int16_t))) {   /* [POP-EXP-0926] int 比较: START=0 时 size_t>=0 恒真触发 -Werror */
                        g_pcm_playing = true;
                    }
                }
                off += ST;
                continue;
            }
            {
                static int32_t s_dc_est = 0;
                int32_t mean = 0;
                for (int i = 0; i < ST; i++) mean += frame[i];
                mean /= ST;
                s_dc_est += (mean - s_dc_est) / 64;
                if (s_dc_est != 0) {
                    for (int i = 0; i < ST; i++) frame[i] =
                        (int16_t)(frame[i] - (int16_t)s_dc_est);
                }
            }

            /* [AEC-DLY2-0917] mic 帧上升沿 — 与 ref 沿配对量化回路延时。
             * 探针位置必须在 h500_aec_process 之前 (原始 mic, DC 移除后):
             * 若在之后, AEC 抵消削弱沿→检测延迟增大、out_ring 引入 32ms
             * chunk 延迟、AGC 动态增益改沿形状 — 三项系统性读数偏高,
             * 均与"数字参考→实际声音"的真实回路延时无关。 */
            if (aec_dly_edge(frame, ST, &s_dly_mic_avg, H500_AEC_DLY_FLOOR_MIC)) {
                int64_t now = esp_timer_get_time();
                int64_t d   = now - s_dly_t_ref_us;
                if (s_dly_t_ref_us != 0 && d > 0 && d < 500000) {
                    /* [DLY-STAT-0918] 每对有效沿都计入统计 (与 2s 打印节流无关) */
                    s_dly_sum_us += d;
                    s_dly_cnt++;
                    if (s_dly_cnt == 1 || d < s_dly_min_us) s_dly_min_us = (int32_t)d;
                    if (s_dly_cnt == 1 || d > s_dly_max_us) s_dly_max_us = (int32_t)d;
                    {
                        uint32_t b = (uint32_t)(d / 16000);   /* 16ms 桶 */
                        if (b >= H500_DLY_HIST_BUCKETS) b = H500_DLY_HIST_BUCKETS - 1;
                        s_dly_hist[b]++;
                    }
                    /* [DLY-STAT2-0918] 连续低于 Z+25ms (探针偏差补偿) 计数 —
                     * CLOSE 时 ≥3 即告警非因果风险 */
                    if (d < (int64_t)(CONFIG_H500_AEC_REF_DELAY_MS + 25) * 1000) {
                        s_dly_low_run++;
                    } else {
                        s_dly_low_run = 0;
                    }
                    if (now - s_dly_last_log > 2000000) {
                        s_dly_last_log = now;
                        /* newlib nano 无 %lld (项目已知坑, [DL-PROBE] 前车之鉴) — 拆 32 位
                         * [DLY-DIST-0917] 节流打印: 会话内 d 值分布佐证 (全量见 CLOSE [DLY-STAT]) */
                        H500_LOGI(LOG_AUDIO,
                                  "[AEC-DLY] ref→mic = %lu.%03lu ms — AEC 参考领先实际声音量",
                                  (unsigned long)(d / 1000), (unsigned long)(d % 1000));
                    }
                }
                s_dly_t_ref_us = 0;   /* 消费, 下一沿重新配对 */
            }

            /* Restore normal AEC/NS/AGC processing and its runtime gates. */
            if(!s_wav_diagnostic)h500_aec_process(frame, ST, NULL);
            /* [UL-MUTE-0926] UL 会话起始直流瞬态静音门: FDX→record 切换后首次
             * 录音, 采集链路偏置瞬态 (+31%FS 直流阶跃 τ≈130ms) 录进文件头 =
             * 回放起步"朴次"。会话开启后 300ms 内覆盖为静音 (帧计数连续,
             * 主机零重同步; 证据环同段为静音, 边界场景可接受)。 */
            if (s_ul_open_ms != 0 &&
                (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS) - s_ul_open_ms < 300) {
                memset(frame, 0, sizeof(int16_t) * ST);
            }
            {
                int64_t fsq = 0;
                for (int i = 0; i < ST; i++) {
                    int16_t s = frame[i];
                    fsq += (int64_t)s * s;
                }
                int rmsMono = (int)sqrtf((float)fsq / (float)ST);
                int dbfs = h500_audio_rms_to_dbfs(rmsMono);
                s_stereo_rms_l = dbfs;
                s_stereo_rms_r = dbfs;
                s_stereo_levels_valid = true;
            }

            /* [PREROLL-0911] 编码常开 + 环写入 (AAI-006 §10): 空闲期也持续
             * 编码入 3s 证据环 — T0 触发冻结才有完整事发前音频可取。
             * pre_prev/pre_step = 编码该帧前 IMA 状态 (描述符独立解码起点)。
             * 线缆发送仍按 UL 方向/会话/grant 门控, 语义与常开前完全一致。 */
            int16_t pre_prev = g_adpcm_enc_state.prev_sample;
            int16_t pre_step = g_adpcm_enc_state.step_index;

            int enc = adpcm_encode(&g_adpcm_enc_state, frame, PCM_16K_SAMPLES, adpcm_buf);
            if (enc > 0) {
                h500_preroll_ring_write(adpcm_buf, enc, pre_prev, pre_step);
            }

#if defined(CONFIG_H500_ENABLE_WAKEWORD) || defined(CONFIG_H500_ENABLE_AI)
            /* [WW-BRIDGE-0922] 与证据环同源的 16k 单声道帧喂 AI 触发源 (常开,
             * 桥内环形缓冲满即丢帧计数, 不反压音频链)。
             * [DSCNN-LAND-0929] 唤醒桥与 DS-CNN 引擎共用此喂点 (Kconfig 互斥)。
             * [DSCNN-DLGATE-0929] 会话期门控喂帧: 检测职责属非活动节点 —
             * v1.5.4 HOLD-ECO-01 "every non-active Node maintains ...
             * scream detection" + 通话中受理的是其他节点事件; Active Lock
             * 下活动节点即应急通道。工程实证: DL 单播报警铃声经喇叭回采
             * sc=930 误报 (该形态 AEC 不跑 [FDX-STATS aec=0us n=0], 原始
             * 回声直喂); FDX 回声残余同类风险; UL-only 取证=AI_CAPTURE 态
             * (主机 final 判决中, 节点检测使命已完成)。 */
            {
                static bool s_ai_sess_gated = false;
                bool sess_on = !h500_ai_detection_allowed();
                if (sess_on) {
                    if (!s_ai_sess_gated) {
                        s_ai_sess_gated = true;
                        H500_LOGI(LOG_AUDIO, "[DSCNN] 音频会话中: AI 喂帧门控 "
                                  "(检测职责=非活动节点, 回声自触发防护 "
                                  "[DSCNN-DLGATE-0929])");
                    }
                } else {
                    s_ai_sess_gated = false;
                }
                if (!sess_on) h500_ai_feed(frame, PCM_16K_SAMPLES);
            }
#endif
#ifdef CONFIG_H500_AUDIO_SENTRY
            /* [SENTRY-0928] 同帧并排喂音频哨兵 (REQ-029, ECO 常开 100% 占空,
             * 纯记录不进判决链; L0 常开 ~320MAC/帧, L1 仅事件期)。 */
            h500_sentry_feed(frame, PCM_16K_SAMPLES);
#endif

            if ((g_direction_mask & 0x02) == 0) {
                fps_skip_dir++;   /* [UL-FPS] 门控跳过计数 */
                off += ST;
                continue;
            }
            if (g_audio_session == 0xFFFF || g_audio_session == 0) {
                fps_skip_sess++;   /* [UL-FPS] 门控跳过计数 */
                off += ST;
                continue;
            }
            /* [PREROLL-0911] 会话 P 优先片期间: 实时帧不上线 — 线缆帧由
             * rs422 tx_task 按 grant 从快照泵拉取 (h500_audio_preroll_fill_frame)。
             * 采集/编码/环写入继续, 会话 L 重开后 live 从当前点无缝起步。 */
            if (h500_preroll_session_active(g_audio_session)) {
                fps_skip_pump++;   /* [UL-FPS-ON 0911c] */
                off += ST;
                continue;
            }

            if (enc > 0) {
                h500_adpcm_frame_t f;
                f.bytes = 10 + (uint16_t)enc;

                /* off0-1: SESSION_ID16 LE */
                f.data[0] = (uint8_t)(g_audio_session & 0xFF);
                f.data[1] = (uint8_t)((g_audio_session >> 8) & 0xFF);

                /* off2-5: SAMPLE_COUNTER32 LE (每帧递增) */
                f.data[2] = (uint8_t)(g_sample_counter & 0xFF);
                f.data[3] = (uint8_t)((g_sample_counter >> 8) & 0xFF);
                f.data[4] = (uint8_t)((g_sample_counter >> 16) & 0xFF);
                f.data[5] = (uint8_t)((g_sample_counter >> 24) & 0xFF);

                /* off6-7: SAMPLE_COUNT16 LE */
                f.data[6] = (uint8_t)(PCM_16K_SAMPLES & 0xFF);
                f.data[7] = (uint8_t)((PCM_16K_SAMPLES >> 8) & 0xFF);

                /* off8: CODEC8 (1=IMA-ADPCM4) */
                f.data[8] = 1;

                /* off9: AUDIO_FLAGS8 (首帧 START, 后续帧 0) */
                f.data[9] = (g_sample_counter == 0) ? 0x01 : 0x00;

                /* off10+: ADPCM nibbles */
                memcpy(f.data + 10, adpcm_buf, enc);

                g_sample_counter += PCM_16K_SAMPLES;

                if (g_enc_cb) {
                    g_enc_cb(&f, g_enc_ud);
                }
                fps_frames++;   /* [UL-FPS] 产帧计数 */

                /* [UL-BEAT-DIAG 0912] 记录相邻产帧间隔直方图 */
                {
                    uint64_t now_us = (uint64_t)esp_timer_get_time();
                    if (s_last_enc_us != 0) {
                        uint64_t dt = now_us - s_last_enc_us;
                        uint32_t b  = (uint32_t)(dt / 8000ULL);   /* 桶宽 8ms */
                        if (b > 7) b = 7;
                        s_enc_dt_hist[b]++;
                    }
                    s_last_enc_us = now_us;
                    s_enc_cnt++;
                }
            }

            off += ST;
        }
    }
}

static bool feed_dl_pcm(int16_t *pcm, int samples)
{

    int32_t cur    = g_vol_cur_q8;
    int32_t target = g_vol_target_q8;
    int32_t step   = g_vol_step_q8;
    if (cur != target) {
        cur += step;
        if ((step > 0 && cur > target) || (step < 0 && cur < target)) {
            cur = target;   /* 步进过冲钳到位 */
        }
        g_vol_cur_q8 = cur;
    }
    h500_volume_apply((uint8_t)((cur + 127) >> 8), pcm, samples);

    int out_len = 0;
    esp_resp_err_t r = esp_resample_run(g_rs_down_h, &g_rs_down_info,
                        (unsigned char *)pcm, g_rs_down_out,
                        (int)samples * (int)sizeof(int16_t), &out_len);
    if (r <= 0 || out_len <= 0) return false;
    int out_samples = out_len / (int)sizeof(int16_t);

    /* [AEC-CONSERVE-0918] P0 守恒律: 每个参考样本必须对应一个真正播出的
     * 样本。原顺序 ref 先喂、播放后写 → 重采样失败/ringbuf 满两条路径
     * "参考已入账、声音从未出喇叭", 每次 +320 样本等效预填, 不可逆且静默
     * (累积钳在 CAP-1=4095=256ms 病态对齐 → AEC 结构性失效)。改为 ringbuf
     * 写成功后才打点+喂参考 = 对"确实会播出"的事后确认。位置语义不变
     * (16k/音量后); 喂入滞后 µs 级, 配对按内容序不受影响。失败路径本块
     * 不喂 → 由 [AEC-STARVE] 补零守恒。 */
    if (!h5xx_ringbuf_write(&g_pcm_rb, (int16_t *)g_rs_down_out, (size_t)out_samples * sizeof(int16_t))) {
        s_feed_drop++;   /* 缓冲满(生产>消费), 丢本块(连同其参考) */
        return true;
    }

    /* [AEC-DLY-0916] ref 数字参考上升沿 ([FIX3-0918] 随守恒搬到播出确认后) */
    if (aec_dly_edge(pcm, samples, &s_dly_ref_avg, H500_AEC_DLY_FLOOR_REF)) {
        s_dly_t_ref_us = esp_timer_get_time();
    }

    h500_aec_feed_reference(pcm, samples);

    if (!g_pcm_playing &&
        (int)h5xx_ringbuf_count(&g_pcm_rb) >=
            (int)(PCM_START_SAMPLES * sizeof(int16_t))) {   /* [POP-EXP-0926] 同上 */
        g_pcm_playing = true;
    }
    return true;
}

/* [DL-PROBE-0915] output_task 消费探针共享指针 (排查 DL-STALL, 定位后删除) */
static uint32_t *g_dl_probe_frames = NULL;
static size_t   *g_dl_probe_rb     = NULL;

/* [AMP-TAIL-0926] 功放关断同时清 I2S DMA 陈旧尾巴: DMA 循环残留 ~160ms 旧音频,
 * 下次播放使能瞬间旧尾巴先出喇叭 = 起步杂音。关功放后写 20×10ms 静音覆盖
 * 残留 (喇叭已哑, 无听感); 下次 EN 起步 = 纯零输入。音量 0% 仍 pop 的
 * 实验证明瞬态在音量级之后 (功放 EN/DMA 层), 本修清除其中的 DMA 尾巴分量。 */
static bool aud_out_amp_off_flush(void)
{
    /* [WAKE-0926j] 规格 §6.1 关断序 (v1.4.4 S06:370 "30 ms ramp to zero →
     * keep zeros 8 ms → AMP_SD_MODE=0") 节点化: 关断点音频已静默 (idle 去抖
     * 后), 等价 ramp-to-zero; 写 200ms 零帧 ≥ 规格 8ms 且为下次使能预喂
     * "≥3 zero frames"; 先 MUTE (live→hi-Z 不可闻方向) 再 SD 低。
     * 返回 false = 会话中途开场让路 (功放未关断)。 */
    h500_amp_mute_set(true);   /* [MUTE-GATE-0926d] 先静音再关断: 关断瞬态被 hi-Z 吞掉 */
    s_mute_asserted = true;
    static int16_t zbuf[PCM_PLAY_CHUNK];
    memset(zbuf, 0, sizeof(zbuf));
    for (int k = 0; k < 20; ++k) {   /* 20×10ms=200ms > DMA 残留 ~160ms */
        /* [FLUSH-YIELD-0926k] 每块让路检查: 串行 20 块阻塞 output_task
         * ~200ms, 新会话恰在 flush 中开场时 DL 帧无人消费 → qfull+late
         * +PLC 160ms 静音洞 (session 0x0042 台架实证), 且解除静音被同堵。 */
        if (g_audio_session != 0 && g_audio_session != 0xFFFF) return false;
        (void)h500_i2s_output_write(zbuf, (int)sizeof(zbuf), 20);
    }
    h500_amp_enable(false);
    g_vol_cur_q8 = g_vol_target_q8;   /* [WAKE-0926j] 复位增益爬坡态 */
    g_vol_step_q8 = 0;
    return true;
}

/* [WAKE-0926j] ECO 门控功放挂起 (audio_service.h 导出, eco_mgr 序1 专用):
 * 规格 §6.1 关断序 — 写 ~10ms 零帧 (S06:370 "keep zeros 8 ms") → MUTE →
 * SD 低, 并同步 s_amp_on 影子 (原 eco 直落 SD 不同步影子 → 唤醒后首会话
 * 误走热路径, 冷使能无静音覆盖)。20ms 超时写, 可在 eco/定时器上下文调用。 */
void h500_audio_amp_suspend(void)
{
    static int16_t zbuf[PCM_PLAY_CHUNK];
    h500_amp_mute_set(true);
    s_mute_asserted = true;
    memset(zbuf, 0, sizeof(zbuf));
    (void)h500_i2s_output_write(zbuf, (int)sizeof(zbuf), 20);
    h500_amp_enable(false);
    s_amp_on = false;
    g_vol_cur_q8 = g_vol_target_q8;
    g_vol_step_q8 = 0;
}

static void audio_output_task(void *arg)
{
    (void)arg;
    int16_t *pcm_16k = (int16_t *)malloc(PCM_16K_SAMPLES * sizeof(int16_t));
    static int16_t playbuf[PCM_PLAY_CHUNK];   /* 从 PCM ringbuf 读出喂 I2S */
    /* [PLC-T1-0903] 丢帧插值合成块 (≤2 帧, 与 pcm_16k 同域 16k mono) */
    static int16_t plc_synth_buf[PLC_SYNTH_MAX_SAMPLES];

    H500_ASSERT(pcm_16k != NULL);

    adpcm_dec_t adpcm_state;
    adpcm_dec_init(&adpcm_state);

    g_rs_down_info = (resample_info_t){
        .src_rate      = H500_ADPCM_SAMPLE_RATE,   /* 16000 */
        .src_ch        = 1,                          /* mono */
        .dest_rate     = H500_I2S_OUTPUT_RATE,       /* 48000 */
        .dest_bits     = 16,
        .dest_ch       = 1,                          /* mono */
        .src_bits      = 16,
        .mode          = RESAMPLE_DECODE_MODE,       /* 关键: 下行升采样用 DECODE(官方同款) */
        .max_indata_bytes = 1024,                    /* 容纳最大解码帧(实际 ≤ PCM_16K_SAMPLES*2=256B) */
        .type          = ESP_RESAMPLE_TYPE_INTERP,
        .complexity    = 3,
        .down_ch_idx   = 0,
        .prefer_flag   = ESP_RSP_PREFER_TYPE_MEMORY,
    };
    g_rs_down_h = esp_resample_create(&g_rs_down_info, &g_rs_down_in, &g_rs_down_out);
    H500_ASSERT(g_rs_down_h != NULL && g_rs_down_in != NULL && g_rs_down_out != NULL);

    size_t button_offset=sizeof(h500_button_pcm)/sizeof(h500_button_pcm[0]);
    uint32_t button_warm_until=0;
    while (1) {
        h500_hb_touch(H500_HB_AUD_OUT);    /* [SUPV-S1-0916] 队列读 20ms 超时, 周期醒 */
        const uint32_t now_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);   /* [AMP-DATA-0921b] 真实时钟 (空闲判定用) */
        /* [DL-PROBE-0915] output_task 消费节拍探针 (排查 DL-STALL-0915):
         * 每秒打印 解码帧数/累计迟丢/满丢/ringbuf水位/迭代最大耗时。
         * [QUIET-0915] 挂总开关 CONFIG_H500_LOG_PROBES (默认关); 关闭时
         * g_dl_probe_* 为 NULL, 各增量点判空自灭, 零开销。 */
#ifdef CONFIG_H500_LOG_PROBES
        {
            static int64_t pr_prev_iter_us = 0, pr_iter_max_us = 0, pr_sec_us = 0;
            static uint32_t pr_frames = 0;
            static uint32_t pr_late0 = 0, pr_feed0 = 0;
            static size_t   pr_rb = 0;
            int64_t now_us = esp_timer_get_time();
            if (pr_prev_iter_us && (now_us - pr_prev_iter_us) > pr_iter_max_us) {
                pr_iter_max_us = now_us - pr_prev_iter_us;
            }
            pr_prev_iter_us = now_us;
            if (pr_sec_us == 0) { pr_sec_us = now_us; pr_late0 = s_drop_late; pr_feed0 = s_feed_drop; }
            if (now_us - pr_sec_us >= 1000000) {
                /* [DL-PROBE-0915] 空闲静默; iter_max 用 32 位 ms 打印
                 * (newlib nano 不支持 %lld, 项目已知坑) */
                if (pr_frames > 0 || (s_drop_late - pr_late0) > 0 ||
                    (s_feed_drop - pr_feed0) > 0) {
                    H500_LOGI(LOG_AUDIO,
                              "[DL-PROBE] frames=%u late+%u feed_drop+%u rb=%u iter_max=%ums",
                              (unsigned)pr_frames,
                              (unsigned)(s_drop_late - pr_late0),
                              (unsigned)(s_feed_drop - pr_feed0),
                              (unsigned)(pr_rb / 2),
                              (unsigned)(pr_iter_max_us / 1000));
                }
                pr_frames = 0; pr_iter_max_us = 0;
                pr_sec_us = now_us; pr_late0 = s_drop_late; pr_feed0 = s_feed_drop;
            }
            g_dl_probe_frames = &pr_frames;
            g_dl_probe_rb = &pr_rb;
        }
#endif /* CONFIG_H500_LOG_PROBES */
        if (g_rs_down_dirty && !g_pcm_playing && g_rs_down_h) {
            esp_resample_destroy(g_rs_down_h);
            g_rs_down_h = esp_resample_create(&g_rs_down_info, &g_rs_down_in, &g_rs_down_out);
            H500_ASSERT(g_rs_down_h != NULL);
            g_rs_down_dirty = false;
            H500_LOGI(LOG_AUDIO, "[RS-RESET] resample handle recreated (FIR state cleared)");
        }
        if (g_dec_sync_dirty) {
            adpcm_state.prev_sample = g_dec_sync_prev_sample;
            adpcm_state.step_index  = g_dec_sync_step_index;
            g_dec_sync_dirty = false;
            H500_LOGI(LOG_AUDIO, "[STATE-SYNC] adpcm dec synced: prev=%d step=%d",
                      adpcm_state.prev_sample, adpcm_state.step_index);
        }

        // Local clips use this same I2S writer; no RS422 AUDIO.DATA is required.
        if(h500_local_wav_claimed()) {
            button_offset=sizeof(h500_button_pcm)/sizeof(h500_button_pcm[0]);s_button_sound_pending=false;
            if(!s_amp_on){h500_amp_mute_set(true);h500_amp_enable(true);s_amp_on=true;vTaskDelay(pdMS_TO_TICKS(AMP_MUTE_HOLD_MS));}
            h500_amp_mute_set(false);s_mute_asserted=false;s_mute_release_ms=0;s_mute_cold_pending=false;
            static int16_t local_pcm[960];
            size_t n=h500_local_wav_render(local_pcm,960,h500_audio_get_volume());
            size_t done=0;
            while(done<n*2 && h500_local_wav_claimed()) {
                int written=h500_i2s_output_write((const uint8_t*)local_pcm+done,(int)(n*2-done),100);
                if(written<=0 || (written&1)){h500_local_wav_output_error();vTaskDelay(pdMS_TO_TICKS(20));break;}
                done+=(size_t)written;
            }
            s_idle_ms=now_ms;g_pcm_playing=false;
            continue;
        }
        // Same task owns both local PCM and call I2S output: no competing writer.
        const size_t button_count=sizeof(h500_button_pcm)/sizeof(h500_button_pcm[0]);
        if(s_button_sound_pending && !s_test_playing) {
            s_button_sound_pending=false;button_offset=0;
            button_warm_until=now_ms+500;
            if(!s_amp_on) {
                h500_amp_mute_set(true);h500_amp_enable(true);s_amp_on=true;
                s_mute_asserted=true;
                button_warm_until=now_ms+500;
            }
            H500_LOGI(LOG_AUDIO,"BUTTON SOUND build=HJ-20261027-BUTTON-10PCT gain=%u%% call_level=%u node_volume=%ld",
                      (unsigned)(100/H500_BUTTON_SOUND_DIVISOR), (unsigned)s_button_sound_level,
                      (long)((g_vol_target_q8+127)>>8));
        }
        if(!s_button_sound_enabled || s_button_sound_level==0 || s_test_playing)button_offset=button_count;
        if(button_offset<button_count) {
            if((int32_t)(now_ms-button_warm_until)<0){vTaskDelay(pdMS_TO_TICKS(10));continue;}
            h500_amp_mute_set(false);s_mute_asserted=false;s_mute_release_ms=0;s_mute_cold_pending=false;
            static int16_t pcm[960];size_t count=button_count-button_offset;if(count>960)count=960;
            int volume=g_vol_target_q8;if(volume<0)volume=0;if(volume>25600)volume=25600;
            const uint8_t call_level=s_button_sound_level;
            for(size_t i=0;i<count;i++) {
                int32_t sample=(int32_t)((int64_t)h500_button_pcm[button_offset+i]*volume*call_level/76800);
                if(sample>32767)sample=32767;else if(sample<-32768)sample=-32768;
                pcm[i]=(int16_t)(sample/H500_BUTTON_SOUND_DIVISOR);
            }
            int written=h500_i2s_output_write(pcm,(int)(count*sizeof(int16_t)),100);
            if(written<=0 || (written%2)!=0) {
                button_offset=button_count;
                H500_LOGW(LOG_AUDIO,"BUTTON SOUND output failed");
            } else button_offset+=(size_t)written/2;
            s_idle_ms=now_ms;
            if(button_offset>=button_count)H500_LOGI(LOG_AUDIO,"BUTTON SOUND complete");
            continue;
        }

        if (s_test_playing) {
            g_pcm_playing = false;   /* 回放接管后重置抖动缓冲播放态 */
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }

        h500_adpcm_frame_t f;
        TickType_t rx_wait = pdMS_TO_TICKS(20);
        int recv_rc = xQueueReceive(g_adpcm_rx_q, &f, rx_wait);
        if (recv_rc != pdPASS) {
            /* [LOSS-25-0920] 20ms 无帧计 1 连续丢帧: 覆盖 DL 完全静默场景
             * (帧全停时 counter-jump 路径不会触发, 本路径保证 500ms close 可达) */
            if (g_audio_session != 0 && g_audio_session != 0xFFFF) {
                s_loss_consec_bump(1);
            }
        } else {

        if (esp_timer_get_time() - f.arrival_us > (int64_t)DL_LATE_DROP_MS * 1000) {
            s_drop_late++;
            static uint32_t late_log_cnt = 0;
            late_log_cnt++;
            if (late_log_cnt <= 3 || (late_log_cnt % 100) == 0) {
                H500_LOGW(LOG_AUDIO, "DL drop: frame age %ldus > %dms (late, cnt=%d)",
                          (long)(esp_timer_get_time() - f.arrival_us),
                          DL_LATE_DROP_MS, s_drop_late);
            }
            continue;
        }

        if (f.bytes < 10) {
            continue;
        }

        uint16_t frame_session = (uint16_t)f.data[0] | ((uint16_t)f.data[1] << 8);
        if (g_audio_session == 0xFFFF) {
            if (!(g_draining && frame_session == g_closed_session)) {
                s_drop_wrong_session++;
                continue;
            }
        } else if (g_audio_session != 0 && frame_session != g_audio_session) {
            s_drop_wrong_session++;
            continue;
        }

        uint32_t frame_counter = (uint32_t)f.data[2] |
                                 ((uint32_t)f.data[3] << 8) |
                                 ((uint32_t)f.data[4] << 16) |
                                 ((uint32_t)f.data[5] << 24);
        uint8_t codec         = f.data[8];
        uint8_t audio_flags   = f.data[9];

        uint32_t plc_synth_n = 0;   /* [PLC-T1-0903] 本轮 gap 需插值补偿的样本数 */

        if (audio_flags & 0x01) {
            adpcm_dec_init(&adpcm_state);
            s_expected_counter = frame_counter;
            s_last_counter     = frame_counter;
            s_prev_valid       = false;   /* [PLC-T1] 插值起点无效, 首帧 gap 不插值 */
            s_loss_consec        = 0;     /* [LOSS-25-0920] 新会话/重同步: 连续丢帧状态清零 */
            s_loss_degraded_sent = false;
        } else if (frame_counter > s_expected_counter) {
            uint32_t lost_samples = frame_counter - s_expected_counter;
            if (lost_samples <= PLC_SYNTH_MAX_SAMPLES) {
                plc_synth_n = lost_samples;
            }
            s_drop_lost_frame++;
            if (s_plc_frames != 0xFFFF) s_plc_frames++;
            /* [LOSS-25-0920] gap 的丢帧数折算为连续丢帧并推进 §9 两级触发 */
            s_loss_consec_bump((uint16_t)((lost_samples + PCM_16K_SAMPLES - 1)
                                          / PCM_16K_SAMPLES));
            static uint32_t plc_log_cnt = 0;
            plc_log_cnt++;
            if (plc_log_cnt <= 3 || (plc_log_cnt % 100) == 0) {
                h500_rs422_stats_t rs;
                h500_rs422_get_stats(&rs);
                h500_diag_rec_t dr = {
                    .kind = 2,
                    .seq  = frame_session,
                    .a    = lost_samples,
                    .b    = s_expected_counter,
                    .c    = frame_counter,
                    .d    = (uint32_t)s_feed_drop,
                    .e    = (uint32_t)s_drop_late,
                    .f    = s_drop_reordered,
                    .g    = rs.crc,
                    .h    = rs.short_,
                    .i    = rs.length,
                    .j    = rs.version,
                };
                h500_rs422_diag_post(&dr);
            }
        } else if (frame_counter < s_last_counter &&
                   (s_last_counter - frame_counter) < 640) {
            s_drop_reordered++;
            continue;
        } else {
            s_loss_consec = 0;   /* [LOSS-25-0920] 入序帧: 连续丢帧清零 */
        }
        s_last_counter = frame_counter;
        /* [LOSS-ARMED-0920] START/入序/gap 三分支汇合点 (reordered 已排除):
         * 处理到首个有效 DL 帧即武装丢帧看守 — 此后静默/中断才计入 §9 */
        s_loss_armed = true;

        if (codec != 1) continue;

        int nibble_bytes = f.bytes - 10;
        if (nibble_bytes <= 0) continue;

        int samples = adpcm_decode(&adpcm_state, f.data + 10, nibble_bytes,
                                    pcm_16k, PCM_16K_SAMPLES);
        if (samples <= 0) continue;
        if (g_dl_probe_frames) (*g_dl_probe_frames)++;   /* [DL-PROBE-0915] */

        s_expected_counter = frame_counter + (uint32_t)samples;

        if (plc_synth_n > 0 && s_prev_valid) {
            int32_t d = (int32_t)pcm_16k[0] - (int32_t)s_prev_last_sample;
            for (uint32_t i = 0; i < plc_synth_n; i++) {
                int32_t v = (int32_t)s_prev_last_sample
                          + d * (int32_t)(i + 1) / (int32_t)(plc_synth_n + 1);
                plc_synth_buf[i] = (int16_t)v;
            }
            uint32_t off = 0;
            while (off < plc_synth_n) {
                uint32_t chunk = plc_synth_n - off;
                if (chunk > PCM_16K_SAMPLES) chunk = PCM_16K_SAMPLES;   /* 320/块 */
                (void)feed_dl_pcm(plc_synth_buf + off, (int)chunk);
                off += chunk;
            }
        }

        (void)feed_dl_pcm(pcm_16k, samples);
        s_prev_last_sample = pcm_16k[samples - 1];
        s_prev_valid       = true;
        }   /* ===== 下行解码块结束(else) ===== */

        /* [LOSS-25-0920] S04 §9: 25 连续丢帧(500ms) → 本端 session close。
         * 镜像 AUDIO.CLOSE 收尾三步 (teardown/幂等清理/状态回 IDLE), 无 ACK
         * (规格 §9 会话表未定义节点侧 close 的线上通知; 主机经 health/CLOSE
         * 超时感知, 见 docs/07 LOSS-25-0920)。 */
        if (s_loss_close_req) {
            s_loss_close_req = false;
            uint16_t sess = g_audio_session;
            H500_LOGW(LOG_AUDIO, "[LOSS-CLOSE] %d 连续丢帧(%dms) → 本端关闭会话 "
                          "session=%04x lost_total=%lu (S04 §9)",
                      H500_LOSS_CLOSE_FRAMES, H500_LOSS_CLOSE_FRAMES * 20,
                      sess, (unsigned long)s_drop_lost_frame);
            /* [FDX-SNAP-0927] 节点自拆会话同样留档: 丢帧最严重的会话恰以本
             * 路径收场, 旧实现无 FDX-STATS 快照且计数器在下次 OPEN 被静默
             * 清零 = 证据灭失。须在 clear_session 改写 session 之前读取。 */
            h500_app_dump_fdx_stats();
            h500_audio_clear_session();
            h500_rs422_idem_flush_audio();
            h500_device_end_call();
        }

        if (g_pcm_playing && !g_spk_mute) {
            if (g_dl_probe_rb) *g_dl_probe_rb = h5xx_ringbuf_count(&g_pcm_rb);  /* [DL-PROBE-0915] */
            bool wrote_any = false;
            int drain_cnt = 0;
            while (drain_cnt < PCM_DRAIN_MAX_CHUNKS) {
                size_t cnt = h5xx_ringbuf_count(&g_pcm_rb);
                if (cnt < PCM_PLAY_CHUNK * (int)sizeof(int16_t)) {
                    if (!wrote_any) {
                        static size_t s_last_cnt = 0;
                        if (cnt == 0 && s_last_cnt != 0) {
                            g_underrun_cnt++;
                            H500_LOGW(LOG_AUDIO, "playout underrun #%d (rb empty, refill)", g_underrun_cnt);
                        }
                        s_last_cnt = cnt;
                        if (g_draining && cnt == 0 &&
                            uxQueueMessagesWaiting(g_adpcm_rx_q) == 0) {
                            H500_LOGI(LOG_AUDIO, "[DL-DRAIN] drain complete, clear state");
                            g_draining = false;
                            g_pcm_playing = false;
                            h5xx_ringbuf_reset(&g_pcm_rb);
                            g_vol_cur_q8 = g_vol_target_q8;   /* [WAKE-0926j] 复位增益爬坡态: 防零帧会话滞留 0 音量污染下会话热路径 */
                            g_vol_step_q8 = 0;
                            s_idle_ms = now_ms;   /* [AMP-DATA-0921b] 从 DMA 尾音播完点重新计时 */
                        }
                        if (!g_loopback && !s_test_playing) {
                            /* [AMP-DIAG-0921] !s_test_playing: 诊断双音(400ms)>去抖窗
                             * (300ms), 不豁免会被 aud_out 中途掐功放 — 诊断音戛然而止。 */
                            if ((now_ms - s_idle_ms) >= AMP_IDLE_MUTE_MS && s_amp_on) {
                                if (aud_out_amp_off_flush())   /* [AMP-TAIL-0926][FLUSH-YIELD-0926k] false=会话开场让路, 功放未关 */
                                    s_amp_on = false;
                            }
                        }
                    }
                    break;
                }
                const bool amp_hold = (!g_loopback) &&
                    ((uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS) < s_amp_hold_until_ms);   /* [SDHOLD-0926] 输入稳定期内暂缓 SD 释放 */
                if ((!s_amp_on || g_loopback) && !amp_hold) {
                    /* [WAKE-0926j] 兜底使能分支: 正常流冷使能已前移到
                     * AUDIO.OPEN (本分支仅 loopback / OPEN 未及使能时命中)。
                     * 静音保持 100ms 到点由下方时间戳检查解除+增益爬坡。 */
                    h500_amp_enable(true);
                    s_amp_on = true;
                    s_idle_ms = now_ms;
                    if (!g_loopback) {
                        /* [MUTE-GATE-0926d] 非阻塞静音保持 (兜底路径, 正常流
                         * 已由 AUDIO.OPEN 前置使能 [WAKE-0926j])。
                         * [SPEC8MS-0927] 保持窗改规格字面 8ms (S06:366, 原 100ms)。 */
                        s_mute_release_ms = now_ms + AMP_MUTE_HOLD_MS;
                    } else {
                        h500_amp_mute_set(false);
                        s_mute_asserted = false;
                        s_mute_release_ms = 0;
                    }
                }
                /* [MUTE-GATE-0926d] 静音保持到点 → 解除 (非阻塞) */
                if (s_mute_release_ms != 0 && now_ms >= s_mute_release_ms) {
                    h500_amp_mute_set(false);
                    s_mute_asserted = false;
                    s_mute_release_ms = 0;
                    s_mute_cold_pending = false;   /* [MUTE-GATE-0926h] 冷窗满期, 恢复热释放入口 */
                    /* [WAKE-0926j] 规格 §6.1 30ms 数字增益爬坡淡入 (20ms 帧粒度
                     * → 2 帧 ≈40ms): 残余解锁瞬态随增益淡入。爬坡态由 drain/
                     * 关断点复位 (防零帧会话把音量滞留 0)。 */
                    g_vol_cur_q8  = 0;
                    g_vol_step_q8 = g_vol_target_q8 / 2;
                    H500_LOGI(LOG_AUDIO, "[MUTE] release (cold, +%dms) + gain ramp [SPEC8MS-0927]", AMP_MUTE_HOLD_MS);
                }
                /* [MUTE-GATE-0926d] 热会话静音释放: 功放 30s 窗内保持"开+静音",
                 * 输入/输出均已稳定, 新会话直接解除静音起音 (无重新使能 = 零咔哒)。
                 * [MUTE-GATE-0926h] 冷启动禁用此捷径 — 0926d~g 首响 pop 未消的
                 * 根因: 冷使能后 ~20ms 本分支即放行, 1s 冷窗从未真正生效。 */
                if (s_mute_asserted && g_pcm_playing && !amp_hold && !s_mute_cold_pending) {
                    h500_amp_mute_set(false);
                    s_mute_asserted = false;
                    H500_LOGI(LOG_AUDIO, "[MUTE] release (warm) [MUTE-GATE-0926d]");
                }
                h5xx_ringbuf_read(&g_pcm_rb, playbuf, PCM_PLAY_CHUNK * sizeof(int16_t));
                int total = 0;
                int stall = 0;   /* [I2S-STALL-0927d] 连续零进展重试计数 */
                const int target = PCM_PLAY_CHUNK * (int)sizeof(int16_t);
                const uint8_t *pp = (const uint8_t *)playbuf;
                while (total < target) {
                    int w = h500_i2s_output_write(pp + total, target - total, 100);
                    if (w <= 0) {
                        /* [I2S-STALL-0927d] 有界重试: 旧结构在 write 持续零进展
                         * (如通道被外部停用后驱动拒写) 时原地空转, 饿死 aud_out
                         * 心跳 → 监督域只能事后复位 (0927 崩溃#2 形态)。
                         * 8 次 × (100ms 超时+2ms) ≈ 0.8s 上界 < hb 阈值 2s;
                         * 超限丢本块保任务活性, DMA ~80ms 缓冲吸收单块缺口。 */
                        if (++stall >= 8) {
                            s_i2s_stall_drop++;
                            if (s_i2s_stall_drop <= 3 || (s_i2s_stall_drop % 100) == 0) {
                                H500_LOGW(LOG_AUDIO,
                                          "[I2S-STALL] write 零进展×8 丢块 (cnt=%d) — 通道被停用?",
                                          s_i2s_stall_drop);
                            }
                            break;
                        }
                        vTaskDelay(pdMS_TO_TICKS(2));
                        continue;
                    }
                    stall = 0;
                    total += w;
                }
                s_idle_ms = now_ms;
                wrote_any = true;
                drain_cnt++;
            }
        } else {
            /* [AMP-DATA-0921] !g_pcm_playing (CLOSE/drain 后) 或 muted: 同款
             * 去抖后静默 (原为死代码——影子清 false 但 GPIO 调用被注释,
             * 功放实际常开到 ECO 门控, IDLE 底噪直通喇叭)。 */
            if (!g_loopback && !s_test_playing && s_amp_on) {
                if ((now_ms - s_idle_ms) >= AMP_IDLE_MUTE_MS) {
                    if (aud_out_amp_off_flush())   /* [AMP-TAIL-0926][FLUSH-YIELD-0926k] false=会话开场让路, 功放未关 */
                        s_amp_on = false;
                }
            }
        }
    }
}

/* ===== Public ===== */

esp_err_t h500_audio_service_init(void)
{
    esp_err_t r;

    r = h500_i2s_input_init();
    if (r != ESP_OK) {
        H500_LOGE(LOG_AUDIO, "I2S0 input init FAILED 0x%x — continue (input masked)", r);
    }

    r = h500_i2s_output_init();
    if (r != ESP_OK) {
        /* Fatal: without I2S1 TX there is no playback path at all. */
        H500_LOGE(LOG_AUDIO, "I2S1 output init FAILED 0x%x — abort", r);
        H500_ASSERT(false);
    }
    h500_mic_vcc_enable(true);
    /* [AMP-DATA-0921] 功放不再 init 常开 (boot 静默) — aud_out 首块 DL 数据
     * 才使能, 空闲 300ms 静默。原 h500_amp_enable(true) 造成 IDLE 底噪直通
     * 喇叭 ("莎莎"嫌疑) 且 spkfb 包络在 IDLE 恒有偏置。 */

    {
        int32_t boot_target = (int32_t)h500_config_get_volume() << 8;
        g_vol_target_q8 = boot_target;
        g_vol_cur_q8    = boot_target;
        g_vol_step_q8   = 0;
    }
    g_adpcm_tx_q = xQueueCreate(CONFIG_H500_AUDIO_TX_QUEUE_DEPTH, sizeof(h500_adpcm_frame_t));

    /* [PREROLL-0911] 证据环初始化 (PSRAM ~58KB; 失败→模块降级 unavailable) */
    (void)h500_preroll_ring_init();

    g_adpcm_rx_q = xQueueCreate(DL_RX_QUEUE_FRAMES, sizeof(h500_adpcm_frame_t));
    H500_ASSERT(g_adpcm_tx_q != NULL && g_adpcm_rx_q != NULL);

    g_pcm_rb_mem = (uint8_t *)malloc(PCM_RB_SAMPLES * sizeof(int16_t));
    H500_ASSERT(g_pcm_rb_mem != NULL);
    h5xx_ringbuf_init(&g_pcm_rb, g_pcm_rb_mem, PCM_RB_SAMPLES * sizeof(int16_t));
    g_pcm_playing = false;
    g_underrun_cnt = 0;
    return ESP_OK;
}

esp_err_t h500_audio_service_start(void)
{
    if (g_started) return ESP_OK;

    h500_mic_vcc_enable(true);
    /* [AMP-DATA-0921] 同 init: 功放交 aud_out 数据驱动, start 不再常开 */

    h500_i2s_input_start();
    h500_i2s_output_start();

    h500_aec_init(16000, 1, 20);

    vTaskDelay(pdMS_TO_TICKS(50));

    BaseType_t in_rc = xTaskCreatePinnedToCore(audio_input_task,  "aud_in",  CONFIG_H500_AUDIO_INPUT_STACK,
                            NULL, H500_TASK_PRIO_AUDIO_IN,  &g_audio_in,  1);
    BaseType_t out_rc = xTaskCreatePinnedToCore(audio_output_task, "aud_out", CONFIG_H500_AUDIO_OUTPUT_STACK,
                            NULL, H500_TASK_PRIO_AUDIO_OUT, &g_audio_out, 1);
    /* [DIAG] create tasks / service started 打印已关闭 */
    (void)in_rc; (void)out_rc;
    g_started = true;
    /* [VOL-RAMP-0903] 旧 g_vol 已拆为 Q8 三件套 */

    //h500_audio_enable_loopback(false);
    //h500_audio_play_test_tone(1000,1);
    /* [LOOPBACK-DISABLE 2026-08-27] 屏蔽: 全局变量默认 false, 显式复位无意义 */
   // h500_audio_enable_loopback(true);
    return ESP_OK;
}

esp_err_t h500_audio_service_stop(void)
{
    h500_aec_deinit();
    h500_i2s_input_stop();
    h500_i2s_output_stop();
    h5xx_ringbuf_reset(&g_pcm_rb);
    g_started = false;
    /* H500_LOGI(LOG_AUDIO, "service stopped"); */
    return ESP_OK;
}

void h500_audio_set_encoded_cb(h500_audio_encoded_cb_t cb, void *user)
{
    g_enc_cb = cb;
    g_enc_ud = user;
}

esp_err_t h500_audio_feed_downlink_adpcm(const uint8_t *adpcm_bytes, int len)
{

    if ((g_direction_mask & 0x01) == 0) {
        return ESP_ERR_INVALID_STATE;
    }
    h500_adpcm_frame_t f;
    int copy = (len > (int)sizeof(f.data)) ? (int)sizeof(f.data) : len;
    f.bytes = (uint16_t)copy;
    memcpy(f.data, adpcm_bytes, copy);
    int64_t now_us = esp_timer_get_time();
    f.arrival_us = now_us;
    {
        if (s_last_dl_arrival_us != 0) {
            int64_t delta_us = now_us - s_last_dl_arrival_us;
            if (delta_us > 0 && delta_us < 2000000) {
                int64_t dev_us = delta_us - 20000;   /* 标称 20ms 超帧 */
                if (dev_us < 0) dev_us = -dev_us;
                uint16_t dev_ms = (uint16_t)(dev_us / 1000);
                if (dev_ms > s_jitter_peak_ms) s_jitter_peak_ms = dev_ms;
            }
        }
        s_last_dl_arrival_us = now_us;
    }

    bool ok = (xQueueSend(g_adpcm_rx_q, &f, 0) == pdPASS);
    if (!ok) {
        s_feed_drop++;
        static uint32_t qf_log_cnt = 0;
        qf_log_cnt++;
        if (qf_log_cnt <= 3 || (qf_log_cnt % 100) == 0) {
            H500_LOGW(LOG_AUDIO, "DL drop: rx queue full (cnt=%d, depth=%d) — "
                      "output_task stalled?", s_feed_drop, DL_RX_QUEUE_FRAMES);
        }
    }
    else if (s_rx_frames != 0xFFFFFFFFu) s_rx_frames++;   /* [AUDIO-STATS] [ALIGN2-0920] 32bit */
    return ok ? ESP_OK : ESP_ERR_TIMEOUT;
}


void h500_audio_set_session(uint16_t session_id, uint8_t direction_mask)
{
    h500_local_wav_stop();
    s_wav_diagnostic=false;
    /* [PREROLL-0911] 换会话前解绑 P 泵 (P 会话自身随后由 begin 重新绑定;
     * P→L 切换时在此自然收尾)。 */
    h500_preroll_session_end();
    g_audio_session  = session_id;
    g_direction_mask = direction_mask;   /* [L1-DIRECTION] 保存方向掩码 (§6.4) */
    if (direction_mask & 0x02) {
        s_ul_open_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);   /* [UL-MUTE-0926] */
    }
    if (direction_mask & 0x01) {
        /* [SDHOLD-0926j] SDHOLD 保持窗退役 (旧 500ms 使能延迟违反 §6.3
         * Wake≤200ms 硬上限): 冷使能已前移到下方 OPEN 处, 覆盖职责移交
         * MUTE 窗 (100ms) + 30ms 增益爬坡。此变量仅余兜底使能分支引用。 */
        s_amp_hold_until_ms = 0;
        s_mute_release_ms = 0;   /* [MUTE-GATE-0926h] 清上一会话残留定时, 防保持期内被旧到点时刻提前解除 */
        if (!s_amp_on) {
            /* [WAKE-0926j] 规格 §6.1 启动序 (v1.4.4 S06:366 "queue ≥3 zero
             * frames → AMP_SD_MODE=1 → wait 8 ms → 30 ms digital gain ramp")
             * 节点两级链落地: 零数据已喂 (关断路径清 DMA) → AMP_SD=1 (本行) →
             * MUTE 保持 [SPEC8MS-0927] 8ms (规格字面值; 原 0926j 取 100ms=7.7τ
             * 掩蔽 HT517 共模 kick 属未登记偏离, 用户拍板回规格字面。解除检查
             * 在播放块内, 实际窗仍 ≥ 首帧+80ms 预填) → 30ms 数字增益爬坡淡入
             * (解除点启动)。§6.3 (v1.5.4) 硬上限 200ms: 使能@OPEN, 名义解除
             * @+8ms, 预算更宽裕。旧 SDHOLD 500ms+1s 窗超限, 退役。 */
            s_mute_cold_pending = true;
            s_mute_asserted = true;   /* [MUTE-GATE-0926h] 影子同步 */
            h500_amp_mute_set(true);   /* SD 低时置静音 = 无输出迁移 (幂等) */
            h500_amp_enable(true);   /* [WAKE-0926j] 使能前移到 OPEN (原首数据才使能): 偏置建立与 grant/首帧延迟重叠 */
            s_amp_on = true;
            s_mute_release_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS) + AMP_MUTE_HOLD_MS;
            s_amp_hold_until_ms = 0;   /* [SDHOLD-0926j] SDHOLD 退役: 覆盖职责移交 MUTE 窗+增益爬坡 */
            H500_LOGI(LOG_AUDIO, "[MUTE] cold enable @OPEN, unmute->+%dms, gain ramp [SPEC8MS-0927]", AMP_MUTE_HOLD_MS);
        } else {
            /* [MUTE-GATE-0926h] 热会话: 功放运行中 → 什么都不动, 音频直接起。
             * 滞留静音态自愈 (异常路径残留时恢复出声, 唯一迁移点)。 */
            s_mute_cold_pending = false;
            if (s_mute_asserted) {
                h500_amp_mute_set(false);
                s_mute_asserted = false;
                H500_LOGI(LOG_AUDIO, "[MUTE] release (warm self-heal) [MUTE-GATE-0926h]");
            }
        }
    }
#ifdef CONFIG_H500_ENABLE_AEC
    /* [AEC-ON-0915b] 客户要求 AEC 默认开启: 撤销 [AEC-GATE-0915] 的 cfg 门
     * (h500_ctl 无 config 命令, 运行时切换不可达), FDX 会话无条件激活。
     * ⚠ 已知问题未解: AEC 激活时 UL 跌至 37~38fps/loss~25% ([AEC-LOWCOST-0904]
     * CPU 饥饿签名), 20ms 帧预算不够——优化中 (参考对齐修复 + filter 调参),
     * 解决前 AEC 开启期间 UL 质量受损属预期。 */
    /* [AEC-CONSERVE2-0918] 强制 false→true 过渡: 本函数末尾 h5xx_ringbuf_reset
     * 会丢弃 pcm_rb 内残留音频, 而这些音频的参考可能已入 ref 环 → "幽灵参考"
     * = 净超喂 (等价 Z_eff 抬高最多 ~100ms, 新会话开局即非因果)。原实现在方向
     * 掩码不变 (0x03→0x03, 未 CLOSE 直接重开) 时被 set_active 的
     * `s_aec_active==on` 早退挡住: 既不清环也不重新预填。先置 false 强制清环,
     * 再按方向置位 ⇒ OPEN 后 ref 环恒为干净的 DLY 预填态, 与 pcm_rb 复位后的
     * "零已播出音频"严格对账。CLOSE→OPEN 序列本就经 false→true, 无额外代价。 */
    h500_audio_set_aec_enabled(false);
    h500_audio_set_aec_enabled((direction_mask & 0x03) == 0x03);
#endif
    g_sample_counter = 0;   /* 新会话重置样本计数器 */
    /* [L1-SESSION] 重置下行 counter 跟踪, 等首帧 START 同步 */
    s_expected_counter  = 0;
    s_last_counter       = 0;
    s_prev_valid         = false;   /* [PLC-T1-0903] 插值起点随会话失效 */
    /* [AUDIO-STATS] 会话级统计计数器清零 (AUDIO.OPEN 时) */
    s_rx_frames          = 0;
    s_tx_frames          = 0;
    s_plc_frames         = 0;
    s_jitter_peak_ms     = 0;
    s_last_dl_arrival_us = 0;
    /* [LOSS-ARMED-0920] 会话级丢帧看守状态复位 (OPEN 路径必经): armed 回未武装
     * 态 (新会话启动期不计), 顺带补齐 consec/degraded 原实现只在 clear_session
     * 复位的缺口 (不 CLOSE 直接重开时靠 START 分支兜底, 显式复位更稳) */
    s_loss_armed         = false;
    s_loss_consec        = 0;
    s_loss_degraded_sent = false;
    s_loss_close_req     = false;
    /* [DLY-STAT-0918] 会话级延迟统计随会话清零 */
    s_dly_cnt    = 0;
    s_dly_min_us = 0;
    s_dly_max_us = 0;
    s_dly_sum_us = 0;
    s_dly_low_run = 0;
    for (int i = 0; i < H500_DLY_HIST_BUCKETS; i++) {
        s_dly_hist[i] = 0;
    }

    h500_rs422_reset_uplink_drops();
    h500_rs422_txloop_reset();   /* [TXLOOP-STATS 0911c] */

    adpcm_enc_init(&g_adpcm_enc_state);

    h500_aec_reset();

    g_grant_valid       = false;
    g_grant_arrival_us  = 0;
    g_grant_window_us   = 0;
    g_last_grant_tick   = 0;

    /* [UL-BEAT-DIAG 0912] 产帧节拍探针随会话清零 */
    s_last_enc_us = 0;
    s_enc_cnt     = 0;
    for (int i = 0; i < (int)(sizeof(s_enc_dt_hist) / sizeof(s_enc_dt_hist[0])); i++) {
        s_enc_dt_hist[i] = 0;
    }

    /* [GRANT-RX-FIX 0912] grant 到达计数改为"会话内"值:
     * 原为跨会话累加 (第二次会话报 grant_rx=1107 = 485+622), 与 DL-RX /
     * txloop(iters) 的会话内口径不一致, FDX-STATS 无法直接对账。
     * 清零后: grant_rx ≈ DL-RX ≈ txloop iters, 差额即 grant 静默丢失数。 */
    g_grant_count = 0;
    /* 统一为会话级口径: E1(session 失配)/B3(窗口过紧) 拒绝计数也随会话清零,
     * 否则无法判断本次会话是否真的出现过这两类问题 (原为跨会话累加)。 */
    g_drop_session   = 0;
    g_drop_too_tight = 0;

    if (direction_mask & 0x01) {
        g_rs_down_dirty = true;
    }

    g_draining = false;
    g_pcm_playing = false;

    h5xx_ringbuf_reset(&g_pcm_rb);
    xQueueReset(g_adpcm_rx_q);
    /* H500_LOGI(LOG_AUDIO, "AUDIO.OPEN: session=0x%04x dir=0x%02x(%s%s), sample_counter reset, adpcm_enc reset, grant reset",
              session_id, direction_mask,
              (direction_mask & 0x01) ? "DL" : "",
              (direction_mask & 0x02) ? "+UL" : ""); */
}

void h500_audio_clear_session(void)
{
    h500_local_wav_stop();
    s_wav_diagnostic=false;
    /* [VAD-CLIP-0917] S06:141 验收数据 — 会话结束打印 */
    {
        h500_aec_stats_t st;
        h500_aec_get_stats(&st);
        H500_LOGI(LOG_AUDIO, "[VAD-CLIP] vad=%lu/%lu speech(%.1f%%) clip_total=%lu clip_session=%lu",
                  (unsigned long)st.vad_frames_speech, (unsigned long)st.vad_frames_total,
                  st.vad_frames_total ? 100.0f * st.vad_frames_speech / st.vad_frames_total : 0,
                  (unsigned long)st.clip_total, (unsigned long)st.clip_session);
        h500_aec_reset_session_stats();
    }

    /* [DLY-STAT-0918] 会话级 [AEC-DLY] 统计 + Z 因果护栏
     * [DLY-STAT2-0918] 告警改"连续 ≥3 次 < Z+25ms"; s_feed_drop 入账
     * ([AEC-CONSERVE-0918] 失效模式的唯一可见证据); 16ms 直方图
     * [ALIGN2-0920] Z 改运行时 getter */
    if (s_dly_cnt > 0) {
        char hist[256];   /* [FIX4-0918] 32 桶 × "1234," 防截断 */

        int pos = 0;
        for (int i = 0; i < H500_DLY_HIST_BUCKETS && pos < (int)sizeof(hist) - 8; i++) {
            pos += snprintf(hist + pos, sizeof(hist) - pos, "%lu,",
                            (unsigned long)s_dly_hist[i]);
        }
        H500_LOGI(LOG_AUDIO,
                  "[DLY-STAT] n=%lu min=%ldus avg=%ldus max=%ldus Z=%dms "
                  "low_run=%lu%s feed_drop=%d hist16ms=[%s]",
                  (unsigned long)s_dly_cnt, (long)s_dly_min_us,
                  (long)(s_dly_sum_us / (int64_t)s_dly_cnt), (long)s_dly_max_us,
                  h500_aec_get_ref_delay_samples() / 16,
                  (unsigned long)s_dly_low_run,
                  (s_dly_low_run >= 3) ? " [WARN] 连续低于 Z+25ms 非因果风险" : "",
                  s_feed_drop, hist);
    }

    /* [ALIGN2-0920] GCC-PHAT-lite 互相关探针统计 — N̂ = 真回声路径延迟
     * (样本级精度、连续语音可用, 补沿配对探针的盲区); 双门控后计数;
     * δ=N̂−Z 即对齐误差, 供运行时 ref_delay 调参。注意: N̂ 含物理路径全
     * 延迟, 与 [AEC-DLY] 读数差 ~20ms 属口径差非矛盾。 */
    {
        int32_t ac, amin, aavg, amax, alast;
        uint32_t ahist[16];
        h500_aec_get_align_stats(&ac, &amin, &aavg, &amax, &alast, ahist);
        if (ac > 0)
            H500_LOGI(LOG_AUDIO,
                      "[ALIGN] n=%d min=%dus avg=%dus max=%dus last=%dus Z=%dms "
                      "hist16ms=[%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u]",
                      ac, amin, aavg, amax, alast,
                      h500_aec_get_ref_delay_samples() / 16,
                      ahist[0], ahist[1], ahist[2], ahist[3],
                      ahist[4], ahist[5], ahist[6], ahist[7],
                      ahist[8], ahist[9], ahist[10], ahist[11],
                      ahist[12], ahist[13], ahist[14], ahist[15]);
    }

    h500_preroll_session_end();            /* [PREROLL-0911] CLOSE 收尾 P 泵+快照 */
    g_closed_session  = g_audio_session;   /* 保存快照, 供 drain 时帧校验 */
    g_audio_session   = 0xFFFF;            /* 立即拒绝新帧入队 */
    g_direction_mask  = 0;                 /* feed_downlink_adpcm 拒绝新帧 */
    g_draining        = true;              /* drain 模式: output_task 继续播 */
    /* 不设 g_pcm_playing=false! 让 output_task 继续从 ringbuf drain */
    /* 不清空 ringbuf! 让 DMA 内 ~80ms + ringbuf 残留自然播完 */
    /* [L1-GRANT] CLOSE 时清理 grant 状态, 防止残留 grant 触发已关闭会话的上行。 */
    g_grant_valid       = false;
    g_grant_arrival_us  = 0;
    g_grant_window_us   = 0;
    g_last_grant_tick   = 0;
#ifdef CONFIG_H500_ENABLE_AEC
    h500_audio_set_aec_enabled(false);   /* [AEC-GATE-0904] 关会话即关 AEC */
#endif
    /* [LOSS-25-0920] 会话级连续丢帧状态复位 */
    s_loss_consec        = 0;
    s_loss_degraded_sent = false;
    s_loss_close_req     = false;
}

void h500_audio_set_decoder_sync(const uint8_t *codec_state, int len)
{
    /* [CODEC-ICD-0911] 按 ICD S04:142 布局解析 10B codec_state:
     *   off0-1 SESSION_ID16, off2-5 APPLIES_SAMPLE_COUNTER32,
     *   off6-7 PREDICTOR16, off8 STEP_INDEX8(0..88), off9 DIRECTION8(0=DL)。
     * 旧实现按 off0/off2 读 predictor/step = 与 ICD 错位 (主机若按 ICD 组帧
     * 即会话号被当预测值装入)。同步校验: SESSION 与当前会话不符 → 丢弃。 */
    if (codec_state == NULL || len < 10) {
        H500_LOGW(LOG_AUDIO, "[STATE-SYNC] invalid len=%d, drop", len);
        return;
    }
    uint16_t sess = (uint16_t)(codec_state[0] | (codec_state[1] << 8));
    uint32_t counter = (uint32_t)codec_state[2] | ((uint32_t)codec_state[3] << 8) |
                       ((uint32_t)codec_state[4] << 16) |
                       ((uint32_t)codec_state[5] << 24);
    int16_t prev = (int16_t)((uint16_t)codec_state[6] | ((uint16_t)codec_state[7] << 8));
    int16_t step = (int16_t)codec_state[8];
    uint8_t dir  = codec_state[9];
    if (step < 0) step = 0;
    if (step > 88) step = 88;
    if (dir != 0u) {
        H500_LOGW(LOG_AUDIO, "[STATE-SYNC] dir=%u != DL, drop", dir);
        return;
    }
    if (sess != g_audio_session) {
        H500_LOGW(LOG_AUDIO, "[STATE-SYNC] session 0x%04x != current 0x%04x, drop",
                  sess, g_audio_session);
        return;
    }
    g_dec_sync_prev_sample = prev;
    g_dec_sync_step_index  = step;
    g_dec_sync_dirty       = true;
    H500_LOGI(LOG_AUDIO,
              "[STATE-SYNC] recv (ICD): sess=0x%04x counter=%lu prev=%d step=%d",
              sess, (unsigned long)counter, prev, step);
}

void h500_audio_on_grant_ul(uint16_t session_id, uint16_t superframe_id,
                             uint16_t start_offset_us, uint16_t window_us, uint8_t flags)
{

    uint64_t now_us = (uint64_t)esp_timer_get_time();
    portENTER_CRITICAL(&g_grant_lock);
    g_grant_session         = session_id;
    g_grant_arrival_us      = now_us;                          /* µs 精度时戳 */
    g_grant_start_offset_us = (uint32_t)start_offset_us;       /* 150 B2 下限 */
    g_grant_window_us       = (uint32_t)window_us;             /* 8300 或 3000 */
    g_grant_flags           = flags;
    g_grant_valid           = true;                             /* 覆盖旧 grant (单 slot) */
    portEXIT_CRITICAL(&g_grant_lock);
    g_last_grant_tick        = xTaskGetTickCount();
    g_grant_count++;


    /* [GRANT-JIT-FIX 0912] 两处修正:
     * 1) 改用 µs 精度: 原实现用 xTaskGetTickCount(), 分辨率 = portTICK_PERIOD_MS
     *    (默认 10ms), 比 20ms 帧周期还粗, 根本测不出 µs 级调度抖动。
     * 2) 跳过会话间隙: 基线是 static, 上一次 CLOSE → 本次 OPEN 期间本来就没有
     *    grant, 该间隔会被误报成抖动 (实测 [GRANT-JIT] dt=12230ms 即属此类)。
     * [GRANT-JIT-GRACE-0927f] 第三处修正 — 会话开局宽限: 首批 grant 恰撞
     * OPEN 重活窗口 (set_session + ECO 退出 pm 切频 ~10ms + RS-RESET 全落在
     * 头两张票之间), 分发时戳被一次性拖晚 ~5ms → 开局首条 JIT 告警为良性
     * 建立期抖动 (0927f 前台架实证: 开局 dt=25166 单发、后续零跟随、稳态
     * TX-OK 全满分)。间隙判界时装填宽限 3 张票, 宽限期内基线照常更新仅跳过
     * 判界 — 与 [LOSS-ARMED-0920] 首帧武装同模式。初始化 3 覆盖 boot 后
     * 首个会话。 */
    {
        static uint64_t s_last_arrive_us = 0;
        static uint32_t s_jit_log_cnt    = 0;
        static uint32_t s_jit_grace      = 3;

        if (s_last_arrive_us != 0) {
            int dt_us = (int)(now_us - s_last_arrive_us);
            if (dt_us > 500 * 1000) {
                /* 会话间隙: 仅重置基线 + 装填开局宽限, 不告警 */
                s_jit_grace = 3;
            } else if (s_jit_grace > 0) {
                s_jit_grace--;   /* 开局宽限: 跳过判界, 基线照常更新 */
            } else if ((dt_us < 15000 || dt_us > 25000) &&
                       (s_jit_log_cnt++ % 20 == 0)) {
                H500_LOGW(LOG_AUDIO, "[GRANT-JIT] dt=%dus (期望20000)", dt_us);
            }
        }
        s_last_arrive_us = now_us;
    }


    h500_rs422_wakeup_tx_task();
}

bool h500_audio_grant_consume(void)
{
    return h500_audio_grant_consume_ex(NULL, NULL, NULL, NULL, NULL);
}

void h500_audio_get_encoder_state(uint16_t *out_session, uint32_t *out_counter,
                                  int16_t *out_prev, int16_t *out_step)
{
    /* [PREROLL-0911] 会话 P: STATE_SYNC×2 锚点取优先片"下一待发帧"的
     * predictor/index/counter (AAI-006 T2) — 主机 UL 解码器应用后即可从
     * 片首无缝续解 (主机 [SYNC-ANCHOR-0911] 按 APPLIES_SAMPLE_COUNTER 锚定)。 */
    uint32_t pr_cnt = 0;
    int16_t  pr_prev = 0, pr_step = 0;
    if (h500_preroll_session_encoder_state(g_audio_session, &pr_cnt, &pr_prev, &pr_step)) {
        if (out_session) *out_session = g_audio_session;
        if (out_counter) *out_counter = pr_cnt;
        if (out_prev)    *out_prev    = pr_prev;
        if (out_step)    *out_step    = pr_step;
        return;
    }
    /* [CODEC-ICD-0911] 扩展为 codec_state 全四元组: 会话号 + 采样计数锚点
     * (ICD off2-5 APPLIES_SAMPLE_COUNTER 的数据源) + 编码器 predictor/step */
    if (out_session) *out_session = g_audio_session;
    if (out_counter) *out_counter = g_sample_counter;
    if (out_prev)    *out_prev    = (int16_t)g_adpcm_enc_state.prev_sample;
    if (out_step)    *out_step    = (int16_t)g_adpcm_enc_state.step_index;
}

/* ---- [PREROLL-0911] 会话 P (优先片, AAI-006 §10 T1-T4) ---- */

esp_err_t h500_audio_preroll_session_begin(uint16_t session_id)
{
    esp_err_t err = h500_preroll_session_begin(session_id);
    if (err != ESP_OK) {
        H500_LOGW(LOG_AUDIO, "[PREROLL] session P begin FAILED sess=0x%04x err=%s "
                  "(no evidence — continue as live-only)",
                  session_id, esp_err_to_name(err));
    }
    return err;
}

void h500_audio_preroll_session_end(void)
{
    h500_preroll_session_end();
}

bool h500_audio_preroll_fill_frame(h500_adpcm_frame_t *out)
{
    if (out == NULL || g_audio_session == 0 || g_audio_session == 0xFFFF) return false;
    uint32_t cnt = 0;
    const uint8_t *ad = NULL;
    int alen = 0;
    if (!h500_preroll_session_next(g_audio_session, &cnt, &ad, &alen)) return false;

    /* 线缆帧格式与 live UL 完全同构 (170B): counter 取描述符环域值
     * (时间序连续, 与 STATE_SYNC 锚点同源); flags=b2 PRE_ROLL, 无 START —
     * 解码状态由前置 STATE_SYNC×2 给出, 主机不得按 START 归零。 */
    out->bytes = (uint16_t)(10 + alen);
    out->data[0] = (uint8_t)(g_audio_session & 0xFF);
    out->data[1] = (uint8_t)((g_audio_session >> 8) & 0xFF);
    out->data[2] = (uint8_t)(cnt & 0xFF);
    out->data[3] = (uint8_t)((cnt >> 8) & 0xFF);
    out->data[4] = (uint8_t)((cnt >> 16) & 0xFF);
    out->data[5] = (uint8_t)((cnt >> 24) & 0xFF);
    out->data[6] = (uint8_t)(PCM_16K_SAMPLES & 0xFF);
    out->data[7] = (uint8_t)((PCM_16K_SAMPLES >> 8) & 0xFF);
    out->data[8] = 1;                       /* CODEC: IMA-ADPCM4 */
    out->data[9] = H500_PREROLL_FRAME_FLAG; /* b2 PRE_ROLL (AAI §6) */
    memcpy(out->data + 10, ad, (size_t)alen);
    return true;
}

/* [UL-BEAT-DIAG 0912] 只读: 最近一次产帧时刻 (µs, 0=尚未产帧)。
 * rs422 tx_task 在 no_frame 分支据此计算 "距上次产帧多久"。 */
uint64_t h500_audio_last_enc_us(void)
{
    return s_last_enc_us;
}

/* [UL-BEAT-DIAG 0912] 打印产帧间隔直方图 (桶宽 8ms)。
 * 期望形态:
 *   正常  : 集中在 [16,24) 桶 (20ms/帧)
 *   失配  : [8,16) 与 [24,32) 两簇并存, 约 4:1 → 16ms 块产出 20ms 帧 */
void h500_audio_enc_beat_dump(void)
{
    H500_LOGI(LOG_AUDIO,
              "[UL-BEAT] enc n=%lu dt8ms=[%lu,%lu,%lu,%lu,%lu,%lu,%lu,%lu]",
              (unsigned long)s_enc_cnt,
              (unsigned long)s_enc_dt_hist[0], (unsigned long)s_enc_dt_hist[1],
              (unsigned long)s_enc_dt_hist[2], (unsigned long)s_enc_dt_hist[3],
              (unsigned long)s_enc_dt_hist[4], (unsigned long)s_enc_dt_hist[5],
              (unsigned long)s_enc_dt_hist[6], (unsigned long)s_enc_dt_hist[7]);
}

bool h500_audio_grant_consume_ex(uint64_t *out_arrival_us,
                                 uint32_t *out_start_offset_us,
                                 uint32_t *out_window_us,
                                 uint16_t *out_session,
                                 uint8_t *out_flags)
{

    bool result = false;
    bool consumed = false;
    uint64_t snap_arrival = 0;
    uint32_t snap_soff    = 0;
    uint32_t snap_win     = 0;
    uint16_t snap_sess    = 0;
    uint8_t  snap_flags   = 0;
    portENTER_CRITICAL(&g_grant_lock);
    if (g_grant_valid) {
        consumed = true;
        uint64_t now     = (uint64_t)esp_timer_get_time();
        uint64_t elapsed = now - g_grant_arrival_us;
        snap_arrival     = g_grant_arrival_us;
        snap_soff        = g_grant_start_offset_us;
        snap_win         = g_grant_window_us;
        snap_sess        = g_grant_session;
        snap_flags       = g_grant_flags;
        bool e1 = (g_grant_session == g_audio_session);
        /* B1: elapsed ≤ window_us */
        bool b1 = (elapsed <= (uint64_t)g_grant_window_us);
        uint32_t wire_budget = (g_grant_flags & 0x02u)
                                   ? 1700u
                                   : (uint32_t)H500_GRANT_WIRE_BUDGET_USEC;
        bool b3 = ((elapsed + wire_budget) <= (uint64_t)g_grant_window_us);
        if (!e1) {
            g_drop_session++;
        } else if (!b3) {
            g_drop_too_tight++;
        }
        if (e1 && b1 && b3) result = true;
        g_grant_valid = false;   /* 无论有效/过期/session_mismatch, 消费即清零 */
    }
    portEXIT_CRITICAL(&g_grant_lock);

    if (consumed) {
        if (out_arrival_us)        *out_arrival_us        = snap_arrival;
        if (out_start_offset_us)   *out_start_offset_us   = snap_soff;
        if (out_window_us)         *out_window_us         = snap_win;
        if (out_session)           *out_session           = snap_sess;
        if (out_flags)             *out_flags             = snap_flags;
    }
    return result;
}

bool h500_audio_grant_peek(void)
{

    bool result = false;
    portENTER_CRITICAL(&g_grant_lock);
    if (g_grant_valid) {
        uint64_t now     = (uint64_t)esp_timer_get_time();
        uint64_t elapsed = now - g_grant_arrival_us;
        result = (elapsed <= g_grant_window_us);
    }
    portEXIT_CRITICAL(&g_grant_lock);
    return result;
}

bool h500_audio_grant_stale(void)
{

    if (g_last_grant_tick == 0) return false;
    TickType_t dt = xTaskGetTickCount() - g_last_grant_tick;
    return (dt > pdMS_TO_TICKS(H500_GRANT_GAP_TIMEOUT_MS));
}


uint64_t h500_audio_grant_last_arrival_us(void)
{
    portENTER_CRITICAL(&g_grant_lock);
    uint64_t v = g_grant_arrival_us;
    portEXIT_CRITICAL(&g_grant_lock);
    return v;
}

uint32_t h500_audio_grant_drop_session_count(void)
{
    return g_drop_session;
}

uint32_t h500_audio_grant_rx_count(void)
{
    return g_grant_count;
}

uint32_t h500_audio_grant_drop_too_tight_count(void)
{
    return g_drop_too_tight;
}

uint16_t h500_audio_get_session(void)
{
    return g_audio_session;
}

uint8_t h500_audio_get_direction(void)   /* [AMPDIR-0927e] */
{
    return (g_audio_session != 0 && g_audio_session != 0xFFFF)
               ? g_direction_mask : 0;
}

void h500_audio_get_stats(h500_audio_stats_t *out)
{
    if (out == NULL) return;
    out->session_id     = g_audio_session;
    out->rx_frames      = s_rx_frames;
    out->tx_frames      = s_tx_frames;
    out->lost_frames    = (s_drop_lost_frame > 0xFFFF) ? 0xFFFF
                                                     : (uint16_t)s_drop_lost_frame;
    out->jitter_peak_ms = s_jitter_peak_ms;
    out->plc_frames     = s_plc_frames;
}


void h500_audio_stats_note_tx(void)
{
    if (s_tx_frames != 0xFFFFFFFFu) s_tx_frames++;   /* [ALIGN2-0920] 32bit */
}

int h500_audio_get_underrun_count(void)
{
    return g_underrun_cnt;
}

void h500_audio_set_volume(uint8_t pct)
{
    if (pct > 100) pct = 100;
    h500_config_set_volume(pct);   /* 写 NVS + commit */
    int32_t target = (int32_t)pct << 8;
    g_vol_target_q8 = target;
    g_vol_cur_q8    = target;
    g_vol_step_q8   = 0;
}

void h500_audio_set_volume_ramp(uint8_t pct, uint16_t ramp_ms)
{
    if (pct > 100) pct = 100;
    h500_config_set_volume(pct);
    int32_t target = (int32_t)pct << 8;
    int32_t cur    = g_vol_cur_q8;
    g_vol_target_q8 = target;
    if (ramp_ms == 0 || target == cur) {
        g_vol_cur_q8  = target;
        g_vol_step_q8 = 0;
        return;
    }
    int32_t frames = (int32_t)ramp_ms / 20;
    if (frames < 1) frames = 1;
    int32_t step = (target - cur) / frames;
    if (step == 0) step = (target > cur) ? 1 : -1;
    g_vol_step_q8 = step;
    H500_LOGI(LOG_AUDIO, "volume ramp: %d%% → %d%% over %ums (step %d Q8/frame)",
              (unsigned)((cur + 127) >> 8), pct, ramp_ms, (int)step);
}

uint8_t h500_audio_get_volume(void)        { return (uint8_t)((g_vol_target_q8 + 127) >> 8); }
void    h500_audio_set_mic_mute(bool mute) { g_mic_mute = mute; }
void    h500_audio_set_spk_mute(bool mute)
{
    g_spk_mute = mute;
    /* H500_LOGI(LOG_AUDIO, "spk_mute set: mute=%d", g_spk_mute); */
}

void h500_audio_set_wav_diagnostic(bool enabled) {
    s_wav_diagnostic=enabled;
    #ifdef CONFIG_H500_ENABLE_AEC
    if(enabled)h500_audio_set_aec_enabled(false);
    #endif
    H500_LOGI(LOG_AUDIO,"WAV diagnostic raw mic=%d build=HJ-20261027-WAV-SELFCHECK",enabled?1:0);
}

#ifdef CONFIG_H500_ENABLE_AEC
static bool s_aec_en = false;
void h500_audio_set_aec_enabled(bool on) { s_aec_en = on; h500_aec_set_active(on); }
bool h500_audio_get_aec_enabled(void)    { return s_aec_en; }
#endif

esp_err_t h500_audio_play_test_tone(uint32_t tone_hz, uint32_t sec)
{
    if (!g_started) {
        H500_LOGE(LOG_AUDIO, "audio service not started, call h500_audio_service_start first");
        return ESP_ERR_INVALID_STATE;
    }
    if (tone_hz == 0 || sec == 0 || sec > 10) {
        return ESP_ERR_INVALID_ARG;
    }

    const uint32_t sr = H500_I2S_OUTPUT_RATE;         /* 48000 */
    const size_t   n  = sr * sec;                     /* 样本数 */
    const size_t   buf_bytes = n * 2;                 /* 16bit mono */

    int16_t *tone = heap_caps_malloc(buf_bytes, MALLOC_CAP_SPIRAM);
    if (!tone) {
        H500_LOGW(LOG_AUDIO, "PSRAM malloc fail (%u B), retry internal", (unsigned)buf_bytes);
        tone = heap_caps_malloc(buf_bytes, MALLOC_CAP_INTERNAL);
    }
    if (!tone) {
        H500_LOGE(LOG_AUDIO, "test tone malloc fail, need %u bytes", (unsigned)buf_bytes);
        return ESP_ERR_NO_MEM;
    }

    const float amp = 32767.0f * 0.7f;                /* 70% 满量程，避免削顶 */
    for (uint32_t i = 0; i < n; i++) {
        tone[i] = (int16_t)(amp * sinf(2.0f * (float)M_PI * (float)tone_hz * (float)i / (float)sr));
    }

    s_test_playing = true;                            /* keep audio_output_task off the bus */
    const int chunk = 1024;
    int total = 0;
    const uint8_t *p = (const uint8_t *)tone;
    while (total < (int)buf_bytes) {
        int len = ((int)buf_bytes - total) > chunk ? chunk : ((int)buf_bytes - total);
        int wr = h500_i2s_output_write(p + total, len, 100);
        if (wr <= 0) {
            H500_LOGW(LOG_AUDIO, "test tone write stall at %d/%u, retrying", total, (unsigned)buf_bytes);
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        total += wr;
    }
    s_test_playing = false;

    if (total != (int)buf_bytes) {
        H500_LOGW(LOG_AUDIO, "test tone i2s wrote only %d/%u bytes (underrun/timeout)",
                  total, (unsigned)buf_bytes);
    } else {
        /* H500_LOGI(LOG_AUDIO, "test tone i2s wrote %d/%u bytes OK", total, (unsigned)buf_bytes); */
    }

    free(tone);
    /* H500_LOGI(LOG_AUDIO, "==== 测试音播放结束 ===="); */
    return ESP_OK;
}

void h500_audio_get_stereo_levels(int16_t *rms_l_dbfs, int16_t *rms_r_dbfs, bool *valid)
{
    if (rms_l_dbfs) *rms_l_dbfs = s_stereo_rms_l;
    if (rms_r_dbfs) *rms_r_dbfs = s_stereo_rms_r;
    if (valid)      *valid      = s_stereo_levels_valid;
}

void h500_audio_enable_loopback(bool on)
{
    g_loopback = on;

    if (on) {
        h500_amp_mute_set(false);   /* [MUTE-GATE-0926d] 回环需出声, 解除静音 */
        h500_amp_enable(true);
        s_amp_on = true;
        s_idle_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);   /* [AMP-DATA-0921b] */
    } else {
        g_pcm_playing = false;
        h5xx_ringbuf_reset(&g_pcm_rb);
    }
}

bool h500_audio_loopback_enabled(void)
{
    return g_loopback;
}

esp_err_t h500_audio_diag_capture_arm(int16_t *buf_l, int16_t *buf_r, int samples)
{
    if (!buf_l || !buf_r || samples <= 0) return ESP_ERR_INVALID_ARG;
    s_cap_l = buf_l;
    s_cap_r = buf_r;
    s_cap_target = samples;
    s_cap_count = 0;
    s_cap_active = false;  /* 等 trigger 才激活 */
    s_cap_armed  = true;
    return ESP_OK;
}

void h500_audio_diag_capture_trigger(void)
{
    if (s_cap_armed) {
        s_cap_active = true;
    }
}

esp_err_t h500_audio_diag_capture_start(int16_t *buf_l, int16_t *buf_r, int samples)
{
    esp_err_t r = h500_audio_diag_capture_arm(buf_l, buf_r, samples);
    if (r == ESP_OK) h500_audio_diag_capture_trigger();
    return r;
}

int h500_audio_diag_capture_stop(void)
{
    s_cap_active = false;
    s_cap_armed  = false;
    int cnt = s_cap_count;
    s_cap_l = NULL;
    s_cap_r = NULL;
    s_cap_target = 0;
    s_cap_count = 0;
    return cnt;
}

static uint8_t s_diag_volume = 100;
void h500_audio_set_diag_volume(uint8_t pct) { s_diag_volume = pct > 100 ? 100 : pct; }

esp_err_t h500_audio_play_multi_tone(uint32_t ms)
{
    if (!g_started) {
        H500_LOGE(LOG_AUDIO, "audio service not started");
        return ESP_ERR_INVALID_STATE;
    }
    if (ms < 10 || ms > 10000) return ESP_ERR_INVALID_ARG;

    const uint32_t sr = H500_I2S_OUTPUT_RATE;     /* 48000 */
    const size_t   n  = (size_t)sr * ms / 1000u;  /* 样本数 */
    const size_t   buf_bytes = n * 2;              /* 16bit mono */

    int16_t *tone = heap_caps_malloc(buf_bytes, MALLOC_CAP_SPIRAM);
    if (!tone) {
        tone = heap_caps_malloc(buf_bytes, MALLOC_CAP_INTERNAL);
    }
    if (!tone) {
        H500_LOGE(LOG_AUDIO, "multi-tone malloc fail (%u B)", (unsigned)buf_bytes);
        return ESP_ERR_NO_MEM;
    }

    /* [DIAG-SPEC-0916] S06:148 电平档: 默认 -30dBFS 长音在本台架环境拾音
     * 仅 ~-47dBFS (贴底噪) 信噪不足; 采用规格备选档 "-6dBFS / 50ms" —
     * 短促高电平 (低打扰) 且拾音 SNR 充足。两音叠加峰值 2.0, /2 归一。 */
    const float amp = 32767.0f * 0.5f * ((float)s_diag_volume / 100.0f);            /* -6dBFS 峰值 */
    const float w1 = 2.0f * (float)M_PI * (float)H500_DIAG_TONE_F1 / (float)sr;
    const float w2 = 2.0f * (float)M_PI * (float)H500_DIAG_TONE_F2 / (float)sr;
    for (uint32_t i = 0; i < n; i++) {
        float t = (float)i;
        float s = sinf(w1 * t) + sinf(w2 * t);
        tone[i] = (int16_t)(amp * (s / 2.0f));
    }

    h500_amp_mute_set(false);   /* [MUTE-GATE-0926d] 诊断音需出声, 解除静音 */
    h500_amp_enable(true);
    s_amp_on = true;
    s_idle_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);   /* [AMP-DATA-0921b] */

    /* [AEC-REF-MT2-0918] 撤销 [AEC-REF-MT-0917] 的补喂 (评审定案 P1: 一次性
     * 灌入比不喂更糟): ①整段 tone 一次灌 4095 环走"保留最新"路径, 尾部样本
     * 在起播瞬间被消费 → 参考/播放错位达 tone 时长量级; ②1k+3k 双纯音激励
     * 相关矩阵条件数差, 错位强参考驱动自适应 → 发散风险且 esp-sr 无 reset
     * API, 损伤跨会话; ③本路径无 80ms ringbuf 预填, N 比 DL 路径小
     * ~80-100ms, 对 Z=96 必然非因果, 逐块同步喂也不可消。
     * 现语义 = 诊断期冻结 (评审方案 (b) 的零代码实现): 不喂参考 → ref 环
     * 耗尽 → h500_aec_process 的 [AEC-STARVE] 补零接手 → LMS 梯度 ∝ ref=0
     * 系数冻结零损伤, mic/ref 消费时钟照走。tone 回声不被抵消属预期
     * (诊断音无语音价值; DIA-03 采集取 raw stereo, 不经 AEC)。 */

    s_test_playing = true;
    s_tone_spkfb_max = -1;   /* [SPKFB-SELFTEST-0921] 起播重置 (-1=未采样) */
    const int chunk = 1024;
    int total = 0;
    bool cap_trig = false;  /* I2S1 首写成功后 trigger capture (协议 §6.5 自诊断用) */
    const uint8_t *p = (const uint8_t *)tone;
    while (total < (int)buf_bytes) {
        int len = ((int)buf_bytes - total) > chunk ? chunk : ((int)buf_bytes - total);
        int wr = h500_i2s_output_write(p + total, len, 100);
        if (wr <= 0) {
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        /* [SPKFB-SELFTEST-0921] 喇叭包络逐块采样 (~10.7ms/块) 取峰值 —
         * diag mode2 "喇叭输出有效"检查项数据源。播放停止后 D8+RC 包络
         * 快速衰减 (τ放 15ms), 必须在播放窗口内采样。 */
        {
            int spkfb_mv = h500_adc_spkfb_mv();
            if (spkfb_mv > s_tone_spkfb_max) s_tone_spkfb_max = spkfb_mv;
        }
        if (!cap_trig) {
            /* I2S1 起播瞬间激活 capture, 保证采集窗口对齐 Multi-tone 播放时段 */
            h500_audio_diag_capture_trigger();
            cap_trig = true;
        }
        total += wr;
    }
    s_test_playing = false;

    free(tone);
    return ESP_OK;
}

/* [SPKFB-SELFTEST-0921] 最近一次诊断双音播放期的喇叭包络峰值 (mV)。
 * -1 = 自 boot 未播放过; diag mode2 以 ≥200mV 判喇叭输出链路 OK
 * (1kHz 会话实测 1820mV, -6dBFS 双音直驱更高, 阈值余量 ~9x)。 */
int h500_audio_tone_spkfb_max_mv(void)
{
    return s_tone_spkfb_max;
}


