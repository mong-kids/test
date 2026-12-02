#include "aec_processor.h"
#include "h500_log.h"
#include <math.h>
#include <string.h>
#include "esp_timer.h"
#include "esp_heap_caps.h"   /* [AEC-CONFIG-0916] MALLOC_CAP_* */
#include "esp_aec.h"        /* ESP-SR AEC: aec_create/aec_process/aec_get_chunksize */
#include "freertos/FreeRTOS.h"   /* [AEC-RACE-0918] portMUX 自旋锁 (ref 环跨任务) */
#include "freertos/portmacro.h"

#ifdef CONFIG_H500_ENABLE_NS_AGC
#include "esp_ns.h"         /* [NS-AGC-0917] AFE-04/05 独立同步组件 (非 AFE 框架) */
#include "esp_agc.h"
#endif

/* [ESPSR-246-0916] esp-sr 2.4.6 的 esp32s3 头删了 AEC_SAMPLE_RATE 兼容宏
 * (其他芯片头仍在, 上游不一致) —— 本地补齐, 上游恢复后自动让位。 */
#ifndef AEC_SAMPLE_RATE
#define AEC_SAMPLE_RATE 16000
#endif

/* [AGC-BYPASS-0908/0910] 台架啸叫排查/定案:
 * - 整链旁路后底噪/啸叫消失, 但纯直通人声偏小 → 固定增益档补偿
 * - [HOWL-0910] 8x 重新起啸 → 降到 4x (−6dB 环路增益), 并改由 Kconfig
 *   H500_AGC_FIXED_GAIN 可调 (台架调参免改代码)
 * - 环路增益 = 固定增益 × AEC 残余 × 声学路径; 若仍啸应优先查主机播放
 *   音量与 AEC 参考对齐, 而不是继续压增益
 * 注意: 本宏对必须放在 CONFIG_H500_ENABLE_AEC 编译开关之外——bypass 固定
 * 增益路径在 AEC 选项关闭时也要生效 (mic 不能裸 1x 上行)。 */
#define H500_AGC_BYPASS     1
#ifdef CONFIG_H500_AGC_FIXED_GAIN
#define H500_AGC_FIXED_GAIN CONFIG_H500_AGC_FIXED_GAIN
#else
#define H500_AGC_FIXED_GAIN 4
#endif

/* [VAD-CLIP-0917] S06:141 验收线落地:
 * VAD: WebRTC 独立同步 API — 每帧(320样本@16k)判 SPEECH/SILENCE。
 * CLIP: AFE-05 削波计数 (计量半边) — AGC/固定增益输出端统计。
 *   PCM ABI: H500_AUDIO_F_CLIPPED = 1u<<3 (S06:121)。
 * [FIX5-0918] 本组状态与 aec_clip_detect 必须在 CONFIG_H500_ENABLE_AEC **之外**:
 * ① 固定增益兜底路径 ([FIX-0915] 恒编译 —— mic 不能裸 1x 上行) 要调
 *    aec_clip_detect 并累加 VAD 计数; ② h500_aec_reset / h500_aec_get_stats /
 *    h500_aec_reset_session_stats 无条件引用这四个计数器。原位置在 AEC 开关内
 *    → AEC=n 构建下全部"未声明"(本次 A/B 实验首次编 AEC=n 才暴露; 自
 *    VAD-CLIP-0917 起潜伏)。与 [FIX-0915] 对固定增益路径的处理同理。 */
static uint32_t s_clip_cnt_total   = 0;  /* 累计削波 (跨会话) */
static uint32_t s_clip_cnt_session = 0;  /* 本会话 (CLOSE 重置) */
static uint32_t s_vad_frames_total  = 0; /* VAD 总帧数 */
static uint32_t s_vad_frames_speech = 0; /* VAD SPEECH 帧数 */

static bool aec_clip_detect(int16_t *pcm, int n)
{
    bool clipped = false;
    for (int i = 0; i < n; i++) {
        if (pcm[i] >= 32760 || pcm[i] <= -32760) {
            s_clip_cnt_total++;
            s_clip_cnt_session++;
            clipped = true;
        }
    }
    return clipped;
}

#ifdef CONFIG_H500_ENABLE_AEC

/* [NS-AGC-0917] 独立 NS+AGC 同步组件 — AFE-04/05 规格条款落地。
 * 背景: AFE 框架(feed/fetch 异步双任务)与同步串行架构不兼容(7版连修教训),
 * 改用 esp-sr 独立同步阻塞 API 直接嵌入现有链路:
 *   AEC 输出 → ns_process(降噪) → esp_agc_process(增益+limiter) → IMA/UL
 * AFE-04: NS normal 档 (ns_create 10ms 帧=160样本, 20ms 帧拆两次调用)
 * AFE-05: AGC MODE_3 固定增益+limiter (set_agc_config 三参数, 见 init) */
#ifdef CONFIG_H500_ENABLE_NS_AGC
static ns_handle_t s_ns_handle = NULL;   /* AFE-04 降噪实例 */
static void       *s_agc_handle = NULL;  /* AFE-05 AGC 实例 */
static int16_t     s_ns_out[320];        /* NS 输出缓冲 (20ms=320 样本, 拆 2×160 处理) */
#endif

/* [VAD-CLIP-0917] VAD 实例 (S06:141 验收) — 仅 NS+AGC 分支使用。
 * 计数状态与 aec_clip_detect 已上移到 CONFIG_H500_ENABLE_AEC 之外 (见文件头部
 * [FIX5-0918]), 本处只保留随 NS+AGC 开关的 VAD 句柄。 */
#ifdef CONFIG_H500_ENABLE_NS_AGC
#include "esp_vad.h"
static vad_handle_t s_vad_handle = NULL;
#endif

/* [SW-AGC-v5.10] 双级 AGC + ng移到输出端+freeze l1g (修 v5.9 "突然一点没声音")
 *
 * v5.9 实机日志 (SHA=73bcb42de) 用户反馈"声音大了点了,但是会出现突然一点没声音的现象":
 *   v5.9 消了 pumping (out波动 3x→1.5x ✅), 但引入新问题: 字间停顿后下个字突然小
 *   会话1关键帧:
 *     7336ms: pre=6166 l1g=1.87 out=11391 (说话正常)
 *     8336ms: pre=97   l1g=1.52 out=147   (停顿, ng=0→l1tgt=1.5→ATTACK把l1g从1.87砸到1.52)
 *     → 下个字开口: l1g=1.52, 需RELEASE=0.30爬5~8帧才回到1.87 → 前2~3帧out偏小 = "突然没声音"
 *   根因: ng=0时 l1_target=NOISE_GATE_GAIN(1.5), ATTACK=0.50 3帧(60ms)把l1g砸到1.5
 *         下个字开口 ng=1, l1tgt恢复, 但l1g从1.5用RELEASE=0.30爬升慢 → 前2~3帧偏小
 *
 * v5.10 修复 (Step 4/5/7, 不碰参数宏):
 *   1) Step 4: l1_target = target_rms/sm (去掉ng插值, 不再 l1_target=1.5+...*ng)
 *   2) Step 5: ng<0.1时 freeze l1g (不ATTACK不RELEASE, 保持说话时的值)
 *      → 字间停顿 l1g 不被砸到1.5, 保持1.87
 *      → 下个字开口 ng=1, l1g=1.87 已就位, out立即=pre*1.87 (不偏小!)
 *   3) Step 7: total_gain = l1g * l2g * ng (ng移到输出端)
 *      → ng=0时 out=0 (静音正确, 不放大底噪)
 *      → ng=1时 out=pre*l1g*l2g (正常, l1g已是说话值)
 *      → 过渡区(350≤pre<800) ng=t², out平滑渐入
 *
 * v5.9 注释保留 (见下方历史段)
 *
 * [SW-AGC-v5.11] 噪声门最小增益 0.0→0.3 (修 v5.10 "突然没声音")
 *
 *   v5.10 实测 (主机数据.txt + 从机数据.txt 20260823分析11):
 *     loopback(原始 PCM 直播 0.5x 衰减) 声音大且流畅 → PDM/I2S/RS422 全正常
 *     但远端录音"突然变小": AGC-DIAG 会话2 关键帧 out 序列剧烈跳变
 *       42336ms in=1176 pre=9415  out=21042  (大声正常)
 *       43336ms in=73   pre=584   out=1084   (停顿, sm滞后 sm=1111>pre)
 *       46336ms in=1860 pre=14883 out=31078  (大声)
 *       47336ms in=342  pre=2739  out=27508  (L2未压 l2g=1)
 *       48336ms in=182  pre=1462  out=8978   (sm=1773>pre, l1g=6.37)
 *       49336ms in=41   pre=330   out=0      (ng=0 完全静音! ← 主因)
 *       50336ms in=98   pre=790   out=14363  (恢复)
 *     根因3层:
 *       A) 噪声门 pre<=350 → ng=0 → out=0 (最严重, 直接"没声音")
 *       B) sm SMOOTH_UP=0.10/DOWN=0.30 跟不上 in 41~1860 跳变 → l1g 反错位
 *       C) L2 HOLD=5 帧拖尾 → 大声后几帧被压
 *
 *   v5.11 最小改动 (仅改 noise_gate_factor 一行):
 *     noise_gate_factor: pre<=350 时 return 0.0f → return 0.3f
 *       → pre=330 l1g=12 l2g=1 out=330×12×0.3≈1188 (不再为0)
 *     不改 freeze 阈值(0.1): ng=0.3>=0.1 仍触发 ATTACK/RELEASE
 *       但 v5.10 已把 ng 移出 l1_target, l1_target=12000/sm 不受 ng 影响
 *       → 不会回归 v5.9 "l1g 被 ATTACK 砸到 1.5" 问题
 *     代价: idle 底噪 pre=200 会被放大到 ~1440 持续输出
 *       (loopback 同款底噪可接受, 用户已验证 loopback 流畅)
 *
 *   预期效果:
 *     - 49336ms 类帧 out 从 0 → ~1188, 不再完全静音
 *     - 43336ms 类帧 ng 从 0.27 → 0.3, out 从 1084 → ~1200 (略升)
 *     - 整体 out 波动 0~31078 → 1188~31078, "突然没声音"消除
 *     - 若底噪明显, 后续可调 ng 最小值 0.3→0.15 或加 sm 快跟踪
 *
 * v5.9 注释保留 (见下方历史段)
 *
 * 历史:
 *   v3~v5.8 (见上文)
 *   v5.8 实机日志 编译 Aug 23 17:41 (SHA=e32a3b123) 用户反馈"越改越差了 现在都波波音了":
 *     启动日志 ✅ Two-stage AGC v5.8 enabled ... sm_dn=0.70 ... fast=80frames(1600ms) noise=[350~800]
 *     会话1 (session=0x0001, reset=11506ms) 关键帧 pumping 链:
 *       12336ms pre=19942 sm=15418 l1g=1.13 out=21072  ← FAST=0.50 在1600ms窗内让sm追到pre的77%
 *       13336ms pre=9457   sm=2849   l1g=4.60 out=23279  ← SMOOTH_DOWN=0.70 在3帧(60ms)把sm从15418砸到2849
 *       14336ms pre=2802   sm=3088   l1g=3.23 out=7969   ← out从23279→7969降3x = 波波音!
 *     根因1 SMOOTH_DOWN=0.70 太快: sm 在3帧(60ms)内跟着音节谷值跳到底
 *       → l1tgt=target/sm 跟着跳4x → l1g 的 ATTACK/RELEASE 追不上 → out 忽大忽小 = pumping
 *     根因2 FAST=80帧(1600ms) 延长: FAST=0.50 在正常说话阶段(非首句)也生效
 *       → sm 追到大声帧峰值77% → 后续帧 SMOOTH_DOWN 快降 → 加剧 sm 高低位落差
 *     根因3 SMOOTH_UP_FAST=0.50 过激: 即使 FAST 窗内, sm 也不应追到 pre 的 75%+
 *   v5.9 三参数回退/调慢 (不碰架构, 纯参数):
 *     1) SMOOTH_DOWN: 0.70→0.30 (慢降3x, sm 下降 ~200ms 不跟音节谷值跳; pumping 消除)
 *        sm clamp (sm≤pre*2+500) 兜底: 防止慢降导致大声后 sm 残留过高 → "先大后小"
 *        反推 14336ms 同条件: sm 从 15418 用 0.30 降: 10帧后 sm≈2802×0.97+15418×0.03=3136 (不是 2849 的暴降)
 *          → sm 稳定在 ~3000 → l1tgt 稳定 4x → l1g 稳定 4x → out 稳定 ~8000 (不跳)
 *     2) FAST_START_FRAMES: 80→30 回退 (1600ms→600ms, 不在正常说话时追峰值)
 *     3) SMOOTH_UP_FAST: 0.50→0.30 (即使 FAST 窗生效, sm 3帧只到 pre 的 50%, 不追峰值77%)
 *     保留 v5.8 膝盖 [350,800]: pre≥800→ng=1.00 正常小声全增益 (无副作用, 不引入 pumping)
 *
 * v5.8 注释保留 (见下方历史段)
 *
 * v5 设计动机 (解决 v4 矛盾):
 *   v4 单级 AGC 同时承担"电平控制"+"防削波", 两者时间常数冲突:
 *     - 防削波需快 attack (gain 快降)
 *     - 电平控制需慢 release (gain 慢升, 防 pumping)
 *     - sm 上升立即跟 → 跟踪峰值 → 弱信号 target 被压低
 *   调高 MAX_GAIN → 弱信号变响, 但强→弱过渡时 gain 摆幅大 → overshoot 严重
 *
 * v5 双级架构 (广播级 AGC 标准做法):
 *   L1 慢电平器 (主控电平, ~200-300ms):
 *     - sm: 非对称 (上升慢 ~200ms 不跟峰值, 下降快 ~70ms 弱信号快速恢复)
 *     - gain: attack 0.15 (~100ms 降, 中快), release 0.10 (~200ms 升, 中速)
 *     - target_rms = 8000 (-9dBFS, 留 headroom, 比 v4 12000 小 → 减小摆幅)
 *     - gain 范围 [0.5, 12.0] (8x 预增益后总 4~96x)
 *     - 软拐点噪声门 [100, 500] (平方曲线, 不硬切换防 pumping)
 *
 *   L2 峰值限幅器 (仅防削波, 不参与电平):
 *     - 检测预测输出 peak * l1_gain, 超 28000 (-1dBFS) 则快降 l2_gain
 *     - attack 0.5 (~40ms 快, 防 L1 慢反应时的瞬时削波)
 *     - release 0.02 (~1s 慢, 平滑恢复)
 *     - l2_gain ∈ (0.1, 1.0], 只降不超 1.0
 *
 *   组合: total_gain = l1_gain * l2_gain
 *     - L1 提供稳定电平 (慢, 无 pumping)
 *     - L2 兜底防削波 (快, 兜底 L1 反应不及)
 *
 * 预期:
 *   - 强信号 (pre>4000): out ≈ 8000 ± 500, L2 偶尔触发
 *   - 弱信号 (pre~500): gain → 12 (cap), out ≈ 6000
 *   - 极弱 (pre<100): 噪声门衰减, out < 1000 (不放大底噪)
 *   - 强→弱过渡: sm 70ms 下降 + gain 200ms 上升, out 平滑爬升
 *   - 弱→强过渡: sm 200ms 上升 (慢), L2 快降兜底, 无削波
 */

static volatile bool s_init = false;   /* [FIX2-0918] 跨任务标志 (input_task 读 / 控制 init-deinit 写) */

#define H500_PRE_GAIN_FACTOR       8        /* 预增益 8x = 18dB [v5.4: 保持, 12x 会让 in=1265 大声 peak=46764→clip] */

/* L1: 慢电平器 */
#define H500_L1_TARGET_RMS        12000    /* 目标 RMS (-6dBFS) */
#define H500_L1_SMOOTH_UP         0.10f    /* sm 上升慢 (~1.5s, 正常阶段不跟峰值) */
#define H500_L1_SMOOTH_UP_FAST    0.30f    /* [v5.9: 0.50→0.30] 快速启动窗内 sm 上升 (~100ms, 温和追上不追峰) */
#define H500_L1_SMOOTH_DOWN       0.30f    /* [v5.9: 0.70→0.30] sm 下降慢3x (~200ms, 不跟音节谷值跳=消pumping; sm clamp 兜底防残留垫高) */
#define H500_L1_FAST_START_FRAMES 30       /* [v5.9: 80→30回退] 1600ms 窗在正常说话时 FAST=0.50 追峰值致 pumping; 回退 600ms 不碰正常说话 */
#define H500_L1_SM_CLAMP_RATIO    2.0f     /* [v5.6] sm 上限倍率: sm ≤ pre*RATIO + 500 */
#define H500_L1_SM_CLAMP_OFFSET   500      /* [v5.6] sm 上限余量 (防止极小声时 clamp 为零) */
#define H500_L1_SM_CLAMP_PULLBACK 1.5f     /* [v5.6] 超限时拉回倍率: pre*PULLBACK + 300 (留 50% headroom) */
#define H500_L1_ATTACK            0.50f    /* gain 降 (3帧到位, [v5.5: 0.20→0.50]) */
#define H500_L1_RELEASE           0.30f    /* gain 升 [v5.7: 0.20→0.30 1.5x 加速 ~130ms 到位, ng 跳变间隙不落后] */
#define H500_L1_MIN_GAIN          0.5f     /* 最小 gain */
#define H500_L1_MAX_GAIN          24.0f    /* 最大 gain (总 192x) */

/* 软拐点噪声门 */
#define H500_NOISE_FLOOR          350      /* 静音门限 [0906c 回滚 0905l 的错误重标定: 门判定量在 8x 预增益之后(底噪 pre≈320/语音 pre≈712), 原窗口 [350,800] 本就正确——0905l 改 [20,70] 使底噪也全增益 24x → -14dBFS 嘶声+回环炸裂。当时真正元凶是直流偏移, 已由 0906b DC-BLOCK 根治] */
#define H500_NOISE_KNEE_TOP       800      /* 软拐点顶端 [0906c 回滚, 同上; DC 去除后原窗口语义恢复: 底噪 ng≈0.3 衰减, 语音全增益] */
#define H500_NOISE_GATE_GAIN      1.5f     /* 静音时 gain */

/* L2: 峰值限幅器 */
#define H500_L2_THRESHOLD         32000    /* 软限幅阈值 (接近 32767 饱和) */
#define H500_L2_ATTACK            0.3f     /* 限幅器降 (~70ms) */
#define H500_L2_RELEASE           0.30f    /* 限幅器升 [v5.5: 0.15→0.30, 400ms 回 1.0, 不再拖尾] */
#define H500_L2_MIN               0.1f     /* 限幅器最小值 (防 mute) */
#define H500_L2_HOLD_FRAMES       5        /* 连续 5 帧超阈值才触发 [v5.7: 3→5 过滤 3~4 帧间歇爆破音; ≥100ms 真峰值才深压] */

/* [AGC-BYPASS-0908] 台架啸叫排查: 1=旁路 AGC 动态链(L1/L2/噪声门),
 * 0=恢复 v5.11 全链。依据: 主机音量↓啸叫减弱 / 拔节点mic停啸 / 捂mic无效
 * → 环路为 主机喇叭→节点mic链路→UL→主机喇叭, 而 AGC 链总增益上限
 * 8x(pre)×24x(L1)=192x, 安静期自动拉高增益放大拾取信号。
 * [AGC-BYPASS-0908b] 实测定案: 整链旁路后底噪/啸叫消失, 但纯直通人声偏小
 * → 加固定增益档 H500_AGC_FIXED_GAIN(仅静态增益, 无动态爬升, 环路增益
 * 恒定可预算)。0=纯直通, 8=原预增益档; 若 8x 重新起啸则降到 4x。
 * 长期方案(限制 L1_MAX_GAIN 或 VAD 门控)定案后删除本开关。
 * (宏定义已上移到文件头部 CONFIG_H500_ENABLE_AEC 之外, 见 [AGC-BYPASS-0908/0910]) */

static float s_l1_sm   = 0.0f;
static float s_l1_gain = 1.0f;
static float s_l2_gain = 1.0f;
static int   s_l2_over_cnt = 0;   /* [v5.3] pred_peak > THRESHOLD 的连续帧数 */
static int   s_fast_start_cnt = 0;  /* [v5.6] reset 后快速启动帧计数, 窗口内 sm 上升用 FAST 系数 */

/* ===== ESP-SR AEC (Acoustic Echo Cancellation) =====
 * 参考: xiaozhi-esp32 afe_audio_processor.cc (AEC_MODE_VOIP_HIGH_PERF)
 *       ESP-ADF aec_stream.c (aec_process 分离 mic/ref/out)
 * API: aec_create(16000, filter_length, 1, mode)
 *      本项目 mode=H500_AEC_MODE(VOIP_LOW_COST, [AEC-LOWCOST-0904] CPU 预算所迫)
 *      aec_process(handle, mic, ref, out) — 每帧 chunksize 样本
 *      aec_get_chunksize(handle) — AEC_FRAME_LENGTH_MS=32 → 512 样本(32ms@16kHz)
 *
 * 帧长不匹配: AEC 需 512 样本/帧, H-500 每次调用传 320 样本(20ms)
 *   → 用环形缓冲累积, 够 512 才处理, 输出也缓冲后按 320 取出
 *   参考信号(喇叭输出)由 h500_aec_feed_reference 喂入, AEC 自适应滤波器
 *   学习回音路径延迟并从 mic 中减去参考信号的回音分量 */
static aec_handle_t *s_aec = NULL;
static int  s_aec_chunksize = 0;   /* AEC 帧长 (预期 512) */
/* [AEC-GATE-0904] AEC 级激活位: 仅全双工会话(dir=0x03)置 true, 平时 false。
 * false 时 mic 直通 AGC(不加 32ms chunksize 延迟), feed_reference 早退。
 * 参考: xiaozhi-esp32 afe_audio_processor.cc EnableDeviceAec 运行时开关范式 */
static volatile bool s_aec_active = false;   /* [FIX2-0918] 跨任务标志 (input_task 读 / 控制会话门控写) */
/* [AEC-TIME-0904] aec_process 单次耗时累计(会话级): FDX-STATS 打印 avg/max。
 * 依据: HIGH_PERF 实测 UL 帧生产饥饿(no_frame=371/742)——需量化 CPU 成本。 */
static int64_t  s_aec_time_sum_us = 0;
static uint32_t s_aec_time_cnt    = 0;
static int32_t  s_aec_time_max_us = 0;

/* 环形缓冲: 累积 ref/mic 到 chunksize, 缓存 AEC 输出按 320 取出
 * [REF-DLY-0917] ref 环独立扩容 4096: 容纳参考延迟预填 (实测 ref→mic
 * = 103~155ms, 见 [AEC-DLY] 探针) + 正常 chunk 流转余量。mic/out 不需要。 */
#define AEC_RING_SIZE      2048    /* mic/out: ≥ 2×chunksize + call_size 余量 */
#define AEC_REF_RING_SIZE  4096    /* ref: + 延迟预填 768 (48ms@16k, [REF-DLY2-0918]) */
/* [REF-DLY-0917] 参考延迟对齐: 播放链 (ringbuf 预填 80ms + DMA/DAC/amp/
 * 声学/mic/resample ~20-70ms) 使参考数字点领先实际回声 [AEC-DLY] 实测
 * 103~155ms (规格 S06:141 要求 <1 帧=20ms) —— AEC "对账"错位 → 残余大
 * (啸叫/ERLE 障碍根因)。修复: 会话激活时 ref 环预填 DLY 个零样本
 * (幻影历史静音), 参考晚 DLY 到达 AEC 与实际回声对齐。
 * [REF-DLY2-0917] Z 取 N 的下界而非均值 (96 ≈ 103−余量): 恒有 Z≤N——
 * 若 Z>N, 回声源落在滤波器参考窗的"未来"侧, 非因果, 结构上不可能抵消;
 * N−Z 需 ≤ filter_length×chunksize=4×512/16k=128ms 跨度 (N=170 时余量
 * 74ms)。Kconfig 可调, 默认 96ms。 */
#define CFG_STR_(x) #x
#define CFG_STR(x) CFG_STR_(x)
#ifndef CONFIG_H500_AEC_REF_DELAY_MS
#define CONFIG_H500_AEC_REF_DELAY_MS 48   /* [REF-DLY2-0918] 与 Kconfig 默认同步: N_true≈63~68ms 的下界 */
#endif
/* [BUG-MASKWRAP-0917] 旧写法 `samples & (AEC_REF_RING_SIZE/2-1)` 把默认
 * 128ms(=2048 样本) 静默回绕成 0 —— 预填从未生效 (Z 实际=0, AEC 全程
 * 零对齐运行)。改为编译期上界守卫: 超环半长直接 #error, 杜绝静默回绕。
 * 上界=环半长: 预填 + 在途 ref 流转不得占满环 (满环 wr==rd 歧义)。 */
#define AEC_REF_DLY_MAX  ((AEC_REF_RING_SIZE / 2) - 1)
#if (CONFIG_H500_AEC_REF_DELAY_MS * (AEC_SAMPLE_RATE / 1000)) > AEC_REF_DLY_MAX
#error "H500_AEC_REF_DELAY_MS 预填样本数超出 ref 环半长 — 增大 AEC_REF_RING_SIZE 或减小延迟"
#endif
/* [ALIGN2-0920] S06:311 运行时 ref_delay (样本): 默认取 Kconfig, 运行时经
 * CONFIG key 0x0005 (VT_I32 样本, 规格 ±640..+640 — 注: 默认 768 超出键范围,
 * 属规格张力 CCB 项) 或 h500_aec_set_ref_delay_samples() 修改; 生效于下一次
 * set_active 预填 (运行中不改, 避免对账基准漂移)。 */
static int s_ref_delay_smp = CONFIG_H500_AEC_REF_DELAY_MS * (AEC_SAMPLE_RATE / 1000);
#define AEC_REF_DLY_SAMPLES  (CONFIG_H500_AEC_REF_DELAY_MS * (AEC_SAMPLE_RATE / 1000))
static int16_t s_ref_buf[AEC_REF_RING_SIZE]; /* 参考信号环形缓冲 */
static int s_ref_wr = 0, s_ref_rd = 0;
static int16_t s_mic_buf[AEC_RING_SIZE];   /* mic 信号环形缓冲 */
static int s_mic_wr = 0, s_mic_rd = 0;
static int16_t s_out_buf[AEC_RING_SIZE];   /* AEC 输出环形缓冲 */
static int s_out_wr = 0, s_out_rd = 0;
/* [AEC-RACE-0918] ref 环写侧(output_task/控制任务)与读侧(input_task)跨任务并发,
 * rd 被两侧推进 —— 所有 ref 环指针变更必须在 s_ref_lock 内 (关本核中断, µs 级) */
static portMUX_TYPE s_ref_lock = portMUX_INITIALIZER_UNLOCKED;
/* [AEC-STARVE-0918] ref 断流补零 chunk 计数 (可观测性, 节流告警用) */
static uint32_t s_ref_starve_cnt = 0;
/* [AEC-RESYNC-0918] Δ 目标内容控制器 (消费侧/input_task 专用, 状态无需锁)。
 * [FIX4-0918] 误差信号修正 (三轮评审 P0): 有效预填是"两环内容差"
 *   Z_eff = (ref_wr − mic_wr) − (ref_rd − mic_rd) = C_ref − C_mic
 * 旧式只取 (ref_wr − mic_wr): 缺掉的 (ref_rd − mic_rd) 恰是本控制器自己的
 * 动作量 → delta 对纠偏零响应 → 一旦触发永不收敛、单向跑飞 (每 100ms 丢 1
 * 样本, 3 分钟即把 Z_eff 拉低 ~112ms, 残余逼近 filter 跨度上限 → ERLE 塌陷)。
 * 超出 Z 达死区 300 样本 (18.75ms, 防误纠正常抖动) 且持续 500ms 才动作;
 * 速率按超出量比例 1..32 样本/100ms (上限 ≈2% 参考时基压缩, 无听觉痕迹)。
 * 只纠超喂方向; 欠喂方向由 [AEC-STARVE] 补零守恒 (J=G 推导已复核成立)。 */
#define H500_AEC_DELTA_DEADBAND     300   /* 死区: 超出 Z 的样本数 */
#define H500_AEC_DELTA_HOLD_FRAMES  25    /* 持续帧数 (25×20ms=500ms) */
#define H500_AEC_DELTA_RATE_MAX     32    /* 每 100ms 最多丢弃样本数 (≈2%) */
static uint32_t s_delta_over_cnt = 0;
static uint32_t s_delta_pend     = 0;
/* ---- [ALIGN2-0920] GCC-PHAT-lite 时域互相关探针 ----
 * 动机: 沿配对探针 ([AEC-DLY]) 有四缺陷: 整帧打点 +20ms 偏差 / 连续语音零样本 /
 * 伪沿消费配对 / 静音>2.9s EMA 守卫失明。改用时域互相关: 消费配对的 mic_chunk 与
 * ref 历史环 (ref_lin, 512ms) 做互相关, 峰位 = 真回声路径延迟 N̂ (样本级精度,
 * 连续语音可用, 无需突发沿)。相对配对位 (nominal=Z) 的偏移 δ=N̂−Z 即对齐误差。
 * 每 32 chunk (~1s) 粗(步4)+细(步1) 两级搜索, CPU ≈2.2ms/秒 (input_task)。
 * 报告: 会话级 min/avg/max/last, CLOSE 打 [ALIGN] 行 (getter 供 h500_app)。 */
#define AEC_ALIGN_RING_LEN  8192   /* 512ms @16k, 512 整除无跨界拆分 */
#define AEC_ALIGN_CHUNK     512
#define AEC_ALIGN_N_MIN     128    /* 8ms 搜索下限 */
#define AEC_ALIGN_N_MAX     3840   /* 240ms 搜索上限 (Z 768 + 640 余量 + 裕度) */
static int16_t  s_align_ref[AEC_ALIGN_RING_LEN];
static uint32_t s_align_wr        = 0;   /* 样本写指针 (单调) */
static uint32_t s_align_chunk_cnt = 0;
static uint16_t s_align_cnt       = 0;   /* 会话内测量次数 */
static int32_t  s_align_min_us    = 0;
static int32_t  s_align_max_us    = 0;
static int64_t  s_align_sum_us    = 0;
static int32_t  s_align_last_us   = 0;
#define AEC_ALIGN_HIST_BUCKETS 16   /* N̂ 直方图 (覆盖至 256ms, 16ms/桶) */
static uint32_t s_align_hist[AEC_ALIGN_HIST_BUCKETS] = {0};
/* [ALIGN2-判读] 门控: 近端静默 (AEC 输出 RMS 低) 且远端 ref 窗能量高才计 —
 * 双讲时纯 xcorr 被近端基音/包络假峰污染 (0920p 实测 8-238ms 乱跳) */
static int32_t  s_align_prev_out_rms = 0;   /* 上一 chunk 的 AEC 输出 RMS (近端活动代理) */

/* AEC 单帧处理缓冲 (16 字节对齐, ESP-SR API 要求) */
static int16_t s_aec_mic_chunk[512] __attribute__((aligned(16)));
static int16_t s_aec_ref_chunk[512] __attribute__((aligned(16)));
static int16_t s_aec_out_chunk[512] __attribute__((aligned(16)));

/* 环形缓冲计数 (write - read, 线性递增指针, 掩码取模) */
#define AEC_RING_MASK (AEC_RING_SIZE - 1)
#define AEC_REF_RING_MASK (AEC_REF_RING_SIZE - 1)
#define RING_CNT(wr, rd)  ((int)((unsigned)(wr) - (unsigned)(rd)) & AEC_RING_MASK)
#define REF_RING_CNT(wr, rd)  ((int)((unsigned)(wr) - (unsigned)(rd)) & AEC_REF_RING_MASK)

#endif

esp_err_t h500_aec_init(int sr, int ch, int frame_ms)
{
#ifdef CONFIG_H500_ENABLE_AEC
    if (s_init) return ESP_OK;
    (void)ch; (void)frame_ms; (void)sr;
    s_l1_sm = 0;
    s_l1_gain = 1.0f;
    s_l2_gain = 1.0f;
    s_l2_over_cnt = 0;
    s_fast_start_cnt = 0;   /* [v5.6] init 时不在快速启动窗, 等 reset 再激活 */

    /* [AEC-DIGITAL-0904] 恢复 AEC 实例, 参考信号=数字参考(DL 音量后 PCM)。
     * 决策链: ①0828 屏蔽时的两个嫌疑根因已定案与 AEC 无关("DL 杂音"=WiFi EMI
     * 打歪 UART 停止位, 0903 关 WiFi 对比定案; "UL 丢包"=tx 忙等饿死 rx+同步
     * 打印阻塞, TX-IDLE-INTR/LOG-DEFER 已修); ②客户喇叭反馈电路经原理图分析
     * 为 D8 半波整流+C51/R102 RC 包络检波器——只保留响度包络, 波形/相位信息
     * 物理丢失, 不能作 AEC 波形参考 → 模拟参考方案否决, 回归数字参考。
     * ⚠ 声学效果从未验证过(0827 集成后 0828 即屏蔽, 无全双工实测)——收敛性/
     * ERLE/双讲是首验项。已知风险: 参考喂入点在 ringbuf 预填(80ms)+DMA 之前,
     * 参考领先实际喇叭输出 ~100ms, filter_length=4 跨度 ~128ms, 余量 ~30ms。
     * [AEC-LOWCOST-0904] 模式 VOIP_HIGH_PERF → VOIP_LOW_COST: HIGH_PERF 下
     * aec_process 全速运转时 input_task(core1/prio14, 被 prio15 output_task 抢)
     * 超 20ms 帧预算 → UL 帧生产跌至 25~37.5fps(上机: 742 grant, no_frame=371,
     * DL 静音/无 AEC 时恢复 50fps)。LOW_COST 为规约本意方向, CPU 大降;
     * 消回音质量随之下降——正好与"声学未验证"一起首验。耗时打点见
     * s_aec_time_* (FDX-STATS aec=avg/max)。
     * [ESPSR-246-0916] esp-sr 2.1.5→2.4.6 (AFE-01 规格精确锁版) + 模式
     * VOIP_LOW_COST→FD_LOW_COST (AAI-D06 规格点名全双工模式, 2.1.5 无此
     * 枚举/2.4.x 新增, 正对本项目 FDX 对讲场景)。FD 模式耗时基线待实测
     * (对比锚点: VOIP_LOW_COST@aec=5.2ms/20ms 帧, 多轮 FDX 零丢帧)。 */
#define H500_AEC_MODE AEC_MODE_FD_LOW_COST
    /* [AEC-CONFIG-0916] 改用 2.4.6 aec_create_from_config (旧 4 参签名
     * 仍被保留但 config 版拿到全字段控制权):
     * - nlp_level=AGGR 为库默认档 (esp_aec_nlp.h 注释明示)——ERLE 验收
     *   (C1 用例, ≥20dB) 时 NORMAL/VERYAGGR 逐档调优的旋钮就在这;
     * - caps=SPIRAM|8BIT: AEC 缓冲进 PSRAM——与 2.4.6 默认布局实测一致
     *   (0916g: internal free 112K→132K, aec 7.6ms/32ms=23.7% 预算);
     * - mic_num=1 为 MONO-MIX 现状; 恢复双 mic AFE (V3-A5, S06:132 的
     *   AEC·BSS/MISO 链) 时改 2 + 缓冲改交织布局;
     * - designated initializer 全字段显式, 规避结构体零初始化陷阱。
     * 等价性验证锚点 (0916g 旧签名实测): chunksize=512 / FDX aec avg
     * 7.58ms max 9.44ms / boot internal free ~132K——三项一致即行为等价。 */
    aec_config_t aec_cfg = {
        .mic_num       = 1,
        .ref_num       = 1,
        .out_num       = 1,
        .filter_length = 4,
        .sample_rate   = AEC_SAMPLE_RATE,
        .caps          = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT,
        .mode          = H500_AEC_MODE,
        .nlp_level     = AEC_NLP_LEVEL_AGGR,
    };
    s_aec = aec_create_from_config(&aec_cfg);
    if (s_aec != NULL) {
        s_aec_chunksize = aec_get_chunksize(s_aec);
        /* [AEC-CHUNKGUARD-0918] 三块处理缓冲为静态 512 — 库返回值越界即拒绝
         * 启用 (2.4.6 FD 模式实测 512; 防上游变更时静态缓冲溢出) */
        if (s_aec_chunksize <= 0 || s_aec_chunksize > 512) {
            H500_LOGW(LOG_AUDIO, "[AEC] chunksize %d out of [1,512], AEC disabled, AGC-only mode",
                      s_aec_chunksize);
            aec_destroy(s_aec);
            s_aec = NULL;
            s_aec_chunksize = 0;
        }
    } else {
        H500_LOGW(LOG_AUDIO, "[AEC] aec_create failed (PSRAM不足?), AEC disabled, AGC-only mode");
        s_aec_chunksize = 0;
    }
    if (s_aec != NULL) {
        s_ref_wr = s_ref_rd = 0;
        s_mic_wr = s_mic_rd = 0;
        s_out_wr = s_out_rd = 0;
        H500_LOGI(LOG_AUDIO, "[AEC] ESP-SR AEC created: chunksize=%d (%.0fms@16kHz) mode=%s",
                  s_aec_chunksize, (float)s_aec_chunksize * 1000.0f / (float)AEC_SAMPLE_RATE,
                  aec_get_mode_string(H500_AEC_MODE));
    }
    s_aec_active = false;   /* [AEC-GATE-0904] 开机默认关闭, 会话方向门控按需激活 */

#ifdef CONFIG_H500_ENABLE_NS_AGC
    /* [NS-AGC-0917] 独立组件创建 — 同步阻塞 API, 直接嵌入现有链路 */
    s_ns_handle = ns_create(10);   /* AFE-04: NS 10ms 帧 (160 样本@16k, 库 assert 硬约束) */
    if (s_ns_handle == NULL) {
        H500_LOGW(LOG_AUDIO, "[NS] ns_create failed, NS disabled");
    }
    /* [VAD-CLIP-0917] VAD 实例 (S06:141 VAD continuity 验收) */
    s_vad_handle = vad_create(VAD_MODE_2);
    if (s_vad_handle == NULL) {
        H500_LOGW(LOG_AUDIO, "[VAD] vad_create failed, VAD disabled");
    }
    /* [AGC-TUNE-0917] MODE_2(动态AGC) 安静期爬升→啸叫+声音小(上机实证)。
     * MODE_3(固定数字增益+limiter): 增益恒定(似固定4x,不啸叫) + limiter保护
     * (AFE-05 limiter −3dBFS 达成)。gain=12dB≈4x 与当前稳定行为匹配。 */
    s_agc_handle = esp_agc_open(AGC_MODE_3, 16000);  /* Fixed Gain + Limiter */
    if (s_agc_handle != NULL) {
        /* gain=18dB(12dB时实测声音偏小, NS衰减+limiter截断需补偿), limiter=ON, target=-3dBFS(limiter门槛, 不截正常语音) */
        set_agc_config(s_agc_handle, 18, 1, 3);
        H500_LOGI(LOG_AUDIO, "[NS-AGC] NS=%s AGC=MODE_3(gain=18dB limiter=1 target=-3dBFS)",
                  s_ns_handle ? "on(10ms)" : "off");
    } else {
        H500_LOGW(LOG_AUDIO, "[AGC] esp_agc_open failed, AGC disabled");
    }

    /* [NS-WARMUP-0918e] NS 冷启动炸裂修复 (路线图⑥): ns_create 后 WebRTC NS
     * 内部噪声估计未初始化 → 首会话首批音频先被过度抑制、估计收敛后突然
     * 释放 = 炸裂感 (实测"双向通话前"); AGC limiter 包络同批冷启动叠加。
     * 现有 [AEC-WARMUP-0911] 只预热 aec_process, NS/AGC 在其下游不在路径。
     * 修法 = 镜像 warmup 思路: 开机 1s 静音依次喂 ns→AGC。零输入使噪声
     * 估计收敛到低值 → NS 开局近似直通 (无"静默→释放"爆点); limiter 包络
     * 同步收敛。句柄任一为 NULL 则优雅跳过对应段。 */
    if (s_ns_handle != NULL) {
        int16_t zin[160], nsout[160], agcout[160];
        memset(zin, 0, sizeof(zin));
        for (int i = 0; i < 100; i++) {              /* 100×10ms = 1s */
            ns_process(s_ns_handle, zin, nsout);
            if (s_agc_handle != NULL) {
                esp_agc_process(s_agc_handle, nsout, agcout, 160, 16000);
            }
        }
        H500_LOGI(LOG_AUDIO, "[NS-WARMUP] 100x10ms silence processed (NS cold-start fixed)");
    }
#endif

    /* [AEC-WARMUP-0911] 开机预热: 用静音把 AEC 流水线空转 ~1s。
     * 实测 (0911 会话3/4 对照): 首次会话 AEC 代码/PSRAM 冷 cache 使输入任务
     * 半速率 (UL-TX=268/grant 538, 恰好 50%), 重启后自愈——冷启动代价转移到
     * 开机 ~1s, 首次正式会话即满速率。静音输入无可闻输出, 不碰 ring 状态。 */
    if (s_aec != NULL && s_aec_chunksize > 0) {
        int warm = (AEC_SAMPLE_RATE / s_aec_chunksize) * 8;   /* ≈1s 音频量 */
        for (int i = 0; i < warm; i++) {
            memset(s_aec_mic_chunk, 0, s_aec_chunksize * sizeof(int16_t));
            memset(s_aec_ref_chunk, 0, s_aec_chunksize * sizeof(int16_t));
            aec_process(s_aec, s_aec_mic_chunk, s_aec_ref_chunk, s_aec_out_chunk);
        }
        H500_LOGI(LOG_AUDIO, "[AEC-WARMUP] %d silent chunks processed (cache warmed)", warm);
    }

    s_init = true;
#if H500_AGC_BYPASS
    H500_LOGW(LOG_AUDIO, "[AGC-BYPASS-0908b] 自研动态 AGC(L1/L2/ng) BYPASSED; UL 增益=NS+esp_agc MODE_3(固定+limiter), NS_AGC=n 时兜底固定 %dx",
              H500_AGC_FIXED_GAIN);
#else
    H500_LOGI(LOG_AUDIO, "Two-stage AGC v5.11 enabled (pre=%dx/%ddB target_rms=%d "
              "L1 gain=[%.1f~%.1f]x sm_up=%.2f sm_dn=%.2f atk=%.2f rel=%.3f "
              "noise=[%d~%d] gate=%.2f "
              "L2 thr=%d atk=%.2f rel=%.3f hold=%d frames "
              "fast=%dframes clamp=sm≤pre*%.1f+%d) "
              "[v5.11: ng_min=0.30 (不再置零) ng→output+freeze l1g sm_dn=0.30 noise=[350~800]]",
              H500_PRE_GAIN_FACTOR,
              (int)(20.0f * log10f((float)H500_PRE_GAIN_FACTOR)),
              H500_L1_TARGET_RMS,
              H500_L1_MIN_GAIN, H500_L1_MAX_GAIN,
              H500_L1_SMOOTH_UP, H500_L1_SMOOTH_DOWN,
              H500_L1_ATTACK, H500_L1_RELEASE,
              H500_NOISE_FLOOR, H500_NOISE_KNEE_TOP, H500_NOISE_GATE_GAIN,
              H500_L2_THRESHOLD, H500_L2_ATTACK, H500_L2_RELEASE,
              H500_L2_HOLD_FRAMES,
              H500_L1_FAST_START_FRAMES, H500_L1_SM_CLAMP_RATIO, H500_L1_SM_CLAMP_OFFSET);
#endif /* !H500_AGC_BYPASS: v5.11 参数表仅动态链实际启用时打印 [AGC-LOG-0920] */
    return ESP_OK;
#else
    (void)sr; (void)ch; (void)frame_ms;
    return ESP_ERR_NOT_SUPPORTED;
#endif
}

void h500_aec_deinit(void)
{
#ifdef CONFIG_H500_ENABLE_AEC
    if (s_aec != NULL) {
        aec_destroy(s_aec);
        s_aec = NULL;
        s_aec_chunksize = 0;
        H500_LOGI(LOG_AUDIO, "[AEC] AEC destroyed");
    }
#ifdef CONFIG_H500_ENABLE_NS_AGC
    /* [AEC-LEAK-0918] 原先只销毁 AEC 实例, NS/AGC/VAD 句柄在 service
     * stop→start 循环中每次泄漏一次 (NS 实例内存不小)。补销毁, 与 init 对称。 */
    if (s_ns_handle != NULL) {
        ns_destroy(s_ns_handle);
        s_ns_handle = NULL;
    }
    if (s_agc_handle != NULL) {
        esp_agc_close(s_agc_handle);
        s_agc_handle = NULL;
    }
    if (s_vad_handle != NULL) {
        vad_destroy(s_vad_handle);
        s_vad_handle = NULL;
    }
#endif
    s_aec_active = false;
    s_ref_wr = s_ref_rd = 0;
    s_mic_wr = s_mic_rd = 0;
    s_out_wr = s_out_rd = 0;
    s_l1_sm = 0;
    s_l1_gain = 1.0f;
    s_l2_gain = 1.0f;
    s_l2_over_cnt = 0;
    s_fast_start_cnt = 0;  /* [v5.6] 清零快速启动计数, 与 init 对称 */
    s_init = false;
#endif
}

/* [v5.2+] AUDIO.OPEN 会话开始时重置 AGC 状态, 消除空闲 gain 残值 */
void h500_aec_reset(void)
{
    /* [VAD-SESS-0918] VAD 计数改会话口径: 原跨会话累计, AUDIO.CLOSE 打印的
     * speech% 被历史会话稀释, 与 clip_session 口径不一致 (0917q 判读第 4 条)。
     * [FIX2-0918] 复位必须在 AEC 开关之外: AEC=n 时固定增益兜底路径仍每帧
     * 计数 ([FIX-0915] 恒真分支), 复位须同样无条件生效 */
    s_vad_frames_total  = 0;
    s_vad_frames_speech = 0;
#ifdef CONFIG_H500_ENABLE_AEC
    s_l1_sm = 0.0f;      /* 0 会在下一帧 h500_aec_process 中用 rms_pre 直接初始化 (首帧逻辑) */
    s_l1_gain = 1.0f;    /* 起始中性 gain, 由 release 按需爬升, 不直接带空闲弱音高 gain */
    s_l2_gain = 1.0f;
    s_l2_over_cnt = 0;   /* [v5.3] reset L2 over-counter */
    s_fast_start_cnt = H500_L1_FAST_START_FRAMES;  /* [v5.9] 激活 600ms 快速启动窗 (回退 v5.8 的 1600ms, 不在正常说话时追峰值致 pumping) */
    s_aec_time_sum_us = 0;   /* [AEC-TIME-0904] 会话级耗时统计随会话重置 */
    s_aec_time_cnt    = 0;
    s_aec_time_max_us = 0;
    s_delta_over_cnt  = 0;   /* [FIX4-0918] Δ 控制器状态随会话显式复位 */
    s_delta_pend      = 0;
    H500_LOGI(LOG_AUDIO, "[AGC-RESET] AGC state reset (L1 sm clear, gain=1.0, L2=1.0, fast=%d frames=%.0fms)",
              s_fast_start_cnt, (float)s_fast_start_cnt * 20.0f);
#endif
}

/* [AEC-GATE-0904] 会话方向门控: audio_service 在 set/clear_session 时调用
 * (dir=0x03 全双工开, 其余关)。切换时清三环: ref/mic/out 中残留的旧流与新流
 * 错位对齐会被自适应滤波器学成错误路径。AEC 实例保留(滤波器系数是上次同
 * 声学路径的收敛结果, 重开收敛更快); esp-sr aec 无 reset API, 实例级重置
 * 需 destroy/create, 会话级频率下无必要。 */
void h500_aec_set_active(bool on)
{
#ifdef CONFIG_H500_ENABLE_AEC
    if (s_aec_active == on) return;
    /* [AEC-GATE-ORDER-0918] 先清环+预填, 后置位: 原先先置位后清环, input_task
     * 在窗口内看到 active=true 会把撕裂的环状态喂给 AEC。OFF 期间
     * feed_reference 早退, ON 准备期无并发写者; 与消费者竞态最坏情形 =
     * 一个陈旧 chunk, 自愈。 */
    s_mic_wr = s_mic_rd = 0;
    s_out_wr = s_out_rd = 0;
    portENTER_CRITICAL(&s_ref_lock);
    s_ref_wr = s_ref_rd = 0;
    portEXIT_CRITICAL(&s_ref_lock);
    if (on) {
        /* [REF-DLY-0917] 参考延迟对齐: ref 环清零后写入指针预跳 DLY —
         * AEC 读到的最初 DLY 个参考是静音, 真实参考晚 DLY 到达, 与经
         * 播放链延迟的实际回声时间对齐。DLY 上限环半长 (防满环歧义)。
         * [ALIGN2-0920] DLY 改读运行时变量 s_ref_delay_smp (CONFIG 键可调)。 */
        memset(s_ref_buf, 0, sizeof(s_ref_buf));
        portENTER_CRITICAL(&s_ref_lock);
        s_ref_wr = s_ref_rd + s_ref_delay_smp;
        portEXIT_CRITICAL(&s_ref_lock);
    }
    s_aec_active = on;
    /* [ALIGN2-0920] 会话级互相关统计复位 (s_align_wr 单调保留, 环内容连续) */
    s_align_cnt     = 0;
    s_align_min_us  = 0;
    s_align_max_us  = 0;
    s_align_sum_us  = 0;
    s_align_last_us = 0;
    for (int i = 0; i < AEC_ALIGN_HIST_BUCKETS; i++) s_align_hist[i] = 0;
    H500_LOGI(LOG_AUDIO, "[AEC] echo-cancel %s (duplex gate) [REF-DLY] %d samples (%dms)",
              on ? "active" : "bypass",
              on ? s_ref_delay_smp : 0, on ? (s_ref_delay_smp / 16) : 0);
#endif
}

bool h500_aec_is_active(void)
{
#ifdef CONFIG_H500_ENABLE_AEC
    return s_aec_active;
#else
    return false;
#endif
}

/* [AEC-TIME-0904] 会话级 aec_process 耗时(avg/max, 单次 per 256样本 chunk) */
void h500_aec_get_timing(int32_t *avg_us, int32_t *max_us, uint32_t *cnt)
{
#ifdef CONFIG_H500_ENABLE_AEC
    if (avg_us) *avg_us = s_aec_time_cnt ? (int32_t)(s_aec_time_sum_us / s_aec_time_cnt) : 0;
    if (max_us) *max_us = s_aec_time_max_us;
    if (cnt)    *cnt    = s_aec_time_cnt;
#else
    if (avg_us) *avg_us = 0;
    if (max_us) *max_us = 0;
    if (cnt)    *cnt    = 0;
#endif
}

/* [ALIGN2-0920] S06:311 运行时 ref_delay setter (样本)。
 * clamp [0,4096]=256ms 硬上限; 立即写变量, 生效于下一次 set_active 预填
 * (运行中不改 — 避免对账基准漂移; Δ 控制器/探针/日志同源读此变量)。 */
void h500_aec_set_ref_delay_samples(int samples)
{
#ifdef CONFIG_H500_ENABLE_AEC
    if (samples < 0) samples = 0;
    if (samples > 4096) samples = 4096;
    s_ref_delay_smp = samples;
    H500_LOGI(LOG_AUDIO, "[REF-DLY] runtime set %d samples (%dms) — effective next session",
              samples, samples / 16);
#else
    (void)samples;
#endif
}

/* [ALIGN2-0920] GCC-PHAT-lite 探针统计 getter — CLOSE 打 [ALIGN] 行 (见 h500_app) */
void h500_aec_get_align_stats(int32_t *cnt, int32_t *min_us, int32_t *avg_us,
                              int32_t *max_us, int32_t *last_us, uint32_t *hist)
{
#ifdef CONFIG_H500_ENABLE_AEC
    if (cnt)  *cnt  = (int32_t)s_align_cnt;
    if (min_us) *min_us = s_align_min_us;
    if (avg_us) *avg_us = s_align_cnt ? (int32_t)(s_align_sum_us / s_align_cnt) : 0;
    if (max_us) *max_us = s_align_max_us;
    if (last_us) *last_us = s_align_last_us;
    if (hist) for (int i = 0; i < AEC_ALIGN_HIST_BUCKETS; i++) hist[i] = s_align_hist[i];
#else
    if (cnt) *cnt = 0;
    if (min_us) *min_us = 0;
    if (avg_us) *avg_us = 0;
    if (max_us) *max_us = 0;
    if (last_us) *last_us = 0;
    /* AEC_ALIGN_HIST_BUCKETS 定义在 AEC 使能块内, 此分支用字面量 16
     * (=宏值, 调用方 hist 缓冲区按 API 契约为 16 桶) [底噪测量 0929w] */
    if (hist) for (int i = 0; i < 16; i++) hist[i] = 0;
#endif
}

/* [ALIGN2-0920] 当前 ref_delay (样本) getter — [ALIGN] 行对照用 */
int h500_aec_get_ref_delay_samples(void)
{
#ifdef CONFIG_H500_ENABLE_AEC
    return s_ref_delay_smp;
#else
    return 0;
#endif
}

void h500_aec_feed_reference(const int16_t *ref, int samples)
{
#ifdef CONFIG_H500_ENABLE_AEC
    /* 喂入喇叭即将播放的 PCM 作为 AEC 参考信号
     * 调用点: audio_service.c feed_dl_pcm DL 路径音量应用后(16k mono, 升采样前)
     *         audio_service.c play_multi_tone 3:1 抽取后(诊断路径)
     * 环形缓冲累积, h500_aec_process 在每次够 chunksize(512) 时消费
     *
     * [BUG-REFMASK-0918] P1: 存储索引原用 AEC_RING_MASK(2047), 4096 的 ref 环
     *   物理容量被砍半成 2048 —— 预填 1536 + 稳态在途 ~512 恰好贴满物理线,
     *   任何调度抖动即静默回绕覆写最旧参考 (参考流时序错乱, ERLE 塌陷不可观测),
     *   而逻辑容量/溢出门槛仍按 4096 计算, 丢弃逻辑永不触发。改用
     *   AEC_REF_RING_MASK, 逻辑容量=物理容量。
     * [AEC-RACE-0918] 本函数运行于 output_task/控制任务, 与 input_task 的消费
     *   并发; "丢最旧"对 rd 的推进与消费者 rd 提交构成 RMW 竞争 —— 全部指针
     *   变更收进 s_ref_lock。
     * [AEC-OVERFLOW-0918] 溢出语义: 丢最旧保序连续 (rd 夹紧不越 wr); 整块超
     *   环容量 (multi-tone 灌数万样本) 只保留最新 (CAP-1) 段; 恒留 ≥1 空位,
     *   杜绝满环 wr-rd==CAP 被 &MASK 回绕成 0 (假空) 的歧义。 */
    if (!s_init || !s_aec_active || s_aec == NULL || s_aec_chunksize == 0 || !ref || samples <= 0) return;

    portENTER_CRITICAL(&s_ref_lock);
    int cnt   = REF_RING_CNT(s_ref_wr, s_ref_rd);
    int space = AEC_REF_RING_SIZE - cnt;
    const int16_t *src = ref;
    int n = samples;
    if (n >= space) {
        int drop = (n > AEC_REF_RING_SIZE - 1) ? cnt : (n - space);
        s_ref_rd += drop;
        space += drop;
        if (n > space - 1) {
            src += n - (space - 1);
            n = space - 1;
        }
    }
    for (int i = 0; i < n; i++) {
        s_ref_buf[s_ref_wr & AEC_REF_RING_MASK] = src[i];
        s_ref_wr++;
    }
    portEXIT_CRITICAL(&s_ref_lock);
#else
    (void)ref; (void)samples;
#endif
}

/* 软拐点噪声门: 平方曲线在 [floor, knee_top] 范围渐变
 * - floor 以下: 0 (gain → NOISE_GATE_GAIN)
 * - knee_top 以上: 1 (全 AGC)
 * - 中间: t² 平方曲线 (近 floor 更安静, 平滑过渡)
 * [FIX-0915] 包进 CONFIG_H500_ENABLE_AEC: 本函数引用的 NOISE_* 宏定义在
 * 文件头部同名 #ifdef 块内(8~222 行), AEC 选项关闭时宏不可见; 且本函数
 * 仅被 h500_aec_process 的 AEC 分支调用, 关闭时本就无引用。 */
#ifdef CONFIG_H500_ENABLE_AEC
static float noise_gate_factor(int rms_pre)
{
    if (rms_pre >= H500_NOISE_KNEE_TOP) return 1.0f;
    /* [0906c 回滚说明] 0905l 曾按"原始 mic 域"重标定窗口到 [20,70]——那是
     *   域错误: 本函数的 rms_pre 在 8x 预增益之后(底噪≈320/语音≈712),
     *   [20,70] 使底噪也获全增益 24x(-14dBFS 嘶声)+台架回环 → "炸裂响声"。
     *   0905l 时代"人声轻微"的真正根因是 mic 直流偏移(pre≈9744 恒过窗顶),
     *   已由 0906b DC-BLOCK 根治——原 v5.8 窗口 [350,800] 语义恢复正确:
     *   底噪(320≤350) ng=0.3 衰减, 语音(712+)膝盖内 ng≈0.5-1.0 渐升。 */
    if (rms_pre <= H500_NOISE_FLOOR) return 0.3f;
    float t = (float)(rms_pre - H500_NOISE_FLOOR)
            / (float)(H500_NOISE_KNEE_TOP - H500_NOISE_FLOOR);
    return t * t;
}
#endif /* CONFIG_H500_ENABLE_AEC */

void h500_aec_process(int16_t *mic_mono_16k, int samples, bool *out_vad)
{
#ifdef CONFIG_H500_ENABLE_AEC
    if (!s_init) {
        if (out_vad) *out_vad = true;
        return;
    }

    /* ===== AEC 阶段 (ESP-SR Acoustic Echo Cancellation) =====
     * 流程: mic → mic_ring → [够 chunksize] aec_process → out_ring → 取 samples 覆盖 mic
     *
     * 帧长不匹配处理:
     *   AEC 需 chunksize(512) 样本/帧, H-500 每次调用传 320 样本(20ms@16kHz)
     *   → 用环形缓冲累积: 每次写入 320, 够 512 才调用 aec_process
     *   → AEC 输出 512 入 out_ring, 再按 320 取出供 AGC 处理
     *   → 算法延迟约 32ms(chunksize) + ringbuf 残留, 启动初期用静音填充
     *
     * ref 信号:
     *   喇叭即将播放的 PCM (DL 解码后/loopback AEC 输出)
     *   由 h500_aec_feed_reference 喂入 ref_ring
     *   AEC 自适应滤波器(filter_length=4, ~128ms)学习声学回音路径
     *   从 mic 中减去 ref 的回音分量, 保留近端人声 */
    /* [AEC-GATE-0904] 仅全双工会话激活(s_aec_active); 实例创建失败(s_aec=NULL)
     * 同样直通。两种直通情形 mic_mono_16k 原样进入 AGC, 无算法延迟 */
    if (s_aec_active && s_aec != NULL && s_aec_chunksize > 0) {
        /* A1: mic 入环形缓冲 (覆盖式: 空间不足时丢最早旧数据)
         * [FIX4-0918] 恒留 ≥1 空位 (与 ref 环 [AEC-OVERFLOW-0918] 同款): 旧
         * 写法在 samples>space 时把 content 顶到 ==CAP, RING_CNT 被 &MASK 回
         * 绕成 0 (假空) → 后续写入越界覆写 + 计数跳变 (BUG-MASKWRAP 同族,
         * 该族此前只修了 ref 环)。整块超容量 (samples > CAP-1) 只保留最新
         * CAP-1 段。mic 环单写者, 无需锁。 */
        {
            int space = AEC_RING_SIZE - RING_CNT(s_mic_wr, s_mic_rd);
            const int16_t *src = mic_mono_16k;
            int n = samples;
            if (n >= space) {
                int drop = (n > AEC_RING_SIZE - 1)
                               ? RING_CNT(s_mic_wr, s_mic_rd)
                               : (n - space);
                s_mic_rd += drop;
                space += drop;
                if (n > space - 1) {
                    src += n - (space - 1);
                    n = space - 1;
                }
            }
            for (int i = 0; i < n; i++) {
                s_mic_buf[s_mic_wr & AEC_RING_MASK] = src[i];
                s_mic_wr++;
            }
        }

        /* A2: mic 和 ref 都够 chunksize 时调用 aec_process
         * [AEC-STARVE-0918] ref 断流补零: DL 停帧/晚丢帧超过预填深度时 ref 环
         * 耗尽而 mic 持续到达 —— 旧行为 mic 无限积压 (UL 发静音), ref 恢复后
         * 旧积压与新 ref 错位配对, 且 out 环新增延迟在进=出稳态下永不排干。
         * 改为注入零参考保持 mic/ref 消费时钟同步: 断流期 ref 环耗尽时真实
         * 喇叭已静音 (ringbuf 尾部回声由环内真实 ref 尾帧按 Z 延迟正常配对),
         * 零参考语义正确; LMS 梯度 ∝ ref → 滤波器系数冻结不受伤; 近端语音
         * 照常上行 (旧行为是积压后错位); 恢复后零错位零额外延迟。 */
        while (RING_CNT(s_mic_wr, s_mic_rd) >= s_aec_chunksize &&
               REF_RING_CNT(s_ref_wr, s_ref_rd) < s_aec_chunksize) {
            portENTER_CRITICAL(&s_ref_lock);
            for (int i = 0; i < s_aec_chunksize; i++) {
                s_ref_buf[s_ref_wr & AEC_REF_RING_MASK] = 0;
                s_ref_wr++;
            }
            portEXIT_CRITICAL(&s_ref_lock);
            s_ref_starve_cnt++;
            if ((s_ref_starve_cnt & 0x3F) == 1) {
                H500_LOGW(LOG_AUDIO, "[AEC-STARVE] ref underrun, zero-ref chunk injected (cnt=%lu)",
                          (unsigned long)s_ref_starve_cnt);
            }
        }
        while (RING_CNT(s_mic_wr, s_mic_rd) >= s_aec_chunksize) {
            /* [AEC-RACE-0918] 快照-拷贝-提交, 含掩码修复 (ref 侧原用
             * AEC_RING_MASK 2047, 物理 4096 环被砍半 — 见 feed_reference
             * [BUG-REFMASK-0918])。
             * [FIX2-0918] ref 侧快照→拷贝→提交收进同一临界区: 原先拷贝在
             * 锁外, 生产者走"丢最旧"路径时可越过快照覆写拷贝窗 (环近满时
             * 可达, 见 [AEC-OVERFLOW-0918]); 原子化后生产者无法插入, 提交
             * 直接基于快照赋值, 无需防回退。512 样本 ≈5-12µs/32ms, 占空比
             * 0.04%。mic 环单写者 (input_task) 无竞争, 不加锁。
             * [FIX3-0918] ref cnt 判定挪进锁内 (二轮评审残留 nit): 锁外读
             * wr/rd 两独立变量可陈旧配对 → 锁内盲拷未写区。锁内取 cnt,
             * 不足即退出; mic 单写者, 锁外判定安全 */
            portENTER_CRITICAL(&s_ref_lock);
            if (REF_RING_CNT(s_ref_wr, s_ref_rd) < s_aec_chunksize) {
                portEXIT_CRITICAL(&s_ref_lock);
                break;
            }
            int ref_rd0 = s_ref_rd;
            for (int i = 0; i < s_aec_chunksize; i++) {
                s_aec_ref_chunk[i] = s_ref_buf[(ref_rd0 + i) & AEC_REF_RING_MASK];
            }
            s_ref_rd = ref_rd0 + s_aec_chunksize;
            portEXIT_CRITICAL(&s_ref_lock);
            int mic_rd0 = s_mic_rd;
            for (int i = 0; i < s_aec_chunksize; i++) {
                s_aec_mic_chunk[i] = s_mic_buf[(mic_rd0 + i) & AEC_RING_MASK];
            }
            s_mic_rd += s_aec_chunksize;

            /* [ALIGN2-0920] GCC-PHAT-lite 探针: 追加消费的 ref chunk 到线性
             * 历史环 (512 整除无跨界), 每 32 chunk (~1s) 对 mic_chunk 做一次
             * 粗(步4)+细(步1) 时域互相关 → N̂ (真回声路径延迟)。配对位 =
             * nominal(Z), 峰偏 δ=N̂−Z 即对齐误差 — 连续语音可用, 样本级精度。 */
            memcpy(&s_align_ref[s_align_wr & (AEC_ALIGN_RING_LEN - 1)],
                   s_aec_ref_chunk, sizeof(s_aec_ref_chunk));
            s_align_wr += s_aec_chunksize;
            s_align_chunk_cnt++;
            if ((s_align_chunk_cnt & 31u) == 0 &&
                s_align_wr >= (uint32_t)(AEC_ALIGN_N_MAX + AEC_ALIGN_CHUNK)) {
                /* [ALIGN2-判读] 双门控: ①远端活跃 (ref 窗 RMS>300, 远端在说);
                 * ②近端静默 (AEC 输出 RMS < ref/4 — 近端贡献相对小)。
                 * 双讲时纯 xcorr 被近端基音/包络假峰污染 (0920p 实测 8-238ms 乱跳),
                 * 门控后直方图众数 = 纯回声路径延迟真值。 */
                int32_t ref_rms2 = 0, out_rms2 = 0;
                for (int i = 0; i < AEC_ALIGN_CHUNK; i++) {
                    int32_t r = s_align_ref[(s_align_wr - AEC_ALIGN_CHUNK + i) & (AEC_ALIGN_RING_LEN - 1)];
                    int32_t o = s_aec_out_chunk[i];
                    ref_rms2 += r * r;
                    out_rms2 += o * o;
                }
                bool far_active  = ref_rms2 > 300 * 300 * (AEC_ALIGN_CHUNK / 4);
                bool near_quiet  = out_rms2 * 16 < ref_rms2 * 4;
                if (!far_active || !near_quiet) goto align_done;
                int32_t best_c = -0x7FFFFFFFL;
                int best_n = AEC_ALIGN_N_MIN;
                for (int ns = AEC_ALIGN_N_MIN; ns <= AEC_ALIGN_N_MAX; ns += 4) {
                    int32_t c = 0;
                    for (int i = 0; i < AEC_ALIGN_CHUNK; i++) {
                        c += (int32_t)s_aec_mic_chunk[i] *
                             s_align_ref[(s_align_wr - ns + i) & (AEC_ALIGN_RING_LEN - 1)];
                    }
                    if (c > best_c) { best_c = c; best_n = ns; }
                }
                int32_t fine_c = best_c;
                int fine_n = best_n;
                for (int ns = best_n - 3; ns <= best_n + 3; ns++) {
                    if (ns < AEC_ALIGN_N_MIN || ns > AEC_ALIGN_N_MAX) continue;
                    int32_t c = 0;
                    for (int i = 0; i < AEC_ALIGN_CHUNK; i++) {
                        c += (int32_t)s_aec_mic_chunk[i] *
                             s_align_ref[(s_align_wr - ns + i) & (AEC_ALIGN_RING_LEN - 1)];
                    }
                    if (c > fine_c) { fine_c = c; fine_n = ns; }
                }
                s_align_last_us = fine_n * 1000 / 16;   /* 样本→µs @16k */
                s_align_cnt++;
                s_align_sum_us += s_align_last_us;
                if (s_align_cnt == 1 || s_align_last_us < s_align_min_us)
                    s_align_min_us = s_align_last_us;
                if (s_align_cnt == 1 || s_align_last_us > s_align_max_us)
                    s_align_max_us = s_align_last_us;
                {
                    uint32_t b = (uint32_t)s_align_last_us / 16000;
                    if (b >= AEC_ALIGN_HIST_BUCKETS) b = AEC_ALIGN_HIST_BUCKETS - 1;
                    s_align_hist[b]++;
                }
align_done: ;
            }

            /* AEC 核心: 从 mic 中减去 ref 的回音分量, 输出近端干净人声
             * [AEC-TIME-0904] 计时量化 CPU 成本(每 chunk 512 样本=32ms 音频) */
            int64_t t0 = esp_timer_get_time();
            aec_process(s_aec, s_aec_mic_chunk, s_aec_ref_chunk, s_aec_out_chunk);
            int32_t dt = (int32_t)(esp_timer_get_time() - t0);
            s_aec_time_sum_us += dt;
            s_aec_time_cnt++;
            if (dt > s_aec_time_max_us) s_aec_time_max_us = dt;

            /* A3: out_chunk 写入输出环形缓冲 (覆盖式)
             * [FIX4-0918] 恒留 ≥1 空位 (同 A1 / ref 环): 写入后 content ≤
             * CAP-1, 杜绝 wr−rd==CAP 被 &MASK 回绕成 0 的假空 + 越界覆写。
             * drop = chunksize−out_space+1 ≤ chunksize+1 < CAP, 不会退过 wr。 */
            int out_space = AEC_RING_SIZE - RING_CNT(s_out_wr, s_out_rd);
            if (s_aec_chunksize >= out_space) {
                s_out_rd += (s_aec_chunksize - out_space) + 1;
            }
            for (int i = 0; i < s_aec_chunksize; i++) {
                s_out_buf[s_out_wr & AEC_RING_MASK] = s_aec_out_chunk[i];
                s_out_wr++;
            }
        }

        /* A4: 从 out_ring 取 samples 个样本覆盖 mic_mono_16k (in-place 输出)
         * 不足部分(启动初期 / ref 不足导致未处理)填 0 静音
         * 这是 AEC 引入的算法延迟代价, 约 32ms 静音头 */
        int out_avail = RING_CNT(s_out_wr, s_out_rd);
        int copy_n = (out_avail < samples) ? out_avail : samples;
        for (int i = 0; i < copy_n; i++) {
            mic_mono_16k[i] = s_out_buf[s_out_rd & AEC_RING_MASK];
            s_out_rd++;
        }
        for (int i = copy_n; i < samples; i++) {
            mic_mono_16k[i] = 0;
        }

        /* [AEC-RESYNC-0918] Δ 超喂缓纠
         * [FIX4-0918] 误差信号 = 两环内容差 − Z (推导见状态定义处): 丢参考
         * → C_ref 下降 → delta 下降 → 闭环收敛。无符号减法避免 16k×37h 后
         * int 溢出 UB (与 RING_CNT 同款写法); content < CAP (恒留空位保证)
         * → 线性差即真实存量, 无回绕歧义。s_ref_wr 锁外读 32 位原子值,
         * 相对 300 样本死区的陈旧量可忽略。 */
        {
            int c_ref = (int)((unsigned)s_ref_wr - (unsigned)s_ref_rd);
            int c_mic = (int)((unsigned)s_mic_wr - (unsigned)s_mic_rd);
            int delta = (c_ref - c_mic) - s_ref_delay_smp;   /* [ALIGN2-0920] 目标随运行时 Z */
            if (delta > H500_AEC_DELTA_DEADBAND) {
                if (s_delta_over_cnt < 10000) s_delta_over_cnt++;
                if (s_delta_over_cnt >= H500_AEC_DELTA_HOLD_FRAMES) {  /* 持续 500ms */
                    /* 比例速率: 超出越大收得越快 (固定 1 样本/100ms 纠 1000
                     * 样本需 100s, 期间 AEC 全程错着)。丢的是参考侧样本,
                     * 不影响 mic/输出流, 无听觉痕迹。 */
                    int rate = delta / 16;
                    if (rate < 1) rate = 1;
                    if (rate > H500_AEC_DELTA_RATE_MAX) rate = H500_AEC_DELTA_RATE_MAX;
                    if (++s_delta_pend >= 5) {          /* 每 5 帧=100ms 丢 rate 样本 */
                        s_delta_pend = 0;
                        portENTER_CRITICAL(&s_ref_lock);
                        s_ref_rd += rate;               /* delta>死区 保证不越 wr */
                        portEXIT_CRITICAL(&s_ref_lock);
                    }
                }
            } else {
                s_delta_over_cnt = 0;
                s_delta_pend = 0;
            }
        }
    }
    /* AEC 未激活(GATE bypass / s_aec=NULL): mic_mono_16k 不变, 直通 AGC */
#endif /* CONFIG_H500_ENABLE_AEC */

#if !defined(CONFIG_H500_ENABLE_AEC) || H500_AGC_BYPASS
#if defined(CONFIG_H500_ENABLE_NS_AGC) && defined(CONFIG_H500_ENABLE_AEC)
    /* [NS-AGC-0917] AFE-04/05 独立组件管线 — 替代固定 4x 增益:
     * AEC 输出 → ns_process(降噪) → esp_agc_process(数字AGC+limiter) → IMA/UL
     * NS: 20ms 帧(320 样本), 一次调用处理整帧
     * AGC: 10ms 帧(160 样本), 拆两次调用 (API 硬约束)
     * 回退: CONFIG_H500_ENABLE_NS_AGC=n 时走下方固定增益 */
    if (s_ns_handle != NULL && s_agc_handle != NULL) {
        /* Step 1: NS 降噪 (AEC 输出 → 干净人声) — 10ms 帧, 20ms 拆两次 */
        ns_process(s_ns_handle, mic_mono_16k,     s_ns_out);
        ns_process(s_ns_handle, mic_mono_16k+160, s_ns_out+160);

        /* Step 2: AGC 数字增益 + limiter (160 样本/次 × 2 次) */
        esp_agc_process(s_agc_handle, s_ns_out,     mic_mono_16k,     160, 16000);
        esp_agc_process(s_agc_handle, s_ns_out+160, mic_mono_16k+160, 160, 16000);

        /* [VAD-CLIP-0917] Step 3: VAD(S06:141) + 削波检测(AFE-05, ≤1/10^6 验收) */
        s_vad_frames_total++;
        if (s_vad_handle != NULL) {
            vad_state_t st = vad_process(s_vad_handle, mic_mono_16k, 16000, 20);
            if (st == VAD_SPEECH) { s_vad_frames_speech++; if (out_vad) *out_vad = true; }
            else                  { if (out_vad) *out_vad = false; }
        } else {
            if (out_vad) *out_vad = true;
        }
        (void)aec_clip_detect(mic_mono_16k, samples);
        return;
    }
    /* NS/AGC 创建失败 → 落到下方固定增益兜底 */
#endif

    /* [AGC-BYPASS-0908b/FIX-0915] 固定增益兜底路径 (NS/AGC 关闭或创建失败)
     * 旁路动态 AGC(L1/L2/噪声门), 仅保留固定
     * 预增益: 固定增益不随安静期自动爬升, 环路增益恒定 → 啸叫临界点可预算。
     * FIX-0915: 该路径移出 CONFIG_H500_ENABLE_AEC——AEC 选项关闭时
     * (esp_aec/ESP-SR 不编译) 固定增益仍必须生效, 否则 mic 裸 1x 上行。
     * VAD 语义与 AEC 直通路径一致(恒 true)。 */
    (void)mic_mono_16k;
    (void)samples;
#  if H500_AGC_FIXED_GAIN > 1
    for (int i = 0; i < samples; i++) {
        int32_t v = (int32_t)mic_mono_16k[i] * H500_AGC_FIXED_GAIN;
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        mic_mono_16k[i] = (int16_t)v;
    }
#  endif
    /* [VAD-CLIP-0917] 固定增益兜底路径也做削波检测 (AFE-05 计量) */
    (void)aec_clip_detect(mic_mono_16k, samples);
    s_vad_frames_total++;  /* VAD 无实例时恒 SPEECH (直通语义) */
    s_vad_frames_speech++;
    if (out_vad) *out_vad = true;
    return;
#endif /* AEC 未编译 或 AGC 旁路 */

#ifdef CONFIG_H500_ENABLE_AEC
    /* ---- 以下为动态 AGC 全链 (仅 AEC 编译开启且未旁路时到达) ---- */

    /* [AGC-DIAG] 处理前 RMS (AEC 输出后, AGC 输入前) */
    int64_t diag_before_sq = 0;
    for (int i = 0; i < samples; i++)
        diag_before_sq += (int64_t)mic_mono_16k[i] * mic_mono_16k[i];
    int rms_before = (int)sqrtf((float)diag_before_sq / samples);

    /* Step 1: 软件预增益 8x + 饱和保护 (立即生效, 无爬坡) */
    for (int i = 0; i < samples; i++) {
        int32_t v = (int32_t)mic_mono_16k[i] * H500_PRE_GAIN_FACTOR;
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        mic_mono_16k[i] = (int16_t)v;
    }

    /* Step 2: 测预增益后 RMS + 峰值 (L1 用 RMS, L2 用 peak) */
    int64_t pre_sq = 0;
    int16_t peak = 0;
    for (int i = 0; i < samples; i++) {
        int16_t s = mic_mono_16k[i];
        int16_t a = (s < 0) ? (int16_t)(-s) : s;
        if (a > peak) peak = a;
        pre_sq += (int64_t)s * s;
    }
    int rms_pre = (int)sqrtf((float)pre_sq / samples);

    /* Step 3: L1 慢电平器 - 非对称平滑
     * 关键: 上升慢 (不跟峰值, 防弱信号被压制), 下降快 (弱信号快速恢复)
     * 对比 v4: v4 上升立即跟 → sm 跟踪峰值 → 弱信号 target 被压低
     */
    if (s_l1_sm < 1.0f) {
        /* 首帧: 直接初始化 sm 为当前 RMS, 避免慢启动 */
        s_l1_sm = (float)rms_pre;
        if (s_l1_sm < 1.0f) s_l1_sm = 1.0f;
    } else {
        /* [v5.6] 选择 sm 平滑系数
         * - 快速启动窗内 (s_fast_start_cnt > 0): 一律用 FAST=0.50 (不管上升下降, 首句要让 sm 尽快追上 pre,
         *   避免 reset 后 sm<<pre → l1tgt 虚高 10x → 首句 out=18763 爆冲)
         * - 正常阶段: 非对称, sm<pre 用 SMOOTH_UP=0.10(慢, 不跟峰值防 target 压低),
         *   sm>pre 用 SMOOTH_DOWN=0.70(快, 断崖强弱切换不留垫高)
         */
        float coef_sm;
        if (s_fast_start_cnt > 0) {
            coef_sm = H500_L1_SMOOTH_UP_FAST;
            s_fast_start_cnt--;
        } else {
            coef_sm = (rms_pre < s_l1_sm) ? H500_L1_SMOOTH_DOWN : H500_L1_SMOOTH_UP;
        }
        s_l1_sm = s_l1_sm * (1.0f - coef_sm) + (float)rms_pre * coef_sm;

        /* [v5.6] sm 上限 clamp - 修复"渐进式累积垫高"后期塌陷
         * 说明: SMOOTH_UP=0.10 虽然单帧只升 10%, 但连续 2-3 秒大声就会把 sm 从 2000 推到 5000+
         * (累积效应), 后续恢复正常音量 pre=1500 时 sm=5000 >> pre, l1tgt=12000/5000=2.4x,
         * 真实需要 8x → out=3600 塌陷 5.2x 听不清. SMOOTH_DOWN=0.70 只处理"断崖式"切换
         * (pre 突然暴跌 ≥ 70%), 不处理这种 0.10 × N 帧的渐进式累积.
         * 做法: 若 sm > pre×2+500 (代表 sm 已严重脱离当前电平 ≥ 2x), 强制拉回 pre×1.5+300
         * (留 50% headroom 不紧贴, 避免 pumping), 保证 l1tgt ≥ 12000/(pre*1.5+300) ≥ 4x 以上
         * (pre=1500 → 12000/2550=4.7x, out≥7000; 之前 2.4x out=3600 → 提升 1.9x).
         */
        float sm_max = (float)rms_pre * H500_L1_SM_CLAMP_RATIO + (float)H500_L1_SM_CLAMP_OFFSET;
        if (s_l1_sm > sm_max) {
            s_l1_sm = (float)rms_pre * H500_L1_SM_CLAMP_PULLBACK + 300.0f;
        }
    }

    /* Step 4: L1 目标增益 (v5.10: ng 不再插值到 l1_target, l1g 不被 ng=0 砸到 1.5)
     * - l1_target = target_rms / sm, 限幅 [MIN, MAX]
     * - ng 只在 Step 7 输出端衰减, 不影响 l1g → 字间停顿 l1g 不降, 下个字开口即就位 */
    float ng_factor = noise_gate_factor(rms_pre);
    float l1_target = (float)H500_L1_TARGET_RMS / s_l1_sm;
    if (l1_target > H500_L1_MAX_GAIN) l1_target = H500_L1_MAX_GAIN;
    if (l1_target < H500_L1_MIN_GAIN) l1_target = H500_L1_MIN_GAIN;

    /* Step 5: L1 gain 平滑 (v5.10: ng<0.1 静音/字间停顿 → freeze l1g 不降不升)
     * - 有声 (ng≥0.1): ATTACK/RELEASE 正常追 l1_target
     * - 静音 (ng<0.1): freeze l1g 保持说话时的值 → 下个字开口 out 立即恢复, 无"突然没声音" */
    if (ng_factor >= 0.1f) {
        float l1_coef = (l1_target < s_l1_gain) ? H500_L1_ATTACK : H500_L1_RELEASE;
        s_l1_gain += (l1_target - s_l1_gain) * l1_coef;
    }

    /* Step 6: L2 峰值限幅器 (仅防削波, 不参与电平控制)
     * - [v5.3] 新增 3 帧滞后 (HOLD_FRAMES=3): 连续 3 帧 pred_peak > THRESHOLD
     *   才真正降 l2_gain; 单帧超(正常语音爆破音 p/b, 自然峰值≈30000) 忽略不压
     *   不超帧立刻清零 over_cnt (不是连续就不算), 保证 release 能回 1.0
     * - 检测预测输出 peak * l1_gain, > THRESHOLD 且 over_cnt 达标 → 快降 l2_gain
     * - 否则慢释放回 1.0
     * 作用: L1 慢反应时 (sm 上升慢 ~200ms), L2 兜底防持续性饱和削波
     */
    int predicted_peak = (int)((float)peak * s_l1_gain);
    if (predicted_peak > H500_L2_THRESHOLD) {
        s_l2_over_cnt++;
        if (s_l2_over_cnt >= H500_L2_HOLD_FRAMES) {
            float l2_target = (float)H500_L2_THRESHOLD / (float)peak / s_l1_gain;
            if (l2_target < H500_L2_MIN) l2_target = H500_L2_MIN;
            s_l2_gain += (l2_target - s_l2_gain) * H500_L2_ATTACK;
        }
    } else {
        s_l2_over_cnt = 0;   /* 断了就清零, 不累计; 单帧爆破音间隙不影响 */
        s_l2_gain += (1.0f - s_l2_gain) * H500_L2_RELEASE;
    }
    if (s_l2_gain > 1.0f) s_l2_gain = 1.0f;
    if (s_l2_gain < H500_L2_MIN) s_l2_gain = H500_L2_MIN;

    /* Step 7: 应用组合增益 (L1 * L2 * ng) + 饱和保护
     * [v5.10] ng 移到输出端: ng=0 时 out=0(静音正确), 但 l1g 不被砸低(保持说话值)
     * → 字间停顿(ng=0)输出为0, 但下个字开口(ng=1)时 l1g 已就位, out 立即恢复 */
    float total_gain = s_l1_gain * s_l2_gain * ng_factor;
    for (int i = 0; i < samples; i++) {
        int32_t v = (int32_t)(mic_mono_16k[i] * total_gain);
        if (v > 32767) v = 32767;
        if (v < -32768) v = -32768;
        mic_mono_16k[i] = (int16_t)v;
    }

    /* [AGC-DIAG] 处理后 RMS + 各级增益, 每 50 帧打印一次 */
    /* [v5.11] AGC-DIAG 打印关闭: 验证 ng_min=0.30 生效后不再需要逐秒打印
     *   避免刷屏淹没 RS422 通讯日志 (TX-OK/GRANT/AUDIO.OPEN-CLOSE)
     *   如需恢复调试, 把 #if 0 改回 #if 1
     * [0905m] 临时重开: 0905l 上机实测录音输出 -53dBFS 全平(预期 -22dBFS),
     *   需逐级定位塌陷(in=原始mic/pre=预增益后/ng/l1g/l2g/out)。 */
#if 0
    int64_t diag_after_sq = 0;
    for (int i = 0; i < samples; i++)
        diag_after_sq += (int64_t)mic_mono_16k[i] * mic_mono_16k[i];
    int rms_after = (int)sqrtf((float)diag_after_sq / samples);
    static uint32_t s_diag_cnt = 0;
    if ((s_diag_cnt++ % 50) == 0) {
        H500_LOGI(LOG_AUDIO, "[AGC-DIAG] in=%d pre=%d pk=%d sm=%.0f "
                  "ng=%.2f l1tgt=%.2f l1g=%.2f l2g=%.2f l2oc=%d tot=%.2f out=%d",
                  rms_before, rms_pre, peak, s_l1_sm,
                  ng_factor, l1_target, s_l1_gain, s_l2_gain, s_l2_over_cnt, total_gain, rms_after);
    }
#endif
    (void)rms_before;   /* 避免未使用变量告警 */

    if (out_vad) *out_vad = true;
#else
    (void)mic_mono_16k; (void)samples;
    if (out_vad) *out_vad = true;
#endif
}

/* [VAD-CLIP-0917] S06:141 验收数据暴露 */
void h500_aec_get_stats(h500_aec_stats_t *out)
{
    if (!out) return;
    out->vad_frames_total  = s_vad_frames_total;
    out->vad_frames_speech = s_vad_frames_speech;
    out->clip_total        = s_clip_cnt_total;
    out->clip_session      = s_clip_cnt_session;
}

void h500_aec_reset_session_stats(void)
{
    s_clip_cnt_session = 0;
}

bool h500_aec_enabled(void)
{
#ifdef CONFIG_H500_ENABLE_AEC
    return s_init;
#else
    return false;
#endif
}
