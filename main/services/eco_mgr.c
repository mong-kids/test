/* [ECO-E1-0915] ECO-LISTEN E1 外设门控 — 设计方案 §4.2 门控清单。
 * [ECO-E2-0916] E2 门控态降频 (不睡) + 5V/12V OUT 门控 — 设计方案 §9
 * (0916 规格复核修订: 轻睡眠被 S04:104 PING 10ms 应答时限 × 现网主机
 * PING 无重试 (H500Manager 8s 判 offline) 否决, 降级 Rev.B 候选;
 * 40MHz 不睡 18.8-24.4mA@3.3V → 24V 入口 ~5-10mA, 余量 >5×)。
 * E3 (mic 尖叫候选检测, 常采流轻量特征) 模型交付后接入。 */

#include "eco_mgr.h"
#include "h5xx_config.h"
#include "h500_log.h"
#include "device_mgr.h"
#include "h500_gpio_hal.h"
#include "h500_i2s_hal.h"
#include "audio_service.h"   /* [WAKE-0926j] h500_audio_amp_suspend: 序1 功放挂起 (§6.1 关断序+影子同步) */
#include "h500_watchdog.h"   /* [STACK-STATS-0916] 门控场景栈水位快照 */
#include "wifi_service.h"

#include "esp_timer.h"
#if defined(CONFIG_PM_ENABLE) && defined(CONFIG_H500_ENABLE_ECO)
#include "esp_pm.h"
#include "esp_private/esp_clk.h"   /* esp_clk_cpu_freq: 实时频率读回 (ROM ticks/us, 变频后立即反映) */
#define H500_ECO_PM 1
#endif

static volatile bool     s_gated            = false;
static volatile bool     s_hold             = false; /* [ECO-HOLD] OTA 会话抑制 (设计方案 §7.3 "OTA 窗口临时退 ECO") */
static volatile bool     s_amp_was_on       = false; /* 门控前 amp 影子 (GPIO21 回读不可靠, 设计方案 §7.4) */
static volatile bool     s_pwr12v_was_on    = false; /* [ECO-E2-0916] 门控前 5V/12V OUT 影子 (v1.5.4 §6.1 OFF 清单) */
static volatile bool     s_pwr5v_was_on     = false;
static volatile int64_t  s_last_activity_us = 0;

#ifdef H500_ECO_PM
/* esp_pm_configure: 任务上下文 (set_state 来自协议/定时器 daemon 任务, 非 ISR)。
 * 门控态: max=min=ECO_FREQ 固定降频 (不做 DFS —— 门控期无会话, 无需按需升频);
 * 退出: 恢复默认全速。非门控路径不碰 esp_pm, CPU 行为与旧版逐位一致。
 * [ECO-FREQ-LOG-0916] configure 同步生效, 调用后用 esp_clk_cpu_freq() 读回
 * 实频对照目标值打印 (读 ROM ticks/us 实时计数, 非缓存) — enter/exit 各一条,
 * 读回不符预期时黄字告警 (时钟树异常时第一现场可判)。 */
static void eco_pm_apply(int freq_mhz, bool quiet)
{
    esp_pm_config_t pm = {
        .max_freq_mhz = freq_mhz,
        .min_freq_mhz = freq_mhz,
        .light_sleep_enable = false,   /* 不睡: UART 常听零丢帧, PING 10ms 应答契约保持 */
    };
    esp_err_t err = esp_pm_configure(&pm);
    int now_mhz = esp_clk_cpu_freq() / 1000000;
    if (err != ESP_OK || now_mhz != freq_mhz) {
        H500_LOGW(LOG_APP, "[ECO] cpu freq set %dMHz: err=%d readback=%dMHz (MISMATCH)",
                  freq_mhz, (int)err, now_mhz);
    } else if (!quiet) {
        H500_LOGI(LOG_APP, "[ECO] cpu freq set %dMHz ok (readback=%dMHz)",
                  freq_mhz, now_mhz);
    }
}

/* [DSCNN-ECOBOOST-0929] ECO 门控 max=min=80MHz 是配置天花板, PM 锁
 * (CPU_FREQ_MAX) 顶不过 esp_pm_configure 上限 — ECO 下 AI 推理实测
 * 1.6s/窗不可用。策略层接口: AI 推理突发期临时全速 (240/240, 静默),
 * 结束恢复当前策略频率 (门控=80 / 非门控=240)。boost 期间的策略变更
 * (enter/exit) 只记目标不施用, boost off 统一恢复 — 顺序竞态封闭。
 * 调用方: ai_infer 任务, 每 0.48s 突发一对; 功耗影响=ECO 占空损失
 * ~1/3 (E3/HIL 议题, 台账 [DSCNN-PMLOCK-0929] 登记)。 */
static volatile bool s_pm_boost = false;
static int           s_pm_target = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
static portMUX_TYPE  s_pm_mux = portMUX_INITIALIZER_UNLOCKED;

static void eco_pm_set(int freq_mhz)
{
    /* 策略变更 (ECO enter/exit): 记目标; boost 中挂起待恢复 */
    taskENTER_CRITICAL(&s_pm_mux);
    s_pm_target = freq_mhz;
    bool boosted = s_pm_boost;
    taskEXIT_CRITICAL(&s_pm_mux);
    if (!boosted) eco_pm_apply(freq_mhz, false);
}

void h500_eco_pm_boost(bool on)
{
    int apply = 0;   /* 0=无动作; >0=要应用的频率 */
    taskENTER_CRITICAL(&s_pm_mux);
    if (on && !s_pm_boost) {
        s_pm_boost = true;
        apply = CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ;
    } else if (!on && s_pm_boost) {
        s_pm_boost = false;
        apply = s_pm_target;
    }
    taskEXIT_CRITICAL(&s_pm_mux);
    if (apply) eco_pm_apply(apply, true);
}
#else
static void eco_pm_apply(int freq_mhz, bool quiet) { (void)freq_mhz; (void)quiet; }
static void eco_pm_set(int freq_mhz) { (void)freq_mhz; }
void h500_eco_pm_boost(bool on) { (void)on; }
#endif

static bool eco_eligible_state(void)
{
    switch (h500_device_get_state()) {
        case H500_STATE_ID_WAIT:
        case H500_STATE_ID_READY:
        case H500_STATE_IDLE:
        case H500_STATE_ECO_PENDING:
            return true;   /* 设计方案 §3: ECO_LISTEN 态集 */
        default:
            return false;  /* ACTIVE_CALL / OTA / DIAG / ERROR / INIT */
    }
}

static void eco_enter(void)
{
    if (s_gated) return;
    s_gated = true;

    /* 序 1: 功放挂起 — [WAKE-0926j] 规格 §6.1 关断序 (零帧→MUTE→SD 低) 且
     * 同步 audio_service 的 s_amp_on 影子。原直落 h500_amp_enable(false)
     * 影子失同步: 唤醒后首会话误走热路径, 冷使能失去静音覆盖。 */
    s_amp_was_on = h500_amp_get();
    h500_audio_amp_suspend();

    /* 序 2: WiFi 停 (OTA-only 外设; h500_wifi_stop 幂等, OTA 流程重启)。 */
    (void)h500_wifi_stop();

    /* [LED-KEEP-1014] Keep the LED1 (GPIO47) state set at boot. ECO must
     * not extinguish the board status indicator after its 30s idle delay.
     * LED2 still follows 24V_OUT; event/call LEDs retain their own control.
     * Explicit SET_OUTPUT commands can still change LED1 intentionally. */

    /* 序 4: I2S1 输出停 (DL 通道; 首次 write 自动重启, 已停时幂等)。 */
    (void)h500_i2s_output_stop();

    /* 序 5 [ECO-E2-0916]: 5V/12V OUT 拉低 (v1.5.4 §6.1 OFF 清单, E1 漏项)。
     * 影子恢复同 amp 模式; 门控期 SET_OUTPUT latch 语义与 amp 相同
     * (ECO 语义优先, 唤醒/ACTIVE 恢复)。 */
    s_pwr12v_was_on = h500_pwr_12v_out_get();
    s_pwr5v_was_on  = h500_pwr_5v_out_get();
    h500_pwr_12v_out(false);
    h500_pwr_5v_out(false);

    /* 序 6 [ECO-E2-0916]: CPU 降频 (不睡)。S3 降 CPU 频率不动 80MHz APB,
     * UART/I2S0 mic 常采/ADC 轮询全速继续 —— §6.1 保持清单不受影响。 */
    eco_pm_set(CONFIG_H500_ECO_CPU_FREQ_MHZ);

    /* [STACK-STATS-0916] 门控场景水位 (空闲稳态基线)。
     * [STACK-QUIET-0920] 基线已采完, 高频挂点收进 LOG_PROBES (默认关),
     * boot60s 保留为长期抽样点 — 详见 h500_app.c 同标注释 */
#ifdef CONFIG_H500_LOG_PROBES
    h500_stack_stats_dump("eco_enter");
#endif
    H500_LOGI(LOG_APP, "[ECO] enter gating (state=%s amp_was=%d freq=%dMHz)",
              h500_device_state_str(), s_amp_was_on ? 1 : 0,
              CONFIG_H500_ECO_CPU_FREQ_MHZ);
}

static void eco_exit(void)
{
    if (!s_gated) return;
    s_gated = false;

    /* amp 恢复门控前状态 (SET_OUTPUT latch 语义); 仅 GPIO/幂等外设操作,
     * set_state 可能来自定时器/协议上下文, 不能在此碰 WiFi 等阻塞 API。
     * LED 由纪律重推导, WiFi 由 OTA 流程 —— 均不恢复。
     * [I2S-PREARM-0916] I2S1 输出通道在 exit 时主动预启 (幂等): 门控期
     * eco_enter 停了通道, 首帧到达才懒重启的话——驱动先报
     * E "channel is not enabled" 再走 HAL 自动重启, 首帧在等待中老化
     * >100ms 被 late 丢 + PLC 补 20ms 豁口 (0916b 长闲置→门控→来电实测)。
     * 预启后首帧即写即播。start() 内部已处理"已启用"幂等。 */
    h500_i2s_output_start();
    /* [ECO-AMP-SESSION-0927d] 打进 ECO 节点场景: AUDIO.OPEN 的 set_session 已
     * 冷使能功放 (WAKE-0926j 使能@OPEN, 先于本 exit 执行), 而 s_amp_was_on
     * 是门控 30+s 前的快照 — 会话尾 flush 关断后才进 ECO, 该影子恒 false →
     * 按影子恢复会把活动会话刚使能的功放拉回关断 (节点 DL 无声 +
     * audio_service s_amp_on 影子失同步)。
     * [AMPDIR-0927e] 收紧为"仅 DL 方向会话"才强制恢复: 0927d 首版判据是
     * "任意活动会话" — 纯录音 UL-only (dir=0x02) 会话也被强开功放 = 无音频
     * 可放白耗电 + 功放/电源轨开关噪声耦合 PDM mic = 录音莎莎回归
     * ([AMP-DATA-0921] 同源, 台架 0927d 实测)。UL-only 维持影子语义 (恒关)。 */
    {
        bool call_dl_active = ((h500_audio_get_direction() & 0x01u) != 0);
        h500_amp_enable(call_dl_active ? true : s_amp_was_on);
    }
    s_amp_was_on = false;

    /* [ECO-E2-0916] 逆序恢复: CPU 全速先行 (aec 5.2ms/20ms 预算需 240MHz),
     * 5V/12V OUT 按门控前影子恢复。 */
    eco_pm_set(CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
    h500_pwr_12v_out(s_pwr12v_was_on);
    h500_pwr_5v_out(s_pwr5v_was_on);
    s_pwr12v_was_on = false;
    s_pwr5v_was_on = false;

    H500_LOGI(LOG_APP, "[ECO] exit gating -> ACTIVE");
}

void h500_eco_init(void)
{
#ifdef CONFIG_H500_ENABLE_ECO
    s_last_activity_us = esp_timer_get_time();
    H500_LOGI(LOG_APP, "[ECO] E1+E2 armed, enter_delay=%dms eco_freq=%dMHz pm=%d",
              CONFIG_H500_ECO_ENTER_DELAY_MS, CONFIG_H500_ECO_CPU_FREQ_MHZ,
#ifdef H500_ECO_PM
              1
#else
              0
#endif
    );
#else
    H500_LOGI(LOG_APP, "[ECO] disabled (CONFIG_H500_ENABLE_ECO=n)");
#endif
}

void h500_eco_notify_activity(void)
{
#ifdef CONFIG_H500_ENABLE_ECO
    s_last_activity_us = esp_timer_get_time();
#endif
}

void h500_eco_on_state_change(void)
{
#ifdef CONFIG_H500_ENABLE_ECO
    s_last_activity_us = esp_timer_get_time();
    if (!eco_eligible_state()) {
        eco_exit();   /* 迁入 ACTIVE: 立即退出 */
    }
#endif
}

void h500_eco_hold(bool on)
{
#ifdef CONFIG_H500_ENABLE_ECO
    if (on == s_hold) return;
    s_hold = on;
    if (on) {
        eco_exit();   /* 已门控则立即退出 (OTA 不能被掐 WiFi/amp) */
    } else {
        s_last_activity_us = esp_timer_get_time();  /* 释放后重起空闲窗 */
    }
#endif
}

void h500_eco_periodic(void)
{
#ifdef CONFIG_H500_ENABLE_ECO
    if (s_gated || s_hold || !eco_eligible_state()) return;
    int64_t idle_us = esp_timer_get_time() - s_last_activity_us;
    if (idle_us >= (int64_t)CONFIG_H500_ECO_ENTER_DELAY_MS * 1000) {
        eco_enter();  /* 仅 main_loop 上下文进入: WiFi stop 等阻塞调用安全 */
    }
#endif
}

bool h500_eco_is_gated(void)
{
#ifdef CONFIG_H500_ENABLE_ECO
    return s_gated;
#else
    return false;
#endif
}
