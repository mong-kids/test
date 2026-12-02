/**
 * @file h5xx_config.h
 * @brief H-500 Global Configuration — Pin Definitions, Constants, Parameters
 *
 * This file contains all hardware pin mappings, protocol constants,
 * and compile-time tuning parameters for the H-500 terminal board.
 *
 * ⚠️  Pin Constraints (MUST follow per h500项目讨论1.md §2.1.6):
 *    - GPIO0/45/46: NEVER use as input pins (Strapping Pins)
 *    - GPIO4:      24V bus ADC VOLT_IN_ADC = ADC1_CH3 (ADC1 only: ADC2 与 WiFi 冲突)
 *    - GPIO26-32:  Reserved for Flash/PSRAM (do NOT use externally)
 */

#ifndef H5XX_CONFIG_H
#define H5XX_CONFIG_H

#include "sdkconfig.h"
#include "driver/gpio.h"
#include "driver/i2s.h"
#include "driver/uart.h"
#include "driver/adc.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ============================================================
 *  L1 Protocol Compile-time Contract
 *  （H500-PTI-004 v0.1 S04 第 0 节，main daemon / ESP firmware /
 *   simulator / 测试机共用，禁止 Kconfig 覆盖）
 * ============================================================ */
#define H500_PROTO_VERSION       0x01u   /* 帧版本号，接收方不匹配则 silent drop（REQ-001） */
#define H500_BAUD_DEFAULT        230400u /* 默认波特率（REQ-009）；115200 仅 service 降级 */
#define H500_BAUD_SERVICE        115200u /* service / 维护降级波特率（非默认） */
#define H500_HEADER_BYTES        10u     /* 帧头：VERSION+FLAGS+DST+SRC+SEQ(2)+TYPE+SUBTYPE+LEN(2) */
#define H500_CRC_BYTES           2u      /* CRC-16/CCITT-FALSE 校验域 */
#define H500_MAX_PAYLOAD         1024u   /* payload 上限 */
#define H500_MAX_DECODED         1036u   /* 解码帧上限 = HEADER(10) + PAYLOAD(1024) + CRC(2) */
#define H500_MAX_COBS            1041u   /* COBS 编码后上限（MAX_DECODED + ceil(n/254)） */
#define H500_MAX_WIRE            1042u   /* 线缆字节上限 = COBS + 0x00 delimiter */
#define H500_AUDIO_PAYLOAD       170u    /* AUDIO.DATA payload（REQ-008/013） */
#define H500_AUDIO_MAX_WIRE      184u    /* 音频帧线缆上限 */
#define H500_EVENT_MAX_PAYLOAD   18u     /* EVENT payload 上限 */

/* ============================================================
 *  GPIO / Pin Assignments  (H-500 Terminal Board v1.0)
 * ============================================================ */

/* ---- GPIO / Inputs ---- */
#define H500_GPIO_BUTTON          GPIO_NUM_14   /* BOOT button, Falling-edge ISR, PU */
#define H500_GPIO_ID_IN           GPIO_NUM_40   /* Daisy-chain ID input, Rising-edge ISR, PD */
/* [TAMPER 2026-08-31] 防拆开关 EVENT.TAMPER (02/03) 触发引脚 —— 硬件未实装,
 *   GPIO 编号未定, 暂不定义。实装后在此定义 H500_GPIO_TAMPER 并在
 *   h500_app.c 挂 falling-edge ISR 调 h500_device_event_tamper(id, 1/0)。
 *   命令链路（发送 API + pending 重试 + 主机 CONFIRM/去重）已全部就绪。 */

/* ---- GPIO / Outputs ---- */
#define H500_GPIO_LED1            GPIO_NUM_47   /* Status LED */
#define H500_GPIO_LED2            GPIO_NUM_48   /* Call LED */
#define H500_GPIO_LED3            GPIO_NUM_39   /* Call LED */
#define H500_GPIO_LEDBLINK        GPIO_NUM_42   /* Call LED */
#define H500_GPIO_AMP_SD          GPIO_NUM_21   /* HT517 功放 EN, Active-High(高=使能). ⚠️回读恒0疑似引脚指错, 需核对原理图 */
#define H500_GPIO_AMP_MUTE        GPIO_NUM_3    /* [MUTE-GATE-0926d] TPA3116 MUTE (pin12, 飞线 IO3/TP1→R97 上端), Active-High(高=输出 hi-Z 静音). ⚠️IO3=strap 脚(JTAG 源选择), 复位期被 R97 100K 下拉+内部上拉分压≈2.3V, 只影响 JTAG 调试源(生产 eFuse 禁用), 串口 UART0 不受影响 */
#define H500_GPIO_24V_OUT         GPIO_NUM_38   /* 24V output enable (optional) */
#define H500_GPIO_12V_OUT         GPIO_NUM_12   /* 12V output enable (optional) */
#define H500_GPIO_5V_OUT          GPIO_NUM_13   /* 5V output enable (optional) */
#define H500_GPIO_ID_OUT          GPIO_NUM_41   /* Daisy-chain ID output, Active High */
#define H500_GPIO_TERM_EN         GPIO_NUM_11   /* 120Ω Terminator enable, Active High, PD default */
#define H500_GPIO_MIC_VCC         GPIO_NUM_9   /* 120Ω Terminator enable, Active High, PD default */

/* ---- I2S0 (MIC Input) — Digital MEMS Mic (PDM RX mode) ----
 * 注意: PDM 麦克风与 STD 麦克风接线不同!
 *   - PDM 只需要 CLK(主机输出) + DATA(输入), 没有 WS/LRCLK, 也不需要 MCLK。
 *   - 配置必须使用 i2s_pdm_rx_config_t + i2s_channel_init_pdm_rx_mode,
 *     不能用 i2s_std_config_t (STD 模式收 PDM 麦会完全收不到数据)。
 *   - 参考正常工作的 demo: 01_led/main/audio_rec_play.c::init_pdm_mic()。
 * 复用原板子 GPIO 映射: GPIO5 -> PDM CLK, GPIO7 -> PDM DATA。 */
#define H500_I2S_INPUT_NUM        I2S_NUM_0
#define H500_I2S_INPUT_PDM_CLK    GPIO_NUM_6   /* PDM CLK output (host master) */
#define H500_I2S_INPUT_PDM_DIN    GPIO_NUM_7   /* PDM DATA input */

/* ---- I2S1 (SPK Output) — MAX98357A/HT517 Class-D Amplifier ---- */
#define H500_I2S_OUTPUT_NUM       I2S_NUM_1
#define H500_I2S_OUTPUT_BCLK      GPIO_NUM_15  /* I2S1 BCLK output */
#define H500_I2S_OUTPUT_WS        GPIO_NUM_16  /* I2S1 WS output */
#define H500_I2S_OUTPUT_DOUT      GPIO_NUM_17  /* I2S1 SDATA output */
/* HT517/MAX98357A use their own PLL and do NOT need MCLK.
 * Use I2S_GPIO_UNUSED (NOT GPIO_NUM_NC) so the I2S driver cleanly skips the
 * MCLK pin — GPIO_NUM_NC (-1) is mishandled by some IDF versions and breaks
 * the clock tree (channel reports enabled but write fails with not-enabled).
 * Reference: working demo audio_rec_play.c uses I2S_GPIO_UNUSED. */
#define H500_I2S_OUTPUT_MCLK      I2S_GPIO_UNUSED

/* ---- UART1 (RS-422) — SP3491EN-L Transceiver ---- */
#define H500_UART_NUM             UART_NUM_1
#define H500_UART_TX_PIN          GPIO_NUM_43
#define H500_UART_RX_PIN          GPIO_NUM_44
#define H500_UART_DE_PIN          GPIO_NUM_10

/* ---- ADC1 — 5V / 12V / 24V Rail Voltage Monitors ----
 * Both rails are sampled by ADC1. ESP32-S3 ADC1 channel ↔ GPIO mapping is
 * FIXED by hardware (no software routing), so the channel alone selects the pin:
 *   ADC1_CH0 = GPIO1,  ADC1_CH1 = GPIO2,  ADC1_CH2 = GPIO3,  ADC1_CH3 = GPIO4 ...
 * (see TRM "ADC" chapter). ESP32-S3 ADC attenuation is a discrete 2-bit switch
 * with only 4 valid levels (TRM§39.3.5): 0/2.5/6/12 dB → k=100/75/50/25%.
 * 5V/12V dividers bring the pin voltage to ~1V (see DIV_NUM/DIV_DEN below),
 * which is fully covered by 0 dB (full scale = Vref 1100mV) → best 12-bit accuracy.
 * NOTE: H500_ADC_ATTEN is the shared default for 5V/12V (DB_0, best accuracy);
 * the 24V channel overrides it per-rail via g_rail_cfg[].atten = DB_12 — 26.4V
 * 经分压后 ≈1.185V, 超 DB_0 满幅(1.1V)。[PWR-24V-0920] 24V 通道已实装。
 */
#define H500_ADC_UNIT             ADC_UNIT_1
#define H500_ADC_ATTEN            ADC_ATTEN_DB_0
#define H500_ADC_BITWIDTH         ADC_BITWIDTH_12

/* [SPKFB-ENV-0904] GPIO8 = ADC1_CH7: 客户硬件喇叭反馈电路(原理图 R92/C50/D8/
 *   R101/C51/R102)为 D8(SK310) 半波整流 + C51/R102 RC 保持——输出是音频的
 *   包络直流电平(充电 τ≈10ms/放电 τ≈15ms), 只反映响度不保留波形/相位。
 *   用途: 播放存在/响度普通检测(oneshot 按需采样, 无 DMA 无任务)。
 *   ⚠ 不能作 AEC 波形参考(整流已物理丢失波形信息)——AEC 用数字参考。
 *   衰减: 包络幅度≈Vpeak-0.3V 可达数伏 → DB_12 宽量程; oneshot 逐通道衰减
 *   独立设置, 与电压通道(DB_0, 最佳精度)互不影响。 */
#define H500_ADC_SPKFB_CHANNEL     ADC_CHANNEL_7    /* GPIO8 = ADC1_CH7 */
#define H500_ADC_SPKFB_ATTEN       ADC_ATTEN_DB_12  /* 包络可至数伏, 宽量程 */
#define H500_ADC_SPKFB_FS_MV       3100             /* DB_12 满幅近似 mV(raw 回退换算) */

/* 5V rail monitor: GPIO1 = ADC1_CH0
 * Divider R = (R12 + R14) / R14 = (10K + 2.4K) / 2.4K ≈ 5.1667.
 * Expressed as fixed-point numerator/denominator to avoid integer rounding error. */
#define H500_ADC_5V_CHANNEL       ADC_CHANNEL_0   /* GPIO1 = ADC1_CH0 */
#define H500_ADC_5V_DIV_NUM       517             /* (10000 + 2400) / 2400 = 5.1667 → ×517/100 */
#define H500_ADC_5V_DIV_DEN       100
#define H500_ADC_5V_NOMINAL_MV    5000            /* nominal rail voltage for threshold centering */

/* 12V rail monitor: GPIO2 = ADC1_CH1
 * Divider R = (R24 + R25) / R25 = (10K + 910R) / 910R ≈ 11.989 → 12.0. */
#define H500_ADC_12V_CHANNEL      ADC_CHANNEL_1   /* GPIO2 = ADC1_CH1 */
#define H500_ADC_12V_DIV_NUM      1200
#define H500_ADC_12V_DIV_DEN      100             /* 12.0 */
#define H500_ADC_12V_NOMINAL_MV   12000           /* nominal rail voltage for threshold centering */

/* 24V bus monitor [PWR-24V-0920]: GPIO4 = ADC1_CH3, net VOLT_IN_ADC.
 * 原理图: IN_24V → R36 100K(1%) → 节点 → R38 4.7K(1%) → GND;
 *         R37 1K + C21 0.1uF RC 滤波 → ADC 脚; D4 ESD5D005TA 钳位。
 * Divider R = (R36 + R38) / R38 = (100K + 4.7K) / 4.7K ≈ 22.2766 → ×2228/100。
 * 24V@pin ≈ 1.077V, OV 上限 26.4V@pin ≈ 1.185V → 必须用 DB_12(见上 NOTE)。
 * ⚠ REQ-019 记载 "v_bus = v_adc × 11.0(10:1 分压)" 与原理图不符, 以原理图为准。
 * 阈值取 REQ-019 受控值(OV 26.4V / 迟滞 0.5V); UV 阈值 Kconfig 可配
 * (默认 21600=REQ-019; 12V 台架调试经 sdkconfig 临时下调 [PWR-24V-0920b])。 */
#define H500_ADC_24V_CHANNEL      ADC_CHANNEL_3   /* GPIO4 = ADC1_CH3 */
#define H500_ADC_24V_ATTEN        ADC_ATTEN_DB_12
#define H500_ADC_24V_DIV_NUM      2228            /* (100K + 4.7K) / 4.7K = 22.2766 */
#define H500_ADC_24V_DIV_DEN      100
#define H500_ADC_24V_NOMINAL_MV   24000
#define H500_ADC_24V_UV_MV        CONFIG_H500_ADC_24V_UV_MV /* REQ-019 默认 21600 */
#define H500_ADC_24V_OV_MV        26400           /* REQ-019: OV > 26.4V */
#define H500_ADC_24V_HYST_MV      500             /* REQ-019: 迟滞 0.5V */

/* ============================================================
 *  I2S Audio Configuration
 * ============================================================ */
#define H500_I2S_DMA_DESC_NUM     8
/* [I2S-SPEC-32SLOT-0903] 下行(I2S1 spk) DMA: 规约物理层 48k/2×32-bit slot/Philips,
 *   每帧(1 sample × 2 slot) 8B → 480 帧 = 3840B/desc (≤4092 上限, 32B 缓存行对齐)。
 *   8 desc × 480 = 80ms 播放缓冲(旧 16-bit mono 时 170ms); 突发容忍改由
 *   ringbuf(120ms)+prefill(80ms) 承担, 总弹性 ~200ms 仍 ≥ 规约 max jitter 100ms。
 *   若实测 underrun 可增 desc 数(每 +1 desc = +3.84KB DMA 内存)。 */
#define H500_I2S_DMA_FRAME_NUM    480
/* [上行无拼接-0820] 上行(I2S0 mic) DMA 设为 640 stereo pairs:
 *   [PDM-CLK-32K-0821] 采样率从 48k 改 32k, PDM_CLK 从 3.072MHz 降到 2.048MHz 降底噪。
 *   640 ÷ 2(降采样比 32k/16k) = 320 = PCM_16K_SAMPLES (1 ADPCM 帧)
 *   => 1 次 DMA = 1 个 ADPCM 帧, 无需拼接。
 *   640/32000 = 20ms, 与 ADPCM 帧时长一致, 1:1 对齐。
 *   下行保持 1024 不变(PCM_PLAY_CHUNK=480, 1024 是 480 的约数对齐兼容)。 */
#define H500_I2S_INPUT_DMA_FRAME_NUM  960         /* 20ms stereo PCM at 48kHz */

/* ============================================================
 *  RS-422 Protocol Constants
 *  （L1 REQ-005 地址空间 / REQ-009 UART 配置；buffer/baud 固化为 L1 受控值，
 *   不再依赖 Kconfig，禁止 menuconfig 覆盖）
 * ============================================================ */
#define H500_UART_RX_BUF          2048u   /* L1 REQ-009: RX ring buffer 2048B */
#define H500_UART_TX_BUF          1024u   /* L1 REQ-009: TX buffer 1024B */
#define H500_UART_DEF_BAUD        H500_BAUD_DEFAULT   /* 230400 默认（L1 REQ-009） */
#define H500_UART_EVENT_QDEPTH    20

/* 地址空间（L1 REQ-005 / S04 第 4 节）：
 *   MAIN=0x00（主机 RK3568），NODE_01..16=0x01..0x10，
 *   RESERVED=0x11..0xFD，UNASSIGNED=0xFE（未分配/未注册），
 *   BROADCAST=0xFF（广播）。
 * ⚠️ legacy BROADCAST=0x00 已废弃（与 MAIN 冲突），现固化为 L1 值。 */
#define H500_ADDR_MAIN            0x00
#define H500_NODE_ID_MIN          0x01
#define H500_NODE_ID_MAX          0x10
#define H500_ADDR_UNASSIGNED      0xFE
#define H500_ADDR_BROADCAST       0xFF
#define H500_NODE_ID_INVALID      0xFE   /* 同 UNASSIGNED，未分配 */

/* ============================================================
 *  Audio / ADPCM Constants
 * ============================================================ */
#define H500_ADPCM_SAMPLE_RATE    CONFIG_H500_AUDIO_CODEC_SAMPLE_RATE
#define H500_ADPCM_CHANNELS       1
#define H500_ADPCM_FRAME_MS       CONFIG_H500_AUDIO_FRAME_MS
#define H500_ADPCM_FRAME_SAMPLES  ((H500_ADPCM_SAMPLE_RATE * H500_ADPCM_FRAME_MS) / 1000)
#define H500_ADPCM_FRAME_BYTES    (H500_ADPCM_FRAME_SAMPLES / 2)  /* 4:1 compression */

#define H500_I2S_INPUT_RATE       CONFIG_H500_AUDIO_INPUT_SAMPLE_RATE
#define H500_I2S_OUTPUT_RATE      CONFIG_H500_AUDIO_OUTPUT_SAMPLE_RATE
#define H500_RESAMPLE_RATIO       (H500_I2S_INPUT_RATE / H500_ADPCM_SAMPLE_RATE)  /* 32k/16k = 2 */

/* ============================================================
 *  Thread / Task Default Priorities
 * ============================================================ */
#define H500_TASK_PRIO_AUDIO_IN   16   /* core 1: input + ai_infer
                                        * [PRIO-FIX-APPLIED 0911] 14→16 落实 (见下 0828 分析):
                                        * UL 编码(ADPCM+resample)实时性优先, output 被偶尔抢占
                                        * 不影响播放 (DMA 170ms + ringbuf 80ms 缓冲吸收);
                                        * 旧值 14 时 output 忙会挤压 input → UL 编码延迟 → 丢包 4~28%。 */
#define H500_TASK_PRIO_AUDIO_OUT  15   /* core 1: DL 解码 + I2S1 播放。
                                        * output 阻塞在 i2s_channel_write 时让出 CPU 给 input, 不饿死。
                                        * 必须与 INPUT 同 core: 若放 core 0, prio 14 > rs422_rx(7) 会
                                        * 抢占 rs422_rx → ring buffer 溢出 → 帧错位 → "RX bad LEN" 暴增。 */
/* [GRANT-MODEL-0823] 翻转触发模型后, TX 必须 > RX:
 *   grant 到达 → on_grant_ul → wakeup_tx_task(notify) → tx_task 应立即抢占 rx_task 发送
 *   若 TX < RX: rx_task 批量 dispatch 50 个 grant 时 tx_task 完全没机会运行
 *   → 50 个 grant 全过期 → 全丢。TX(13) > RX(12) > MAIN(3)。
 *   保持 < AUDIO_OUT(15): 避免抢占 I2S 输出时序。
 *   [NOTIFY-FIX-0823] tx_task 内循环消费所有 pending notify, 避免批量 grant 丢失。 */
#define H500_TASK_PRIO_RS422_TX   13
#define H500_TASK_PRIO_RS422_RX   12
/* [EVT-TX-TASK 2026-09-02] 事件 UL 发送专职任务 (device_mgr.c):
 * 定时器回调(Tmr Svc/esp_timer)只 kick, h500_rs422_send 在本任务执行。
 * 必须低于 RX(12): 事件帧非实时, 不得抢占音频 grant 消费;
 * 高于 MAIN_LOOP(3): 事件重试(at-least-once)不被状态机饿死。 */
#define H500_TASK_PRIO_EVT_TX     11
#define H500_TASK_PRIO_MAIN_LOOP  10  /* [PRIO-0915] 3→10: 调度文"优先级隔离";
                                       * ECO 判定/OTA 超时/延时调度(announce ms 级)
                                       * 不应被低优先级长活阻塞; 仍低于 evt_tx(11)/
                                       * rs422(12,13)/audio(15,16), 500ms 事件窗阻塞
                                       * 不饿 idle(TWDT 监控) */
#define H500_TASK_PRIO_AI_INFER   2
#define H500_TASK_PRIO_OTA_WORK   1
#define H500_TASK_PRIO_WIFI_OTA   1

/* ============================================================
 *  NVS Keys
 * ============================================================ */
#define H500_NVS_NS               "h500"
#define H500_NVS_KEY_NODE_ID      "node_id"     /* legacy, 单拷贝无 CRC */
#define H500_NVS_KEY_NODE_ID_A    "nid_a"       /* dual-copy A: {node_id, crc8} blob */
#define H500_NVS_KEY_NODE_ID_B    "nid_b"       /* dual-copy B: {node_id, crc8} blob */
#define H500_NVS_KEY_LOCATION     "loc_id"      /* [LOC-ID-0915] S04:164 assign_id location_id16 */
#define H500_NVS_KEY_VOLUME       "volume"
#define H500_NVS_KEY_BAUD_RATE    "baud_rate"
#define H500_NVS_KEY_AEC_EN       "aec_en"
#define H500_NVS_KEY_AI_EN        "ai_en"
#define H500_NVS_KEY_CALL_CNT     "call_cnt"
#define H500_NVS_KEY_ERR_CNT      "err_cnt"
#define H500_NVS_KEY_WIFI_SSID    "wifi_ssid"
#define H500_NVS_KEY_WIFI_PASS    "wifi_pass"
#define H500_NVS_KEY_WIFI_OTA_URL "wifi_ota_url"
#define H500_NVS_KEY_CFG_A        "cfg_a"       /* config bank A: {gen,volume,aec,ai,rsv,crc32} blob */
#define H500_NVS_KEY_CFG_B        "cfg_b"       /* config bank B (双 bank 轮换, config_mgr) */
#define H500_NVS_KEY_EVTQ_A       "evtq_a"      /* [ZERLOSS-0910] 事件队列双区 A (device_mgr) */
#define H500_NVS_KEY_EVTQ_B       "evtq_b"      /* [ZERLOSS-0910] 事件队列双区 B (device_mgr) */

/* ============================================================
 *  Default Values
 * ============================================================ */
#define H500_DEFAULT_VOLUME       CONFIG_H500_AUDIO_DEFAULT_VOLUME
#define H500_DEFAULT_AEC_EN       0
#define H500_DEFAULT_AI_EN        0

/* ============================================================
 *  Voltage Thresholds — expressed as % offset from each rail's
 *  nominal voltage (CONFIG_H500_VOLTAGE_UV_PCT / _OV_PCT / _HYST_PCT).
 *  Actual mV thresholds are computed per-rail in h500_adc_hal.c.
 * ============================================================ */
#define H500_VOLTAGE_UV_PCT       CONFIG_H500_VOLTAGE_UV_PCT
#define H500_VOLTAGE_OV_PCT       CONFIG_H500_VOLTAGE_OV_PCT
#define H500_VOLTAGE_HYST_PCT     CONFIG_H500_VOLTAGE_HYST_PCT

/* ============================================================
 *  Helper Macros
 * ============================================================ */
#define H500_ARRAY_SIZE(a)        (sizeof(a) / sizeof((a)[0]))
#define H500_UNUSED(x)            ((void)(x))
#define H500_IN                   IRAM_ATTR
#define H500_ISR                  IRAM_ATTR

#ifdef __cplusplus
}
#endif

#endif /* H5XX_CONFIG_H */
