/**
 * @file    app_node.c
 * @brief   Digital Canary - SENSOR NODE application (FreeRTOS + LwIP).
 *
 * Tasks / timers (highest priority first):
 *
 *  ISR  EXTI (DO pins)  : fast-path alarm. Drives LED+buzzer directly,
 *                         masks its own EXTI line (storm protection),
 *                         notifies AlarmTask.               < 2 us
 *  ISR  ADC DMA half/full: notifies SensorTask (20 Hz)
 *  AlarmTask      (High)        : DO events, ACK button, re-arm EXTI
 *  SensorTask     (AboveNormal) : average, filter, convert, FSMs     ~200 us
 *  CommsTxTask    (Normal)      : DATA packet every 500 ms or on change
 *  CommsRxTask    (Normal)      : hub ACK / silence commands (blocks in netconn_recv)
 *  CliTask        (BelowNormal) : serial test console
 *  uart_tx        (Low)         : console output
 *  Timer daemon   : output patterns (100 ms), warm-up, watchdog supervisor,
 *                   heartbeat (500 ms), hub-lost timeout, EXTI re-arm
 *
 * Nothing polls and nothing busy-waits: every task blocks on a
 * notification, a stream buffer or netconn_recv until an interrupt (or a
 * timer, itself driven by the SysTick interrupt) wakes it.
 */
#include "app_node.h"
#include "node_pins.h"
#include "canary_config.h"
#include "gas_model.h"
#include "alarm_fsm.h"
#include "protocol.h"
#include "cli.h"
#include "uart_io.h"
#include "board_util.h"
#include "mq7_heater.h"

#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "semphr.h"

#include "lwip/api.h"
#include "lwip/ip_addr.h"

#include <string.h>
#include <stdio.h>

/* ---- CubeMX-generated handles (defined in main.c) ---- */
extern ADC_HandleTypeDef  hadc1;
extern TIM_HandleTypeDef  htim2;
extern UART_HandleTypeDef huart3;
extern IWDG_HandleTypeDef hiwdg;

/* ---- notification bits ---- */
/* SensorTask */
#define EV_ADC_HALF      (1u << 0)
#define EV_ADC_FULL      (1u << 1)
#define EV_WARMUP_DONE   (1u << 2)
#define EV_CAL_START     (1u << 3)
/* AlarmTask: bits 0..3 = DO channel 0..3 */
#define EV_DO_MASK       0x0Fu
#define EV_BUTTON        (1u << 4)
#define EV_ACK_REMOTE    (1u << 5)
/* CommsTxTask */
#define EV_TX_HEARTBEAT  (1u << 0)
#define EV_TX_NOW        (1u << 1)
#define EV_TX_BADPKT     (1u << 2)

/* watchdog check-in bits */
#define WDG_SENSOR       (1u << 0)
#define WDG_COMMS        (1u << 1)

#define CAL_BLOCKS       40u      /* 2 s of clean-air samples */

/* ---- ADC DMA buffer: interleaved [ch0 ch1 ch0 ch1 ...] ---- */
#define ADC_BUF_LEN      (CANARY_NUM_CH * ADC_SEQ_PER_HALF * 2u)   /* 40 samples */
/* 32-byte aligned and padded to whole cache lines in case D-cache is on */
static uint16_t s_adc_buf[(ADC_BUF_LEN + 15u) & ~15u] __attribute__((aligned(32)));

/* ---- task handles ---- */
static TaskHandle_t s_sensor_task, s_alarm_task, s_tx_task, s_rx_task, s_cli_task;
static TimerHandle_t s_warmup_tmr, s_rearm_tmr, s_hub_lost_tmr;
#if MQ7_HEATER_CYCLE
static TimerHandle_t s_mq7_tmr, s_mq7_pwm_tmr;
#endif

/* ---- state shared between tasks (protected by s_lock) ---- */
typedef struct {
    channel_rt_t rt[CANARY_NUM_CH];
    ch_fsm_t     chf[CANARY_NUM_CH];
    ch_state_t   chs[CANARY_NUM_CH];
    bool         injected[CANARY_NUM_CH];
    uint16_t     inject_ppm[CANARY_NUM_CH];
    bool         do_active[CANARY_NUM_CH];
    sys_fsm_t    sys;
    uint32_t     cal_blocks_left;
    bool         cal_all;             /* calibrate every channel, not only R0 == 0 */
} node_state_t;

static node_state_t      s_st;
static SemaphoreHandle_t s_lock;

/* ---- ISR <-> task shared flags (single-word, written atomically) ---- */
static volatile bool     s_fastpath_armed;   /* false during warm-up */
static volatile uint8_t  s_do_latched;       /* set by ISR, cleared by SensorTask */
static volatile uint8_t  s_do_masked;        /* EXTI lines currently masked */
static volatile outputs_t s_outputs = { PAT_SLOW_BLINK, PAT_OFF };
static volatile bool     s_alarm_state;      /* sys in ALARM (for output override) */
static volatile bool     s_hub_lost = true;
static volatile bool     s_hang;
static bool               s_watch;          /* live readings on (CLI task only) */
#if !CANARY_LITE
static volatile uint8_t  s_badpkt_kind;
#endif

/* ---- statistics ---- */
typedef struct {
    uint32_t sensor_max_us, sensor_last_us, sensor_overruns, sensor_late;
    uint32_t adc_errors, do_events, do_storm_masks;
    uint32_t tx_ok, tx_err, rx_ok, rx_err[PROTO_ERR_COUNT], rx_oversize;
    uint32_t button_presses;
} node_stats_t;
static node_stats_t s_stats;
static volatile bool s_timing_flag;

static reset_cause_t s_reset_cause;
static uint16_t      s_tx_seq;

/* DO pin table */
typedef struct { GPIO_TypeDef *port; uint16_t pin; } pin_t;
static const pin_t k_do_pins[CANARY_NUM_CH] = {
    { DO_CH0_GPIO_Port, DO_CH0_Pin }, { DO_CH1_GPIO_Port, DO_CH1_Pin },
};

static inline bool do_pin_low(unsigned ch)
{
    /* MQ modules pull DO LOW when the gas is above the module's pot setting */
    return (k_do_pins[ch].port->IDR & k_do_pins[ch].pin) == 0u;
}

static uint32_t uptime_ms(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}

/* =================================================================== */
/*  Interrupt handlers (HAL weak callbacks)                             */
/* =================================================================== */

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    BaseType_t woken = pdFALSE;

    for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
        if (GPIO_Pin == k_do_pins[ch].pin) {
            /* 1. FAST PATH FIRST: hazard -> outputs on, before anything else.
             *    This is the edge-to-LED latency measured on the scope. */
            if (s_fastpath_armed) {
                PIN_SET(ALARM_LED_GPIO_Port, ALARM_LED_Pin);
                BUZZER_WRITE(true);
                PIN_SET(LD3_GPIO_Port, LD3_Pin);
                s_do_latched |= (uint8_t)(1u << ch);
            }
            /* 2. Mask this line so a chattering comparator cannot flood the
             *    CPU with interrupts. AlarmTask re-enables it after 200 ms. */
            EXTI->IMR &= ~(uint32_t)GPIO_Pin;
            s_do_masked |= (uint8_t)(1u << ch);
            /* 3. Hand the rest to a task */
            if (s_alarm_task) {
                xTaskNotifyFromISR(s_alarm_task, 1u << ch, eSetBits, &woken);
            }
            portYIELD_FROM_ISR(woken);
            return;
        }
    }

    if (GPIO_Pin == USER_Btn_Pin) {
        EXTI->IMR &= ~(uint32_t)USER_Btn_Pin;   /* debounce: re-armed by the timer */
        if (s_alarm_task) {
            xTaskNotifyFromISR(s_alarm_task, EV_BUTTON, eSetBits, &woken);
        }
        portYIELD_FROM_ISR(woken);
    }
}

void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc != &hadc1 || s_sensor_task == NULL) {
        return;
    }
    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(s_sensor_task, EV_ADC_HALF, eSetBits, &woken);
    portYIELD_FROM_ISR(woken);
}

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc != &hadc1 || s_sensor_task == NULL) {
        return;
    }
    BaseType_t woken = pdFALSE;
    xTaskNotifyFromISR(s_sensor_task, EV_ADC_FULL, eSetBits, &woken);
    portYIELD_FROM_ISR(woken);
}

void HAL_ADC_ErrorCallback(ADC_HandleTypeDef *hadc)
{
    /* Overrun etc. Count it; SensorTask notices the missing samples
     * (late counter) and the restart below gets data flowing again. */
    if (hadc == &hadc1) {
        s_stats.adc_errors++;
        (void)HAL_ADC_Stop_DMA(&hadc1);
        (void)HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_buf, ADC_BUF_LEN);
    }
}

/* =================================================================== */
/*  Timers (run in the FreeRTOS timer daemon task)                       */
/* =================================================================== */

/* 100 ms: drive LED / buzzer patterns and the board LEDs */
static void output_tmr_cb(TimerHandle_t t)
{
    (void)t;
    static uint32_t tick;
    tick++;
    const outputs_t o = s_outputs;
    bool led = pattern_level(o.led, tick);
    bool buz = pattern_level(o.buzzer, tick);

    /* A DO edge the SensorTask has not processed yet keeps the alarm on,
     * so the timer never undoes the ISR's fast path. */
    if (s_do_latched != 0u && !s_alarm_state) {
        led = true;
        buz = true;
    }
    PIN_WRITE(ALARM_LED_GPIO_Port, ALARM_LED_Pin, led);
    PIN_WRITE(LD3_GPIO_Port, LD3_Pin, led);
    BUZZER_WRITE(buz);
    PIN_WRITE(LD1_GPIO_Port, LD1_Pin, (tick % 10u) == 0u);   /* alive blink */
    PIN_WRITE(LD2_GPIO_Port, LD2_Pin, !s_hub_lost);
}

#if MQ7_HEATER_CYCLE
/* MQ-7 heater cycle. s_mq7 is only touched by the timer daemon task (both callbacks below),
 * so it needs no lock; SensorTask only reads the volatile window flag. */
static mq7_t             s_mq7;
static uint32_t          s_mq7_step;
static volatile bool     s_mq7_window;

/* 4 ms, runs ONLY in the 1.4 V phase: 7 of 25 steps on = 28 % duty = 1.4 V average */
static void mq7_pwm_cb(TimerHandle_t t)
{
    (void)t;
    s_mq7_step = (s_mq7_step + 1u) % MQ7_PWM_STEPS;
    PIN_WRITE(MQ7_HEATER_GPIO_Port, MQ7_HEATER_Pin, mq7_pwm_level(&s_mq7, s_mq7_step));
}

/* 1 s: advance the 60 s / 90 s cycle, switch between steady 5 V and PWM */
static void mq7_phase_cb(TimerHandle_t t)
{
    (void)t;
    const bool changed = mq7_tick(&s_mq7);
    s_mq7_window = mq7_in_window(&s_mq7);
    if (changed) {
        if (s_mq7.phase == MQ7_PHASE_LOW) {
            s_mq7_step = 0u;
            PIN_WRITE(MQ7_HEATER_GPIO_Port, MQ7_HEATER_Pin, mq7_pwm_level(&s_mq7, 0u));
            xTimerStart(s_mq7_pwm_tmr, 0);
        } else {
            xTimerStop(s_mq7_pwm_tmr, 0);
            PIN_SET(MQ7_HEATER_GPIO_Port, MQ7_HEATER_Pin);       /* back to steady 5 V */
        }
        LOG("[mq7] heater %s (cycle %lu)\r\n", mq7_phase_name(&s_mq7), (unsigned long)s_mq7.cycles);
    }
}

/* ---- CO channel handling, called by SensorTask with s_lock held ----
 * The reading is valid only inside the window. Between windows the last good value is held. */
static float s_held_ppm[CANARY_NUM_CH];
static bool  s_cyc_cal_want[CANARY_NUM_CH];
static bool  s_prev_win[CANARY_NUM_CH];

static inline bool is_cycled(unsigned ch) { return g_channel_cfg[ch].type == SENSOR_MQ7; }

static void cycled_step(unsigned ch, channel_rt_t *rt)
{
    const bool win = s_mq7_window;
    if (win) {
        if (!rt->fault && rt->ppm >= 0.0f) { s_held_ppm[ch] = rt->ppm; }
        if (s_cyc_cal_want[ch]) {
            gas_cal_accumulate(rt);
            if (rt->cal_n >= CAL_BLOCKS) {                       /* 2 s of valid samples: enough */
                if (gas_cal_finish(&g_channel_cfg[ch], rt)) {
                    s_cyc_cal_want[ch] = false;
                    s_held_ppm[ch] = gas_rs_to_ppm(&g_channel_cfg[ch], rt->rs_ohm);
                    LOG("[cal] ch%u %s R0 = %lu ohm\r\n", ch, g_channel_cfg[ch].label,
                        (unsigned long)g_channel_cfg[ch].r0_ohm);
                }
            }
        }
    } else {
        if (s_prev_win[ch] && s_cyc_cal_want[ch]) {                  /* window just ended: calibrate */
            if (gas_cal_finish(&g_channel_cfg[ch], rt)) {
                s_cyc_cal_want[ch] = false;
                s_held_ppm[ch] = gas_rs_to_ppm(&g_channel_cfg[ch], rt->rs_ohm);
                LOG("[cal] ch%u %s R0 = %lu ohm (end of 1.4 V phase)\r\n", ch, g_channel_cfg[ch].label,
                    (unsigned long)g_channel_cfg[ch].r0_ohm);
            }
        }
        rt->ppm = rt->fault ? -1.0f : s_held_ppm[ch];            /* hold */
    }
    s_prev_win[ch] = win;
}
#else
static inline bool is_cycled(unsigned ch) { (void)ch; return false; }
#endif

static void warmup_tmr_cb(TimerHandle_t t)
{
    (void)t;
    xTaskNotify(s_sensor_task, EV_WARMUP_DONE, eSetBits);
}

static void heartbeat_tmr_cb(TimerHandle_t t)
{
    (void)t;
    xTaskNotify(s_tx_task, EV_TX_HEARTBEAT, eSetBits);
}

static void hub_lost_tmr_cb(TimerHandle_t t)
{
    (void)t;
    if (!s_hub_lost) {
        s_hub_lost = true;
        LOG("[node] HUB LOST (no reply for %u ms)\r\n", (unsigned)HUB_LOST_TIMEOUT_MS);
    }
}

/* Re-enable masked EXTI lines (DO + button) after the hold-off */
static void rearm_tmr_cb(TimerHandle_t t)
{
    (void)t;
    taskENTER_CRITICAL();
    for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
        if (s_do_masked & (1u << ch)) {
            __HAL_GPIO_EXTI_CLEAR_IT(k_do_pins[ch].pin);
            EXTI->IMR |= k_do_pins[ch].pin;
        }
    }
    s_do_masked = 0u;
    __HAL_GPIO_EXTI_CLEAR_IT(USER_Btn_Pin);
    EXTI->IMR |= USER_Btn_Pin;
    taskEXIT_CRITICAL();
}

/* =================================================================== */
/*  SensorTask                                                          */
/* =================================================================== */

static void publish_outputs_locked(void)
{
    outputs_t o = sys_fsm_outputs(&s_st.sys);
    s_alarm_state = (s_st.sys.state == SYS_ALARM);
    s_outputs = o;
}

/* CO (MQ-7) calibrates at the end of its next 1.4 V phase instead of in the 2 s block above */
static void request_cycled_cal(bool all)
{
#if MQ7_HEATER_CYCLE
    for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
        if (is_cycled(ch) && (all || g_channel_cfg[ch].r0_ohm <= 0.0f)) {
            s_cyc_cal_want[ch] = true;
        }
    }
#else
    (void)all;
#endif
}

static void process_block(const uint16_t *half)
{
    bool changed = false;

    xSemaphoreTake(s_lock, portMAX_DELAY);

    for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
        channel_rt_t *rt = &s_st.rt[ch];
        gas_process_block(&g_channel_cfg[ch], rt, &half[ch], CANARY_NUM_CH, ADC_SEQ_PER_HALF);
#if MQ7_HEATER_CYCLE
        if (is_cycled(ch)) { cycled_step(ch, rt); }     /* CO: only valid at the end of the 1.4 V phase */
#endif

        /* DO input: latched edge OR level still low */
        const bool low = do_pin_low(ch);
        bool do_act = false;
        if (s_st.sys.warmup_done) {
            do_act = low || (s_do_latched & (1u << ch));
            if (!low && !(s_do_masked & (1u << ch))) {
                taskENTER_CRITICAL();
                s_do_latched &= (uint8_t)~(1u << ch);
                taskEXIT_CRITICAL();
            }
        }
        s_st.do_active[ch] = do_act;

        float ppm;
        bool fault;
        if (s_st.injected[ch]) {
            ppm = (float)s_st.inject_ppm[ch];       /* test mode: bypass the ADC */
            fault = false;
            do_act = false;
        } else {
            ppm = rt->ppm;
            fault = rt->fault;
        }
        s_st.chs[ch] = ch_fsm_step(&s_st.chf[ch], ppm, g_channel_cfg[ch].warn_ppm,
                                   g_channel_cfg[ch].alarm_ppm, fault, do_act);

        if (s_st.cal_blocks_left > 0u && !is_cycled(ch) && (s_st.cal_all || g_channel_cfg[ch].r0_ohm <= 0.0f)) {
            gas_cal_accumulate(rt);
        }
    }

    /* Calibration finished? */
    if (s_st.cal_blocks_left > 0u && --s_st.cal_blocks_left == 0u) {
        for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
            if (!is_cycled(ch) && (s_st.cal_all || g_channel_cfg[ch].r0_ohm <= 0.0f)) {
                if (gas_cal_finish(&g_channel_cfg[ch], &s_st.rt[ch])) {
                    LOG("[cal] ch%u %s R0 = %lu ohm\r\n", ch, g_channel_cfg[ch].label,
                                (unsigned long)g_channel_cfg[ch].r0_ohm);
                } else {
                    LOG("[cal] ch%u %s FAILED (sensor fault?)\r\n", ch, g_channel_cfg[ch].label);
                }
            }
        }
        s_st.cal_all = false;
        if (!s_st.sys.warmup_done) {
            sys_fsm_warmup_done(&s_st.sys);
            s_fastpath_armed = true;
            LOGS("[node] warm-up complete, alarms ARMED\r\n");
        }
    }

    const sys_state_t prev = s_st.sys.state;
    changed = sys_fsm_update(&s_st.sys, s_st.chs);
    publish_outputs_locked();
    const sys_state_t now = s_st.sys.state;

    xSemaphoreGive(s_lock);

    if (changed) {
        if (prev != now) {
            LOG("[node] state %s -> %s\r\n", sys_state_name(prev), sys_state_name(now));
        }
        xTaskNotify(s_tx_task, EV_TX_NOW, eSetBits);   /* tell the hub immediately */
    }
}

/* Called once when the ADC produces no data: inspects the actual hardware
 * registers and prints which CubeMX setting is wrong, in plain words. */
#if CANARY_LITE
static void adc_diagnose(HAL_StatusTypeDef a, HAL_StatusTypeDef t) { (void)a; (void)t; }
#else
static void adc_diagnose(HAL_StatusTypeDef start_adc, HAL_StatusTypeDef start_tim)
{
    int problems = 0;
    LOGS("\r\n[diag] ADC is not delivering data. Checking the configuration...\r\n");

    if (start_adc != HAL_OK) {
        LOG("[diag] HAL_ADC_Start_DMA failed (status %d, ADC error 0x%lX)\r\n",
                    (int)start_adc, (unsigned long)hadc1.ErrorCode);
        problems++;
    }
    if (start_tim != HAL_OK) {
        LOG("[diag] HAL_TIM_Base_Start(TIM2) failed (status %d) - is TIM2 enabled in CubeMX?\r\n",
                    (int)start_tim);
        problems++;
    }

    /* --- DMA --- */
    if (hadc1.DMA_Handle == NULL) {
        LOGS("[diag] X ADC1 has no DMA. CubeMX: ADC1 > DMA Settings > Add > ADC1.\r\n");
        problems++;
    } else {
        DMA_Stream_TypeDef *st = (DMA_Stream_TypeDef *)hadc1.DMA_Handle->Instance;
        const uint32_t cr = st->CR;
        if ((cr & DMA_SxCR_MINC) == 0u) {
            LOGS("[diag] X DMA stream was never configured. Almost always this means\r\n"
                       "        MX_DMA_Init() runs AFTER MX_ADC1_Init() in main.c (a known CubeMX bug).\r\n"
                       "        Fix: in main.c move MX_DMA_Init(); above MX_ADC1_Init(); (or in CubeMX\r\n"
                       "        Project Manager > Advanced Settings, drag MX_DMA_Init above MX_ADC1_Init).\r\n");
            problems++;
        } else if ((cr & DMA_SxCR_CIRC) == 0u) {
            LOGS("[diag] X DMA mode is Normal. CubeMX: ADC1 > DMA Settings > Mode = Circular.\r\n");
            problems++;
        }
        IRQn_Type irq = (st == DMA2_Stream0) ? DMA2_Stream0_IRQn :
                        (st == DMA2_Stream4) ? DMA2_Stream4_IRQn : (IRQn_Type)-100;
        if (irq != (IRQn_Type)-100 && NVIC_GetEnableIRQ(irq) == 0u) {
            LOGS("[diag] X DMA interrupt disabled. CubeMX: NVIC > tick 'DMA2 stream0 global interrupt'.\r\n");
            problems++;
        }
    }

    /* --- ADC trigger / mode --- */
    const uint32_t cr2 = ADC1->CR2;
    if ((cr2 & ADC_CR2_EXTEN) == 0u) {
        LOGS("[diag] X ADC external trigger is off. CubeMX: ADC1 > External Trigger Conversion\r\n"
                   "        Source = 'Timer 2 Trigger Out event', edge = rising.\r\n");
        problems++;
    } else if ((cr2 & ADC_CR2_EXTSEL) != ADC_EXTERNALTRIGCONV_T2_TRGO) {
        LOGS("[diag] X ADC is triggered by the wrong source. Set 'Timer 2 Trigger Out event'.\r\n");
        problems++;
    }
    if ((cr2 & ADC_CR2_DDS) == 0u) {
        LOGS("[diag] X 'DMA Continuous Requests' is Disabled. CubeMX: ADC1 > set it to Enabled.\r\n");
        problems++;
    }
    const uint32_t nconv = ((ADC1->SQR1 & ADC_SQR1_L) >> ADC_SQR1_L_Pos) + 1u;
    if (nconv != CANARY_NUM_CH) {
        LOG("[diag] X ADC 'Number Of Conversion' is %lu, must be %u (and Scan mode Enabled).\r\n",
                    (unsigned long)nconv, (unsigned)CANARY_NUM_CH);
        problems++;
    }

    /* --- TIM2 --- */
    if ((TIM2->CR1 & TIM_CR1_CEN) == 0u) {
        LOGS("[diag] X TIM2 is not running. CubeMX: TIM2 > Clock Source = Internal Clock.\r\n");
        problems++;
    }
    if ((TIM2->CR2 & TIM_CR2_MMS) != TIM_TRGO_UPDATE) {
        LOGS("[diag] X TIM2 TRGO is not 'Update Event'. CubeMX: TIM2 > Trigger Output (TRGO)\r\n"
                   "        Parameters > Trigger Event Selection = Update Event.\r\n");
        problems++;
    }
    if (TIM2->ARR == 0u || TIM2->PSC == 0u) {
        LOG("[diag] ? TIM2 prescaler %lu / period %lu look wrong (expected 10799 / 49).\r\n",
                    (unsigned long)TIM2->PSC, (unsigned long)TIM2->ARR);
        problems++;
    }

    if (problems == 0) {
        LOGS("[diag] Registers look right. Check the ADC1 global and DMA2 stream0 interrupts are\r\n"
                   "       enabled in NVIC with 'Uses FreeRTOS functions' ticked (priority >= 5).\r\n");
    }
    LOGS("[diag] Fix it in CubeMX, regenerate, rebuild. Meanwhile the real channels show\r\n"
               "       FAULT (no data) and 'inject' commands still work - they bypass the ADC.\r\n\r\n");
}
#endif

static void sensor_task(void *arg)
{
    (void)arg;
    TickType_t last = xTaskGetTickCount();
    uint32_t stalls = 0u;

    const HAL_StatusTypeDef st_adc = HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_buf, ADC_BUF_LEN);
    const HAL_StatusTypeDef st_tim = HAL_TIM_Base_Start(&htim2);   /* TRGO paces the ADC */

    for (;;) {
        uint32_t ev = 0u;
        /* Wait for the ADC DMA interrupt. The timeout is not polling: it only
         * fires if the ADC stops, which is itself a fault. */
        if (xTaskNotifyWait(0u, 0xFFFFFFFFu, &ev, pdMS_TO_TICKS(4u * SENSOR_PERIOD_MS)) == pdFALSE) {
            s_stats.sensor_late++;
            s_timing_flag = true;
            stalls++;
            if (stalls == 1u) {
                adc_diagnose(st_adc, st_tim);              /* explain once ... */
            } else if ((stalls % 50u) == 0u) {             /* ... then a reminder every ~10 s */
                LOG("[node] ADC still stalled (%lu timeouts) - see [diag] above\r\n",
                            (unsigned long)stalls);
            }
            HAL_ADC_ErrorCallback(&hadc1);
            /* Keep the state machines running with "no signal" (all zeros):
             * real channels go to FAULT (correct - there is no data), injected
             * channels and the console keep working. The task is alive and has
             * detected the fault, so it still checks in with the watchdog. */
            static const uint16_t no_signal[ADC_BUF_LEN / 2u];
            process_block(no_signal);
            wdg_checkin(WDG_SENSOR);
            continue;
        }
        if (stalls != 0u && (ev & (EV_ADC_HALF | EV_ADC_FULL))) {
            LOG("[node] ADC data flowing again after %lu timeouts\r\n", (unsigned long)stalls);
            stalls = 0u;
        }

        if (s_hang) {
            LOGS("[node] SensorTask hung on purpose - watchdog should reset in ~3 s\r\n");
            vTaskSuspend(NULL);                    /* stops checking in */
        }

        if (ev & EV_WARMUP_DONE) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_st.cal_blocks_left = CAL_BLOCKS;     /* auto-cal channels with R0 == 0 */
            request_cycled_cal(false);
            xSemaphoreGive(s_lock);
            LOGS("[node] warm-up timer done, calibrating in clean air (2 s)\r\n");
        }
        if (ev & EV_CAL_START) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            s_st.cal_all = true;
            s_st.cal_blocks_left = CAL_BLOCKS;
            request_cycled_cal(true);
            xSemaphoreGive(s_lock);
        }

        const TickType_t now = xTaskGetTickCount();
        if ((now - last) > pdMS_TO_TICKS(2u * SENSOR_PERIOD_MS)) {
            s_stats.sensor_late++;                 /* missed a period */
            s_timing_flag = true;
        }

        if (ev & (EV_ADC_HALF | EV_ADC_FULL)) {
            last = now;
            const uint32_t t0 = dwt_cycles();

            if (SCB->CCR & SCB_CCR_DC_Msk) {       /* D-cache on: DMA wrote behind the cache */
                SCB_InvalidateDCache_by_Addr((uint32_t *)s_adc_buf, (int32_t)sizeof s_adc_buf);
            }
            /* HALF -> first half is stable; FULL -> second half is stable */
            if (ev & EV_ADC_HALF) {
                process_block(&s_adc_buf[0]);
            }
            if (ev & EV_ADC_FULL) {
                process_block(&s_adc_buf[ADC_BUF_LEN / 2u]);
            }

            const uint32_t us = dwt_us(dwt_cycles() - t0);
            s_stats.sensor_last_us = us;
            if (us > s_stats.sensor_max_us) { s_stats.sensor_max_us = us; }
            if (us > SENSOR_TASK_BUDGET_US) { s_stats.sensor_overruns++; s_timing_flag = true; }
            wdg_checkin(WDG_SENSOR);
        }
    }
}

/* =================================================================== */
/*  AlarmTask                                                           */
/* =================================================================== */

static void do_ack(const char *who)
{
    bool ok;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    ok = sys_fsm_ack(&s_st.sys);
    publish_outputs_locked();
    xSemaphoreGive(s_lock);
    if (ok) {
        LOG("[node] alarm silenced by %s\r\n", who);
        xTaskNotify(s_tx_task, EV_TX_NOW, eSetBits);
    }
}

static void alarm_task(void *arg)
{
    (void)arg;
    for (;;) {
        uint32_t ev = 0u;
        xTaskNotifyWait(0u, 0xFFFFFFFFu, &ev, portMAX_DELAY);

        if (ev & EV_DO_MASK) {
            for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
                if (ev & (1u << ch)) {
                    s_stats.do_events++;
                    if (s_fastpath_armed) {
                        LOG("[node] DO edge ch%u (%s) -> FAST ALARM\r\n", ch, g_channel_cfg[ch].label);
                    } else {
                        LOG("[node] DO edge ch%u ignored (warm-up)\r\n", ch);
                    }
                }
            }
            xTaskNotify(s_tx_task, EV_TX_NOW, eSetBits);
            xTimerReset(s_rearm_tmr, 0);
        }
        if (ev & EV_BUTTON) {
            s_stats.button_presses++;
            do_ack("button");
            xTimerReset(s_rearm_tmr, 0);
        }
        if (ev & EV_ACK_REMOTE) {
            do_ack("hub");
        }
    }
}

/* =================================================================== */
/*  Communications                                                      */
/* =================================================================== */

static size_t build_data_packet(uint8_t *buf, size_t cap)
{
    data_msg_t m;
    memset(&m, 0, sizeof m);
    m.seq = s_tx_seq++;
    m.node_id = CANARY_NODE_ID;
    m.uptime_ms = uptime_ms();
    m.reset_cause = (uint8_t)s_reset_cause;

    xSemaphoreTake(s_lock, portMAX_DELAY);
    m.sys_state = (uint8_t)s_st.sys.state;
    if (s_st.sys.silenced) { m.flags |= NODE_FLAG_SILENCED; }
    for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
        m.ch[ch].raw_adc = s_st.rt[ch].raw_avg;
        m.ch[ch].state = (uint8_t)s_st.chs[ch];
        if (s_st.injected[ch]) {
            m.ch[ch].ppm = s_st.inject_ppm[ch];
            m.ch[ch].flags |= CH_FLAG_INJECTED;
            m.flags |= NODE_FLAG_INJECT;
        } else {
            m.ch[ch].ppm = gas_ppm_to_u16(s_st.rt[ch].ppm);
        }
        if (s_st.do_active[ch]) { m.ch[ch].flags |= CH_FLAG_DO_ACTIVE; }
        if (g_channel_cfg[ch].r0_ohm <= 0.0f && g_channel_cfg[ch].type != SENSOR_POT) {
            m.flags |= NODE_FLAG_UNCAL;
        }
    }
    xSemaphoreGive(s_lock);

    if (s_hub_lost)    { m.flags |= NODE_FLAG_HUB_LOST; }
    if (s_timing_flag) { m.flags |= NODE_FLAG_TIMING; s_timing_flag = false; }
    if (!s_fastpath_armed) {
        const uint32_t up_s = m.uptime_ms / 1000u;
        m.warmup_s_left = (uint8_t)((up_s < WARMUP_TIME_S) ? (WARMUP_TIME_S - up_s) : 0u);
    }
    return proto_encode_data(&m, buf, cap);
}

#if !CANARY_LITE
/* Deliberately broken packets for the "fail in a well-defined manner" test */
static size_t corrupt_packet(uint8_t *buf, size_t n, badpkt_kind_t kind)
{
    switch (kind) {
    case BADPKT_CRC:   buf[12] ^= 0x5Au; return n;               /* payload changed, CRC stale */
    case BADPKT_MAGIC: buf[0] = 0xDEu; buf[1] = 0xADu; return n;
    case BADPKT_LEN:   return n - 3u;                              /* truncated */
    case BADPKT_RANGE: {                                           /* valid CRC, impossible state */
        data_msg_t m;
        memset(&m, 0, sizeof m);
        m.seq = s_tx_seq++;
        m.node_id = CANARY_NODE_ID;
        m.sys_state = 200u;
        return proto_encode_data(&m, buf, PROTO_MAX_LEN);
    }
    case BADPKT_JUNK:
    default:
        for (size_t i = 0; i < n; i++) { buf[i] = (uint8_t)(dwt_cycles() >> (i % 24u)); }
        return n;
    }
}

#endif

static err_t udp_send(struct netconn *nc, const ip_addr_t *dst, uint16_t port, const uint8_t *data, size_t n)
{
    struct netbuf *nb = netbuf_new();
    if (nb == NULL) {
        return ERR_MEM;
    }
    void *p = netbuf_alloc(nb, (u16_t)n);
    err_t e = ERR_MEM;
    if (p != NULL) {
        memcpy(p, data, n);
        e = netconn_sendto(nc, nb, dst, port);
    }
    netbuf_delete(nb);
    return e;
}

static void comms_tx_task(void *arg)
{
    (void)arg;
    ip_addr_t hub;
    ipaddr_aton(HUB_IP_STR, &hub);
    struct netconn *nc = netconn_new(NETCONN_UDP);
    configASSERT(nc);
    uint8_t buf[PROTO_MAX_LEN];

    for (;;) {
        uint32_t ev = 0u;
        xTaskNotifyWait(0u, 0xFFFFFFFFu, &ev, portMAX_DELAY);

        if (ev & (EV_TX_HEARTBEAT | EV_TX_NOW)) {
            size_t n = build_data_packet(buf, sizeof buf);
            if (n && udp_send(nc, &hub, HUB_DATA_PORT, buf, n) == ERR_OK) {
                s_stats.tx_ok++;
            } else {
                s_stats.tx_err++;                  /* cable out etc. - keep going */
            }
        }
#if !CANARY_LITE
        if (ev & EV_TX_BADPKT) {
            size_t n = build_data_packet(buf, sizeof buf);
            n = corrupt_packet(buf, n, (badpkt_kind_t)s_badpkt_kind);
            (void)udp_send(nc, &hub, HUB_DATA_PORT, buf, n);
            LOG("[node] sent corrupted packet (%u bytes)\r\n", (unsigned)n);
        }
#endif
        wdg_checkin(WDG_COMMS);
    }
}

static void comms_rx_task(void *arg)
{
    (void)arg;
    struct netconn *nc = netconn_new(NETCONN_UDP);
    configASSERT(nc);
    netconn_bind(nc, IP_ADDR_ANY, NODE_CMD_PORT);
    uint8_t buf[PROTO_MAX_LEN];

    for (;;) {
        struct netbuf *nb = NULL;
        if (netconn_recv(nc, &nb) != ERR_OK) {      /* blocks until a packet arrives */
            continue;
        }
        const u16_t len = netbuf_len(nb);
        if (len > sizeof buf) {
            s_stats.rx_oversize++;
            netbuf_delete(nb);
            continue;
        }
        netbuf_copy(nb, buf, len);
        netbuf_delete(nb);

        hub_msg_t m;
        proto_err_t e = proto_decode_hub(buf, len, &m);
        if (e != PROTO_OK) {
            s_stats.rx_err[e]++;
            LOG("[node] rejected packet from hub: %s\r\n", proto_err_name(e));
            continue;
        }
        s_stats.rx_ok++;
        if (s_hub_lost) {
            s_hub_lost = false;
            LOGS("[node] hub link OK\r\n");
        }
        xTimerReset(s_hub_lost_tmr, 0);
        if (m.cmd == CMD_SILENCE) {
            xTaskNotify(s_alarm_task, EV_ACK_REMOTE, eSetBits);
        }
    }
}

/* =================================================================== */
/*  CLI                                                                 */
/* =================================================================== */

#if !CANARY_LITE
static void print_status(void)
{
    static const char *const kHdr = "ch gas  sensor          raw  ppm    state  R0(ohm) src\r\n";
    static node_state_t snap;              /* static: keep it off the CLI stack */
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snap = s_st;
    xSemaphoreGive(s_lock);

    uart_printf("\r\nSystem %s%s | hub %s | up %lu s | reset: %s\r\n",
                sys_state_name(snap.sys.state), snap.sys.silenced ? " (silenced)" : "",
                s_hub_lost ? "LOST" : "OK", (unsigned long)(uptime_ms() / 1000u),
                board_reset_name(s_reset_cause));
    uart_write(kHdr);
    for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
        const channel_cfg_t *c = &g_channel_cfg[ch];
        const sensor_curve_t *cv = gas_curve(c->type);
        long ppm = snap.injected[ch] ? (long)snap.inject_ppm[ch]
                 : (snap.rt[ch].ppm >= 0.0f ? (long)snap.rt[ch].ppm : -1L);
        char ppm_s[12];
        if (ppm < 0) { strcpy(ppm_s, "---"); } else { snprintf(ppm_s, sizeof ppm_s, "%ld", ppm); }
        uart_printf("%u  %-4s %-15s %4u %-6s %-6s %7lu %s%s\r\n", ch, c->label, cv ? cv->part : "?",
                    snap.rt[ch].raw_avg, ppm_s, ch_state_name(snap.chs[ch]),
                    (unsigned long)c->r0_ohm, snap.injected[ch] ? "INJECT" : "sensor",
                    snap.do_active[ch] ? " DO!" : "");
    }
    for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
        uart_printf("   thr ch%u: warn %u alarm %u ppm\r\n", ch,
                    g_channel_cfg[ch].warn_ppm, g_channel_cfg[ch].alarm_ppm);
    }
}

/* One compact line per call, easy for people and for tools/the terminal to read:
 *   [ 42s] ALC 548 0.4 OK | CO 729 250.0* ALARM
 * = label, raw ADC count, ppm (1 decimal, "--" until calibrated), '*' if injected, state */
#endif

static void print_watch(void)
{
    static node_state_t snap;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    snap = s_st;
    xSemaphoreGive(s_lock);

    uart_printf("[%3lus]", (unsigned long)(uptime_ms() / 1000u));
    for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
        float p = snap.injected[ch] ? (float)snap.inject_ppm[ch] : snap.rt[ch].ppm;
        long p10 = (p >= 0.0f) ? (long)(p * 10.0f) : -1L;
        char ppm_s[16];
        if (p10 < 0) { strcpy(ppm_s, "--"); }
        else         { snprintf(ppm_s, sizeof ppm_s, "%ld.%ld", p10 / 10, p10 % 10); }
        uart_printf("%s%s %u %s%s %s", (ch == 0u) ? " " : " | ", g_channel_cfg[ch].label,
                    snap.rt[ch].raw_avg, ppm_s, snap.injected[ch] ? "*" : "",
                    ch_state_name(snap.chs[ch]));
    }
    uart_write("\r\n");
}

#if !CANARY_LITE
static void print_stats(void)
{
    uart_printf("\r\nSensorTask: last %lu us, max %lu us, budget %u us, overruns %lu, late %lu\r\n",
                (unsigned long)s_stats.sensor_last_us, (unsigned long)s_stats.sensor_max_us,
                (unsigned)SENSOR_TASK_BUDGET_US, (unsigned long)s_stats.sensor_overruns,
                (unsigned long)s_stats.sensor_late);
    uart_printf("ADC errors %lu | DO events %lu | button %lu | WDG missed windows %lu\r\n",
                (unsigned long)s_stats.adc_errors, (unsigned long)s_stats.do_events,
                (unsigned long)s_stats.button_presses, (unsigned long)wdg_missed_windows());
    uart_printf("UDP tx ok %lu err %lu | rx ok %lu oversize %lu\r\n",
                (unsigned long)s_stats.tx_ok, (unsigned long)s_stats.tx_err,
                (unsigned long)s_stats.rx_ok, (unsigned long)s_stats.rx_oversize);
    uart_write("rx rejected:");
    for (unsigned e = 1; e < PROTO_ERR_COUNT; e++) {
        uart_printf(" %s=%lu", proto_err_name((proto_err_t)e), (unsigned long)s_stats.rx_err[e]);
    }
    uart_printf("\r\nUART tx dropped %lu, rx errors %lu | free heap %u B, min ever %u B\r\n",
                (unsigned long)uart_tx_dropped(), (unsigned long)uart_rx_errors(),
                (unsigned)xPortGetFreeHeapSize(), (unsigned)xPortGetMinimumEverFreeHeapSize());
}

#endif

static void execute(const cli_cmd_t *c)
{
    switch (c->id) {
    case CMD_HELP:   uart_write(cli_help_text()); break;
#if !CANARY_LITE
    case CMD_STATUS: print_status(); break;
    case CMD_STATS:  print_stats(); break;
#endif

    case CMD_INJECT:
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_st.injected[c->ch] = true;
        s_st.inject_ppm[c->ch] = (uint16_t)c->a;
        xSemaphoreGive(s_lock);
        uart_printf("OK ch%u injected %lu ppm (TEST MODE)\r\n", c->ch, (unsigned long)c->a);
        break;

    case CMD_CLEAR:
        xSemaphoreTake(s_lock, portMAX_DELAY);
        for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
            if (c->ch == CLI_CH_ALL || c->ch == ch) { s_st.injected[ch] = false; }
        }
        xSemaphoreGive(s_lock);
        uart_write("OK back to real sensor readings\r\n");
        break;

#if !CANARY_LITE
    case CMD_THR:
        xSemaphoreTake(s_lock, portMAX_DELAY);
        g_channel_cfg[c->ch].warn_ppm = (uint16_t)c->a;
        g_channel_cfg[c->ch].alarm_ppm = (uint16_t)c->b;
        xSemaphoreGive(s_lock);
        uart_printf("OK ch%u warn %lu alarm %lu\r\n", c->ch, (unsigned long)c->a, (unsigned long)c->b);
        break;

#endif
    case CMD_CAL:
        xTaskNotify(s_sensor_task, EV_CAL_START, eSetBits);
        uart_write("OK calibrating all channels for 2 s - keep sensors in clean air\r\n");
        break;

#if !CANARY_LITE
    case CMD_R0:
        xSemaphoreTake(s_lock, portMAX_DELAY);
        g_channel_cfg[c->ch].r0_ohm = (float)c->a;
        xSemaphoreGive(s_lock);
        uart_printf("OK ch%u R0 = %lu ohm\r\n", c->ch, (unsigned long)c->a);
        break;

    case CMD_SKIPWARM:
        if (xTimerIsTimerActive(s_warmup_tmr)) {
            xTimerStop(s_warmup_tmr, 0);
            xTaskNotify(s_sensor_task, EV_WARMUP_DONE, eSetBits);
            uart_write("OK warm-up skipped (readings may be high until sensors are hot)\r\n");
        } else {
            uart_write("OK warm-up already finished\r\n");
        }
        break;

#endif
    case CMD_ACK:    do_ack("console"); break;

    case CMD_HANG:
        s_hang = true;
        uart_write("OK hanging SensorTask...\r\n");
        break;

#if !CANARY_LITE
    case CMD_BADPKT:
        s_badpkt_kind = (uint8_t)c->a;
        xTaskNotify(s_tx_task, EV_TX_BADPKT, eSetBits);
        break;

#endif
    case CMD_WATCH:
        s_watch = true;
        uart_write("watch ON - press any key to stop\r\n");
        break;

#if !CANARY_LITE
    case CMD_RESETSTATS:
        memset(&s_stats, 0, sizeof s_stats);
        uart_write("OK\r\n");
        break;

    case CMD_REBOOT:
        uart_write("rebooting...\r\n");
        vTaskDelay(pdMS_TO_TICKS(50));           /* let the UART drain */
        NVIC_SystemReset();
        break;

#endif
    default:
        uart_write("ERR not supported on the node\r\n");
        break;
    }
}

static void cli_task(void *arg)
{
    (void)arg;
    static cli_line_t line;
    cli_line_init(&line);
    uart_write("\r\nDigital Canary SENSOR NODE - type 'help'\r\n> ");

    for (;;) {
        char ch;
        /* While watching, the wait doubles as a 500 ms timeout (it blocks, no polling). */
        if (uart_read_byte(&ch, s_watch ? pdMS_TO_TICKS(500) : portMAX_DELAY) == 0u) {
            if (s_watch) {
                print_watch();
            }
            continue;
        }
        if (s_watch) {                         /* any key stops the stream */
            s_watch = false;
            cli_line_init(&line);
            uart_write("\r\nwatch OFF\r\n> ");
            continue;
        }
        if (ch >= 0x20 && ch <= 0x7E) {
            char echo[2] = { ch, 0 };
            uart_write(echo);
        }
        switch (cli_line_feed(&line, ch)) {
        case LINE_READY: {
            uart_write("\r\n");
            cli_cmd_t cmd;
            cli_err_t e = cli_parse(line.buf, &cmd);
            if (e == CLI_OK) {
                execute(&cmd);
            } else {
                uart_printf("ERR %s\r\n", cli_err_name(e));
            }
            uart_write("> ");
            break;
        }
        case LINE_OVERFLOW:
            uart_printf("\r\nERR line too long (max %u)\r\n> ", (unsigned)CLI_LINE_MAX);
            break;
        case LINE_BAD_CHAR:
            uart_write("\r\nERR invalid character in line\r\n> ");
            break;
        default:
            break;
        }
    }
}

/* =================================================================== */
/*  Start-up                                                            */
/* =================================================================== */

void app_node_start(void)
{
    s_reset_cause = board_reset_cause();
    dwt_init();
#if BUZZER_PASSIVE
    BUZZER_WRITE(false);
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);        /* tone generator runs; CCR3 gates it */
#endif
    uart_io_init(&huart3);

    s_lock = xSemaphoreCreateMutex();
    configASSERT(s_lock);
    memset(&s_st, 0, sizeof s_st);
    sys_fsm_init(&s_st.sys);

    LOG("\r\n=== Digital Canary node %u | reset cause: %s ===\r\n",
                (unsigned)CANARY_NODE_ID, board_reset_name(s_reset_cause));
    if (s_reset_cause == RESET_WATCHDOG) {
        LOGS("!!! Recovered from a WATCHDOG reset (a task stopped responding)\r\n");
    }
    LOG("Warm-up %u s. IP %s -> hub %s:%u\r\n", (unsigned)WARMUP_TIME_S,
                NODE_IP_STR, HUB_IP_STR, (unsigned)HUB_DATA_PORT);

    /* Tasks: stack sizes in words (x4 bytes) */
    xTaskCreate(alarm_task,    "alarm",  384, NULL, tskIDLE_PRIORITY + 5, &s_alarm_task);
    xTaskCreate(sensor_task,   "sensor", 512, NULL, tskIDLE_PRIORITY + 4, &s_sensor_task);
    xTaskCreate(comms_tx_task, "tx",     512, NULL, tskIDLE_PRIORITY + 3, &s_tx_task);
    xTaskCreate(comms_rx_task, "rx",     512, NULL, tskIDLE_PRIORITY + 3, &s_rx_task);
    xTaskCreate(cli_task,      "cli",    640, NULL, tskIDLE_PRIORITY + 2, &s_cli_task);
    configASSERT(s_alarm_task && s_sensor_task && s_tx_task && s_rx_task && s_cli_task);

    /* Timers */
    TimerHandle_t out = xTimerCreate("out", pdMS_TO_TICKS(OUTPUT_TICK_MS), pdTRUE, NULL, output_tmr_cb);
    TimerHandle_t hb  = xTimerCreate("hb",  pdMS_TO_TICKS(HEARTBEAT_PERIOD_MS), pdTRUE, NULL, heartbeat_tmr_cb);
    s_warmup_tmr   = xTimerCreate("warm", pdMS_TO_TICKS(WARMUP_TIME_S * 1000u), pdFALSE, NULL, warmup_tmr_cb);
    s_rearm_tmr    = xTimerCreate("rearm", pdMS_TO_TICKS(DO_REARM_MS), pdFALSE, NULL, rearm_tmr_cb);
    s_hub_lost_tmr = xTimerCreate("hubl", pdMS_TO_TICKS(HUB_LOST_TIMEOUT_MS), pdFALSE, NULL, hub_lost_tmr_cb);
    configASSERT(out && hb && s_warmup_tmr && s_rearm_tmr && s_hub_lost_tmr);
#if MQ7_HEATER_CYCLE
    mq7_init(&s_mq7);
    PIN_WRITE(MQ7_HEATER_GPIO_Port, MQ7_HEATER_Pin, mq7_pwm_level(&s_mq7, 0u)); /* 5 V phase, or PWM start */
    s_mq7_tmr     = xTimerCreate("mq7",  pdMS_TO_TICKS(1000u), pdTRUE, NULL, mq7_phase_cb);
    s_mq7_pwm_tmr = xTimerCreate("mq7p", pdMS_TO_TICKS(MQ7_PWM_STEP_MS), pdTRUE, NULL, mq7_pwm_cb);
    configASSERT(s_mq7_tmr && s_mq7_pwm_tmr);               /* needs configTICK_RATE_HZ = 1000 */
    xTimerStart(s_mq7_tmr, 0);
    if (s_mq7.phase == MQ7_PHASE_LOW) {                    /* continuous 1.4 V mode */
        s_mq7_step = 0u;
        xTimerStart(s_mq7_pwm_tmr, 0);
    }
#endif
    xTimerStart(out, 0);
    xTimerStart(hb, 0);
    xTimerStart(s_warmup_tmr, 0);
    xTimerStart(s_hub_lost_tmr, 0);

    wdg_supervisor_start(&hiwdg, WDG_SENSOR | WDG_COMMS);
}
