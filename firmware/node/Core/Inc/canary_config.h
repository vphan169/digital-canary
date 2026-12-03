/**
 * @file    canary_config.h
 * @brief   Digital Canary - project-wide configuration.
 *
 * Project-wide tunables: sensor assignment, thresholds, IP addresses and
 * timing. Plain C (no HAL).
 */
#ifndef CANARY_CONFIG_H
#define CANARY_CONFIG_H

#include <stdint.h>

/* ------------------------------------------------------------------ */
/* Sensor channels                                                     */
/* ------------------------------------------------------------------ */
/* ---- Build flavour ----------------------------------------------------------------
 * 1 = LITE (default): the node console only has help / watch / inject / clear / cal / ack / hang,
 *     the hub has NO console, and the debug log lines are compiled out.
 * 0 = FULL: every console command and every log line (use it when bringing up new hardware).
 * Change it here, or add CANARY_LITE=0 to the compiler's defined symbols. */
#ifndef CANARY_LITE
#define CANARY_LITE 1
#endif

#define CANARY_NUM_CH            2u      /* gas channels: 0 = alcohol (MQ-3), 1 = CO (MQ-7) */

/* ADC / analog front end
 * The MQ module's AO pin swings 0..5 V. The STM32 ADC accepts 0..3.3 V,
 * so every AO goes through a divider: AO --R1-- ADC pin --R2-- GND.
 * With R1 = 10k and R2 = 14.7k 5.0 V becomes 2.98 V at the pin.
 * The R2 to ground also pulls the pin to 0 V if the AO wire falls off,
 * which is how a disconnected sensor is detected (see ADC_FAULT_LOW). */
#define ADC_FULL_SCALE           4095.0f
#define ADC_VREF_V               3.3f
#define DIVIDER_R1_OHM           10000.0f
#define DIVIDER_R2_OHM           14700.0f
#define SENSOR_SUPPLY_V          5.0f    /* MQ module VCC */

/* Raw ADC counts outside this window (averaged) mean the sensor is
 * disconnected / shorted. A real MQ sensor in clean air sits roughly
 * between 200 and 1500 counts with the divider above. */
#define ADC_FAULT_LOW            40u
#define ADC_FAULT_HIGH           4085u
#define FAULT_DEBOUNCE_SAMPLES   5u      /* consecutive bad samples (= 250 ms at 20 Hz) */
#define FAULT_CLEAR_SAMPLES      20u     /* consecutive good samples to leave FAULT (1 s) */

/* Threshold hysteresis: a level clears only when the reading falls
 * this fraction below its threshold (stops the alarm chattering). */
#define THRESHOLD_HYSTERESIS     0.10f

/* ------------------------------------------------------------------ */
/* Timing                                                              */
/* ------------------------------------------------------------------ */
#define ADC_SAMPLE_RATE_HZ       200u    /* TIM2 TRGO rate: one scan of all channels per trigger */
#define ADC_SEQ_PER_HALF         10u     /* scans per DMA half-buffer -> 20 Hz processing */
#define SENSOR_PERIOD_MS         (1000u * ADC_SEQ_PER_HALF / ADC_SAMPLE_RATE_HZ) /* 50 ms */

#define WARMUP_TIME_S            120u    /* alarms suppressed after power-on */
#define HEARTBEAT_PERIOD_MS      500u    /* node -> hub DATA packet rate     */
#define NODE_LOST_TIMEOUT_MS     2000u   /* hub: no packet for this long => NODE LOST (4 missed) */
#define HUB_LOST_TIMEOUT_MS      3000u   /* node: no reply from hub => HUB LOST flag */
#define SUPERVISOR_PERIOD_MS     1000u   /* watchdog supervisor window */
#define DO_REARM_MS              200u    /* EXTI line re-enabled this long after a DO edge */
#define OUTPUT_TICK_MS           100u    /* LED / buzzer pattern resolution */
#define DISPLAY_PERIOD_MS        250u

/* Budget used by the deadline monitor (DWT cycle counter) */
#define SENSOR_TASK_BUDGET_US    5000u

/* ------------------------------------------------------------------ */
/* Network (static IPs, direct cable or small switch)                  */
/* Must match CubeMX -> LWIP -> General Settings.                       */
/* ------------------------------------------------------------------ */
#define NODE_IP_STR              "192.168.1.10"
#define HUB_IP_STR               "192.168.1.20"
#define HUB_DATA_PORT            5000u   /* node -> hub DATA */
#define NODE_CMD_PORT            5001u   /* hub  -> node ACK / commands */
#define CANARY_NODE_ID           1u

#endif /* CANARY_CONFIG_H */
