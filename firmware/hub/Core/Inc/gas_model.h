/**
 * @file    gas_model.h
 * @brief   Converts MQ-sensor ADC readings to an estimated gas concentration.
 *
 * MQ sensors are a heated tin-oxide resistor (Rs) in series with a load
 * resistor RL on the module. More gas -> lower Rs -> higher AO voltage.
 *
 *   Vout = Vc * RL / (Rs + RL)      =>   Rs = RL * (Vc - Vout) / Vout
 *
 * The datasheet plots Rs/R0 against ppm on log-log axes, which is a
 * straight line, i.e. a power law:   ppm = A * (Rs/R0)^B
 * R0 is the sensor's resistance in a reference atmosphere; we estimate it
 * in clean air using the datasheet's clean-air ratio (Rs/R0 in air).
 *
 * IMPORTANT: MQ sensors are not selective and drift with temperature and
 * humidity. The numbers are ESTIMATES good to roughly +/-30-50 % after
 * calibration. That is fine for a teaching project; it is not a certified
 * gas detector.
 */
#ifndef GAS_MODEL_H
#define GAS_MODEL_H

#include <stdint.h>
#include <stdbool.h>
#include "canary_config.h"

typedef enum {
    SENSOR_MQ2 = 0,
    SENSOR_MQ3,      /* alcohol (ethanol) vapour  */
    SENSOR_MQ4,      /* methane (CH4)            */
    SENSOR_MQ5,      /* natural gas / LPG        */
    SENSOR_MQ6,      /* LPG / butane / propane   */
    SENSOR_MQ7,      /* carbon monoxide          */
    SENSOR_MQ9,      /* CO + combustibles        */
    SENSOR_POT,      /* potentiometer stand-in for demos: ppm = 0..10000 linear */
    SENSOR_TYPE_COUNT
} sensor_type_t;

typedef struct {
    const char   *label;        /* short gas name for display, <= 4 chars */
    sensor_type_t type;
    float         rl_ohm;       /* load resistor on the module */
    float         r0_ohm;       /* 0 => auto-calibrate at end of warm-up */
    uint16_t      warn_ppm;
    uint16_t      alarm_ppm;
} channel_cfg_t;

typedef struct {
    float a;                    /* ppm = a * ratio^b */
    float b;
    float clean_air_ratio;      /* Rs/R0 in clean air (datasheet) */
    const char *part;
} sensor_curve_t;

/* Per-channel runtime state for the conversion pipeline */
typedef struct {
    float    v_filt;            /* EMA-filtered AO voltage (before the divider) */
    bool     filt_init;
    uint16_t raw_avg;           /* last block-averaged ADC count */
    uint8_t  bad_count;         /* consecutive out-of-range samples */
    uint8_t  good_count;        /* consecutive in-range samples (while faulted) */
    bool     fault;             /* debounced hardware fault */
    float    rs_ohm;
    float    ppm;
    /* calibration accumulator */
    float    cal_sum_rs;
    uint32_t cal_n;
} channel_rt_t;

extern channel_cfg_t g_channel_cfg[CANARY_NUM_CH];

const sensor_curve_t *gas_curve(sensor_type_t t);

/** ADC counts at the pin -> voltage at the module's AO pin (undoes the divider). */
float gas_adc_to_vout(uint16_t counts);

/** AO voltage -> sensor resistance Rs. Returns <0 if vout is invalid. */
float gas_vout_to_rs(float vout, float rl_ohm);

/** Rs -> ppm for this channel. Returns <0 if it cannot be computed. */
float gas_rs_to_ppm(const channel_cfg_t *cfg, float rs_ohm);

/**
 * Process one block of samples for a channel.
 * @param samples   pointer to the first sample of this channel
 * @param stride    distance between consecutive samples of the same channel
 * @param n         number of samples
 * Updates rt->raw_avg, v_filt, fault, rs_ohm, ppm.
 */
void gas_process_block(const channel_cfg_t *cfg, channel_rt_t *rt,
                       const uint16_t *samples, uint32_t stride, uint32_t n);

/** Calibration: accumulate current Rs while in clean air. */
void gas_cal_accumulate(channel_rt_t *rt);
/** Finish calibration: sets cfg->r0_ohm. Returns false if no valid data. */
bool gas_cal_finish(channel_cfg_t *cfg, channel_rt_t *rt);

/** Saturate a float ppm into the 16-bit field used on the wire. */
uint16_t gas_ppm_to_u16(float ppm);

#endif /* GAS_MODEL_H */
