/**
 * @file    gas_model.c
 * @brief   MQ sensor conversion pipeline. Pure C, no HAL.
 */
#include "gas_model.h"
#include <math.h>
#include <stddef.h>

/*
 * Channel table: label, sensor type, load resistor, R0 (0 = auto-calibrate),
 * warn and alarm thresholds in ppm. Thresholds are lowered for the demo;
 * real-world reference points:
 *
 *  - CO:  WorkSafeBC 8-h exposure limit 25 ppm; home CO alarms sound at
 *         ~70 ppm after 1-4 h, ~150 ppm after 10-50 min.
 *  - CH4: lower explosive limit (LEL) 5 % = 50 000 ppm; industrial
 *         detectors usually warn at 10 % LEL (5 000 ppm).
 *  - Alcohol (MQ-3): ethanol STEL 1 000 ppm; LEL 3.3 % = 33 000 ppm.
 */
channel_cfg_t g_channel_cfg[CANARY_NUM_CH] = {
    /* label  type         RL      R0  warn   alarm */
    { "ALC",  SENSOR_MQ3, 24700.0f, 0.0f,  150,  500 },   /* A0: bare MQ-3, RL = 10k + 14.7k divider = 24.7k */
    { "CO",   SENSOR_MQ7, 24700.0f, 0.0f,   35,  100 },   /* A1: bare MQ-7, RL = 24.7k */
};

/*
 * Power-law fits to the datasheet curves (ppm = a * (Rs/R0)^b).
 * Source: curve fits widely used in the open-source MQUnifiedsensor
 * library, which digitised the Hanwei/Winsen datasheet graphs.
 */
static const sensor_curve_t k_curves[SENSOR_TYPE_COUNT] = {
    [SENSOR_MQ2] = {  574.25f, -2.222f,  9.83f, "MQ-2 (LPG)"  },
    /* MQ-3: datasheet curve is in mg/L (0.3934 * ratio^-1.504, R0 defined at
     * 0.4 mg/L). Converted to ppm ethanol: 1 mg/L = 1000*24.45/46.07 = 531 ppm. */
    [SENSOR_MQ3] = {  208.9f,  -1.504f, 60.0f,  "MQ-3 (EtOH)" },
    [SENSOR_MQ4] = { 1012.7f,  -2.786f,  4.4f,  "MQ-4 (CH4)"  },
    [SENSOR_MQ5] = {  177.65f, -2.56f,   6.5f,  "MQ-5 (CH4)"  },
    [SENSOR_MQ6] = { 1009.2f,  -2.35f,  10.0f,  "MQ-6 (LPG)"  },
    [SENSOR_MQ7] = {   99.042f,-1.518f, 27.5f,  "MQ-7 (CO)"   },
    [SENSOR_MQ9] = {  599.65f, -2.244f,  9.6f,  "MQ-9 (CO)"   },
    [SENSOR_POT] = {    0.0f,   0.0f,    1.0f,  "Potentiometer" },
};

/* EMA smoothing factor applied once per block (20 Hz): tau ~ 0.2 s */
#define EMA_ALPHA 0.25f

const sensor_curve_t *gas_curve(sensor_type_t t)
{
    if ((unsigned)t >= SENSOR_TYPE_COUNT) {
        return NULL;
    }
    return &k_curves[t];
}

float gas_adc_to_vout(uint16_t counts)
{
    const float v_pin = ((float)counts / ADC_FULL_SCALE) * ADC_VREF_V;
    return v_pin * (DIVIDER_R1_OHM + DIVIDER_R2_OHM) / DIVIDER_R2_OHM;
}

float gas_vout_to_rs(float vout, float rl_ohm)
{
    /* Vout must be strictly between 0 and Vc for a finite, positive Rs. */
    if (!(vout > 0.01f) || !(vout < SENSOR_SUPPLY_V) || !(rl_ohm > 0.0f)) {
        return -1.0f;
    }
    return rl_ohm * (SENSOR_SUPPLY_V - vout) / vout;
}

float gas_rs_to_ppm(const channel_cfg_t *cfg, float rs_ohm)
{
    const sensor_curve_t *c = gas_curve(cfg->type);
    if (c == NULL || !(rs_ohm > 0.0f) || !(cfg->r0_ohm > 0.0f)) {
        return -1.0f;
    }
    const float ratio = rs_ohm / cfg->r0_ohm;
    const float ppm = c->a * powf(ratio, c->b);
    if (!isfinite(ppm) || ppm < 0.0f) {
        return -1.0f;
    }
    return ppm;
}

void gas_process_block(const channel_cfg_t *cfg, channel_rt_t *rt,
                       const uint16_t *samples, uint32_t stride, uint32_t n)
{
    if (n == 0u || samples == NULL) {
        return;
    }

    /* 1. Block average (integer, exact) */
    uint32_t sum = 0u;
    for (uint32_t i = 0; i < n; i++) {
        sum += samples[i * stride];
    }
    const uint16_t avg = (uint16_t)((sum + n / 2u) / n);
    rt->raw_avg = avg;

    /* 2. Fault debounce: rails mean disconnected or shorted */
    const bool bad = (avg < ADC_FAULT_LOW) || (avg > ADC_FAULT_HIGH);
    if (bad) {
        rt->good_count = 0u;
        if (rt->bad_count < 255u) {
            rt->bad_count++;
        }
        if (rt->bad_count >= FAULT_DEBOUNCE_SAMPLES) {
            rt->fault = true;
        }
    } else {
        rt->bad_count = 0u;
        if (rt->fault) {
            if (rt->good_count < 255u) {
                rt->good_count++;
            }
            if (rt->good_count >= FAULT_CLEAR_SAMPLES) {
                rt->fault = false;
                rt->good_count = 0u;
                rt->filt_init = false;   /* restart the filter after a fault */
            }
        }
    }

    if (rt->fault || bad) {
        /* Do not let rail values pollute the filter */
        rt->ppm = -1.0f;
        rt->rs_ohm = -1.0f;
        return;
    }

    /* 3. EMA filter on the voltage */
    const float v = gas_adc_to_vout(avg);
    if (!rt->filt_init) {
        rt->v_filt = v;
        rt->filt_init = true;
    } else {
        rt->v_filt += EMA_ALPHA * (v - rt->v_filt);
    }

    /* 4. Convert */
    if (cfg->type == SENSOR_POT) {
        /* Potentiometer stand-in: full scale (5 V at AO) = 10 000 ppm */
        rt->rs_ohm = 0.0f;
        rt->ppm = (rt->v_filt / SENSOR_SUPPLY_V) * 10000.0f;
        return;
    }
    rt->rs_ohm = gas_vout_to_rs(rt->v_filt, cfg->rl_ohm);
    rt->ppm = gas_rs_to_ppm(cfg, rt->rs_ohm);   /* -1 if not calibrated yet */
}

void gas_cal_accumulate(channel_rt_t *rt)
{
    if (!rt->fault && rt->rs_ohm > 0.0f) {
        rt->cal_sum_rs += rt->rs_ohm;
        rt->cal_n++;
    }
}

bool gas_cal_finish(channel_cfg_t *cfg, channel_rt_t *rt)
{
    const sensor_curve_t *c = gas_curve(cfg->type);
    bool ok = false;
    if (cfg->type == SENSOR_POT) {
        ok = true;                       /* nothing to calibrate */
    } else if (c != NULL && rt->cal_n > 0u) {
        const float rs_air = rt->cal_sum_rs / (float)rt->cal_n;
        cfg->r0_ohm = rs_air / c->clean_air_ratio;
        ok = cfg->r0_ohm > 0.0f;
    }
    rt->cal_sum_rs = 0.0f;
    rt->cal_n = 0u;
    return ok;
}

uint16_t gas_ppm_to_u16(float ppm)
{
    if (!(ppm >= 0.0f)) {
        return 0xFFFFu;                  /* "invalid / unknown" marker */
    }
    if (ppm >= 65534.0f) {
        return 65534u;                   /* saturate below the marker */
    }
    return (uint16_t)(ppm + 0.5f);
}
