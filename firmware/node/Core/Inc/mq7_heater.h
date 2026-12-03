/**
 * @file    mq7_heater.h
 * @brief   MQ-7 (carbon monoxide) heater cycle: 5 V for 60 s, then ~1.4 V for 90 s.
 *
 * The MQ-7 only senses CO well at the END of the low-voltage phase, so:
 *   - the node drives the heater through a logic-level MOSFET (gate on MQ7_HEATER),
 *   - the 1.4 V phase is made by switching the MOSFET 7 steps on / 25 (= 28 %, 1.4 V / 5 V),
 *   - the CO reading is only taken in the last MQ7_WINDOW_S seconds of the low phase
 *     and held until the next window (so it updates once per 150 s cycle).
 *
 * This file is pure logic (no hardware).
 * CONTINUOUS MODE (MQ7_STEADY_LOW 1, the default): the heater stays at ~1.4 V all the time (no 5 V
 * phase) and CO is read continuously after MQ7_SETTLE_S seconds. Gives a live CO value, at the
 * price of the periodic 5 V clean-up, so the baseline may drift over minutes to hours and the
 * accuracy is lower. Set MQ7_STEADY_LOW 0 for the datasheet cycle (valid reading only in the last
 * MQ7_WINDOW_S seconds of each 150 s cycle, held in between).
 *
 * Set MQ7_HEATER_CYCLE to 0 to keep the heater on 5 V all the time (module boards, or a
 * quick bench test): the CO channel then behaves like every other channel.
 */
#ifndef MQ7_HEATER_H
#define MQ7_HEATER_H

#include <stdint.h>
#include <stdbool.h>

#ifndef MQ7_HEATER_CYCLE
#define MQ7_HEATER_CYCLE     1
#endif

#ifndef MQ7_STEADY_LOW
#define MQ7_STEADY_LOW       1       /* 1 = 1.4 V all the time, live CO; 0 = 60 s / 90 s cycle */
#endif
#define MQ7_SETTLE_S         30u     /* continuous mode: valid this long after power-up */
#define MQ7_HIGH_S           60u     /* 5 V phase (cleans the element)        */
#define MQ7_LOW_S            90u     /* ~1.4 V phase (sensing)                */
#define MQ7_WINDOW_S         5u      /* measure in the last 5 s of the low phase */
#define MQ7_PWM_STEPS        25u     /* PWM steps per period                  */
#define MQ7_LOW_DUTY_STEPS   7u      /* 7/25 = 28 %  ->  0.28 * 5 V = 1.4 V   */
#define MQ7_PWM_STEP_MS      4u      /* 25 steps x 4 ms = 100 ms period (10 Hz) */

typedef enum { MQ7_PHASE_HIGH = 0, MQ7_PHASE_LOW } mq7_phase_t;

typedef struct {
    mq7_phase_t phase;
    uint32_t    t_s;        /* seconds spent in the current phase */
    uint32_t    cycles;     /* completed full cycles              */
} mq7_t;

/** Start a cycle: HIGH phase, t = 0. */
void mq7_init(mq7_t *m);
/** Advance by one second. Returns true if the phase changed. */
bool mq7_tick(mq7_t *m);
/** True while the CO reading is valid (last MQ7_WINDOW_S s of the LOW phase). */
bool mq7_in_window(const mq7_t *m);
/** Heater gate level for PWM step 0..MQ7_PWM_STEPS-1 (always on in the HIGH phase). */
bool mq7_pwm_level(const mq7_t *m, uint32_t step);
const char *mq7_phase_name(const mq7_t *m);

#endif /* MQ7_HEATER_H */
