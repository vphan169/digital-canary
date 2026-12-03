/**
 * @file    alarm_fsm.h
 * @brief   Channel and system state machines + LED/buzzer patterns.
 *
 *  Channel FSM (one per gas):
 *
 *        ppm>=warn          ppm>=alarm or DO edge
 *   NORMAL ------> WARNING -----------------------> ALARM
 *     ^  <------     ^   <-----------------------    |
 *     |  ppm<0.9warn |      ppm<0.9alarm & DO clear  |
 *     |                                              |
 *     +------ FAULT <---- sensor disconnected (from any state)
 *             leaves FAULT after 1 s of good readings
 *
 *  System FSM:
 *   WARMUP --(timer)--> NORMAL/WARNING/ALARM/FAULT = worst channel,
 *   priority ALARM > FAULT > WARNING > NORMAL.
 *   ACK (button or hub) silences the buzzer; the LED stays on.
 *   A NEW channel entering ALARM re-sounds the buzzer.
 */
#ifndef ALARM_FSM_H
#define ALARM_FSM_H

#include <stdint.h>
#include <stdbool.h>
#include "canary_config.h"

typedef enum {
    CH_NORMAL = 0,
    CH_WARNING,
    CH_ALARM,
    CH_FAULT,
    CH_STATE_COUNT
} ch_state_t;

typedef enum {
    SYS_WARMUP = 0,
    SYS_NORMAL,
    SYS_WARNING,
    SYS_ALARM,
    SYS_FAULT,
    SYS_STATE_COUNT
} sys_state_t;

typedef enum {
    PAT_OFF = 0,
    PAT_ON,
    PAT_SLOW_BLINK,   /* 1 Hz, 50 % */
    PAT_FAST_BLINK,   /* 5 Hz, 50 % */
    PAT_CHIRP,        /* 100 ms on every 2 s */
    PAT_COUNT
} pattern_t;

typedef struct {
    pattern_t led;
    pattern_t buzzer;
} outputs_t;

typedef struct {
    ch_state_t state;
} ch_fsm_t;

typedef struct {
    sys_state_t state;
    bool        warmup_done;
    bool        silenced;
    uint8_t     alarm_mask;      /* bit n = channel n in ALARM */
    uint8_t     fault_mask;      /* bit n = channel n in FAULT */
    uint8_t     warn_mask;
    uint8_t     silenced_mask;   /* alarm_mask at the time of the ACK */
} sys_fsm_t;

/** Evaluate one channel. ppm < 0 means "unknown" (not calibrated): stays NORMAL unless DO fires. */
ch_state_t ch_fsm_step(ch_fsm_t *f, float ppm, uint16_t warn, uint16_t alarm,
                       bool fault, bool do_active);

void sys_fsm_init(sys_fsm_t *s);
/** Recompute the system state from the channel states. Returns true if anything changed. */
bool sys_fsm_update(sys_fsm_t *s, const ch_state_t ch[CANARY_NUM_CH]);
void sys_fsm_warmup_done(sys_fsm_t *s);
/** Acknowledge (silence). Returns true if it had an effect. */
bool sys_fsm_ack(sys_fsm_t *s);

outputs_t sys_fsm_outputs(const sys_fsm_t *s);

/** Pattern level for a given 100 ms tick counter. */
bool pattern_level(pattern_t p, uint32_t tick);

const char *ch_state_name(ch_state_t s);
const char *sys_state_name(sys_state_t s);

#endif /* ALARM_FSM_H */
