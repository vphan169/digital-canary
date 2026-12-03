/**
 * @file    alarm_fsm.c
 * @brief   Channel / system state machines. Pure C.
 */
#include "alarm_fsm.h"

ch_state_t ch_fsm_step(ch_fsm_t *f, float ppm, uint16_t warn, uint16_t alarm,
                       bool fault, bool do_active)
{
    if (fault) {
        f->state = CH_FAULT;
        return f->state;
    }

    const float h = 1.0f - THRESHOLD_HYSTERESIS;
    const bool known = (ppm >= 0.0f);
    ch_state_t next;

    /* Level the reading would give with no history */
    if (do_active || (known && ppm >= (float)alarm)) {
        next = CH_ALARM;
    } else if (known && ppm >= (float)warn) {
        next = CH_WARNING;
    } else {
        next = CH_NORMAL;
    }

    /* Hysteresis: hold a higher level until the reading is clearly below it */
    if (f->state == CH_ALARM && next < CH_ALARM && known && ppm >= (float)alarm * h) {
        next = CH_ALARM;
    }
    if ((f->state == CH_ALARM || f->state == CH_WARNING) && next < CH_WARNING &&
        known && ppm >= (float)warn * h) {
        next = CH_WARNING;
    }
    /* Coming out of FAULT just takes the computed level */

    f->state = next;
    return f->state;
}

void sys_fsm_init(sys_fsm_t *s)
{
    s->state = SYS_WARMUP;
    s->warmup_done = false;
    s->silenced = false;
    s->alarm_mask = 0u;
    s->fault_mask = 0u;
    s->warn_mask = 0u;
    s->silenced_mask = 0u;
}

void sys_fsm_warmup_done(sys_fsm_t *s)
{
    s->warmup_done = true;
}

bool sys_fsm_update(sys_fsm_t *s, const ch_state_t ch[CANARY_NUM_CH])
{
    uint8_t am = 0u, fm = 0u, wm = 0u;
    for (unsigned i = 0; i < CANARY_NUM_CH; i++) {
        if (ch[i] == CH_ALARM)   { am |= (uint8_t)(1u << i); }
        if (ch[i] == CH_FAULT)   { fm |= (uint8_t)(1u << i); }
        if (ch[i] == CH_WARNING) { wm |= (uint8_t)(1u << i); }
    }

    sys_state_t next;
    if (!s->warmup_done) {
        next = SYS_WARMUP;
    } else if (am) {
        next = SYS_ALARM;
    } else if (fm) {
        next = SYS_FAULT;
    } else if (wm) {
        next = SYS_WARNING;
    } else {
        next = SYS_NORMAL;
    }

    /* Silence logic: a channel that was not in alarm when the user pressed
     * ACK re-arms the buzzer. Leaving ALARM/FAULT clears the silence. */
    if (s->silenced) {
        const uint8_t active = (uint8_t)(am | fm);
        if ((active & (uint8_t)~s->silenced_mask) != 0u || active == 0u) {
            s->silenced = false;
            s->silenced_mask = 0u;
        }
    }

    const bool changed = (next != s->state) || (am != s->alarm_mask) ||
                         (fm != s->fault_mask) || (wm != s->warn_mask);
    s->state = next;
    s->alarm_mask = am;
    s->fault_mask = fm;
    s->warn_mask = wm;
    return changed;
}

bool sys_fsm_ack(sys_fsm_t *s)
{
    if (s->state == SYS_ALARM || s->state == SYS_FAULT) {
        const bool was = s->silenced;
        s->silenced = true;
        s->silenced_mask = (uint8_t)(s->alarm_mask | s->fault_mask);
        return !was;
    }
    return false;
}

outputs_t sys_fsm_outputs(const sys_fsm_t *s)
{
    outputs_t o = { PAT_OFF, PAT_OFF };
    switch (s->state) {
    case SYS_WARMUP:  o.led = PAT_SLOW_BLINK; o.buzzer = PAT_OFF;   break;
    case SYS_NORMAL:  o.led = PAT_OFF;        o.buzzer = PAT_OFF;   break;
    case SYS_WARNING: o.led = PAT_SLOW_BLINK; o.buzzer = PAT_OFF;   break;
    case SYS_ALARM:   o.led = PAT_ON;         o.buzzer = PAT_ON;    break;
    case SYS_FAULT:   o.led = PAT_FAST_BLINK; o.buzzer = PAT_CHIRP; break;
    default:          o.led = PAT_FAST_BLINK; o.buzzer = PAT_ON;    break; /* fail loud */
    }
    if (s->silenced) {
        o.buzzer = PAT_OFF;
    }
    return o;
}

bool pattern_level(pattern_t p, uint32_t tick)
{
    switch (p) {
    case PAT_OFF:        return false;
    case PAT_ON:         return true;
    case PAT_SLOW_BLINK: return (tick % 10u) < 5u;
    case PAT_FAST_BLINK: return (tick % 2u) == 0u;
    case PAT_CHIRP:      return (tick % 20u) == 0u;
    default:             return true;   /* unknown pattern: fail loud */
    }
}

const char *ch_state_name(ch_state_t s)
{
    static const char *const n[CH_STATE_COUNT] = { "OK", "WARN", "ALARM", "FAULT" };
    return ((unsigned)s < CH_STATE_COUNT) ? n[s] : "?";
}

const char *sys_state_name(sys_state_t s)
{
    static const char *const n[SYS_STATE_COUNT] = { "WARMUP", "NORMAL", "WARNING", "ALARM", "FAULT" };
    return ((unsigned)s < SYS_STATE_COUNT) ? n[s] : "?";
}
