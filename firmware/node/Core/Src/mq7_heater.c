#include "mq7_heater.h"

void mq7_init(mq7_t *m)
{
#if MQ7_STEADY_LOW
    m->phase = MQ7_PHASE_LOW;
#else
    m->phase = MQ7_PHASE_HIGH;
#endif
    m->t_s = 0u;
    m->cycles = 0u;
}

bool mq7_tick(mq7_t *m)
{
#if MQ7_STEADY_LOW
    if (m->t_s < 0xFFFFFFFFu) { m->t_s++; }
    return false;                      /* never changes phase */
#else
    m->t_s++;
    const uint32_t len = (m->phase == MQ7_PHASE_HIGH) ? MQ7_HIGH_S : MQ7_LOW_S;
    if (m->t_s < len) {
        return false;
    }
    m->t_s = 0u;
    if (m->phase == MQ7_PHASE_HIGH) {
        m->phase = MQ7_PHASE_LOW;
    } else {
        m->phase = MQ7_PHASE_HIGH;
        m->cycles++;
    }
    return true;
#endif
}

bool mq7_in_window(const mq7_t *m)
{
#if MQ7_STEADY_LOW
    return m->t_s >= MQ7_SETTLE_S;
#else
    return m->phase == MQ7_PHASE_LOW && m->t_s >= (MQ7_LOW_S - MQ7_WINDOW_S);
#endif
}

bool mq7_pwm_level(const mq7_t *m, uint32_t step)
{
    if (m->phase == MQ7_PHASE_HIGH) {
        return true;
    }
    return (step % MQ7_PWM_STEPS) < MQ7_LOW_DUTY_STEPS;
}

const char *mq7_phase_name(const mq7_t *m)
{
    return (m->phase == MQ7_PHASE_HIGH) ? "5V" : "1.4V";
}
