/**
 * @file    hub_model.c
 * @brief   Hub state machine. Pure C.
 */
#include "hub_model.h"
#include <string.h>

void hub_model_init(hub_model_t *h)
{
    memset(h, 0, sizeof(*h));
    h->state = HUB_WAITING;
    seq_reset(&h->seq);
}

static uint8_t active_mask(const data_msg_t *m)
{
    uint8_t mask = 0u;
    for (unsigned i = 0; i < CANARY_NUM_CH; i++) {
        if (m->ch[i].state == CH_ALARM || m->ch[i].state == CH_FAULT) {
            mask |= (uint8_t)(1u << i);
        }
    }
    return mask;
}

hub_event_t hub_model_rx(hub_model_t *h, const uint8_t *buf, size_t len, proto_err_t *err)
{
    data_msg_t m;
    proto_err_t e = proto_decode_data(buf, len, &m);
    if (err) { *err = e; }
    if (e != PROTO_OK) {
        h->rx_err[e]++;
        return HUB_EV_BAD_PACKET;
    }

    hub_event_t ev = HUB_EV_UPDATE;

    /* Node reboot: uptime went backwards. Restart sequence tracking. */
    if (h->have_data && m.uptime_ms < h->last.uptime_ms) {
        h->node_resets++;
        if (m.reset_cause == RESET_WATCHDOG) {
            h->wdt_resets++;
        }
        h->seq.have = false;          /* restart sequence tracking, keep the counters */
        ev = HUB_EV_NODE_REBOOTED;
    }
    (void)seq_track(&h->seq, m.seq);

    if (h->state != HUB_ONLINE) {
        ev = HUB_EV_ONLINE;
    }
    h->state = HUB_ONLINE;
    h->last = m;
    h->have_data = true;
    h->rx_ok++;

    /* Re-arm the hub buzzer if a new channel goes into alarm/fault */
    if (h->silenced) {
        const uint8_t act = active_mask(&m);
        if ((act & (uint8_t)~h->silenced_mask) != 0u || act == 0u) {
            h->silenced = false;
        }
    }
    return ev;
}

hub_event_t hub_model_timeout(hub_model_t *h)
{
    if (h->state == HUB_ONLINE) {
        h->state = HUB_NODE_LOST;
        h->node_lost_events++;
        h->silenced = false;           /* a new problem: sound again */
        return HUB_EV_LOST;
    }
    return HUB_EV_NONE;
}

bool hub_model_ack(hub_model_t *h)
{
    h->silenced = true;
    h->silenced_mask = h->have_data ? active_mask(&h->last) : 0u;
    /* Only forward to the node if it is reachable and alarming */
    return h->state == HUB_ONLINE &&
           (h->last.sys_state == SYS_ALARM || h->last.sys_state == SYS_FAULT);
}

outputs_t hub_model_outputs(const hub_model_t *h)
{
    outputs_t o = { PAT_OFF, PAT_OFF };
    switch (h->state) {
    case HUB_WAITING:
        o.led = PAT_SLOW_BLINK;
        break;
    case HUB_NODE_LOST:
        o.led = PAT_FAST_BLINK;
        o.buzzer = PAT_CHIRP;
        break;
    case HUB_ONLINE:
        switch ((sys_state_t)h->last.sys_state) {
        case SYS_ALARM:   o.led = PAT_ON;         o.buzzer = PAT_ON;    break;
        case SYS_FAULT:   o.led = PAT_FAST_BLINK; o.buzzer = PAT_CHIRP; break;
        case SYS_WARNING: o.led = PAT_SLOW_BLINK; break;
        default: break;
        }
        break;
    default:
        o.led = PAT_FAST_BLINK; o.buzzer = PAT_ON;
        break;
    }
    if (h->silenced) {
        o.buzzer = PAT_OFF;
    }
    return o;
}

const char *hub_state_name(hub_state_t s)
{
    static const char *const n[HUB_STATE_COUNT] = { "WAITING", "ONLINE", "NODE LOST" };
    return ((unsigned)s < HUB_STATE_COUNT) ? n[s] : "?";
}
