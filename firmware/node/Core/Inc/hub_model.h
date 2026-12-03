/**
 * @file    hub_model.h
 * @brief   Hub-side state machine (pure C).
 *
 *            first valid DATA            no DATA for NODE_LOST_TIMEOUT_MS
 *   WAITING ------------------> ONLINE ------------------------------> NODE_LOST
 *                                 ^                                        |
 *                                 +------------ valid DATA ----------------+
 *
 * Invalid packets never change state; they only increment counters.
 */
#ifndef HUB_MODEL_H
#define HUB_MODEL_H

#include <stdint.h>
#include <stdbool.h>
#include "protocol.h"

typedef enum { HUB_WAITING = 0, HUB_ONLINE, HUB_NODE_LOST, HUB_STATE_COUNT } hub_state_t;

typedef struct {
    hub_state_t   state;
    data_msg_t    last;           /* last valid DATA */
    bool          have_data;
    bool          silenced;       /* local buzzer silenced by hub button */
    uint8_t       silenced_mask;
    seq_tracker_t seq;
    uint32_t      rx_ok;
    uint32_t      rx_err[PROTO_ERR_COUNT];
    uint32_t      node_lost_events;
    uint32_t      node_resets;    /* reboots detected (uptime went backwards) */
    uint32_t      wdt_resets;     /* of which caused by the watchdog */
} hub_model_t;

typedef enum {
    HUB_EV_NONE = 0,
    HUB_EV_ONLINE,          /* WAITING/LOST -> ONLINE */
    HUB_EV_UPDATE,          /* new data, same link state */
    HUB_EV_NODE_REBOOTED,   /* new data, node restarted */
    HUB_EV_BAD_PACKET,
    HUB_EV_LOST
} hub_event_t;

void hub_model_init(hub_model_t *h);
/** Feed a raw UDP payload. *err gets the decode result. */
hub_event_t hub_model_rx(hub_model_t *h, const uint8_t *buf, size_t len, proto_err_t *err);
/** Called when the node-lost timer expires. */
hub_event_t hub_model_timeout(hub_model_t *h);
/** Hub button pressed. Returns true if the node should be told to silence too. */
bool hub_model_ack(hub_model_t *h);
outputs_t hub_model_outputs(const hub_model_t *h);
const char *hub_state_name(hub_state_t s);

#endif /* HUB_MODEL_H */
