/**
 * @file    protocol.h
 * @brief   Node <-> hub UDP message format.
 *
 * All multi-byte fields are little-endian. Packets are serialised byte by
 * byte (no packed structs), so the format is identical on any compiler.
 *
 *  Offset Size Field
 *  0      2    magic       0xCA57
 *  2      1    version     1
 *  3      1    type        PKT_DATA / PKT_HUB
 *  4      2    seq         increments per packet, wraps
 *  6      1    node_id
 *  7      1    payload_len
 *  8      N    payload
 *  8+N    2    crc16       CRC-16/CCITT-FALSE over bytes [0, 8+N)
 *
 *  DATA payload (node -> hub, 8 + 6 x CANARY_NUM_CH = 20 bytes with 2 channels)
 *   0  sys_state  1  flags  2  reset_cause  3  warmup_s_left
 *   4  uptime_ms (u32)
 *   8  CANARY_NUM_CH x { raw_adc u16, ppm u16 (0xFFFF = unknown), ch_state u8, ch_flags u8 }
 *
 *  HUB payload (hub -> node, 4 bytes)
 *   0  ack_seq (u16)  2  cmd  3  hub_flags
 *
 * The receiver checks length, magic, version, type, payload length, CRC
 * and that every enum is in range BEFORE using anything. A packet that
 * fails any check is counted and dropped; it can never change state.
 */
#ifndef PROTOCOL_H
#define PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "canary_config.h"
#include "alarm_fsm.h"

#define PROTO_MAGIC          0xCA57u
#define PROTO_VERSION        1u
#define PROTO_HDR_LEN        8u
#define PROTO_CRC_LEN        2u
#define PROTO_DATA_PAYLOAD   (8u + 6u * CANARY_NUM_CH)
#define PROTO_HUB_PAYLOAD    4u
#define PROTO_MAX_LEN        (PROTO_HDR_LEN + PROTO_DATA_PAYLOAD + PROTO_CRC_LEN)

typedef enum { PKT_DATA = 1, PKT_HUB = 2 } pkt_type_t;

typedef enum { CMD_NONE = 0, CMD_SILENCE = 1, CMD_COUNT } hub_cmd_t;

/* DATA flags */
#define NODE_FLAG_SILENCED    0x01u
#define NODE_FLAG_HUB_LOST    0x02u
#define NODE_FLAG_INJECT      0x04u   /* at least one channel is injected (test mode) */
#define NODE_FLAG_TIMING      0x08u   /* a deadline was missed since last packet */
#define NODE_FLAG_UNCAL       0x10u   /* at least one channel has no R0 yet */

/* per-channel flags */
#define CH_FLAG_INJECTED      0x01u
#define CH_FLAG_DO_ACTIVE     0x02u

typedef enum {
    RESET_POWER_ON = 0,
    RESET_PIN,
    RESET_WATCHDOG,
    RESET_SOFTWARE,
    RESET_OTHER,
    RESET_CAUSE_COUNT
} reset_cause_t;

typedef struct {
    uint16_t raw_adc;
    uint16_t ppm;
    uint8_t  state;     /* ch_state_t */
    uint8_t  flags;
} ch_report_t;

typedef struct {
    uint16_t    seq;
    uint8_t     node_id;
    uint8_t     sys_state;   /* sys_state_t */
    uint8_t     flags;
    uint8_t     reset_cause; /* reset_cause_t */
    uint8_t     warmup_s_left;
    uint32_t    uptime_ms;
    ch_report_t ch[CANARY_NUM_CH];
} data_msg_t;

typedef struct {
    uint16_t seq;
    uint8_t  node_id;
    uint16_t ack_seq;
    uint8_t  cmd;            /* hub_cmd_t */
    uint8_t  hub_flags;
} hub_msg_t;

typedef enum {
    PROTO_OK = 0,
    PROTO_ERR_SHORT,
    PROTO_ERR_MAGIC,
    PROTO_ERR_VERSION,
    PROTO_ERR_TYPE,
    PROTO_ERR_LEN,
    PROTO_ERR_CRC,
    PROTO_ERR_RANGE,
    PROTO_ERR_COUNT
} proto_err_t;

uint16_t crc16_ccitt(const uint8_t *data, size_t len);

/** Encode. Returns number of bytes written, 0 if buf too small. */
size_t proto_encode_data(const data_msg_t *m, uint8_t *buf, size_t cap);
size_t proto_encode_hub(const hub_msg_t *m, uint8_t *buf, size_t cap);

/** Look at the header only. */
proto_err_t proto_peek_type(const uint8_t *buf, size_t len, pkt_type_t *type);

proto_err_t proto_decode_data(const uint8_t *buf, size_t len, data_msg_t *out);
proto_err_t proto_decode_hub(const uint8_t *buf, size_t len, hub_msg_t *out);

const char *proto_err_name(proto_err_t e);

/* ---- sequence tracking (lost / duplicate / reordered detection) ---- */
typedef enum { SEQ_FIRST, SEQ_OK, SEQ_GAP, SEQ_DUP, SEQ_OLD } seq_result_t;

typedef struct {
    bool     have;
    uint16_t last;
    uint32_t lost;
    uint32_t dup;
    uint32_t old;
} seq_tracker_t;

seq_result_t seq_track(seq_tracker_t *t, uint16_t seq);
void seq_reset(seq_tracker_t *t);

#endif /* PROTOCOL_H */
