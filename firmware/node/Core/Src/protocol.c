/**
 * @file    protocol.c
 * @brief   Packet encode / decode / validation. Pure C.
 */
#include "protocol.h"
#include <string.h>

/* ---------- little-endian helpers ---------- */
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

uint16_t crc16_ccitt(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc = (uint16_t)(crc ^ (uint16_t)((uint16_t)data[i] << 8));
        for (int b = 0; b < 8; b++) {
            if (crc & 0x8000u) {
                crc = (uint16_t)((uint16_t)(crc << 1) ^ 0x1021u);
            } else {
                crc = (uint16_t)(crc << 1);
            }
        }
    }
    return crc;
}

static size_t finish(uint8_t *buf, uint8_t type, uint16_t seq, uint8_t node, uint8_t plen)
{
    put16(&buf[0], PROTO_MAGIC);
    buf[2] = PROTO_VERSION;
    buf[3] = type;
    put16(&buf[4], seq);
    buf[6] = node;
    buf[7] = plen;
    const size_t n = PROTO_HDR_LEN + plen;
    put16(&buf[n], crc16_ccitt(buf, n));
    return n + PROTO_CRC_LEN;
}

size_t proto_encode_data(const data_msg_t *m, uint8_t *buf, size_t cap)
{
    const size_t total = PROTO_HDR_LEN + PROTO_DATA_PAYLOAD + PROTO_CRC_LEN;
    if (cap < total) {
        return 0u;
    }
    uint8_t *p = &buf[PROTO_HDR_LEN];
    p[0] = m->sys_state;
    p[1] = m->flags;
    p[2] = m->reset_cause;
    p[3] = m->warmup_s_left;
    put32(&p[4], m->uptime_ms);
    for (unsigned i = 0; i < CANARY_NUM_CH; i++) {
        uint8_t *c = &p[8u + 6u * i];
        put16(&c[0], m->ch[i].raw_adc);
        put16(&c[2], m->ch[i].ppm);
        c[4] = m->ch[i].state;
        c[5] = m->ch[i].flags;
    }
    return finish(buf, PKT_DATA, m->seq, m->node_id, (uint8_t)PROTO_DATA_PAYLOAD);
}

size_t proto_encode_hub(const hub_msg_t *m, uint8_t *buf, size_t cap)
{
    const size_t total = PROTO_HDR_LEN + PROTO_HUB_PAYLOAD + PROTO_CRC_LEN;
    if (cap < total) {
        return 0u;
    }
    uint8_t *p = &buf[PROTO_HDR_LEN];
    put16(&p[0], m->ack_seq);
    p[2] = m->cmd;
    p[3] = m->hub_flags;
    return finish(buf, PKT_HUB, m->seq, m->node_id, (uint8_t)PROTO_HUB_PAYLOAD);
}

/* Validates everything common to all packet types. */
static proto_err_t check_frame(const uint8_t *buf, size_t len, uint8_t want_type, uint8_t want_plen)
{
    if (buf == NULL || len < PROTO_HDR_LEN + PROTO_CRC_LEN) {
        return PROTO_ERR_SHORT;
    }
    if (get16(&buf[0]) != PROTO_MAGIC) {
        return PROTO_ERR_MAGIC;
    }
    if (buf[2] != PROTO_VERSION) {
        return PROTO_ERR_VERSION;
    }
    if (buf[3] != want_type) {
        return PROTO_ERR_TYPE;
    }
    const uint8_t plen = buf[7];
    if (plen != want_plen || len != (size_t)PROTO_HDR_LEN + plen + PROTO_CRC_LEN) {
        return PROTO_ERR_LEN;
    }
    const size_t n = PROTO_HDR_LEN + plen;
    if (crc16_ccitt(buf, n) != get16(&buf[n])) {
        return PROTO_ERR_CRC;
    }
    return PROTO_OK;
}

proto_err_t proto_peek_type(const uint8_t *buf, size_t len, pkt_type_t *type)
{
    if (buf == NULL || len < PROTO_HDR_LEN) {
        return PROTO_ERR_SHORT;
    }
    if (get16(&buf[0]) != PROTO_MAGIC) {
        return PROTO_ERR_MAGIC;
    }
    if (buf[2] != PROTO_VERSION) {
        return PROTO_ERR_VERSION;
    }
    if (buf[3] != PKT_DATA && buf[3] != PKT_HUB) {
        return PROTO_ERR_TYPE;
    }
    *type = (pkt_type_t)buf[3];
    return PROTO_OK;
}

proto_err_t proto_decode_data(const uint8_t *buf, size_t len, data_msg_t *out)
{
    proto_err_t e = check_frame(buf, len, PKT_DATA, (uint8_t)PROTO_DATA_PAYLOAD);
    if (e != PROTO_OK) {
        return e;
    }
    data_msg_t m;
    const uint8_t *p = &buf[PROTO_HDR_LEN];
    m.seq = get16(&buf[4]);
    m.node_id = buf[6];
    m.sys_state = p[0];
    m.flags = p[1];
    m.reset_cause = p[2];
    m.warmup_s_left = p[3];
    m.uptime_ms = get32(&p[4]);
    if (m.sys_state >= SYS_STATE_COUNT || m.reset_cause >= RESET_CAUSE_COUNT) {
        return PROTO_ERR_RANGE;
    }
    for (unsigned i = 0; i < CANARY_NUM_CH; i++) {
        const uint8_t *c = &p[8u + 6u * i];
        m.ch[i].raw_adc = get16(&c[0]);
        m.ch[i].ppm = get16(&c[2]);
        m.ch[i].state = c[4];
        m.ch[i].flags = c[5];
        if (m.ch[i].state >= CH_STATE_COUNT || m.ch[i].raw_adc > 4095u) {
            return PROTO_ERR_RANGE;
        }
    }
    *out = m;   /* only copied out once fully validated */
    return PROTO_OK;
}

proto_err_t proto_decode_hub(const uint8_t *buf, size_t len, hub_msg_t *out)
{
    proto_err_t e = check_frame(buf, len, PKT_HUB, (uint8_t)PROTO_HUB_PAYLOAD);
    if (e != PROTO_OK) {
        return e;
    }
    hub_msg_t m;
    const uint8_t *p = &buf[PROTO_HDR_LEN];
    m.seq = get16(&buf[4]);
    m.node_id = buf[6];
    m.ack_seq = get16(&p[0]);
    m.cmd = p[2];
    m.hub_flags = p[3];
    if (m.cmd >= CMD_COUNT) {
        return PROTO_ERR_RANGE;
    }
    *out = m;
    return PROTO_OK;
}

const char *proto_err_name(proto_err_t e)
{
    static const char *const n[PROTO_ERR_COUNT] = {
        "OK", "SHORT", "MAGIC", "VERSION", "TYPE", "LEN", "CRC", "RANGE"
    };
    return ((unsigned)e < PROTO_ERR_COUNT) ? n[e] : "?";
}

/* ---------- sequence tracking ---------- */
void seq_reset(seq_tracker_t *t)
{
    memset(t, 0, sizeof(*t));
}

seq_result_t seq_track(seq_tracker_t *t, uint16_t seq)
{
    if (!t->have) {
        t->have = true;
        t->last = seq;
        return SEQ_FIRST;
    }
    /* Signed 16-bit difference handles wrap-around (65535 -> 0) */
    const int16_t d = (int16_t)(uint16_t)(seq - t->last);
    if (d == 1) {
        t->last = seq;
        return SEQ_OK;
    }
    if (d == 0) {
        t->dup++;
        return SEQ_DUP;
    }
    if (d < 0) {
        t->old++;
        return SEQ_OLD;
    }
    t->lost += (uint32_t)(d - 1);
    t->last = seq;
    return SEQ_GAP;
}
