/**
 * @file    cli.c
 * @brief   Strict command parser. Pure C.
 */
#include "cli.h"
#include "canary_config.h"
#include <string.h>
#include <stdlib.h>
#include <errno.h>

#define MAX_TOKENS 5

static int tokenize(char *s, char *tok[], int max)
{
    int n = 0;
    while (*s) {
        while (*s == ' ' || *s == '\t') { s++; }
        if (!*s) { break; }
        if (n == max) { return max + 1; }   /* too many */
        tok[n++] = s;
        while (*s && *s != ' ' && *s != '\t') { s++; }
        if (*s) { *s++ = '\0'; }
    }
    return n;
}

static void lower(char *s)
{
    for (; *s; s++) {
        if (*s >= 'A' && *s <= 'Z') { *s = (char)(*s - 'A' + 'a'); }
    }
}

/* Strict unsigned decimal parse: digits only, no sign, no trailing junk. */
static cli_err_t parse_u32(const char *s, uint32_t lo, uint32_t hi, uint32_t *out)
{
    if (s == NULL || *s == '\0') {
        return CLI_ERR_NUMBER;
    }
    for (const char *p = s; *p; p++) {
        if (*p < '0' || *p > '9') {
            return CLI_ERR_NUMBER;
        }
    }
    if (strlen(s) > 9u) {           /* > 999 999 999: certainly out of range */
        return CLI_ERR_RANGE;
    }
    errno = 0;
    unsigned long v = strtoul(s, NULL, 10);
    if (errno != 0 || v < lo || v > hi) {
        return CLI_ERR_RANGE;
    }
    *out = (uint32_t)v;
    return CLI_OK;
}

static cli_err_t parse_ch(const char *s, bool allow_all, uint8_t *out)
{
    if (allow_all && strcmp(s, "all") == 0) {
        *out = CLI_CH_ALL;
        return CLI_OK;
    }
    uint32_t v;
    cli_err_t e = parse_u32(s, 0u, CANARY_NUM_CH - 1u, &v);
    if (e == CLI_OK) {
        *out = (uint8_t)v;
    }
    return e;
}

typedef struct { const char *name; cli_cmd_id_t id; int nargs; } cmd_def_t;

static const cmd_def_t k_cmds[] = {
    { "help",       CMD_HELP,       0 },
    { "?",          CMD_HELP,       0 },
    { "inject",     CMD_INJECT,     2 },
    { "clear",      CMD_CLEAR,      1 },
    { "cal",        CMD_CAL,        0 },
    { "ack",        CMD_ACK,        0 },
    { "hang",       CMD_HANG,       0 },
    { "watch",      CMD_WATCH,      0 },
#if !CANARY_LITE
    { "status",     CMD_STATUS,     0 },
    { "stats",      CMD_STATS,      0 },
    { "thr",        CMD_THR,        3 },
    { "r0",         CMD_R0,         2 },
    { "skipwarmup", CMD_SKIPWARM,   0 },
    { "badpkt",     CMD_BADPKT,     1 },
    { "resetstats", CMD_RESETSTATS, 0 },
    { "reboot",     CMD_REBOOT,     0 },
#endif
};

cli_err_t cli_parse(const char *line, cli_cmd_t *out)
{
    if (line == NULL) {
        return CLI_ERR_EMPTY;
    }
    if (strlen(line) > CLI_LINE_MAX) {
        return CLI_ERR_TOO_LONG;
    }
    char work[CLI_LINE_MAX + 1u];
    strcpy(work, line);
    for (const char *p = work; *p; p++) {
        if ((unsigned char)*p < 0x20u && *p != '\t') { return CLI_ERR_BAD_CHAR; }
        if ((unsigned char)*p > 0x7Eu)               { return CLI_ERR_BAD_CHAR; }
    }
    lower(work);

    char *tok[MAX_TOKENS];
    int n = tokenize(work, tok, MAX_TOKENS);
    if (n == 0) {
        return CLI_ERR_EMPTY;
    }
    if (n > MAX_TOKENS) {
        return CLI_ERR_ARGS;
    }

    const cmd_def_t *def = NULL;
    for (size_t i = 0; i < sizeof(k_cmds) / sizeof(k_cmds[0]); i++) {
        if (strcmp(tok[0], k_cmds[i].name) == 0) {
            def = &k_cmds[i];
            break;
        }
    }
    if (def == NULL) {
        return CLI_ERR_UNKNOWN;
    }
    if (n - 1 != def->nargs) {
        return CLI_ERR_ARGS;
    }

    cli_cmd_t c = { def->id, 0u, 0u, 0u };
    cli_err_t e = CLI_OK;
    switch (def->id) {
    case CMD_INJECT:
        e = parse_ch(tok[1], false, &c.ch);
        if (e == CLI_OK) { e = parse_u32(tok[2], 0u, 65000u, &c.a); }
        break;
    case CMD_CLEAR:
        e = parse_ch(tok[1], true, &c.ch);
        break;
#if !CANARY_LITE
    case CMD_THR:
        e = parse_ch(tok[1], false, &c.ch);
        if (e == CLI_OK) { e = parse_u32(tok[2], 1u, 65000u, &c.a); }
        if (e == CLI_OK) { e = parse_u32(tok[3], 1u, 65000u, &c.b); }
        if (e == CLI_OK && c.a >= c.b) { e = CLI_ERR_RANGE; }   /* warn must be < alarm */
        break;
    case CMD_R0:
        e = parse_ch(tok[1], false, &c.ch);
        if (e == CLI_OK) { e = parse_u32(tok[2], 10u, 10000000u, &c.a); }
        break;
    case CMD_BADPKT: {
        static const char *const kinds[BADPKT_COUNT] = { "crc", "magic", "len", "range", "junk" };
        e = CLI_ERR_RANGE;
        for (uint32_t k = 0; k < BADPKT_COUNT; k++) {
            if (strcmp(tok[1], kinds[k]) == 0) { c.a = k; e = CLI_OK; break; }
        }
        break;
    }
#endif
    default:
        break;
    }
    if (e == CLI_OK) {
        *out = c;
    }
    return e;
}

const char *cli_err_name(cli_err_t e)
{
    static const char *const n[CLI_ERR_COUNT] = {
        "ok", "empty line", "unknown command (type help)", "wrong number of arguments",
        "not a number", "value out of range", "line too long", "invalid character"
    };
    return ((unsigned)e < CLI_ERR_COUNT) ? n[e] : "?";
}

const char *cli_help_text(void)
{
#if CANARY_LITE
    return
        "Commands:\r\n"
        "  watch                    live readings twice a second (any key stops)\r\n"
        "  inject <ch> <ppm>        override channel with a test value (safe demo)\r\n"
        "  clear <ch|all>           stop injecting, back to the real sensor\r\n"
        "  cal                      re-calibrate R0 now (sensors must be in clean air)\r\n"
        "  ack                      silence the buzzer\r\n"
        "  hang                     freeze the sensor task (watchdog test)\r\n"
        "Channels: 0 = ALC, 1 = CO\r\n";
#else
    return
        "Commands:\r\n"
        "  status                   current readings and states\r\n"
        "  stats                    timing / packet / error counters\r\n"
        "  watch                    live readings twice a second (any key stops)\r\n"
        "  inject <ch> <ppm>        override channel with a test value (safe demo)\r\n"
        "  clear <ch|all>           stop injecting, back to the real sensor\r\n"
        "  thr <ch> <warn> <alarm>  set thresholds in ppm (warn < alarm)\r\n"
        "  cal                      re-calibrate R0 now (sensors must be in clean air)\r\n"
        "  r0 <ch> <ohms>           set R0 manually\r\n"
        "  skipwarmup               end the warm-up period now\r\n"
        "  ack                      silence the buzzer\r\n"
        "  hang                     freeze the sensor task (watchdog test)\r\n"
        "  badpkt <crc|magic|len|range|junk>  send a corrupted packet to the peer\r\n"
        "  resetstats               zero the counters\r\n"
        "  reboot                   software reset\r\n"
        "Channels: 0 = ALC, 1 = CO\r\n";
#endif
}

/* ---------- line assembler ---------- */
void cli_line_init(cli_line_t *l)
{
    l->len = 0u;
    l->overflow = false;
    l->bad_char = false;
    l->buf[0] = '\0';
}

line_result_t cli_line_feed(cli_line_t *l, char c)
{
    if (c == '\r' || c == '\n') {
        if (l->overflow) {
            cli_line_init(l);
            return LINE_OVERFLOW;
        }
        if (l->bad_char) {
            cli_line_init(l);
            return LINE_BAD_CHAR;
        }
        if (l->len == 0u) {
            return LINE_NONE;            /* ignore blank lines / CRLF pairs */
        }
        l->buf[l->len] = '\0';
        l->len = 0u;
        return LINE_READY;
    }
    if (c == '\b' || c == 0x7F) {        /* backspace */
        if (l->len > 0u) { l->len--; }
        return LINE_NONE;
    }
    if ((unsigned char)c < 0x20u || (unsigned char)c > 0x7Eu) {
        l->bad_char = true;
        return LINE_NONE;
    }
    if (l->len >= CLI_LINE_MAX) {
        l->overflow = true;              /* keep discarding until end of line */
        return LINE_NONE;
    }
    l->buf[l->len++] = c;
    return LINE_NONE;
}
