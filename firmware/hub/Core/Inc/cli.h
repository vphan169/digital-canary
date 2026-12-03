/**
 * @file    cli.h
 * @brief   Serial command parser (used for testing).
 *
 * Every input is checked: unknown commands, missing/extra arguments,
 * non-numeric or out-of-range numbers, over-long lines and non-printable
 * bytes all produce an "ERR ..." reply and leave the system unchanged.
 */
#ifndef CLI_H
#define CLI_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define CLI_LINE_MAX 64u

typedef enum {
    CMD_HELP = 0,
    CMD_STATUS,
    CMD_STATS,
    CMD_INJECT,      /* inject <ch> <ppm>        */
    CMD_CLEAR,       /* clear <ch|all>           */
    CMD_THR,         /* thr <ch> <warn> <alarm>  */
    CMD_CAL,         /* cal                      */
    CMD_R0,          /* r0 <ch> <ohms>           */
    CMD_SKIPWARM,    /* skipwarmup               */
    CMD_ACK,         /* ack                      */
    CMD_HANG,        /* hang  (watchdog test)    */
    CMD_BADPKT,      /* badpkt <crc|magic|len|range|junk> */
    CMD_RESETSTATS,  /* resetstats               */
    CMD_REBOOT,      /* reboot                   */
    CMD_WATCH,       /* watch  (toggle live readings) */
    CLI_CMD_COUNT
} cli_cmd_id_t;

typedef enum {
    BADPKT_CRC = 0, BADPKT_MAGIC, BADPKT_LEN, BADPKT_RANGE, BADPKT_JUNK, BADPKT_COUNT
} badpkt_kind_t;

#define CLI_CH_ALL 0xFFu

typedef struct {
    cli_cmd_id_t id;
    uint8_t      ch;        /* 0..CANARY_NUM_CH-1 or CLI_CH_ALL */
    uint32_t     a;         /* first numeric argument  */
    uint32_t     b;         /* second numeric argument */
} cli_cmd_t;

typedef enum {
    CLI_OK = 0,
    CLI_ERR_EMPTY,
    CLI_ERR_UNKNOWN,
    CLI_ERR_ARGS,       /* wrong number of arguments */
    CLI_ERR_NUMBER,     /* not a number */
    CLI_ERR_RANGE,      /* number out of range */
    CLI_ERR_TOO_LONG,
    CLI_ERR_BAD_CHAR,
    CLI_ERR_COUNT
} cli_err_t;

cli_err_t cli_parse(const char *line, cli_cmd_t *out);
const char *cli_err_name(cli_err_t e);
const char *cli_help_text(void);

/* ---- line assembler: feed bytes from the UART, get complete lines ---- */
typedef struct {
    char     buf[CLI_LINE_MAX + 1u];
    size_t   len;
    bool     overflow;
    bool     bad_char;
} cli_line_t;

typedef enum { LINE_NONE = 0, LINE_READY, LINE_OVERFLOW, LINE_BAD_CHAR } line_result_t;

void cli_line_init(cli_line_t *l);
/** Feed one byte. When it returns LINE_READY, l->buf holds the NUL-terminated line. */
line_result_t cli_line_feed(cli_line_t *l, char c);

#endif /* CLI_H */
