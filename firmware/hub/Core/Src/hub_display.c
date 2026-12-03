/**
 * @file    hub_display.c
 * @brief   TFT layout (26 columns x 15 rows of 12x16 px cells):
 *
 *   row  0  DIGITAL CANARY         ONLINE   (blue title bar)
 *   row  3  ALC     16 ppm  OK              (green / yellow / red / cyan by state)
 *   row  5  CO     250 ppm  ALARM           (alarm rows flash red)
 *   row  8  NODE: ALARM  (sil / TEST / warm-up)
 *   row 10  rx 1234  bad 3  lost 0
 *   row 14  up 00:12:34  resets 1
 */
#include "hub_display.h"
#include "gas_model.h"
#include <stdio.h>
#include <string.h>

static void fmt_ppm(char *out, size_t n, uint16_t ppm, uint8_t state)
{
    if (state == CH_FAULT) {
        snprintf(out, n, "  ----");
    } else if (ppm == 0xFFFFu) {
        snprintf(out, n, "   ???");          /* not calibrated yet */
    } else if (ppm >= 10000u) {
        snprintf(out, n, "%4uk", (unsigned)(ppm / 1000u));
    } else {
        snprintf(out, n, "%6u", (unsigned)ppm);
    }
}

static uint8_t ch_color(uint8_t state)
{
    switch (state) {
    case CH_NORMAL:  return COL_GREEN;
    case CH_WARNING: return COL_YELLOW;
    case CH_ALARM:   return COL_WHITE;      /* on a red stripe */
    default:         return COL_CYAN;       /* FAULT */
    }
}

static uint8_t sys_color(uint8_t state)
{
    switch (state) {
    case SYS_NORMAL:  return COL_GREEN;
    case SYS_WARNING: return COL_YELLOW;
    case SYS_ALARM:   return COL_WHITE;
    case SYS_WARMUP:  return COL_CYAN;
    default:          return COL_CYAN;
    }
}

void hub_display_render(tft_cells_t *t, const hub_model_t *h, uint32_t now_ms, bool blink)
{
    char line[48];
    tft_clear(t);

    /* Title bar */
    tft_fill_row(t, 0, COL_WHITE, COL_BLUE);
    tft_text(t, 0, 1, COL_WHITE, COL_BLUE, "DIGITAL CANARY");
    if (h->state == HUB_ONLINE) {
        tft_text(t, 0, 19, COL_GREEN, COL_BLUE, "ONLINE");
    } else if (h->state == HUB_NODE_LOST) {
        tft_text(t, 0, 21, COL_RED, COL_BLUE, "LOST");
    } else {
        tft_text(t, 0, 21, COL_YELLOW, COL_BLUE, "WAIT");
    }

    if (h->state == HUB_WAITING) {
        tft_text(t, 5, 1, COL_WHITE, COL_BLACK, "Waiting for sensor node");
        tft_text(t, 7, 1, COL_GREY,  COL_BLACK, "on Ethernet ...");
        snprintf(line, sizeof line, "bad packets %lu", (unsigned long)(h->rx_err[PROTO_ERR_CRC] +
                 h->rx_err[PROTO_ERR_MAGIC] + h->rx_err[PROTO_ERR_LEN] + h->rx_err[PROTO_ERR_RANGE] +
                 h->rx_err[PROTO_ERR_SHORT] + h->rx_err[PROTO_ERR_VERSION] + h->rx_err[PROTO_ERR_TYPE]));
        tft_text(t, 9, 1, COL_GREY, COL_BLACK, line);
    } else {
        const bool lost = (h->state == HUB_NODE_LOST);

        /* Channel rows (last known values, shown grey when the node is lost) */
        for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
            const ch_report_t *r = &h->last.ch[ch];
            const unsigned row = 3u + 2u * ch;
            char ppm[10];
            fmt_ppm(ppm, sizeof ppm, r->ppm, r->state);
            snprintf(line, sizeof line, "%-4.4s%s %s  %-5s%s", g_channel_cfg[ch].label, ppm,
                     (r->state == CH_FAULT) ? "   " : "ppm", ch_state_name((ch_state_t)r->state),
                     (r->flags & CH_FLAG_INJECTED) ? "*" : "");
            uint8_t fg = lost ? COL_GREY : ch_color(r->state);
            uint8_t bg = COL_BLACK;
            if (r->state == CH_ALARM && !lost) {
                bg = blink ? COL_RED : COL_DKRED;
                tft_fill_row(t, row, fg, bg);
            }
            tft_text(t, row, 1, fg, bg, line);
        }

        /* Node status row */
        if (lost) {
            const uint8_t bg = blink ? COL_RED : COL_BLACK;
            tft_fill_row(t, 8, COL_WHITE, bg);
            tft_text(t, 8, 5, COL_WHITE, bg, "!! NODE LOST !!");
        } else {
            const char *extra = "";
            if (h->last.sys_state == SYS_WARMUP)          { extra = " warm-up"; }
            else if (h->last.flags & NODE_FLAG_SILENCED)  { extra = " (silenced)"; }
            else if (h->last.flags & NODE_FLAG_INJECT)    { extra = " TEST"; }
            snprintf(line, sizeof line, "NODE: %s%s", sys_state_name((sys_state_t)h->last.sys_state), extra);
            uint8_t fg = sys_color(h->last.sys_state);
            uint8_t bg = COL_BLACK;
            if (h->last.sys_state == SYS_ALARM) {
                bg = blink ? COL_RED : COL_DKRED;
                tft_fill_row(t, 8, fg, bg);
            }
            tft_text(t, 8, 1, fg, bg, line);
            if (h->last.sys_state == SYS_WARMUP) {
                snprintf(line, sizeof line, "%3us", (unsigned)h->last.warmup_s_left);
                tft_text(t, 8, 21, COL_CYAN, COL_BLACK, line);
            }
        }

        uint32_t bad = 0;
        for (unsigned e = 1; e < PROTO_ERR_COUNT; e++) { bad += h->rx_err[e]; }
        snprintf(line, sizeof line, "rx %lu  bad %lu  lost %lu", (unsigned long)h->rx_ok,
                 (unsigned long)bad, (unsigned long)h->seq.lost);
        tft_text(t, 10, 1, COL_GREY, COL_BLACK, line);
    }

    const uint32_t s = now_ms / 1000u;
    snprintf(line, sizeof line, "up %02lu:%02lu:%02lu  resets %lu", (unsigned long)(s / 3600u),
             (unsigned long)((s / 60u) % 60u), (unsigned long)(s % 60u), (unsigned long)h->node_resets);
    tft_text(t, 14, 1, COL_GREY, COL_BLACK, line);
}
