/**
 * @file    tft_cells.c
 */
#include "tft_cells.h"
#include "font5x7.h"
#include <string.h>

/* 565 = rrrrrggg gggbbbbb */
#define RGB(r, g, b) ((uint16_t)((((r) & 0xF8u) << 8) | (((g) & 0xFCu) << 3) | ((b) >> 3)))
static const uint16_t k_pal[COL_COUNT] = {
    [COL_BLACK]  = RGB(0, 0, 0),
    [COL_WHITE]  = RGB(255, 255, 255),
    [COL_GREEN]  = RGB(0, 220, 80),
    [COL_YELLOW] = RGB(255, 210, 0),
    [COL_RED]    = RGB(230, 30, 30),
    [COL_BLUE]   = RGB(20, 60, 160),
    [COL_GREY]   = RGB(130, 130, 130),
    [COL_CYAN]   = RGB(0, 200, 230),
    [COL_DKRED]  = RGB(100, 0, 0),
};

uint16_t tft_rgb565(uint8_t color)
{
    return k_pal[(color < COL_COUNT) ? color : COL_WHITE];
}

void tft_clear(tft_cells_t *t)
{
    for (unsigned r = 0; r < TFT_ROWS; r++) {
        tft_fill_row(t, r, COL_WHITE, COL_BLACK);
    }
}

void tft_fill_row(tft_cells_t *t, unsigned row, uint8_t fg, uint8_t bg)
{
    if (row >= TFT_ROWS) {
        return;
    }
    for (unsigned c = 0; c < TFT_COLS; c++) {
        t->c[row][c].ch = ' ';
        t->c[row][c].fg = fg;
        t->c[row][c].bg = bg;
    }
}

void tft_text(tft_cells_t *t, unsigned row, unsigned col, uint8_t fg, uint8_t bg, const char *s)
{
    if (row >= TFT_ROWS || s == NULL) {
        return;
    }
    for (; *s && col < TFT_COLS; s++, col++) {
        unsigned char ch = (unsigned char)*s;
        if (ch < 0x20u || ch > 0x7Eu) {
            ch = '?';
        }
        t->c[row][col].ch = (char)ch;
        t->c[row][col].fg = fg;
        t->c[row][col].bg = bg;
    }
}

bool tft_row_equal(const tft_cells_t *a, const tft_cells_t *b, unsigned row)
{
    return memcmp(a->c[row], b->c[row], sizeof a->c[row]) == 0;
}

/* Colour of pixel (x, yin) inside text row `row` (yin 0..15) */
static uint16_t pix(const tft_cells_t *t, unsigned row, unsigned x, unsigned yin)
{
    const tft_cell_t *cell;
    unsigned xin;
    if (x < TFT_X0) {                                   /* left margin takes the first cell's background */
        cell = &t->c[row][0];
        return tft_rgb565(cell->bg);
    }
    unsigned col = (x - TFT_X0) / TFT_CELL_W;
    if (col >= TFT_COLS) {                              /* right margin takes the last cell's background */
        cell = &t->c[row][TFT_COLS - 1u];
        return tft_rgb565(cell->bg);
    }
    cell = &t->c[row][col];
    xin = (x - TFT_X0) % TFT_CELL_W;
    unsigned sx = xin / 2u, sy = yin / 2u;              /* 2x scaling of the 6x8 character box */
    bool on = false;
    if (sx < 5u && sy < 7u) {
        unsigned char ch = (unsigned char)cell->ch;
        if (ch < 0x20u || ch > 0x7Eu) { ch = '?'; }
        on = ((g_font5x7[ch - 0x20u][sx] >> sy) & 1u) != 0u;
    }
    return tft_rgb565(on ? cell->fg : cell->bg);
}

void tft_render_row(const tft_cells_t *t, unsigned row, uint8_t *dst)
{
    if (row >= TFT_ROWS) {
        return;
    }
    for (unsigned y = 0; y < TFT_CELL_H; y++) {
        for (unsigned x = 0; x < TFT_W; x++) {
            uint16_t c = pix(t, row, x, y);
            *dst++ = (uint8_t)(c >> 8);
            *dst++ = (uint8_t)(c & 0xFFu);
        }
    }
}

uint16_t tft_pixel(const tft_cells_t *t, unsigned x, unsigned y)
{
    if (x >= TFT_W || y >= TFT_H) {
        return 0u;
    }
    return pix(t, y / TFT_CELL_H, x, y % TFT_CELL_H);
}
