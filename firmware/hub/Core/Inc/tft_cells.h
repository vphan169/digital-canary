/**
 * @file    tft_cells.h
 * @brief   Colour text-cell screen for the 320x240 ST7789 (pure C).
 *
 * The screen is a grid of 26 x 15 character cells (each 12 x 16 px = 5x7 font
 * drawn at 2x). Only the grid (about 1.2 KB) lives in RAM; pixels are made
 * one text row at a time (320 x 16 px = 10 KB) just before they are sent, so
 * no 150 KB frame buffer is needed and unchanged rows are never re-sent.
 */
#ifndef TFT_CELLS_H
#define TFT_CELLS_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#define TFT_W          320u
#define TFT_H          240u
#define TFT_CELL_W     12u
#define TFT_CELL_H     16u
#define TFT_COLS       26u                       /* 26 * 12 = 312 px, centred (4 px margins) */
#define TFT_ROWS       15u                       /* 15 * 16 = 240 px */
#define TFT_X0         ((TFT_W - TFT_COLS * TFT_CELL_W) / 2u)
#define TFT_ROW_BYTES  (TFT_W * TFT_CELL_H * 2u) /* one text row as RGB565, big-endian */

typedef enum {
    COL_BLACK = 0, COL_WHITE, COL_GREEN, COL_YELLOW, COL_RED,
    COL_BLUE, COL_GREY, COL_CYAN, COL_DKRED, COL_COUNT
} tft_color_t;

typedef struct { char ch; uint8_t fg; uint8_t bg; } tft_cell_t;
typedef struct { tft_cell_t c[TFT_ROWS][TFT_COLS]; } tft_cells_t;

void     tft_clear(tft_cells_t *t);
/** Fill a whole row with blanks in the given colours (title bars, alarm stripes). */
void     tft_fill_row(tft_cells_t *t, unsigned row, uint8_t fg, uint8_t bg);
/** Text at row/col. Characters outside 0x20..0x7E print as '?'. Clips at the right edge. */
void     tft_text(tft_cells_t *t, unsigned row, unsigned col, uint8_t fg, uint8_t bg, const char *s);
bool     tft_row_equal(const tft_cells_t *a, const tft_cells_t *b, unsigned row);
uint16_t tft_rgb565(uint8_t color);
/** Draw one text row into dst (TFT_ROW_BYTES bytes, RGB565 big-endian, ready for the SPI wire). */
void     tft_render_row(const tft_cells_t *t, unsigned row, uint8_t *dst);
/** Colour of the pixel (x,y) of the finished screen. */
uint16_t tft_pixel(const tft_cells_t *t, unsigned x, unsigned y);

#endif
