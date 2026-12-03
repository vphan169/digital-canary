/**
 * @file    st7789.h
 * @brief   ST7789 320x240 SPI TFT (Adafruit 2.0") - DMA driven, no polling.
 *
 * Every SPI transfer runs on DMA; the calling task sleeps on a task
 * notification until HAL_SPI_TxCpltCallback fires. Only text rows that
 * changed since the last flush are sent. While one row is on the wire the CPU
 * already draws the next one (two 10 KB row buffers).
 */
#ifndef ST7789_H
#define ST7789_H

#include "main.h"
#include "tft_cells.h"
#include <stdbool.h>

/** MADCTL for the landscape orientation. */
#define ST7789_MADCTL_LANDSCAPE   0xA0u

/** Must be called from a task (it sleeps). SPI is write-only, so a missing display cannot be detected. */
bool     st7789_init(SPI_HandleTypeDef *hspi);
/** Sends every row of `now` that differs from `shown`, then copies those rows into `shown`. */
bool     st7789_flush(const tft_cells_t *now, tft_cells_t *shown);
/** Make the next flush redraw everything. */
void     st7789_invalidate(tft_cells_t *shown);
uint32_t st7789_errors(void);

#endif
