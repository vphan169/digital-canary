/**
 * @file    hub_display.h
 * @brief   Renders the hub model into the colour text-cell screen (pure C).
 */
#ifndef HUB_DISPLAY_H
#define HUB_DISPLAY_H

#include "tft_cells.h"
#include "hub_model.h"

/** @param now_ms   hub uptime, @param blink  toggles at ~2 Hz for flashing rows */
void hub_display_render(tft_cells_t *t, const hub_model_t *h, uint32_t now_ms, bool blink);

#endif
