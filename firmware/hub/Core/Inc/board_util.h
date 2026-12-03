/**
 * @file    board_util.h
 * @brief   Reset cause, DWT cycle timing, watchdog supervisor.
 */
#ifndef BOARD_UTIL_H
#define BOARD_UTIL_H

#include "main.h"
#include "protocol.h"
#include <stdint.h>
#include <stdbool.h>

/** Read and clear the RCC reset flags. Call once, early. */
reset_cause_t board_reset_cause(void);
const char   *board_reset_name(reset_cause_t r);

/** Enable the Cortex-M7 DWT cycle counter (used for execution-time stats). */
void     dwt_init(void);
static inline uint32_t dwt_cycles(void) { return DWT->CYCCNT; }
uint32_t dwt_us(uint32_t cycles);

/* ---- Watchdog supervisor ----
 * Each monitored task calls wdg_checkin(bit) every time it completes a cycle.
 * A FreeRTOS software timer runs every SUPERVISOR_PERIOD_MS; it refreshes
 * the IWDG only if EVERY bit in `required` was set during that window.
 * A hung or starved task => no refresh => hardware reset in ~3 s.        */
void     wdg_supervisor_start(IWDG_HandleTypeDef *hiwdg, uint32_t required);
void     wdg_checkin(uint32_t bit);
uint32_t wdg_missed_windows(void);

#endif /* BOARD_UTIL_H */
