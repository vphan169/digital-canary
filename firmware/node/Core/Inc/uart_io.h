/**
 * @file    uart_io.h
 * @brief   Interrupt-driven UART console for FreeRTOS (no polling).
 *
 *  RX: HAL_UART_Receive_IT, 1 byte at a time. The RX-complete ISR pushes
 *      the byte into a FreeRTOS stream buffer and re-arms. The CLI task
 *      blocks on the stream buffer (uses no CPU while waiting).
 *  TX: uart_printf() formats into a message buffer (never blocks the
 *      caller for long; drops and counts if full). A TX task sends each
 *      message with HAL_UART_Transmit_IT and sleeps until TX-complete.
 *
 *  Do NOT call uart_printf from an ISR. Integers only (no %f) so newlib-nano
 *  does not need printf float support.
 */
#ifndef UART_IO_H
#define UART_IO_H

#include "main.h"
#include "canary_config.h"
#include "FreeRTOS.h"
#include <stdint.h>
#include <stddef.h>

void     uart_io_init(UART_HandleTypeDef *huart);
void     uart_printf(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
void     uart_write(const char *s);
/** Block until a byte arrives (or timeout). Returns 1 if a byte was read. */
size_t   uart_read_byte(char *c, TickType_t wait);
uint32_t uart_tx_dropped(void);
uint32_t uart_rx_errors(void);

/* Debug log lines: printed in the FULL build, compiled out (dead code) in the LITE build. */
#if CANARY_LITE
#define LOG(...)   do { if (0) { uart_printf(__VA_ARGS__); } } while (0)
#define LOGS(s)    do { if (0) { uart_write(s); } } while (0)
#else
#define LOG(...)   uart_printf(__VA_ARGS__)
#define LOGS(s)    uart_write(s)
#endif

#endif /* UART_IO_H */
