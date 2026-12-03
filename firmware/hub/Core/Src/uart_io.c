/**
 * @file    uart_io.c
 * @brief   Interrupt-driven UART console. See uart_io.h.
 */
#include "uart_io.h"
#include "task.h"
#include "semphr.h"
#include "stream_buffer.h"
#include "message_buffer.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define TX_MSG_MAX      160u
#define TX_BUF_BYTES    2048u
#define RX_BUF_BYTES    128u

static UART_HandleTypeDef  *s_huart;
static StreamBufferHandle_t s_rx_sb;
static MessageBufferHandle_t s_tx_mb;
static SemaphoreHandle_t    s_tx_lock;     /* message buffers allow one writer at a time */
static TaskHandle_t         s_tx_task;
static uint8_t              s_rx_byte;
static volatile uint32_t    s_tx_dropped;
static volatile uint32_t    s_rx_errors;

static void uart_tx_task(void *arg)
{
    (void)arg;
    static uint8_t msg[TX_MSG_MAX];
    for (;;) {
        size_t n = xMessageBufferReceive(s_tx_mb, msg, sizeof msg, portMAX_DELAY);
        if (n == 0u) {
            continue;
        }
        (void)ulTaskNotifyTake(pdTRUE, 0);                 /* clear stale notification */
        if (HAL_UART_Transmit_IT(s_huart, msg, (uint16_t)n) == HAL_OK) {
            /* Sleep until HAL_UART_TxCpltCallback; timeout guards a stuck UART */
            (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100));
        }
    }
}

void uart_io_init(UART_HandleTypeDef *huart)
{
    s_huart = huart;
    s_rx_sb = xStreamBufferCreate(RX_BUF_BYTES, 1);
    s_tx_mb = xMessageBufferCreate(TX_BUF_BYTES);
    s_tx_lock = xSemaphoreCreateMutex();
    configASSERT(s_rx_sb && s_tx_mb && s_tx_lock);
    xTaskCreate(uart_tx_task, "uart_tx", 256, NULL, tskIDLE_PRIORITY + 1, &s_tx_task);
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}

static void enqueue(const char *s, size_t n)
{
    if (n == 0u) {
        return;
    }
    if (n > TX_MSG_MAX) {
        n = TX_MSG_MAX;
    }
    if (xSemaphoreTake(s_tx_lock, pdMS_TO_TICKS(20)) == pdTRUE) {
        if (xMessageBufferSend(s_tx_mb, s, n, 0) == 0u) {
            s_tx_dropped++;
        }
        xSemaphoreGive(s_tx_lock);
    } else {
        s_tx_dropped++;
    }
}

void uart_printf(const char *fmt, ...)
{
    char buf[TX_MSG_MAX];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof buf, fmt, ap);
    va_end(ap);
    if (n < 0) {
        return;
    }
    enqueue(buf, ((size_t)n < sizeof buf) ? (size_t)n : sizeof buf - 1u);
}

void uart_write(const char *s)
{
    /* Split long strings (e.g. help text) into message-sized pieces */
    size_t len = strlen(s);
    while (len > 0u) {
        size_t chunk = (len > TX_MSG_MAX) ? TX_MSG_MAX : len;
        enqueue(s, chunk);
        s += chunk;
        len -= chunk;
    }
}

size_t uart_read_byte(char *c, TickType_t wait)
{
    return xStreamBufferReceive(s_rx_sb, c, 1, wait);
}

uint32_t uart_tx_dropped(void) { return s_tx_dropped; }
uint32_t uart_rx_errors(void)  { return s_rx_errors; }

/* ---------------- HAL callbacks (ISR context) ---------------- */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }
    BaseType_t woken = pdFALSE;
    if (xStreamBufferSendFromISR(s_rx_sb, &s_rx_byte, 1, &woken) == 0u) {
        s_rx_errors++;                     /* CLI task not keeping up: byte dropped */
    }
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
    portYIELD_FROM_ISR(woken);
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart || s_tx_task == NULL) {
        return;
    }
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_tx_task, &woken);
    portYIELD_FROM_ISR(woken);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }
    /* Framing / noise / overrun (e.g. garbage at the wrong baud rate):
     * count it, clear it, and keep receiving. The console never locks up. */
    s_rx_errors++;
    __HAL_UART_CLEAR_FLAG(huart, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_PEF | UART_CLEAR_FEF);
    (void)HAL_UART_Receive_IT(s_huart, &s_rx_byte, 1);
}
