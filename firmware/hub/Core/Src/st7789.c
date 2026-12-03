/**
 * @file    st7789.c
 * @brief   ST7789 driver: HAL SPI DMA + FreeRTOS task notifications.
 */
#include "st7789.h"
#include "hub_pins.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>

#define CMD_SWRESET 0x01u
#define CMD_SLPOUT  0x11u
#define CMD_NORON   0x13u
#define CMD_INVON   0x21u
#define CMD_DISPON  0x29u
#define CMD_CASET   0x2Au
#define CMD_RASET   0x2Bu
#define CMD_RAMWR   0x2Cu
#define CMD_MADCTL  0x36u
#define CMD_COLMOD  0x3Au

static SPI_HandleTypeDef *s_spi;
static TaskHandle_t       s_waiter;
static volatile bool      s_ok;
static uint32_t           s_errors;

/* DMA reads these: they must live in normal SRAM (.bss), never on the stack or in DTCM */
static uint8_t s_row[2][TFT_ROW_BYTES] __attribute__((aligned(32)));

static void cs_low(void)  { PIN_CLR(TFT_CS_GPIO_Port, TFT_CS_Pin); }
static void cs_high(void) { PIN_SET(TFT_CS_GPIO_Port, TFT_CS_Pin); }
static void dc_cmd(void)  { PIN_CLR(TFT_DC_GPIO_Port, TFT_DC_Pin); }
static void dc_data(void) { PIN_SET(TFT_DC_GPIO_Port, TFT_DC_Pin); }

static void cache_clean(const void *p, size_t n)
{
    if (SCB->CCR & SCB_CCR_DC_Msk) {
        uintptr_t a = (uintptr_t)p & ~(uintptr_t)31u;
        SCB_CleanDCache_by_Addr((uint32_t *)a, (int32_t)(n + 32u));
    }
}

/* Start a DMA transfer; the TX-complete interrupt notifies this task. */
static bool dma_start(const uint8_t *d, uint16_t n)
{
    s_waiter = xTaskGetCurrentTaskHandle();
    (void)ulTaskNotifyTake(pdTRUE, 0);
    s_ok = false;
    cache_clean(d, n);
    if (HAL_SPI_Transmit_DMA(s_spi, (uint8_t *)d, n) != HAL_OK) {
        s_errors++;
        return false;
    }
    return true;
}

/* Sleep until the interrupt wakes the task. The timeout only matters if the SPI hangs. */
static bool dma_wait(void)
{
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)) == 0u) {
        s_errors++;
        (void)HAL_SPI_Abort(s_spi);
        return false;
    }
    if (!s_ok) {
        s_errors++;
    }
    return s_ok;
}

static bool tx(const uint8_t *d, uint16_t n)
{
    return dma_start(d, n) && dma_wait();
}

static bool write_cmd(uint8_t cmd, const uint8_t *args, uint16_t n)
{
    bool ok;
    cs_low();
    dc_cmd();
    ok = tx(&cmd, 1);
    if (ok && n > 0u) {
        dc_data();
        ok = tx(args, n);
    }
    cs_high();
    return ok;
}

static bool set_window(unsigned y0, unsigned y1)
{
    const uint8_t ca[4] = { 0x00, 0x00, (uint8_t)((TFT_W - 1u) >> 8), (uint8_t)((TFT_W - 1u) & 0xFFu) };
    const uint8_t ra[4] = { (uint8_t)(y0 >> 8), (uint8_t)y0, (uint8_t)(y1 >> 8), (uint8_t)y1 };
    return write_cmd(CMD_CASET, ca, 4) && write_cmd(CMD_RASET, ra, 4);
}

static void sleep_ms(uint32_t ms)       /* the task sleeps; no busy-wait */
{
    vTaskDelay(pdMS_TO_TICKS(ms));
}

bool st7789_init(SPI_HandleTypeDef *hspi)
{
    s_spi = hspi;
    cs_high();
    dc_data();
    PIN_CLR(TFT_BL_GPIO_Port, TFT_BL_Pin);           /* backlight off during setup */

    PIN_CLR(TFT_RST_GPIO_Port, TFT_RST_Pin);         /* hardware reset */
    sleep_ms(20);
    PIN_SET(TFT_RST_GPIO_Port, TFT_RST_Pin);
    sleep_ms(150);

    const uint8_t colmod = 0x55u;                    /* 16 bit / pixel (RGB565) */
    const uint8_t madctl = (uint8_t)ST7789_MADCTL_LANDSCAPE;
    bool ok = write_cmd(CMD_SWRESET, NULL, 0);
    sleep_ms(150);
    ok = ok && write_cmd(CMD_SLPOUT, NULL, 0);
    sleep_ms(120);
    ok = ok && write_cmd(CMD_COLMOD, &colmod, 1);
    ok = ok && write_cmd(CMD_MADCTL, &madctl, 1);
    ok = ok && write_cmd(CMD_INVON, NULL, 0);        /* this panel needs inversion on */
    ok = ok && write_cmd(CMD_NORON, NULL, 0);
    sleep_ms(10);
    ok = ok && write_cmd(CMD_DISPON, NULL, 0);
    sleep_ms(120);

    PIN_SET(TFT_BL_GPIO_Port, TFT_BL_Pin);           /* backlight on */
    return ok;
}

void st7789_invalidate(tft_cells_t *shown)
{
    memset(shown, 0xFF, sizeof *shown);              /* never equal to a real frame */
}

bool st7789_flush(const tft_cells_t *now, tft_cells_t *shown)
{
    unsigned cur = 0u;
    int pending_row = -1;

    for (unsigned r = 0; r < TFT_ROWS; r++) {
        if (tft_row_equal(now, shown, r)) {
            continue;
        }
        tft_render_row(now, r, s_row[cur]);          /* CPU draws while the previous row is still on the wire */

        if (pending_row >= 0) {
            bool done = dma_wait();
            cs_high();
            if (!done) { return false; }
            memcpy(shown->c[pending_row], now->c[pending_row], sizeof shown->c[0]);
            pending_row = -1;
        }
        if (!set_window(r * TFT_CELL_H, r * TFT_CELL_H + TFT_CELL_H - 1u)) {
            return false;
        }
        const uint8_t ramwr = CMD_RAMWR;
        cs_low();                                    /* stays low for the whole pixel burst */
        dc_cmd();
        if (!tx(&ramwr, 1)) { cs_high(); return false; }
        dc_data();
        if (!dma_start(s_row[cur], (uint16_t)TFT_ROW_BYTES)) { cs_high(); return false; }
        pending_row = (int)r;
        cur ^= 1u;
    }
    if (pending_row >= 0) {
        bool done = dma_wait();
        cs_high();
        if (!done) { return false; }
        memcpy(shown->c[pending_row], now->c[pending_row], sizeof shown->c[0]);
    }
    return true;
}

uint32_t st7789_errors(void) { return s_errors; }

/* ---------------- HAL callbacks (ISR) ---------------- */
static void notify(bool ok)
{
    s_ok = ok;
    if (s_waiter) {
        BaseType_t woken = pdFALSE;
        vTaskNotifyGiveFromISR(s_waiter, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == s_spi) { notify(true); }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *hspi)
{
    if (hspi == s_spi) { notify(false); }
}
