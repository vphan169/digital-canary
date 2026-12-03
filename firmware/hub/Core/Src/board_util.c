/**
 * @file    board_util.c
 */
#include "board_util.h"
#include "canary_config.h"
#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"

reset_cause_t board_reset_cause(void)
{
    reset_cause_t r;
    /* Order matters: the PIN flag is also set by every internal reset. */
    if (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) || __HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST)) {
        r = RESET_WATCHDOG;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_SFTRST)) {
        r = RESET_SOFTWARE;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PORRST) || __HAL_RCC_GET_FLAG(RCC_FLAG_BORRST)) {
        r = RESET_POWER_ON;
    } else if (__HAL_RCC_GET_FLAG(RCC_FLAG_PINRST)) {
        r = RESET_PIN;
    } else {
        r = RESET_OTHER;
    }
    __HAL_RCC_CLEAR_RESET_FLAGS();
    return r;
}

const char *board_reset_name(reset_cause_t r)
{
    static const char *const n[RESET_CAUSE_COUNT] = {
        "power-on", "reset button", "WATCHDOG", "software", "other"
    };
    return ((unsigned)r < RESET_CAUSE_COUNT) ? n[r] : "?";
}

void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55u;          /* unlock DWT on Cortex-M7 */
    DWT->CYCCNT = 0u;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

uint32_t dwt_us(uint32_t cycles)
{
    return cycles / (SystemCoreClock / 1000000u);
}

/* ---------------- watchdog supervisor ---------------- */
/* Fallback watchdog handle (weak): used only when main.c does not define hiwdg. */
__attribute__((weak)) IWDG_HandleTypeDef hiwdg;

static IWDG_HandleTypeDef *s_iwdg;
static uint32_t            s_required;
static volatile uint32_t   s_seen;
static volatile uint32_t   s_missed;

static void supervisor_cb(TimerHandle_t t)
{
    (void)t;
    taskENTER_CRITICAL();
    const uint32_t seen = s_seen;
    s_seen = 0u;
    taskEXIT_CRITICAL();

    if ((seen & s_required) == s_required) {
        (void)HAL_IWDG_Refresh(s_iwdg);
    } else {
        s_missed++;                  /* not refreshing: IWDG will reset us */
    }
}

void wdg_supervisor_start(IWDG_HandleTypeDef *hiwdg, uint32_t required)
{
    s_iwdg = hiwdg;
    s_required = required;
    __HAL_DBGMCU_FREEZE_IWDG();      /* don't reset while halted at a breakpoint */
    if (hiwdg->Instance == NULL) {
        /* Start the watchdog here, after LwIP is up.
         * LSI 32 kHz / 64 = 500 Hz; reload 1500 => 3.0 s timeout. */
        hiwdg->Instance = IWDG;
        hiwdg->Init.Prescaler = IWDG_PRESCALER_64;
        hiwdg->Init.Window = IWDG_WINDOW_DISABLE;
        hiwdg->Init.Reload = 1500u;
        (void)HAL_IWDG_Init(hiwdg);
    }
    (void)HAL_IWDG_Refresh(s_iwdg);
    TimerHandle_t t = xTimerCreate("wdg", pdMS_TO_TICKS(SUPERVISOR_PERIOD_MS), pdTRUE, NULL, supervisor_cb);
    configASSERT(t);
    xTimerStart(t, 0);
}

void wdg_checkin(uint32_t bit)
{
    taskENTER_CRITICAL();
    s_seen |= bit;
    taskEXIT_CRITICAL();
}

uint32_t wdg_missed_windows(void) { return s_missed; }
