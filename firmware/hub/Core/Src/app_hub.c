/**
 * @file    app_hub.c
 * @brief   Digital Canary - HUB application (FreeRTOS + LwIP + ST7789 TFT).
 *
 * Tasks / timers (highest priority first):
 *  ISR  EXTI13 (button)      : notifies CtrlTask
 *  ISR  SPI DMA / UART       : wake DisplayTask / console tasks
 *  CtrlTask    (High)        : button ACK, node-lost event, remote silence,
 *                              updates LED/buzzer outputs
 *  NetRxTask   (AboveNormal) : validates every packet, updates the model,
 *                              replies with an ACK (blocks in netconn_recv)
 *  DisplayTask (BelowNormal) : renders + DMA-flushes the TFT every 250 ms
 *                              or immediately on an event
 *  CliTask     (Low)         : serial console
 *  Timers: node-lost watchdog (2 s, restarted by every valid packet),
 *          output patterns (100 ms), display tick, button re-arm, IWDG supervisor
 *
 * "Canary stops singing": the node-lost timer is a one-shot that every valid
 * DATA packet restarts. If it ever expires, the hub raises NODE LOST.
 * That is event-driven (a timer interrupt), not polling.
 */
#include "app_hub.h"
#include "hub_pins.h"
#include "canary_config.h"
#include "hub_model.h"
#include "hub_display.h"
#include "gas_model.h"
#include "st7789.h"
#include "protocol.h"
#include "cli.h"
#include "uart_io.h"
#include "board_util.h"

#include "FreeRTOS.h"
#include "task.h"
#include "timers.h"
#include "semphr.h"

#include "lwip/api.h"
#include "lwip/ip_addr.h"

#include <string.h>

extern SPI_HandleTypeDef  hspi3;
extern UART_HandleTypeDef huart3;
extern IWDG_HandleTypeDef hiwdg;

/* CtrlTask events */
#define EV_BUTTON      (1u << 0)
#define EV_LOST        (1u << 1)
#define EV_MODEL       (1u << 2)   /* model changed: refresh outputs */
#define EV_BADPKT      (1u << 3)
#define EV_ACK_CLI     (1u << 4)
#define EV_TICK        (1u << 5)
/* DisplayTask events */
#define EV_DISP_TICK   (1u << 0)
#define EV_DISP_NOW    (1u << 1)

#define WDG_DISPLAY    (1u << 0)
#define WDG_CTRL       (1u << 1)

static TaskHandle_t  s_ctrl_task, s_rx_task, s_disp_task;
#if !CANARY_LITE
static TaskHandle_t  s_cli_task;
#endif
static TimerHandle_t s_lost_tmr, s_rearm_tmr;
static SemaphoreHandle_t s_lock;
static hub_model_t   s_model;

static volatile outputs_t s_outputs = { PAT_SLOW_BLINK, PAT_OFF };
#if !CANARY_LITE
static volatile bool s_hang;
static volatile uint8_t s_badpkt_kind;
#endif
static reset_cause_t s_reset_cause;
static uint16_t      s_tx_seq;
static ip_addr_t     s_node_ip;
static uint32_t      s_tx_err, s_rx_oversize, s_rx_max_us, s_display_ok;
static bool          s_display_present;

static uint32_t uptime_ms(void) { return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS); }

static uint16_t next_seq(void)
{
    taskENTER_CRITICAL();
    uint16_t s = s_tx_seq++;
    taskEXIT_CRITICAL();
    return s;
}

/* =================================================================== */
/*  ISRs                                                                */
/* =================================================================== */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == USER_Btn_Pin && s_ctrl_task) {
        EXTI->IMR &= ~(uint32_t)USER_Btn_Pin;          /* debounce, re-armed by timer */
        BaseType_t woken = pdFALSE;
        xTaskNotifyFromISR(s_ctrl_task, EV_BUTTON, eSetBits, &woken);
        portYIELD_FROM_ISR(woken);
    }
}

/* =================================================================== */
/*  Timers                                                              */
/* =================================================================== */
static void lost_tmr_cb(TimerHandle_t t)    { (void)t; xTaskNotify(s_ctrl_task, EV_LOST, eSetBits); }
static void disp_tmr_cb(TimerHandle_t t)    { (void)t; xTaskNotify(s_disp_task, EV_DISP_TICK, eSetBits); }
static void ctrl_tick_cb(TimerHandle_t t)   { (void)t; xTaskNotify(s_ctrl_task, EV_TICK, eSetBits); }

static void rearm_tmr_cb(TimerHandle_t t)
{
    (void)t;
    taskENTER_CRITICAL();
    __HAL_GPIO_EXTI_CLEAR_IT(USER_Btn_Pin);
    EXTI->IMR |= USER_Btn_Pin;
    taskEXIT_CRITICAL();
}

static void output_tmr_cb(TimerHandle_t t)
{
    (void)t;
    static uint32_t tick;
    tick++;
    const outputs_t o = s_outputs;
    const bool led = pattern_level(o.led, tick);
    PIN_WRITE(ALARM_LED_GPIO_Port, ALARM_LED_Pin, led);
    PIN_WRITE(LD3_GPIO_Port, LD3_Pin, led);
    BUZZER_WRITE(pattern_level(o.buzzer, tick));
    PIN_WRITE(LD1_GPIO_Port, LD1_Pin, (tick % 10u) == 0u);
    PIN_WRITE(LD2_GPIO_Port, LD2_Pin, s_model.state == HUB_ONLINE);
}

/* =================================================================== */
/*  Network helpers                                                     */
/* =================================================================== */
static err_t udp_send(struct netconn *nc, const uint8_t *data, size_t n)
{
    struct netbuf *nb = netbuf_new();
    if (nb == NULL) {
        return ERR_MEM;
    }
    err_t e = ERR_MEM;
    void *p = netbuf_alloc(nb, (u16_t)n);
    if (p != NULL) {
        memcpy(p, data, n);
        e = netconn_sendto(nc, nb, &s_node_ip, NODE_CMD_PORT);
    }
    netbuf_delete(nb);
    if (e != ERR_OK) {
        s_tx_err++;
    }
    return e;
}

static void send_hub_msg(struct netconn *nc, uint16_t ack_seq, hub_cmd_t cmd)
{
    hub_msg_t m = { next_seq(), CANARY_NODE_ID, ack_seq, (uint8_t)cmd, 0u };
    uint8_t buf[PROTO_MAX_LEN];
    size_t n = proto_encode_hub(&m, buf, sizeof buf);
    if (n) {
        (void)udp_send(nc, buf, n);
    }
}

/* =================================================================== */
/*  NetRxTask                                                           */
/* =================================================================== */
static void log_node_change(const data_msg_t *prev, const data_msg_t *now, bool had)
{
    if (!had || prev->sys_state != now->sys_state) {
        LOG("[hub] node state: %s\r\n", sys_state_name((sys_state_t)now->sys_state));
    }
    for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
        if (had && prev->ch[ch].state != now->ch[ch].state) {
            LOG("[hub]   ch%u %s: %s -> %s\r\n", ch, g_channel_cfg[ch].label,
                        ch_state_name((ch_state_t)prev->ch[ch].state),
                        ch_state_name((ch_state_t)now->ch[ch].state));
        }
    }
}

static void net_rx_task(void *arg)
{
    (void)arg;
    struct netconn *nc = netconn_new(NETCONN_UDP);
    configASSERT(nc);
    netconn_bind(nc, IP_ADDR_ANY, HUB_DATA_PORT);
    uint8_t buf[PROTO_MAX_LEN];

    for (;;) {
        struct netbuf *nb = NULL;
        if (netconn_recv(nc, &nb) != ERR_OK) {       /* sleeps until a packet arrives */
            continue;
        }
        const uint32_t t0 = dwt_cycles();
        const u16_t len = netbuf_len(nb);
        if (len > sizeof buf) {
            s_rx_oversize++;
            netbuf_delete(nb);
            LOG("[hub] rejected oversize packet (%u bytes)\r\n", (unsigned)len);
            continue;
        }
        netbuf_copy(nb, buf, len);
        netbuf_delete(nb);

        proto_err_t err;
        data_msg_t prev;
        bool had;
        xSemaphoreTake(s_lock, portMAX_DELAY);
        prev = s_model.last;
        had = s_model.have_data && s_model.state == HUB_ONLINE;
        const hub_event_t ev = hub_model_rx(&s_model, buf, len, &err);
        const data_msg_t now = s_model.last;
        xSemaphoreGive(s_lock);

        if (ev == HUB_EV_BAD_PACKET) {
            LOG("[hub] rejected packet: %s (%u bytes) - state unchanged\r\n",
                        proto_err_name(err), (unsigned)len);
            xTaskNotify(s_disp_task, EV_DISP_NOW, eSetBits);
            continue;
        }

        xTimerReset(s_lost_tmr, 0);                    /* the canary is still singing */
        send_hub_msg(nc, now.seq, CMD_NONE);           /* ACK so the node knows the hub is present */

        if (ev == HUB_EV_ONLINE) {
            LOGS("[hub] node ONLINE\r\n");
        }
        if (ev == HUB_EV_NODE_REBOOTED || (ev == HUB_EV_ONLINE && now.reset_cause == RESET_WATCHDOG &&
                                           now.uptime_ms < 10000u)) {
            LOG("[hub] node restarted (reset cause: %s)\r\n", board_reset_name((reset_cause_t)now.reset_cause));
        }
        log_node_change(&prev, &now, had);

        const uint32_t us = dwt_us(dwt_cycles() - t0);
        if (us > s_rx_max_us) { s_rx_max_us = us; }

        xTaskNotify(s_ctrl_task, EV_MODEL, eSetBits);
        if (ev != HUB_EV_UPDATE || prev.sys_state != now.sys_state) {
            xTaskNotify(s_disp_task, EV_DISP_NOW, eSetBits);
        }
    }
}

/* =================================================================== */
/*  CtrlTask                                                            */
/* =================================================================== */
#if !CANARY_LITE
static size_t corrupt(uint8_t *buf, size_t n, badpkt_kind_t k)
{
    switch (k) {
    case BADPKT_CRC:   buf[9] ^= 0xA5u; return n;
    case BADPKT_MAGIC: buf[0] = 0x00u;  return n;
    case BADPKT_LEN:   return n - 2u;
    case BADPKT_RANGE: {
        hub_msg_t m = { next_seq(), CANARY_NODE_ID, 0u, 0u, 0u };
        n = proto_encode_hub(&m, buf, PROTO_MAX_LEN);
        buf[PROTO_HDR_LEN + 2u] = 0x77u;                  /* invalid command ... */
        const uint16_t crc = crc16_ccitt(buf, PROTO_HDR_LEN + PROTO_HUB_PAYLOAD);
        buf[n - 2u] = (uint8_t)crc;                      /* ... with a valid CRC */
        buf[n - 1u] = (uint8_t)(crc >> 8);
        return n;
    }
    default:
        for (size_t i = 0; i < n; i++) { buf[i] = (uint8_t)(dwt_cycles() >> (i % 24u)); }
        return n;
    }
}
#endif

static void ctrl_task(void *arg)
{
    (void)arg;
    struct netconn *nc = netconn_new(NETCONN_UDP);
    configASSERT(nc);

    for (;;) {
        uint32_t ev = 0u;
        xTaskNotifyWait(0u, 0xFFFFFFFFu, &ev, portMAX_DELAY);

        if (ev & (EV_BUTTON | EV_ACK_CLI)) {
            bool forward;
            xSemaphoreTake(s_lock, portMAX_DELAY);
            forward = hub_model_ack(&s_model);
            xSemaphoreGive(s_lock);
            LOG("[hub] silenced by %s%s\r\n", (ev & EV_BUTTON) ? "button" : "console",
                        forward ? " - forwarding SILENCE to node" : "");
            if (forward) {
                send_hub_msg(nc, 0u, CMD_SILENCE);
            }
            if (ev & EV_BUTTON) {
                xTimerReset(s_rearm_tmr, 0);
            }
        }
        if (ev & EV_LOST) {
            xSemaphoreTake(s_lock, portMAX_DELAY);
            const hub_event_t e = hub_model_timeout(&s_model);
            xSemaphoreGive(s_lock);
            if (e == HUB_EV_LOST) {
                LOG("[hub] !!! NODE LOST - no valid packet for %u ms\r\n", (unsigned)NODE_LOST_TIMEOUT_MS);
            }
            xTaskNotify(s_disp_task, EV_DISP_NOW, eSetBits);
        }
#if !CANARY_LITE
        if (ev & EV_BADPKT) {
            uint8_t buf[PROTO_MAX_LEN];
            hub_msg_t m = { next_seq(), CANARY_NODE_ID, 0u, CMD_NONE, 0u };
            size_t n = proto_encode_hub(&m, buf, sizeof buf);
            n = corrupt(buf, n, (badpkt_kind_t)s_badpkt_kind);
            (void)udp_send(nc, buf, n);
            LOG("[hub] sent corrupted packet to node (%u bytes)\r\n", (unsigned)n);
        }
#endif

        /* Recompute outputs after any event */
        xSemaphoreTake(s_lock, portMAX_DELAY);
        s_outputs = hub_model_outputs(&s_model);
        xSemaphoreGive(s_lock);
        wdg_checkin(WDG_CTRL);
    }
}

/* =================================================================== */
/*  DisplayTask                                                         */
/* =================================================================== */
static void display_task(void *arg)
{
    (void)arg;
    static tft_cells_t cells, shown;
    static hub_model_t snap;
    uint32_t n = 0;

    st7789_invalidate(&shown);
    s_display_present = st7789_init(&hspi3);
    LOG("[hub] TFT init %s (SPI cannot read back: the screen itself must light up)\r\n",
                s_display_present ? "sent" : "FAILED (check SPI3 + DMA settings)");

    for (;;) {
        uint32_t ev = 0u;
        xTaskNotifyWait(0u, 0xFFFFFFFFu, &ev, portMAX_DELAY);

#if !CANARY_LITE
        if (s_hang) {
            LOGS("[hub] DisplayTask hung on purpose - watchdog reset in ~3 s\r\n");
            vTaskSuspend(NULL);
        }
#endif

        xSemaphoreTake(s_lock, portMAX_DELAY);
        snap = s_model;
        xSemaphoreGive(s_lock);

        hub_display_render(&cells, &snap, uptime_ms(), (++n & 1u) != 0u);
        if (!s_display_present) {
            /* Retry every ~5 s */
            if ((n % 20u) == 0u) {
                st7789_invalidate(&shown);
                s_display_present = st7789_init(&hspi3);
            }
        } else if (st7789_flush(&cells, &shown)) {
            s_display_ok++;
        } else {
            s_display_present = false;
            LOGS("[hub] TFT write failed - will retry\r\n");
        }
        wdg_checkin(WDG_DISPLAY);
    }
}

#if !CANARY_LITE
/* =================================================================== */
/*  CLI                                                                 */
/* =================================================================== */
static void print_status(void)
{
    static hub_model_t m;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    m = s_model;
    xSemaphoreGive(s_lock);

    uart_printf("\r\nHub: link %s%s | up %lu s | reset: %s\r\n", hub_state_name(m.state),
                m.silenced ? " (silenced)" : "", (unsigned long)(uptime_ms() / 1000u),
                board_reset_name(s_reset_cause));
    if (!m.have_data) {
        uart_write("No data from the node yet.\r\n");
        return;
    }
    uart_printf("Node %u: %s, uptime %lu s, flags 0x%02X, last seq %u\r\n", m.last.node_id,
                sys_state_name((sys_state_t)m.last.sys_state), (unsigned long)(m.last.uptime_ms / 1000u),
                m.last.flags, m.last.seq);
    for (unsigned ch = 0; ch < CANARY_NUM_CH; ch++) {
        const ch_report_t *r = &m.last.ch[ch];
        uart_printf("  ch%u %-4s raw %4u ppm %5u %-5s%s%s\r\n", ch, g_channel_cfg[ch].label, r->raw_adc,
                    r->ppm, ch_state_name((ch_state_t)r->state),
                    (r->flags & CH_FLAG_INJECTED) ? " INJECTED" : "",
                    (r->flags & CH_FLAG_DO_ACTIVE) ? " DO" : "");
    }
}

static void print_stats(void)
{
    static hub_model_t m;
    xSemaphoreTake(s_lock, portMAX_DELAY);
    m = s_model;
    xSemaphoreGive(s_lock);
    uart_printf("\r\nrx ok %lu | lost %lu dup %lu old %lu | oversize %lu | tx err %lu\r\n",
                (unsigned long)m.rx_ok, (unsigned long)m.seq.lost, (unsigned long)m.seq.dup,
                (unsigned long)m.seq.old, (unsigned long)s_rx_oversize, (unsigned long)s_tx_err);
    uart_write("rejected:");
    for (unsigned e = 1; e < PROTO_ERR_COUNT; e++) {
        uart_printf(" %s=%lu", proto_err_name((proto_err_t)e), (unsigned long)m.rx_err[e]);
    }
    uart_printf("\r\nnode-lost events %lu | node resets %lu (watchdog %lu)\r\n",
                (unsigned long)m.node_lost_events, (unsigned long)m.node_resets, (unsigned long)m.wdt_resets);
    uart_printf("NetRx max %lu us | TFT frames %lu errors %lu | WDG missed %lu\r\n",
                (unsigned long)s_rx_max_us, (unsigned long)s_display_ok, (unsigned long)st7789_errors(),
                (unsigned long)wdg_missed_windows());
    uart_printf("UART tx dropped %lu rx errors %lu | heap free %u min %u\r\n",
                (unsigned long)uart_tx_dropped(), (unsigned long)uart_rx_errors(),
                (unsigned)xPortGetFreeHeapSize(), (unsigned)xPortGetMinimumEverFreeHeapSize());
}

static void execute(const cli_cmd_t *c)
{
    switch (c->id) {
    case CMD_HELP:
        uart_write("Hub commands: status, stats, ack, badpkt <crc|magic|len|range|junk>,\r\n"
                   "              hang, resetstats, reboot\r\n"
                   "(inject/thr/cal/r0/skipwarmup/clear are typed on the NODE console)\r\n");
        break;
    case CMD_STATUS: print_status(); break;
    case CMD_STATS:  print_stats(); break;
    case CMD_ACK:    xTaskNotify(s_ctrl_task, EV_ACK_CLI, eSetBits); break;
    case CMD_BADPKT:
        s_badpkt_kind = (uint8_t)c->a;
        xTaskNotify(s_ctrl_task, EV_BADPKT, eSetBits);
        break;
    case CMD_HANG:
        s_hang = true;
        uart_write("OK hanging DisplayTask...\r\n");
        break;
    case CMD_RESETSTATS: {
        xSemaphoreTake(s_lock, portMAX_DELAY);
        memset(s_model.rx_err, 0, sizeof s_model.rx_err);
        s_model.rx_ok = 0; s_model.node_lost_events = 0; s_model.node_resets = 0; s_model.wdt_resets = 0;
        s_model.seq.lost = s_model.seq.dup = s_model.seq.old = 0;
        xSemaphoreGive(s_lock);
        s_tx_err = s_rx_oversize = s_rx_max_us = 0;
        uart_write("OK\r\n");
        break;
    }
    case CMD_REBOOT:
        uart_write("rebooting...\r\n");
        vTaskDelay(pdMS_TO_TICKS(50));
        NVIC_SystemReset();
        break;
    default:
        uart_write("ERR that command is for the node console\r\n");
        break;
    }
}

static void cli_task(void *arg)
{
    (void)arg;
    static cli_line_t line;
    cli_line_init(&line);
    uart_write("\r\nDigital Canary HUB - type 'help'\r\n> ");
    for (;;) {
        char ch;
        if (uart_read_byte(&ch, portMAX_DELAY) == 0u) {
            continue;
        }
        if (ch >= 0x20 && ch <= 0x7E) {
            char echo[2] = { ch, 0 };
            uart_write(echo);
        }
        switch (cli_line_feed(&line, ch)) {
        case LINE_READY: {
            uart_write("\r\n");
            cli_cmd_t cmd;
            cli_err_t e = cli_parse(line.buf, &cmd);
            if (e == CLI_OK) { execute(&cmd); } else { uart_printf("ERR %s\r\n", cli_err_name(e)); }
            uart_write("> ");
            break;
        }
        case LINE_OVERFLOW: uart_write("\r\nERR line too long\r\n> "); break;
        case LINE_BAD_CHAR: uart_write("\r\nERR invalid character in line\r\n> "); break;
        default: break;
        }
    }
}

#endif

/* =================================================================== */
void app_hub_start(void)
{
    s_reset_cause = board_reset_cause();
    dwt_init();
#if BUZZER_PASSIVE
    BUZZER_WRITE(false);
    (void)HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_3);        /* tone generator runs; CCR3 gates it */
#endif
#if !CANARY_LITE
    uart_io_init(&huart3);
#endif
    ipaddr_aton(NODE_IP_STR, &s_node_ip);

    s_lock = xSemaphoreCreateMutex();
    configASSERT(s_lock);
    hub_model_init(&s_model);

    LOG("\r\n=== Digital Canary HUB | reset cause: %s ===\r\nIP %s, listening on UDP %u\r\n",
                board_reset_name(s_reset_cause), HUB_IP_STR, (unsigned)HUB_DATA_PORT);

    xTaskCreate(ctrl_task,    "ctrl", 512, NULL, tskIDLE_PRIORITY + 5, &s_ctrl_task);
    xTaskCreate(net_rx_task,  "rx",   512, NULL, tskIDLE_PRIORITY + 4, &s_rx_task);
    xTaskCreate(display_task, "disp", 512, NULL, tskIDLE_PRIORITY + 2, &s_disp_task);
#if !CANARY_LITE
    xTaskCreate(cli_task,     "cli",  640, NULL, tskIDLE_PRIORITY + 1, &s_cli_task);
    configASSERT(s_cli_task);
#endif
    configASSERT(s_ctrl_task && s_rx_task && s_disp_task);

    s_lost_tmr  = xTimerCreate("lost",  pdMS_TO_TICKS(NODE_LOST_TIMEOUT_MS), pdFALSE, NULL, lost_tmr_cb);
    s_rearm_tmr = xTimerCreate("rearm", pdMS_TO_TICKS(DO_REARM_MS), pdFALSE, NULL, rearm_tmr_cb);
    TimerHandle_t out  = xTimerCreate("out",  pdMS_TO_TICKS(OUTPUT_TICK_MS), pdTRUE, NULL, output_tmr_cb);
    TimerHandle_t disp = xTimerCreate("disp", pdMS_TO_TICKS(DISPLAY_PERIOD_MS), pdTRUE, NULL, disp_tmr_cb);
    TimerHandle_t tick = xTimerCreate("ctk",  pdMS_TO_TICKS(500), pdTRUE, NULL, ctrl_tick_cb);
    configASSERT(s_lost_tmr && s_rearm_tmr && out && disp && tick);
    xTimerStart(out, 0);
    xTimerStart(disp, 0);
    xTimerStart(tick, 0);
    /* s_lost_tmr starts on the first valid packet (xTimerReset starts it) */

    wdg_supervisor_start(&hiwdg, WDG_DISPLAY | WDG_CTRL);
}
