/**
 * @file    hub_pins.h
 * @brief   Hub pin map (Nucleo-F767ZI).
 *
 *  Signal      Pin     Nucleo header   CubeMX mode
 *  ----------- ------- --------------- ---------------------------------
 *  TFT SCK     PC10    CN11 pin 1      SPI3_SCK   (ST7789 "SCK")
 *  TFT MOSI    PC12    CN11 pin 3      SPI3_MOSI  (ST7789 "MOSI")
 *  TFT CS      PF14    CN10 D4         GPIO_Output, label TFT_CS   (ST7789 "TCS")
 *  TFT DC      PF12    CN10 D8         GPIO_Output, label TFT_DC
 *  TFT RST     PF13    CN10 D7         GPIO_Output, label TFT_RST
 *  TFT backlt  PE11    CN10 D5         GPIO_Output, label TFT_BL   (ST7789 "Lite")
 *  ALARM_LED   PD15    CN7 D9          GPIO_Output
 *  BUZZER      PD14    CN7 D10         TIM4_CH3 PWM (passive buzzer) or GPIO_Output (active)
 *  USER_Btn    PC13    blue button     GPIO_EXTI13, rising   (ACK / silence)
 *  LD1 green   PB0     on board        alive blink
 *  LD2 blue    PB7     on board        node link OK
 *  LD3 red     PB14    on board        mirrors alarm LED
 *  UART        PD8/PD9 ST-LINK VCP     USART3 115200 8N1
 *  Ethernet    RMII    RJ45            ETH
 */
#ifndef HUB_PINS_H
#define HUB_PINS_H

#include "main.h"

#ifndef TFT_CS_Pin
#define TFT_CS_Pin          GPIO_PIN_14
#define TFT_CS_GPIO_Port    GPIOF
#endif
#ifndef TFT_DC_Pin
#define TFT_DC_Pin          GPIO_PIN_12
#define TFT_DC_GPIO_Port    GPIOF
#endif
#ifndef TFT_RST_Pin
#define TFT_RST_Pin         GPIO_PIN_13
#define TFT_RST_GPIO_Port   GPIOF
#endif
#ifndef TFT_BL_Pin
#define TFT_BL_Pin          GPIO_PIN_11
#define TFT_BL_GPIO_Port    GPIOE
#endif
#ifndef ALARM_LED_Pin
#define ALARM_LED_Pin       GPIO_PIN_15
#define ALARM_LED_GPIO_Port GPIOD
#endif
#ifndef BUZZER_Pin
#define BUZZER_Pin          GPIO_PIN_14
#define BUZZER_GPIO_Port    GPIOD
#endif
#ifndef USER_Btn_Pin
#define USER_Btn_Pin        GPIO_PIN_13
#define USER_Btn_GPIO_Port  GPIOC
#endif
#ifndef LD1_Pin
#define LD1_Pin             GPIO_PIN_0
#define LD1_GPIO_Port       GPIOB
#endif
#ifndef LD2_Pin
#define LD2_Pin             GPIO_PIN_7
#define LD2_GPIO_Port       GPIOB
#endif
#ifndef LD3_Pin
#define LD3_Pin             GPIO_PIN_14
#define LD3_GPIO_Port       GPIOB
#endif

#define PIN_SET(port, pin)    ((port)->BSRR = (uint32_t)(pin))
#define PIN_CLR(port, pin)    ((port)->BSRR = (uint32_t)(pin) << 16)
#define PIN_WRITE(port, pin, on) do { if (on) PIN_SET(port, pin); else PIN_CLR(port, pin); } while (0)

/* ---- Buzzer ----------------------------------------------------------------------------
 * BUZZER_PASSIVE 1 (default): passive buzzer. PD14 is TIM4_CH3 (hardware PWM, ~2.7 kHz tone).
 *   The timer runs all the time; "on" = 50 % duty, "off" = 0 % duty. Both are a single word
 *   store into CCR3, so they are safe from the interrupt fast path and from the timer task.
 * BUZZER_PASSIVE 0: ACTIVE buzzer (has its own oscillator). PD14 is a plain GPIO_Output. */
#ifndef BUZZER_PASSIVE
#define BUZZER_PASSIVE 1
#endif
#if BUZZER_PASSIVE
extern TIM_HandleTypeDef htim4;
#define BUZZER_WRITE(on)  (TIM4->CCR3 = (on) ? ((TIM4->ARR + 1u) / 2u) : 0u)
#else
#define BUZZER_WRITE(on)  PIN_WRITE(BUZZER_GPIO_Port, BUZZER_Pin, (on))
#endif

#endif
