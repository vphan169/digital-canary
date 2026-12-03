/**
 * @file    node_pins.h
 * @brief   Sensor-node pin map (Nucleo-F767ZI).
 *
 * With these User Labels in CubeMX, CubeMX generates the same macros in
 * main.h and the fallbacks below are not used.
 *
 *  Signal      Pin    Nucleo header       CubeMX mode
 *  ----------- ------ ------------------- ------------------------------
 *  AO ch0 ALC  PA3    CN9  A0             ADC1_IN3   (MQ-3 alcohol)
 *  AO ch1 CO   PC0    CN9  A1             ADC1_IN10  (MQ-7 carbon monoxide)
 *  DO ch0      PF15   CN10 D2             GPIO_EXTI15, falling, pull-up
 *  DO ch1      PF14   CN10 D4             GPIO_EXTI14, falling, pull-up
 *  ALARM_LED   PD15   CN7  D9             GPIO_Output
 *  BUZZER      PD14   CN7  D10            GPIO_Output (drives NPN / module IN)
 *  USER_Btn    PC13   blue button         GPIO_EXTI13, rising (board default)
 *  LD1 green   PB0    on board            GPIO_Output  (alive heartbeat)
 *  LD2 blue    PB7    on board            GPIO_Output  (hub link OK)
 *  LD3 red     PB14   on board            GPIO_Output  (mirrors alarm LED)
 *  UART        PD8/PD9 ST-LINK VCP        USART3 115200 8N1
 *  Ethernet    RMII   RJ45                ETH (board default)
 *
 * Every EXTI line number (15, 14, 9, 13) is different, which the STM32
 * requires (one port per line). A DO input cannot use another pin 13.
 */
#ifndef NODE_PINS_H
#define NODE_PINS_H

#include "main.h"

#ifndef DO_CH0_Pin
#define DO_CH0_Pin        GPIO_PIN_15
#define DO_CH0_GPIO_Port  GPIOF
#endif
#ifndef DO_CH1_Pin
#define DO_CH1_Pin        GPIO_PIN_14
#define DO_CH1_GPIO_Port  GPIOF
#endif
#ifndef ALARM_LED_Pin
#define ALARM_LED_Pin       GPIO_PIN_15
#define ALARM_LED_GPIO_Port GPIOD
#endif
#ifndef BUZZER_Pin
#define BUZZER_Pin        GPIO_PIN_14
#define BUZZER_GPIO_Port  GPIOD
#endif
#ifndef MQ7_HEATER_Pin           /* gate of the logic-level MOSFET that switches the MQ-7 heater */
#define MQ7_HEATER_Pin       GPIO_PIN_13
#define MQ7_HEATER_GPIO_Port GPIOF           /* header D7 */
#endif
#ifndef USER_Btn_Pin
#define USER_Btn_Pin      GPIO_PIN_13
#define USER_Btn_GPIO_Port GPIOC
#endif
#ifndef LD1_Pin
#define LD1_Pin           GPIO_PIN_0
#define LD1_GPIO_Port     GPIOB
#endif
#ifndef LD2_Pin
#define LD2_Pin           GPIO_PIN_7
#define LD2_GPIO_Port     GPIOB
#endif
#ifndef LD3_Pin
#define LD3_Pin           GPIO_PIN_14
#define LD3_GPIO_Port     GPIOB
#endif

/* Fast, ISR-safe pin writes through BSRR (single store, no read-modify-write) */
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

#endif /* NODE_PINS_H */
