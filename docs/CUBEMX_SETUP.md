# CubeMX / STM32CubeIDE setup

You make **two separate CubeIDE projects**: `canary_node` and `canary_hub`.
Most settings are the same for both. The node additionally needs ADC + DMA + TIM2 + the DO interrupt pins; the hub additionally needs SPI3 + DMA and four GPIO outputs for the ST7789 TFT.

Tested assumptions: STM32CubeIDE 1.13 or newer, STM32Cube FW_F7 V1.17.x, FreeRTOS 10.x (as shipped with CubeMX), LwIP 2.1.x.

---

## 0. Create the project

1. **File → New → STM32 Project → Board Selector → NUCLEO-F767ZI**.
2. Name it `canary_node` (later `canary_hub`). Targeted language **C**.
3. When asked *"Initialize all peripherals with their default Mode?"* → **Yes**.
   That pre-configures HSE bypass, 216 MHz clock, ETH (RMII), USART3, LD1/LD2/LD3 and USER_Btn.
4. **Disable USB_OTG_FS** (Connectivity → USB_OTG_FS → Mode: Disable). Not used.

---

## 1. Settings common to BOTH boards

### System Core → SYS
| Setting | Value |
|---|---|
| Debug | Serial Wire |
| **Timebase Source** | **TIM6** (FreeRTOS owns SysTick; CubeMX warns if you skip this) |

### System Core → RCC / Clock Configuration
Leave the board defaults: HSE **BYPASS Clock Source**, SYSCLK **216 MHz**, APB1 54 MHz (APB1 **timer** clock 108 MHz), APB2 108 MHz.
If you change the clock, recompute the TIM2 prescaler (section 2).

### System Core → CORTEX_M7
| Setting | Value | Why |
|---|---|---|
| CPU ICache | **Enabled** | free speed-up |
| CPU DCache | **Disabled** | avoids the Ethernet/ADC/I2C DMA cache-coherency problems. The code also handles DCache = Enabled, but then you must also configure the MPU for the Ethernet buffers; not worth it here |
| MPU | Disabled (default) | not needed with DCache off |

### System Core → GPIO (outputs + labels)
Right-click each pin in the Pinout view → **Enter User Label**. Labels must match exactly (the code uses the macros CubeMX makes from them; it also has fallbacks).

| Pin | Mode | Label | Notes |
|---|---|---|---|
| PD15 | GPIO_Output | `ALARM_LED` | push-pull, no pull, low, speed Low |
| PD14 | **TIM4_CH3** (not GPIO_Output) | `BUZZER` | **passive buzzer**: see "TIM4 (buzzer tone)" below. For an ACTIVE buzzer set it to GPIO_Output and `BUZZER_PASSIVE 0` in `node_pins.h` / `hub_pins.h` |
| PF13 | GPIO_Output | `MQ7_HEATER` | node only: MOSFET gate for the MQ-7 heater cycle. Initial level **Low**, push-pull, no pull. FreeRTOS tick rate must be 1000 Hz (software timers use 4 ms steps) |
| PB0 / PB7 / PB14 | GPIO_Output | `LD1` / `LD2` / `LD3` | board default |
| PC13 | **GPIO_EXTI13** | `USER_Btn` | **External interrupt, Rising edge**, No pull (board has a pull-down) |

### Timers → TIM4 (passive buzzer tone) - BOTH boards
Click **TIM4** → Channel3 = **PWM Generation CH3** (this puts PD14 on TIM4_CH3 automatically). Clock Source can stay Disable.

| Setting | Value |
|---|---|
| Prescaler | **107** (108 MHz timer clock / 108 = 1 MHz) |
| Counter Period (ARR) | **369** (1 MHz / 370 = about 2.7 kHz tone) |
| PWM Generation Channel 3 → Mode | PWM mode 1 |
| Pulse | 0 (the code sets the duty) |
| CH Polarity | High |

If your APB1 timer clock isn't 108 MHz (the TIM2 values 10799 / 49 assume 108 MHz), scale the prescaler so the tone stays at 2 to 4 kHz. Most 12 mm passive buzzers are loudest near 2.7 kHz.

### Connectivity → USART3 (ST-LINK virtual COM port)
| Setting | Value |
|---|---|
| Mode | Asynchronous, PD8 = TX, PD9 = RX (board default) |
| Baud / format | **115200, 8 bits, None, 1 stop** |
| NVIC Settings | ✅ **USART3 global interrupt** |

### Connectivity → ETH
| Setting | Value |
|---|---|
| Mode | **RMII** (board default) |
| NVIC Settings | ✅ **Ethernet global interrupt** |
| GPIO Settings | all ETH pins: Maximum output speed **Very High** |
| Parameter Settings | leave defaults (Rx Mode = Interrupt) |

### System Core → IWDG (watchdog)
| Setting | Value |
|---|---|
| Activated | ✅ |
| Prescaler | **64** |
| Down-counter reload value | **1500**  → 1500 / (32 kHz / 64) = **3.0 s** |
| Window | 4095 (disabled) |

Then **Project Manager → Advanced Settings → Generated Function Calls**: **untick "Generate Function Call" for `MX_IWDG_Init`**.
The firmware starts the watchdog itself *after* LwIP is up (`wdg_supervisor_start()`), so a slow Ethernet start-up can't trigger a reset loop. (If you leave it ticked it still works, the watchdog just starts earlier.)

### Middleware → FREERTOS
| Setting | Value |
|---|---|
| Interface | **CMSIS_V1** (ST's own F767 LwIP example uses V1; V2 also works because the app code uses the native FreeRTOS API) |
| Config parameters → `TOTAL_HEAP_SIZE` | **40960** |
| `USE_MUTEXES` | Enabled |
| `USE_TIMERS` (Software timer definitions) | **Enabled** |
| `TIMER_TASK_PRIORITY` | **6** (above every app task, so LED patterns and the watchdog supervisor stay on time) |
| `TIMER_QUEUE_LENGTH` | 20 |
| `TIMER_TASK_STACK_DEPTH` | 512 |
| `MAX_PRIORITIES` | 7 (default) |
| `USE_TASK_NOTIFICATIONS` | Enabled (default) |
| `CHECK_FOR_STACK_OVERFLOW` | **Option2** (CubeMX generates the hook; put a breakpoint in it) |
| `USE_MALLOC_FAILED_HOOK` | Enabled |
| Include parameters → `vTaskSuspend`, `xTaskGetCurrentTaskHandle`, `vTaskDelay`, `xTimerPendFunctionCall` | **Enabled** |
| Tasks and Queues → `defaultTask` stack size | **512** words |
| Memory management scheme | heap_4 (default) |

### Middleware → LWIP
| Tab / setting | NODE | HUB |
|---|---|---|
| Enabled | ✅ | ✅ |
| General → `LWIP_DHCP` | **Disabled** | **Disabled** |
| IP Address | **192.168.1.10** | **192.168.1.20** |
| Netmask | 255.255.255.0 | 255.255.255.0 |
| Gateway | 192.168.1.1 | 192.168.1.1 |
| Platform Settings → Driver_PHY (both drop-downs) | **LAN8742** | **LAN8742** |
| Key Options → `MEM_SIZE` | 16384 | 16384 |
| Key Options → `LWIP_RAM_HEAP_POINTER` (only shown on some versions) | 0x20078000 | 0x20078000 |
| General → `LWIP_NETIF_LINK_CALLBACK` | Enabled | Enabled |
| `LWIP_NETCONN` | Enabled (default with FreeRTOS) | same |

The IPs must match `canary_config.h` (`NODE_IP_STR`, `HUB_IP_STR`). The board's LAN8742 PHY has auto-MDIX, so a normal Ethernet cable directly between the two Nucleos works. A small switch also works.

### NVIC (System Core → NVIC) – priorities
Priority group is 4 bits (CubeMX sets this for FreeRTOS). Every interrupt that calls a FreeRTOS `...FromISR` function must have priority **5 or higher number** and the **"Uses FreeRTOS functions"** box ticked.

| Interrupt | Preemption priority | Node | Hub |
|---|---|---|---|
| EXTI line[9:5] interrupts | not needed (LPG / PE9 removed) | – | – |
| EXTI line[15:10] interrupts | **5** | ✅ (DO ch0/1 + button) | ✅ (button) |
| Ethernet global | 6 | ✅ | ✅ |
| DMA2 Stream0 (ADC1) | 6 | ✅ | – |
| ADC1/2/3 global | 6 | ✅ | – |
| SPI3 global | 7 | – | ✅ |
| DMA1 stream (SPI3_TX) | 7 | – | ✅ |
| USART3 global | 7 | ✅ | ✅ |
| TIM6 (timebase) | 15 or 0 – leave the CubeMX default | ✅ | ✅ |

### Project Manager
| Setting | Value |
|---|---|
| Toolchain / IDE | STM32CubeIDE |
| Code Generator → "Generate peripheral initialization as a pair of .c/.h files" | either is fine |
| Minimum heap / stack (Project tab) | 0x400 / 0x800 |

---

## 2. NODE-only settings

### Analog → ADC1
Pins (click each pin and pick the ADC function):

| Pin | Function | Gas (default) |
|---|---|---|
| PA3 | ADC1_IN3 | ch0 ALC (MQ-3 alcohol) |
| PC0 | ADC1_IN10 | ch1 CO (MQ-7) |

LPG was removed: if PC3 / ADC1_IN13 is set up, click PC3 and set it to *Reset_State*, and do the same for PE9 (`DO_CH2`).

If you had PA6 / ADC1_IN6 set up earlier for a fourth sensor, click PA6 and set it to *Reset_State*.

Parameter Settings:

| Setting | Value |
|---|---|
| Clock Prescaler | PCLK2 divided by 4 |
| Resolution | 12 bits |
| Data Alignment | Right |
| **Scan Conversion Mode** | **Enabled** |
| Continuous Conversion Mode | **Disabled** (the timer paces it) |
| Discontinuous Conversion Mode | Disabled |
| **DMA Continuous Requests** | **Enabled** |
| End Of Conversion Selection | EOC flag at the end of all conversions |
| **Number Of Conversion** | **2** (must match `CANARY_NUM_CH`; the node prints a warning at boot if it does not) |
| **External Trigger Conversion Source** | **Timer 2 Trigger Out event** |
| External Trigger Conversion Edge | Trigger detection on the rising edge |
| Rank 1 / 2 | Channel 3 / 10, Sampling Time **144 Cycles** each |

DMA Settings → Add **ADC1**: DMA2 Stream 0, Direction Peripheral→Memory, **Mode: Circular**, Increment Memory ✅, Data Width **Half Word / Half Word**.
NVIC: ✅ DMA2 stream0 global interrupt, ✅ ADC1, ADC2 and ADC3 global interrupts (for overrun recovery).

### Timers → TIM2 (ADC trigger, 200 Hz)
| Setting | Value |
|---|---|
| Clock Source | Internal Clock |
| Prescaler | **10799**  (108 MHz / 10800 = 10 kHz) |
| Counter Period | **49**  (10 kHz / 50 = **200 Hz**) |
| auto-reload preload | Enable |
| **Trigger Event Selection (TRGO)** | **Update Event** |
| NVIC | no interrupt needed |

### GPIO → DO (digital alarm) inputs
| Pin | Mode | Label | GPIO mode | Pull |
|---|---|---|---|---|
| PF15 | GPIO_EXTI15 | `DO_CH0` | External Interrupt, **Falling edge** | **Pull-up** |
| PF14 | GPIO_EXTI14 | `DO_CH1` | Falling edge | Pull-up |

(Each EXTI line number must be unique across ports: 15, 14 and 13 for the button. Don't move a DO input to any pin 13.)

---

## 3. HUB-only settings

### Connectivity → SPI3 (ST7789 2.0" TFT, 320×240)
| Setting | Value |
|---|---|
| Mode | **Transmit Only Master** (the display has no data to send back) |
| **Pins** | **PC10 = SPI3_SCK, PC12 = SPI3_MOSI**. If CubeMX offers PB3/PB5 instead, click PC10 and PC12 and assign the functions manually. Leave MISO (PC11) unused |
| Hardware NSS Signal | **Disable** (chip-select is a normal GPIO, below) |
| Data Size | **8 Bits** |
| First Bit | **MSB First** |
| Prescaler | **2** (54 MHz APB1 ÷ 2 = 27 MHz; use 4 if the picture is noisy with long wires) |
| Clock Polarity / Phase | **Low / 1 Edge** (SPI mode 0) |
| NSS | Software |
| DMA Settings → Add **SPI3_TX** | DMA1 Stream 5 (or 7), Memory→Peripheral, **Normal**, Memory increment ✅, **Byte / Byte** |
| NVIC | ✅ SPI3 global interrupt, ✅ the DMA1 stream interrupt, both priority **7** (≥ 5, so they may call FreeRTOS `FromISR` functions) |

### System Core → GPIO (4 outputs for the TFT)
Click each pin, set it to **GPIO_Output**, output level **High** (RST, CS, DC) / **Low** (BL), speed **Very High**, and give it the **User Label** shown. The labels make CubeMX generate `TFT_CS_Pin` etc. in `main.h`; if you skip the labels the code falls back to the same pins from `hub_pins.h`, so the pin choice below must then match.

| Pin | User Label | Goes to the display pin |
|---|---|---|
| PF14 | `TFT_CS` | TCS |
| PF12 | `TFT_DC` | DC |
| PF13 | `TFT_RST` | RST |
| PE11 | `TFT_BL` | Lite (backlight) |

**Check each pin in the CubeMX Pinout view before using it:** it must be unused (grey), not one of the Ethernet RMII pins (PA1, PA2, PA7, PC1, PC4, PC5, PB13, PG11, PG13) and not PD8/PD9 (UART). If you pick different pins, change them in `hub_pins.h` as well.

The hub doesn't need ADC, TIM2 or the DO pins.

---

## 4. After "Generate Code"

### 4.1 Copy the files
Copy **all** the files from this repo into the generated project:

| Repo folder | → CubeIDE project folder |
|---|---|
| `firmware/node/Core/Inc/*.h` (10 files) | `canary_node/Core/Inc/` |
| `firmware/node/Core/Src/*.c` (8 files) | `canary_node/Core/Src/` |
| `firmware/hub/Core/Inc/*.h` (14 files) | `canary_hub/Core/Inc/` |
| `firmware/hub/Core/Src/*.c` (12 files) | `canary_hub/Core/Src/` |

`Core/Inc` and `Core/Src` are already on the include/source paths, so you change no build settings. Press **F5 (Refresh)** on the project in CubeIDE after copying.
CubeMX never deletes files it didn't generate, so re-generating code is safe.

### 4.2 Edit `main.c` (two places, inside USER CODE blocks)

```c
/* USER CODE BEGIN Includes */
#include "app_node.h"        /* hub project: #include "app_hub.h" */
/* USER CODE END Includes */
```

In `StartDefaultTask` (bottom of `main.c`, or in `freertos.c` if you chose separate files), **replace the `for(;;) osDelay(1);` loop**:

```c
void StartDefaultTask(void const * argument)
{
  /* init code for LWIP */
  MX_LWIP_Init();
  /* USER CODE BEGIN 5 */
  app_node_start();          /* hub project: app_hub_start(); */
  vTaskDelete(NULL);         /* default task is no longer needed */
  /* USER CODE END 5 */
}
```

That's the whole integration. The app files implement the HAL callbacks (`HAL_GPIO_EXTI_Callback`, `HAL_ADC_ConvCpltCallback`, `HAL_UART_RxCpltCallback`, `HAL_I2C_MemTxCpltCallback`, ...). **Don't define them anywhere else** or you'll get "multiple definition" link errors.

### 4.3 Linker script (`STM32F767ZITX_FLASH.ld`): reserve the Ethernet memory
The CubeMX Ethernet driver puts its DMA descriptors at fixed addresses (0x2007C000 / 0x2007C0A0) and the LwIP heap at 0x20078000. The default linker script doesn't reserve that memory, so the stack can overwrite it. This is the #1 cause of "ping works for a minute and then the board dies". Edit the `MEMORY` block:

```ld
MEMORY
{
  RAM       (xrw) : ORIGIN = 0x20000000, LENGTH = 480K   /* was 512K: top 32K reserved */
  LWIP_HEAP (xrw) : ORIGIN = 0x20078000, LENGTH = 16K
  Memory_B1 (xrw) : ORIGIN = 0x2007C000, LENGTH = 0xA0
  Memory_B2 (xrw) : ORIGIN = 0x2007C0A0, LENGTH = 0xA0
  FLASH     (rx)  : ORIGIN = 0x8000000,  LENGTH = 2048K
}
```

and add these two output sections inside `SECTIONS { ... }` (for example just before `.bss`):

```ld
  .RxDecripSection (NOLOAD) : { *(.RxDecripSection) } >Memory_B1
  .TxDecripSection (NOLOAD) : { *(.TxDecripSection) } >Memory_B2
```

CubeMX doesn't overwrite the `.ld` file on re-generation, so you only do this once per project.

### 4.4 Build options
Nothing special. `printf` uses integers only, so you **don't** need "Use float with printf from newlib-nano".
Optimisation `-Og` (Debug) is fine. Use `-O2` (Release) for the final latency measurements.

---

## 5. First power-up checklist

1. Open a serial terminal on the ST-LINK COM port at **115200 8N1** (CubeIDE: Window → Show View → Console → Command Shell Console, or PuTTY / Tera Term). Turn on "local echo off" and "CR+LF".
2. Reset the node. You should see the banner: `=== Digital Canary node 1 | reset cause: ... ===`.
3. Type `help`, then `status`.
4. Connect the cable, power the hub. Within 1 s the hub prints `[hub] node ONLINE`, the TFT says `ONLINE`, and the blue LD2 on **both** boards turns on.
5. From a laptop on the same subnet (192.168.1.x) you can also `ping 192.168.1.10` and `ping 192.168.1.20`.

### Troubleshooting
| Symptom | Likely cause |
|---|---|
| Link error "multiple definition of HAL_..._Callback" | You defined a callback in `main.c` too; delete yours |
| Hard fault right after start | FreeRTOS heap too small (raise `TOTAL_HEAP_SIZE`), or linker script not edited (4.3) |
| No ping, LD2 off | DHCP still enabled, wrong IPs, PHY not LAN8742, or ETH interrupt not enabled |
| Board resets every ~3 s | A monitored task isn't running. Run `stats` quickly after boot: "WDG missed" shows it. Check that TIM2 / ADC / DMA are configured (the SensorTask needs ADC data) |
| `status` shows raw ≈ 0 on every channel | ADC trigger not set to TIM2 TRGO, or TIM2 TRGO not "Update Event" |
| TFT stays white or black | SPI cannot read back, so the console only says "TFT init sent". Check 3V3/GND, TCS/DC/RST wires, that CS/DC/RST are GPIO_Output, SPI3 mode (Transmit Only Master, 8 bit, CPOL Low, CPHA 1 Edge) and that the backlight pin `TFT_BL` is High. Backlight on but nothing drawn: DMA stream or SPI3 interrupt not enabled |
| TFT picture upside-down or mirrored | change `ST7789_MADCTL_LANDSCAPE` in `st7789.h` from `0xA0` to `0x60` |
| TFT colours look inverted (red ↔ cyan) | remove the `CMD_INVON` line in `st7789_init()` |
| Console: `[hub] TFT write failed` repeatedly | SPI3_TX DMA missing or its interrupt disabled (`stats` shows TFT errors rising) |
| Interrupts never fire | NVIC line not enabled, or priority < 5 with "Uses FreeRTOS functions" unticked |
