# STMicroelectronics STM32G431RB BSW (`Bsw/stm32g431rb`) — Functional and Non-Functional Requirements Specification

## Document Information

| Field | Value |
|---|---|
| **Module** | STMicroelectronics STM32G431RB Basic Software (`Bsw/stm32g431rb`) — CMSIS/LL HAL, Standalone Startup, 170 MHz PLL Clock Tree, and Bare-Metal Entry |
| **Source Files** | `Bsw/stm32g431rb/Stm32g431_BldcMtrDrv_Hal.c`, `Bsw/stm32g431rb/Stm32g431_Main.c`, `Bsw/stm32g431rb/Stm32g431_Startup.c` |
| **Target Hardware / Platform** | STMicroelectronics NUCLEO-G431RB (`STM32G431RBT6`, ARM Cortex-M4F @ 170 MHz PLL from HSI16, 128 KB Flash @ `0x08000000`, 32 KB SRAM @ `0x20000000`) mated with Infineon TLE9563-3QX BLDC shield or discrete 6-MOSFET stage |

---

## 1. Scope and Purpose

This specification defines the Functional (`REQ-STM32-FR-xxx`) and Non-Functional (`REQ-STM32-NFR-xxx`) requirements for the STM32G431RB Basic Software layer in `Bsw/stm32g431rb/`. Built exclusively on official STMicroelectronics CMSIS Device G4 and Low-Layer (`USE_FULL_LL_DRIVER`) headers, this layer implements all `CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_*.h` contracts, the `Os/Os_Port.h` 1 ms SysTick hook, RM0440-compliant 170 MHz Range 1 Boost Mode clock startup, and bare-metal entry.

---

## 2. Functional Requirements (`REQ-STM32-FR`)

### 2.1 Standalone Startup, Vector Table, 170 MHz Clock Tree, and Entry (`Stm32g431_Startup.c`, `Stm32g431_Main.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-STM32-FR-001** | P0 | **STM32G431RBT6 Vector Table & Reset Copy (`Stm32g431_Startup.c`)**: `Stm32g431_Startup.c` shall place `g_pfnVectors[64]` (16 Cortex-M4 core exceptions + 48 external IRQs matching RM0440 Table 100) in `.isr_vector` at Flash `0x08000000` with slot 0 = `&__StackTop` (`0x20008000`) and weak-aliased handlers for `SysTick`, `EXTI4` (IRQ 10), `ADC1_2` (IRQ 18), `EXTI9_5` (IRQ 23), `TIM1_UP_TIM16` (IRQ 25), `TIM2` (IRQ 28), `SPI1` (IRQ 35), `USART2` (IRQ 38), and `EXTI15_10` (IRQ 40). `Reset_Handler()` shall copy `.data` (`_sidata -> _sdata.._edata`), zero `.bss` (`_sbss.._ebss`), call `SystemInit()`, and branch to `main()`. `Default_Handler()` shall execute `__BKPT(0)` and halt forever. | Linker `.map` check of `.isr_vector` at `0x08000000` + ST-LINK/V3E debugger verification. |
| **REQ-STM32-FR-002** | P0 | **RM0440 §6.1.5 170 MHz Range 1 Boost Mode Clock Initialization (`SystemInit`)**: `SystemInit()` shall enable FPU CP10/CP11 full access (`SCB->CPACR`), set `SCB->VTOR = FLASH_BASE`, step AHB to `/2` before raising frequency, enable `PWR` clock and Range 1 Boost Mode (`LL_PWR_EnableRange1BoostMode()`), program 4 Flash wait states (`LL_FLASH_LATENCY_4`, verified via readback) with prefetch + I/D caches, enable `HSI16`, configure PLL (`PLLM = /4`, `PLLN = 85`, `PLLR = /2` -> VCO `340 MHz`, `SYSCLK = 170 MHz`), switch SYSCLK to PLL, wait `>= 1 us` at intermediate `85 MHz` HCLK, restore AHB/APB1/APB2 prescalers to `/1`, and set `SystemCoreClock = 170000000UL`. | Clock/MCO or TIM2 tick-rate verification at 170 MHz on NUCLEO-G431RB. |
| **REQ-STM32-FR-003** | P0 | **Bare-Metal Application Entry & Syscall Stubs (`Stm32g431_Main.c`)**: `main()` shall call `Rte_Start()` when `BLDCMTRDRV_AUTOSAR_RTE` is defined, or `R_BldcMtrDrv_Init()` otherwise, then execute `Os_Init()`, `Os_Start()`, and `Os_Run()`. `Stm32g431_Main.c` shall also provide minimal newlib-nano syscall stubs (`_close`, `_lseek`, `_read`, `_write`). | `bldcmtrdrv_stm32g431.elf` build (with and without `BLDCMTRDRV_AUTOSAR_RTE`) with zero warnings. |

### 2.2 Advanced TIM1 6-PWM Subsystem (`Stm32g431_BldcMtrDrv_Hal.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-STM32-FR-004** | P0 | **TIM1 16 kHz Center-Aligned 6-PWM with Hardware Dead-Time (`BldcMtrDrv_Hal_Pwm_Init`)**: `Pwm_Init()` shall configure `PA8/PA9/PA10` (`TIM1_CH1/2/3`) and `PB13/PB14/PB15` (`TIM1_CH1N/2N/3N`) as AF6 very-high-speed push-pull, program `TIM1` in center-aligned up-counting mode (`PSC = 0`, `ARR = 5312U`, `RCR = 1` for 1 update ISR per full 16 kHz period: $170\text{ MHz} / (2 \times 5312) = 16001.5\text{ Hz}$), enable ARR and CH1..CH3 CCR preloads in `PWM1` mode initialized to 0% duty, keep all 6 channels disabled (tri-state), program hardware dead-time in `TIM1->BDTR.DTG` via `__LL_TIM_CALC_DEADTIME(170000000U, DIV1, g_dead_time_ns)` with `OSSI`/`OSSR`/`MOE` enabled, generate `UG`, and enable `TIM1_UP_TIM16_IRQn` at NVIC priority 2. | Oscilloscope capture verifying 16.00 kHz center-aligned 6-PWM and hardware `250 ns` dead-time. |
| **REQ-STM32-FR-005** | P0 | **Half-Bridge Mode Control, Dynamic Dead-Time & All-Off (`SetHalfBridge`, `SetDeadTimeNs`, `AllOff`)**: `SetHalfBridge()` shall map `HAL_HB_FLOAT` to disabling both `CHx` and `CHxN`, `HAL_HB_LOW` to `PWM1` with 0% duty + channel enable, `HAL_HB_HIGH` to `LL_TIM_OCMODE_FORCED_ACTIVE` + channel enable, and `HAL_HB_PWM` to `PWM1` + clamped duty (`0..1000` scaled to `0..5312`) + channel enable (enabling `CHx | CHxN` in `HAL_PWM_MODE_6PWM` or `CHx` only in `HAL_PWM_MODE_3PWM`). `SetDeadTimeNs()` shall immediately update `TIM1->BDTR.DTG`. `AllOff()` shall immediately disable all 6 `CHx`/`CHxN` channels and zero `CCR1..CCR3`. | Bench oscilloscope check of all 4 half-bridge states and immediate `AllOff()` coasting. |
| **REQ-STM32-FR-006** | P0 | **16 kHz TIM1 Update ISR (`TIM1_UP_TIM16_IRQHandler`)**: On each `TIM1` update flag (`SR.UIF`), the ISR shall clear `UIF`, call `BldcMtrDrv_Hal_Adc_TriggerScan()` for synchronous shunt-current conversion, and invoke `Stm32_SampleBemfPinsAndNotify()` when `HAL_BEMF_SAMPLE_PWM_16KHZ` and `g_zc_monitor_en != 0U` are active. | Logic analyzer check of 16 kHz update cadence and synchronous ADC trigger. |

### 2.3 ADC1, GPIO/EXTI, and Dual-Mode BEMF Capture (`Stm32g431_BldcMtrDrv_Hal.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-STM32-FR-007** | P0 | **RM0440-Compliant 12-Bit ADC1 Initialization & EOC ISR (`BldcMtrDrv_Hal_Adc_*`, `ADC1_2_IRQHandler`)**: `Adc_Init()` shall clock `ADC12` from `SYSCLK / 4` (`42.5 MHz <= 60 MHz` max), set `PC0` (`IN6`, CSA) and `PC1` (`IN7`, VBUS) to analog no-pull, exit deep-power-down, enable the internal voltage regulator and wait `25 us` (`> 20 us` `tADCVREG_STUP`), run single-ended calibration (`LL_ADC_StartCalibration`) to completion, wait `500 ns` (`>= 4` ADC clock cycles per RM0440 §21.4.9), configure a 1-channel regular rank 1 on `CH6` with `12.5` ADC cycles sampling time, enable `ADC1` and wait for `ADRDY`, and enable `ADC1_2_IRQn` at NVIC priority 3. `ADC1_2_IRQHandler()` shall read 12-bit `ADC1->DR`, supply `BSP_NOMINAL_VBUS_RAW (2034U)`, clear `EOC`/`EOS`, and invoke `g_adc_eoc_cb`. | Bench ADC1 calibration and current readback verification. |
| **REQ-STM32-FR-008** | P0 | **GPIO & Multi-Line EXTI BEMF + INTN Fault Capture (`BldcMtrDrv_Hal_Gpio_*`, `EXTI*_IRQHandler`)**: `Gpio_Init()` shall configure `PB4` (BEMF A / HW_XOR -> `EXTI4`), `PB10` (BEMF B -> `EXTI10`), and `PB5` (BEMF C -> `EXTI5`) as no-pull inputs with both-edge EXTI triggers; `PC7` (`INTN` -> `EXTI7`) as pull-up input with falling-edge EXTI trigger; `PB6` (`SPI1 CSN`) as very-high-speed push-pull output initialized HIGH; and `PC6` (`GATEDRV_EN`) as push-pull output initialized LOW. It shall enable `EXTI4_IRQn`, `EXTI9_5_IRQn`, and `EXTI15_10_IRQn` at NVIC priority 1 (keeping EXTI IMR masked until `EnableFaultIrq`/`EnableZcIrq`). `EXTI9_5_IRQHandler()` shall prioritize `EXTI7` (`INTN`) before `EXTI5` (BEMF C). `Stm32_SampleBemfPinsAndNotify()` shall timestamp edges with 170 MHz `TIM2->CNT` and support `BldcMtrDrv_Hal_Gpio_RejectZcEdge()` rollback in `PWM_16KHZ` mode. | Hardware/bench EXTI latency and fault-shutdown test. |

### 2.4 Interrupt-Driven Async & Blocking SPI1 Transport (`Stm32g431_BldcMtrDrv_Hal.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-STM32-FR-009** | P0 | **SPI1 Mode 1 Configuration & Interrupt-Driven Async Transfer (`BldcMtrDrv_Hal_Spi_*`, `SPI1_IRQHandler`)**: `Spi_Init()` shall map `PA5/PA6/PA7` to AF5 and configure `SPI1` as Master, Full-Duplex, Mode 1 (`CPOL=0`, `CPHA=1`), LSB-first, 8-bit, `170 MHz / 64 = 2.66 MHz`, quarter-FIFO RXNE threshold, software NSS (`PB6` CSN HIGH), and `SPI1_IRQn` at NVIC priority 3. `Spi_TransferAsync()` shall enforce `t_CSN(high) >= 3.5 us` (`595` TIM2 ticks @ 170 MHz) non-blockingly (returning `HAL_ERR_BUSY` if busy or within guard window), flush stale RX FIFO bytes, assert CSN LOW, observe `t_lead = 200 ns` (`>= 160 ns` TLE956x Table 86), prime up to 4 bytes into the hardware TX FIFO, and enable `RXNE` (and `TXE` if `len > 4`). `SPI1_IRQHandler()` shall drain RXNE / refill TXE, wait for `BSY == 0` (bounded `256` cap), observe `t_lag = 200 ns` (`>= 160 ns`), deassert CSN HIGH, capture `TIM2->CNT`, clear busy, and invoke `cb(HAL_OK, ctx)`. `Spi_Transfer()` shall provide a bounded-timeout (`100000U`) polled transfer enforcing `t_lead = 200 ns`, `t_lag = 200 ns`, and `t_CSN(high) = 3500 ns`. | Logic analyzer capture on `PA5/PA6/PA7/PB6` verifying 2.66 MHz Mode 1 LSB-first framing and all Table 86 CSN timings. |

### 2.5 High-Resolution TIM2, SysTick OS Port, USART2, Critical Sections, and IWDG

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-STM32-FR-010** | P0 | **170 MHz 32-Bit TIM2 & Race-Free One-Shot Commutation Countdown (`BldcMtrDrv_Hal_Tmr_*`, `TIM2_IRQHandler`)**: `Tmr_Init()` shall start `TIM2` at `170 MHz` (`PSC = 0`, `ARR = 0xFFFFFFFF`, ~25.26 s wrap) with `TIM2_IRQn` at NVIC priority 1 and `CC1IE` initially disabled. `StartCommCountdownTicks(ticks)` shall fire immediately if `ticks == 0U`, else atomically compute `target = CNT + ticks`, load `CCR1 = target`, clear `CC1IF`, and check `(int32_t)(target - CNT) <= 0`: if the counter already overtook `target` on an ultra-short countdown, it shall dispatch `g_comm_cb` immediately after exiting the critical section rather than waiting a full 25.26 s wrap; otherwise it shall enable `CC1IE`. `TIM2_IRQHandler()` shall clear `CC1IF` and disable `CC1IE` before invoking `g_comm_cb`. `DelayNs(ns)` shall busy-wait on 170 MHz `TIM2->CNT`. | Code inspection + oscilloscope check of short and nominal commutation countdowns. |
| **REQ-STM32-FR-011** | P0 | **1 ms Cortex-M4 SysTick OS Port (`Os_Port_StartTick1ms`, `Os_Port_StopTick1ms`)**: `Os_Port_StartTick1ms(cb)` shall return `1U` on NULL `cb`, configure `SysTick->LOAD = (170000000U / 1000U) - 1UL` (`169999`) clocked from `HCLK`, enable `TICKINT` and `ENABLE`, and invoke `cb()` from `SysTick_Handler()`. `Os_Port_StopTick1ms()` shall zero `SysTick->CTRL` and clear `g_os_tick_cb`. | Verify 1.000 ms OS tick period on NUCLEO-G431RB. |
| **REQ-STM32-FR-012** | P1 | **Non-Blocking USART2 ST-LINK VCP Telemetry (`BldcMtrDrv_Hal_Uart_*`, `USART2_IRQHandler`)**: `Uart_Init()` shall map `PA2` (TX) / `PA3` (RX) to AF7, configure `USART2` at `115200 8N1` (16x oversampling from `170 MHz` PCLK1), and enable `USART2_IRQn` at NVIC priority 5. `Uart_Write()` shall enqueue into the `128`-byte ring buffer inside a critical section and enable `TXEIE`; `USART2_IRQHandler()` shall drain bytes to `USART2->TDR` and disable `TXEIE` when empty. | ST-LINK VCP serial terminal capture at 115200 8N1. |
| **REQ-STM32-FR-013** | P0 | **CMSIS PRIMASK Critical Sections & RM0440 §35.3.2 IWDG (`Irq_*`, `Wdog_*`)**: `Irq_EnterCritical()` / `ExitCritical()` shall save/disable/restore `PRIMASK` via `__get_PRIMASK()`, `__disable_irq()`, and `__set_PRIMASK()`. `Wdog_Init()` shall start `IWDG` (`KR=0xCCCC`, `KR=0x5555`), set `LL_IWDG_PRESCALER_16` (`32 kHz LSI / 16 = 2 kHz`) and `RLR = 500U` (~250 ms timeout), wait with bounded `100000U` cap for `LL_IWDG_IsReady()`, and reload `KR=0xAAAA`. `Wdog_Refresh()` shall call `LL_IWDG_ReloadCounter(IWDG)`. | Bench watchdog reset test (halting refresh triggers reset in ~250 ms; normal 1 ms refresh keeps MCU alive). |

---

## 3. Non-Functional Requirements (`REQ-STM32-NFR`)

| ID | Priority | Title & Requirement | Quantitative Target / Verification |
|---|---|---|---|
| **REQ-STM32-NFR-001** | P0 | **Strict Vendor Header Containment**: All STMicroelectronics CMSIS and LL headers (`stm32g4xx.h`, `stm32g4xx_ll_*.h`) shall be strictly confined to `Bsw/stm32g431rb/` and shall never be included by `CplxDrv/`, `App/`, `Rte/`, or `Os/`. | Static include audit + CMake target isolation (`bldcmtrdrv_core`, `bldcmtrdrv_app`). |
| **REQ-STM32-NFR-002** | P0 | **Deterministic NVIC Priority Hierarchy**: Hardware IRQs shall maintain the strict priority order: BEMF EXTI + INTN Fault (`EXTI4`, `EXTI9_5`, `EXTI15_10`) and Commutation Countdown (`TIM2`) = priority `1` > 16 kHz PWM Update (`TIM1_UP_TIM16`) = priority `2` > `ADC1_2` & `SPI1` = priority `3` > `USART2` = priority `5`. | Code inspection of `NVIC_SetPriority()` calls in `Stm32g431_BldcMtrDrv_Hal.c`. |
| **REQ-STM32-NFR-003** | P0 | **Bounded ISR Execution & Zero Runtime Blocking**: All ISRs (`TIM1_UP_TIM16`, `TIM2`, `ADC1_2`, `EXTI*`, `SPI1`, `USART2`, `SysTick`) shall execute without unbounded loops; `TIM1_UP_TIM16_IRQHandler` shall execute in `<= 4 us` @ 170 MHz (within the `62.5 us` PWM period). | Code inspection + cycle-counter measurement on NUCLEO-G431RB. |
| **REQ-STM32-NFR-004** | P1 | **Standalone Flash & RAM Footprint**: The standalone `bldcmtrdrv_stm32g431.elf` image (linked via `Bsw/stm32g431rb/linker/stm32g431rb_standalone.ld` at `0x08000000` with zero ST HAL bloat—LL drivers only) shall fit well within STM32G431RBT6 limits (`<= 32 KB` of 128 KB Flash, `<= 12 KB` of 32 KB SRAM) and generate `.bin`, `.hex`, and `.srec` images automatically. | `arm-none-eabi-size --format=berkeley bldcmtrdrv_stm32g431.elf` and `.map` report. |
| **REQ-STM32-NFR-005** | P0 | **ISO C99 Strict Compilation**: All STM32G431 BSW sources shall compile cleanly under ISO C99 (`CMAKE_C_STANDARD 99`, `CMAKE_C_EXTENSIONS OFF`) with `-Wall -Wextra` on `arm-none-eabi-gcc`. | CMake cross-compilation of `bldcmtrdrv_stm32g431.elf` with zero warnings/errors. |

---

## 4. Traceability Matrix

| Requirement Range | Design Documentation (`Docs/MUD/`) | Build Targets (`CMakeLists.txt`) | Verification Targets |
|---|---|---|---|
| `REQ-STM32-FR-001..003` | `Docs/MUD/Bsw_Stm32g431/`, `Docs/MUD/Os/`, `Docs/MUD/Rte/` | `bldcmtrdrv_stm32g431.elf` (`Stm32g431_Startup.c`, `Stm32g431_Main.c`) | ARM GCC cross-compile + ST-LINK/V3E bring-up |
| `REQ-STM32-FR-004..013` | `Docs/MUD/Bsw_Stm32g431/`, `Docs/MUD/Bsp_NucleoG431/` | `bldcmtrdrv_port` (`BLDCMTRDRV_PORT=stm32g431rb`), `bldcmtrdrv_stm32g431.elf` | NUCLEO-G431RB bench & logic analyzer verification |
| `REQ-STM32-NFR-001..005` | `Docs/MUD/Bsw_Stm32g431/` | `bldcmtrdrv_port`, `bldcmtrdrv_stm32g431.elf` (`.bin`/`.hex`/`.srec`/`.map`) | `arm-none-eabi-size` + static include & warning audit |
