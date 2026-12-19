# Renesas RA4M1 BSW (`Bsw/ra4m1_fsp`) — Functional and Non-Functional Requirements Specification

## Document Information

| Field | Value |
|---|---|
| **Module** | Renesas RA4M1 Basic Software (`Bsw/ra4m1_fsp`) — HAL, Standalone Startup, and Bare-Metal Entry |
| **Source Files** | `Bsw/ra4m1_fsp/Ra4m1_BldcMtrDrv_Hal.c`, `Bsw/ra4m1_fsp/Ra4m1_Main.c`, `Bsw/ra4m1_fsp/Ra4m1_Startup.c` |
| **Target Hardware / Platform** | Arduino UNO R4 Minima (Renesas RA4M1 `R7FA4M1AB3CFM`, ARM Cortex-M4F @ 48 MHz HOCO / PCLKD, 256 KB Flash @ `0x00000000`, 32 KB SRAM @ `0x20000000`) mated with Infineon BLDC Shield TLE9563-3QX |

---

## 1. Scope and Purpose

This specification defines the Functional (`REQ-RA4M1-FR-xxx`) and Non-Functional (`REQ-RA4M1-NFR-xxx`) requirements for the Renesas RA4M1 Basic Software layer in `Bsw/ra4m1_fsp/`. This layer implements all `CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_*.h` contracts, the `Os/Os_Port.h` 1 ms SysTick hook, standalone bare-metal startup booting directly from Flash `0x00000000` (without Arduino bootloader), and FSP warm-start/entry integration.

---

## 2. Functional Requirements (`REQ-RA4M1-FR`)

### 2.1 Standalone Boot, Vector Table, and Application Entry (`Ra4m1_Startup.c`, `Ra4m1_Main.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-RA4M1-FR-001** | P0 | **Standalone Cortex-M4F Fixed Vector Table (`Ra4m1_Startup.c`)**: `Ra4m1_Startup.c` shall place the 16-entry Cortex-M4F fixed exception vector table `__Vectors[16]` in `.fixed_vectors` at Flash `0x00000000`, with slot 0 = `&__StackTop` (`0x20008000`), slot 1 = `Reset_Handler`, slot 15 = `SysTick_Handler`, and weak-aliased fault/core handlers (`NMI`, `HardFault`, `MemManage`, `BusFault`, `UsageFault`, `SecureFault`, `SVC`, `DebugMon`, `PendSV`, `SysTick`) defaulting to `Default_Handler`. `Default_Handler` shall issue `__asm volatile ("bkpt #0")` and halt forever for debugger inspection. | Linker `.map` verification of `.fixed_vectors` at `0x00000000` + E2 Lite SWD reset/breakpoint test. |
| **REQ-RA4M1-FR-002** | P0 | **Reset Sequence & FSP Warm-Start IOPORT Muxing (`Reset_Handler`, `R_BSP_WarmStart`)**: `Reset_Handler()` shall invoke FSP `SystemInit()` (configuring 48 MHz HOCO, `.data`/`.bss`, FPU, and ICU IELSR routing) and then branch to `main()`. `R_BSP_WarmStart(BSP_WARM_START_POST_C)` shall open `g_ioport_ctrl` with `g_bsp_pin_cfg` to configure all PWM, BEMF, SPI1, ADC0, INTN, and SCI1 pin multiplexers while preserving `P108` (`SWDIO`) and `P300` (`SWCLK`) untouched for Renesas E2 Lite debugging. | Hardware bring-up via Renesas E2 Lite SWD + register/pin verification. |
| **REQ-RA4M1-FR-003** | P0 | **AUTOSAR RTE / Standalone Entry & OS Scheduler Launch (`hal_entry`, `main`)**: `main()` shall delegate to `hal_entry()`. `hal_entry()` shall call `Rte_Start()` when `BLDCMTRDRV_AUTOSAR_RTE` is defined, or `R_BldcMtrDrv_Init()` otherwise. In TLE956x builds, it shall perform direct blocking silicon SPI readbacks (`200000U` poll cap via `TLE956x_ReadRegSync()`) of `GENCTRL`, `CSA`, `HBMODE`, and `M_S_CTRL` into `g_dbg_hw_*` globals. It shall then execute `Os_Init()`, register `Ra4m1_Task1msHook` on `OS_TASK_1MS`, call `Os_Start()`, and enter `Os_Run()`. | `bldcmtrdrv_ra4m1.elf` build (with and without `BLDCMTRDRV_AUTOSAR_RTE`) + E2 Lite live watch of `g_dbg_hw_*`. |
| **REQ-RA4M1-FR-004** | P2 | **1 ms Bring-Up Diagnostic Hook & Heartbeat LED (`Ra4m1_Task1msHook`)**: Every 1 ms, `Ra4m1_Task1msHook()` shall latch TLE956x shadow `hbmode`, `csa`, and OR-accumulated `gen_stat` while `g_mon_state` is `ALIGN (2)` or `OPEN_LOOP (3)`, snapshot `R_GPT1->GTCCR[1]` and `R_GPT1->GTUDDTYC` during `ALIGN (2)`, and toggle the UNO R4 Minima TX LED (`P012`) every 250 ms (2 Hz visual heartbeat). | Bench visual check of P012 LED + E2 Lite live watch of `g_dbg_run_*`. |
| **REQ-RA4M1-FR-005** | P2 | **Minimal Bare-Metal Newlib-Nano Syscall Stubs**: `Ra4m1_Main.c` shall provide `_close()` (returning `-1`), `_lseek()` (returning `0`), `_read()` (returning `0`), and `_write()` (echoing `len`) to silence `libnosys` linker warnings cleanly. | ARM GCC link of `bldcmtrdrv_ra4m1.elf` with zero linker warnings. |

### 2.2 Synchronized 6-PWM Subsystem (`Ra4m1_BldcMtrDrv_Hal.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-RA4M1-FR-006** | P0 | **Hardware-Lockstep 16 kHz Triangle-Wave 6-PWM (`BldcMtrDrv_Hal_Pwm_Init`)**: `BldcMtrDrv_Hal_Pwm_Init()` shall configure `GPT1`, `GPT2`, `GPT3`, `GPT4`, and `GPT7` at `48 MHz` (`PCLKD/1`) in Triangle-wave PWM mode 1 (`GTCR.MD = 4`) with `GTPR = GTPBR = 1500U` ($48\text{ MHz} / (2 \times 1500) = 16\text{ kHz}$) and single-buffered compare transfers (`GTBER = (1<<16)|(1<<18)`). Pin mapping shall be Phase A: `GPT1 GTIOC1B` (HS1, D3/P104) & `GPT2 GTIOC2A` (LS1, D4/P103); Phase B: `GPT7 GTIOC7B` (HS2, D9/P303) & `GPT4 GTIOC4A` (LS2, D1/P302); Phase C: `GPT3 GTIOC3B` (HS3, D10/P112) & `GPT4 GTIOC4B` (LS3, D0/P301). Static `GTIOR` toggle roles (`0x03` HS, `0x13` LS) shall be programmed once while stopped; all 5 timers shall start in exact hardware lockstep via `R_GPT0->GTSTR = PWM_GPT_SYNC_MASK`, with outputs held synchronously LOW until commanded, and `GPT1_COUNTER_OVERFLOW_IRQn` enabled at NVIC priority 2. | Oscilloscope capture verifying phase-locked 16 kHz complementary waveforms across all 6 pins with zero phase skew. |
| **REQ-RA4M1-FR-007** | P0 | **Glitch-Free Half-Bridge Control, Dead-Time & Hardware Register Order (`BldcMtrDrv_Hal_Pwm_SetHalfBridge`, `AllOff`)**: `SetHalfBridge()` shall execute inside a `PRIMASK` critical section and use trough-latched `GTUDDTYC` (`OADTYR`/`OBDTYR` = 1) for `HAL_HB_FLOAT` (HS=LOW, LS=LOW), `HAL_HB_LOW` (HS=LOW, LS=HIGH), `HAL_HB_HIGH` (HS=HIGH, LS=LOW), and `HAL_HB_PWM` (0% and 100% clamped cleanly; intermediate duty computes `cmp_hs = 1500 - duty_counts`, `cmp_ls = cmp_hs - dt_counts` with `dt_counts` derived from `g_dead_time_ns` at 48 MHz, supporting both `HAL_PWM_MODE_6PWM` and `HAL_PWM_MODE_3PWM`). Single-buffered compare writes shall respect RA4M1 HW Manual §22.2.19 (`GTCCR[2] = GTCCRC` for GTIOCA, `GTCCR[3] = GTCCRE` for GTIOCB). `AllOff()` shall immediately force all 3 phases to `HAL_HB_FLOAT`. | Oscilloscope capture of dead-time (`250 ns` = 12 ticks) and sector commutation transitions verifying zero toggle-flip-flop inversion. |
| **REQ-RA4M1-FR-008** | P0 | **16 kHz PWM Crest ISR (`gpt1_pwm_crest_isr`)**: On every GPT1 overflow (`GTCNT = 1500`, exact center of active HS ON-pulse), `gpt1_pwm_crest_isr()` shall clear `R_GPT1->GTST_b.TCFPO` and ICU status, increment `g_dbg_pwm_isr_cnt`, software-trigger `R_ADC_ScanStart(&g_adc0_ctrl)` if `g_adc_ready != 0U`, and invoke `Ra4m1_SampleBemfPinsAndNotify()` when `HAL_BEMF_SAMPLE_PWM_16KHZ` and `g_zc_monitor_en != 0U` are active. `gpt5_blanking_overflow_isr()` shall remain defined as a clean stop-and-clear handler for `vector_data.c` slot 1. | Oscilloscope/logic-analyzer timing check of ADC trigger and BEMF sampling relative to HS PWM pulse center. |

### 2.3 ADC0, GPIO/ICU, and BEMF Zero-Crossing Capture (`Ra4m1_BldcMtrDrv_Hal.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-RA4M1-FR-009** | P0 | **12-Bit ADC0 Scan & EOC Callback (`BldcMtrDrv_Hal_Adc_*`, `adc_callback`)**: `BldcMtrDrv_Hal_Adc_Init()` shall open `g_adc0_ctrl` and configure `g_adc0_channel_cfg` via FSP (`R_ADC_Open`, `R_ADC_ScanCfg`), setting `g_adc_ready = 1U` only on success. On `ADC_EVENT_SCAN_COMPLETE`, `adc_callback()` shall read `BSP_ADC_CH_CSA` (AN022, A5/P100), update `g_dbg_adc_last_raw_i` and `g_dbg_adc_max_raw_i`, read `BSP_ADC_CH_VBUS` (AN016) if `BSP_HAS_VBUS_ADC != 0U` or substitute `BSP_NOMINAL_VBUS_RAW (1770U)` otherwise, and dispatch `g_adc_eoc_cb`. | Bench current measurement + live E2 Lite watch of `g_dbg_adc_last_raw_i` / `g_dbg_adc_max_raw_i`. |
| **REQ-RA4M1-FR-010** | P0 | **GPIO, ICU IRQ0 Fault Capture & 3-Pin BEMF Sampling (`BldcMtrDrv_Hal_Gpio_*`)**: `BldcMtrDrv_Hal_Gpio_Init()` shall open FSP ICU IRQ0 (`g_external_irq_intn_ctrl`, D2/P105) for active-low TLE9563 `INTN` fault delivery via `intn_fault_callback()`. `Gpio_Read()`/`Gpio_Write()` shall map all 7 `Hal_PinId_t` pins via `k_pin_map[]` with optional `BSP_BEMF_COMP_INVERTED` normalization. `Ra4m1_SampleBemfPinsAndNotify()` shall support both `CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U` (3-sample majority vote on `U ^ V ^ W` separated by `__NOP()` pairs, delivered every 16 kHz period with 48 MHz `GPT0` timestamp) and token-based edge detection with `BldcMtrDrv_Hal_Gpio_RejectZcEdge()` rollback support. | Bench motor run + fault injection on D2 (`INTN`). |

### 2.4 Asynchronous & Blocking SPI1 Transport (`Ra4m1_BldcMtrDrv_Hal.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-RA4M1-FR-011** | P0 | **Non-Blocking Async SPI1 with Hardware `t_CSN(high)` Guard (`BldcMtrDrv_Hal_Spi_*`, `spi_callback`)**: `Spi_Init()` shall open FSP `g_spi1_ctrl` (Mode 1: CPOL=0, CPHA=1, LSB-first, 4 MHz) and drive SW CSN (`D8/P304`) HIGH. `Spi_TransferAsync()` shall validate `p_tx != NULL && len > 0`, return `HAL_ERR_BUSY` if `g_spi_async_busy != 0U` or if fewer than `168` GPT0 ticks (`3.5 us` @ 48 MHz) have elapsed since the previous CSN rising edge (`g_spi_csn_high_tick`), assert CSN LOW, and start `R_SPI_WriteRead()` (8-bit width). On completion in `spi_callback()`, it shall deassert CSN HIGH, capture `g_spi_csn_high_tick = R_GPT0->GTCNT`, clear `g_spi_async_busy`, and invoke the user callback with `HAL_OK` or `HAL_ERR_HW`. `Spi_Transfer()` shall provide a bounded-timeout (`100000U` iterations) blocking transfer returning `HAL_ERR_TIMEOUT` on stall. | Logic analyzer verification of SPI Mode 1, LSB-first, `t_CSN(high) >= 3.5 us`, and zero runtime polling. |

### 2.5 High-Resolution 32-Bit Timer, SysTick OS Port, UART, Critical Sections, and WDT0

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-RA4M1-FR-012** | P0 | **48 MHz GPT0 Free-Running Timebase & One-Shot Commutation Countdown (`BldcMtrDrv_Hal_Tmr_*`)**: `Tmr_Init()` shall start `GPT0` in 32-bit saw-wave up-count mode (`GTPR = 0xFFFFFFFF`, `48 MHz`, ~89.48 s wrap) and configure `GPT0_CAPTURE_COMPARE_A_IRQn` at NVIC priority 1 (initially disabled). `Tmr_GetUs()` shall extend 32-bit `GTCNT` into a critical-section-protected 64-bit tick accumulator to avoid wrap glitches. `StartCommCountdownTicks(ticks)` shall fire immediately if `ticks == 0U`, else atomically program `GTCCR[0] = GTCNT + ticks`, clear stale flags, and unmask the IRQ; `gpt0_comm_compare_a_isr()` shall immediately disable NVIC IRQ for strict one-shot semantics before invoking `g_comm_cb`. `DelayNs(ns)` shall busy-wait deterministically on `R_GPT0->GTCNT`. | Bench commutation timing verification + code review of wraparound safety. |
| **REQ-RA4M1-FR-013** | P0 | **1 ms Cortex-M4 SysTick OS Port (`Os_Port_StartTick1ms`, `Os_Port_StopTick1ms`)**: `Os_Port_StartTick1ms(cb)` shall return `1U` on NULL `cb`, call `SysTick_Config(48000000U / 1000U)` (returning `2U` on error), and dispatch `cb()` from `SysTick_Handler()`. `Os_Port_StopTick1ms()` shall clear `TICKINT` and `ENABLE` bits and unregister `cb`. | Verify 1 ms OS tick cadence via P012 2 Hz LED heartbeat and `Os_GetTickMs()`. |
| **REQ-RA4M1-FR-014** | P1 | **Non-Blocking SCI1 Telemetry UART (`BldcMtrDrv_Hal_Uart_*`, `uart_callback`)**: `Uart_Init()` shall open FSP `g_uart1_ctrl` (SCI1, P501/P502, `115200 8N1`) and reset the `128`-byte power-of-two TX ring buffer. `Uart_Write()` shall enqueue bytes inside a critical section, prime the first byte via `R_SCI_UART_Write()` if idle, and chain remaining bytes from `uart_callback()` on `UART_EVENT_TX_COMPLETE` without blocking. `Uart_TxFreeSpace()` shall return remaining capacity (`127 - used`). | Serial terminal capture on SWD header P501/P502 at 115200 8N1 during motor operation. |
| **REQ-RA4M1-FR-015** | P0 | **Nestable PRIMASK Critical Sections & Register-Start WDT0 (`BldcMtrDrv_Hal_Irq_*`, `Wdog_*`)**: `Irq_EnterCritical()` shall save `PRIMASK` via inline assembly `MRS` and execute `CPSID i`; `Irq_ExitCritical()` shall restore `PRIMASK` via `MSR`. `Wdog_Init()` shall open FSP register-start `g_wdt0_ctrl` (compatible with `OFS0 = 0xFFFFFFFF` and E2 Lite debugging), and `Wdog_Refresh()` shall call `R_WDT_Refresh(&g_wdt0_ctrl)`. | Code inspection + E2 Lite debug session confirming watchdog does not spuriously reset under SWD halt. |

---

## 3. Non-Functional Requirements (`REQ-RA4M1-NFR`)

| ID | Priority | Title & Requirement | Quantitative Target / Verification |
|---|---|---|---|
| **REQ-RA4M1-NFR-001** | P0 | **Strict Vendor Header Containment**: All Renesas FSP headers (`hal_data.h`, `vector_data.h`, `r_adc.h`, `r_icu.h`, `r_ioport.h`, `r_sci_uart.h`, `r_spi.h`, `r_wdt.h`) shall be strictly confined to `Bsw/ra4m1_fsp/` and shall never leak into `CplxDrv/`, `App/`, `Rte/`, or `Os/`. | Static include audit + CMake `bldcmtrdrv_core` / `bldcmtrdrv_app` include paths. |
| **REQ-RA4M1-NFR-002** | P0 | **Deterministic NVIC Priority Hierarchy**: Hardware interrupts shall obey the strict priority ordering: Commutation Countdown (`GPT0_CAPTURE_COMPARE_A_IRQn`, priority `1`) > 16 kHz PWM Crest (`GPT1_COUNTER_OVERFLOW_IRQn`, priority `2`) > lower-priority peripherals (`ADC0`, `SPI1`, `SCI1`). | Code inspection of `R_BSP_IrqCfg*` and `ra_gen/hal_data.c`. |
| **REQ-RA4M1-NFR-003** | P0 | **Bounded ISR Execution & Zero Runtime Blocking**: `gpt1_pwm_crest_isr()`, `gpt0_comm_compare_a_isr()`, `adc_callback()`, `spi_callback()`, `intn_fault_callback()`, and `uart_callback()` shall contain zero unbounded loops or blocking waits. `gpt1_pwm_crest_isr()` shall execute in `<= 10 us` within the `62.5 us` (16 kHz) PWM period. | Code inspection + GPIO toggle / cycle-counter profiling on RA4M1 @ 48 MHz. |
| **REQ-RA4M1-NFR-004** | P1 | **Standalone Flash & RAM Footprint**: The standalone `bldcmtrdrv_ra4m1.elf` image (linked via `Bsw/ra4m1_fsp/linker/ra4m1_standalone.ld` with `libfsp.a` at `0x00000000`) shall fit well within RA4M1 resources (`<= 64 KB` of 256 KB Flash, `<= 16 KB` of 32 KB SRAM) and generate `.bin`, `.hex`, and `.srec` artifacts automatically via post-build `objcopy`/`size`. | `arm-none-eabi-size --format=berkeley bldcmtrdrv_ra4m1.elf` and `.map` memory-usage report. |
| **REQ-RA4M1-NFR-005** | P0 | **ISO C99 Strict Compilation**: All RA4M1 BSW sources shall compile cleanly under ISO C99 (`CMAKE_C_STANDARD 99`, `CMAKE_C_EXTENSIONS OFF`) with `-Wall -Wextra` on `arm-none-eabi-gcc` (with `-mcpu=cortex-m4 -mfpu=fpv4-sp-d16 -mfloat-abi=hard`). | CMake cross-compilation of `bldcmtrdrv_ra4m1.elf` with zero warnings/errors. |

---

## 4. Traceability Matrix

| Requirement Range | Design Documentation (`Docs/MUD/`) | Build Targets (`CMakeLists.txt`) | Verification Targets |
|---|---|---|---|
| `REQ-RA4M1-FR-001..005` | `Docs/MUD/Bsw_Ra4m1/`, `Docs/MUD/Os/`, `Docs/MUD/Rte/` | `bldcmtrdrv_ra4m1.elf` (`Ra4m1_Startup.c`, `Ra4m1_Main.c`, `vector_data.c`) | ARM GCC cross-compile + E2 Lite SWD bring-up |
| `REQ-RA4M1-FR-006..015` | `Docs/MUD/Bsw_Ra4m1/`, `Docs/MUD/Bsp_Ra4m1Tle9563/` | `bldcmtrdrv_port` (`BLDCMTRDRV_PORT=ra4m1_fsp`), `bldcmtrdrv_ra4m1.elf` | UNO R4 Minima + TLE9563-3QX bench verification |
| `REQ-RA4M1-NFR-001..005` | `Docs/MUD/Bsw_Ra4m1/` | `bldcmtrdrv_port`, `bldcmtrdrv_ra4m1.elf` (`.bin`/`.hex`/`.srec`/`.map`) | `arm-none-eabi-size` + static include & warning audit |
