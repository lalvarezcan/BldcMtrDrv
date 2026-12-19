# Board Support Packages (`Bsp`) — Functional and Non-Functional Requirements Specification

## Document Information

| Field | Value |
|---|---|
| **Module** | Board Support Package (`Bsp`) Layer — Common Contract and Board Implementations (`host_sim`, `ra4m1_tle9563`, `stm32g431rb`) |
| **Source Files** | `CplxDrv/BldcMtrDrv/Bsp/Bsp_Board.h`, `CplxDrv/BldcMtrDrv/Bsp/host_sim/Bsp_HostSim.c`, `CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563/Bsp_Ra4m1Pins.h`, `CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563/Bsp_Ra4m1Tle9563.c`, `CplxDrv/BldcMtrDrv/Bsp/stm32g431rb/Bsp_NucleoG431Pins.h`, `CplxDrv/BldcMtrDrv/Bsp/stm32g431rb/Bsp_NucleoG431Tle9563.c` |
| **Target Hardware / Platform** | Host PC SIL Simulator (`host_sim`), Arduino UNO R4 Minima (Renesas RA4M1 `R7FA4M1AB3CFM` @ 48 MHz) + Infineon BLDC Shield TLE9563-3QX, and STMicroelectronics NUCLEO-G431RB (`STM32G431RBT6` @ 170 MHz) + TLE9563-3QX or discrete 6-MOSFET bridge |

---

## 1. Scope and Purpose

This specification defines the Functional (`REQ-BSP-FR-xxx`) and Non-Functional (`REQ-BSP-NFR-xxx`) requirements for the Board Support Package (`Bsp`) layer under `CplxDrv/BldcMtrDrv/Bsp/`. Each BSP translates board-level hardware topology—pinout, clock rates, ADC reference, VBUS resistor divider, shunt resistance, CSA gain/bias, BEMF sensing topology, and selected gate driver—into the hardware-agnostic `GateDrv_If_t` and `Sense_Cal_t` contracts consumed by `CplxDrv/BldcMtrDrv/BldcMtrDrv.c` and `Core/`.

---

## 2. Functional Requirements (`REQ-BSP-FR`)

### 2.1 Common BSP Contract (`Bsp_Board.h`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-BSP-FR-001** | P0 | **Single Board Initialization Entry Point (`Bsp_Init`)**: Every board implementation shall expose `Hal_Status_t Bsp_Init(GateDrv_If_t *p_gatedrv_out, Sense_Cal_t *p_cal_out)`. If either `p_gatedrv_out` or `p_cal_out` is `NULL`, `Bsp_Init()` shall return `HAL_ERR_PARAM` without touching peripheral hardware. | Unit test calling `Bsp_Init(NULL, &cal)` and `Bsp_Init(&gd, NULL)` in `bldcmtrdrv_tests`. |
| **REQ-BSP-FR-002** | P0 | **HAL Peripheral Initialization & Error Propagation**: `Bsp_Init()` shall initialize all required HAL subsystems (`Gpio`, `Tmr`, `Adc`, `Pwm`, `Wdog`) and immediately abort and propagate the first non-`HAL_OK` `Hal_Status_t` error code if any HAL initialization fails. | Code review + unit tests. |
| **REQ-BSP-FR-003** | P0 | **Compile-Time Gate-Driver Selection**: Every BSP shall support selecting either the Infineon TLE956x SBC adapter (default) or the discrete MOSFET gate-driver adapter when `BLDCMTRDRV_USE_DISCRETE_GATEDRV` is defined (`-DBLDCMTRDRV_GATEDRV=discrete`), populating `*p_gatedrv_out` and computing matching CSA fields in `*p_cal_out` (`TLE956x_Adapter_ComputeCal()` or `set_csa_config()`). | CMake build matrix with `-DBLDCMTRDRV_GATEDRV=tle9563` and `-DBLDCMTRDRV_GATEDRV=discrete` + `bldcmtrdrv_tests`. |
| **REQ-BSP-FR-004** | P1 | **Compile-Time BEMF Topology and Sampling Mode Configuration**: Every BSP shall configure both BEMF comparator topology (`HAL_BEMF_MODE_HW_XOR` vs `HAL_BEMF_MODE_SW_XOR_3PIN`) and sampling trigger (`HAL_BEMF_SAMPLE_EXT_IRQ` vs `HAL_BEMF_SAMPLE_PWM_16KHZ`) via `BldcMtrDrv_Hal_Gpio_SetBemfMode()` and `BldcMtrDrv_Hal_Gpio_SetBemfSampleMode()` immediately after `BldcMtrDrv_Hal_Gpio_Init()`. | Unit tests and CMake build flags (`BLDCMTRDRV_BEMF_MODE`, `BLDCMTRDRV_BEMF_SAMPLE`). |

### 2.2 Host Simulation BSP (`Bsp_HostSim.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-BSP-FR-005** | P0 | **Host Simulation Peripheral Init Order and Default BEMF Modes**: `Bsp_HostSim.c` shall initialize HAL peripherals in the order `Gpio -> Tmr -> Pwm -> Adc -> Wdog`. It shall default to `HAL_BEMF_MODE_HW_XOR` (overridable to `HAL_BEMF_MODE_SW_XOR_3PIN` via `BLDCMTRDRV_USE_SW_XOR_3PIN`) and `HAL_BEMF_SAMPLE_EXT_IRQ` (overridable to `HAL_BEMF_SAMPLE_PWM_16KHZ` via `BLDCMTRDRV_USE_PWM_16KHZ_BEMF_SAMPLE`). | `bldcmtrdrv_tests` (`Bsp_Init` + BEMF mode/sample tests). |
| **REQ-BSP-FR-006** | P0 | **Host Simulation Analog & Gate-Driver Calibration Parameters**: `Bsp_HostSim.c` shall configure a 12-bit 3.3 V simulated ADC (`vadc_ref_mV = 3300`, `adc_counts_max = 4095U`) with an 11:1 VBUS divider (`vbus_div_num = 11U`, `vbus_div_den = 1U`, full-scale 36.3 V). For TLE956x mode, it shall configure `vcc1_mV = 5000`, `shunt_mOhm = 10`, `vos_mV = 0`, `init_gain_vv = 20U`, `GATEDRV_CSA_UNIDIRECTIONAL`, `use_6pwm = 1U`, `TLE956X_VARIANT_AUTO`, 400 mV VDS thresholds, 6 us VDS filter, 2.2 nF CSA cap, `OC_TH4`, and 500 ms timeout watchdog. For discrete mode, it shall configure `csa_vref_uni_mV = 1000`, `csa_vref_bi_mV = 2500`, `shunt_mOhm = 10`, `vos_mV = 0`, `fixed_gain_vv = 20U`, `fault_active_low = 1U`. | `bldcmtrdrv_tests` verifying `Sense_Cal_t` values and closed-loop SIL accuracy. |

### 2.3 Renesas RA4M1 + TLE9563-3QX Shield BSP (`Bsp_Ra4m1Pins.h`, `Bsp_Ra4m1Tle9563.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-BSP-FR-007** | P0 | **Arduino UNO R4 Minima + TLE9563-3QX Pin & Peripheral Map (`Bsp_Ra4m1Pins.h`)**: `Bsp_Ra4m1Pins.h` shall define the exact schematic signal mapping for RA4M1 (`R7FA4M1AB3CFM` @ 48 MHz HOCO / PCLKD): 6-PWM (`D3/P104` GPT1 GTIOC1B = HS1, `D4/P103` GPT2 GTIOC2A = LS1, `D9/P303` GPT7 GTIOC7B = HS2, `D1/P302` GPT4 GTIOC4A = LS2, `D10/P112` GPT3 GTIOC3B = HS3, `D0/P301` GPT4 GTIOC4B = LS3), BEMF comparators (`D5/P102` = U/fallback XOR, `D6/P106` = V, `D7/P107` = W, `BSP_BEMF_COMP_INVERTED = 0U`), INTN fault (`D2/P105` ICU IRQ0), SPI1 (`D8/P304` SW CSN, `D11/P109` MOSIB, `D12/P110` MISOB, `D13/P111` RSPCKB at `BSP_SPI_BITRATE_HZ = 4000000U`), ADC0 (`A5/P100` AN022 = CSO, `VIN/P500` AN016 = VBUS), telemetry UART (`SCI1` P501/P502, `115200` baud, `128`-byte TX ring), and `BSP_GATEDRV_EN` (`P012`), while preserving SWD (`P108` SWDIO, `P300` SWCLK). | Schematic review against Arduino UNO R4 Minima and Infineon BLDC Shield TLE9563-3QX + hardware bring-up. |
| **REQ-BSP-FR-008** | P0 | **RA4M1 Timing, 5 V ADC & 5 mOhm / 40 V/V CSA Calibration**: `Bsp_Ra4m1Pins.h` and `Bsp_Ra4m1Tle9563.c` shall define `BSP_PWM_FREQ_HZ = 16000U`, `BSP_PWM_DEAD_TIME_NS = 250U`, `BSP_PWM_BLANK_DELAY_US = 2U`, `BSP_PWM_PERIOD_COUNTS = 1500U` ($48\text{ MHz} / (2 \times 1500) = 16\text{ kHz}$), `BSP_PWM_TIMER_CLOCK_HZ = BSP_TMR_TICK_FREQ_HZ = 48000000U`, `BSP_ADC_REF_MV = 5000`, `BSP_ADC_COUNTS_MAX = 4095U`, `BSP_HAS_VBUS_ADC = 0U`, `BSP_NOMINAL_VBUS_RAW = 1770U` (~18.0 V with `833/100` divider), `BSP_TLE9563_VCC1_MV = 5000`, `BSP_SHUNT_MOHM = 5`, `BSP_CSA_VOS_MV = 0`, and `BSP_CSA_INIT_GAIN_VV = 40U` (yielding $200\text{ mV/A}$ unidirectional scale). | Code review + `bldcmtrdrv_ra4m1.elf` build & bench current calibration check. |
| **REQ-BSP-FR-009** | P0 | **RA4M1 Safe Init Sequencing, Default 3-Pin 16 kHz BEMF & Driver Accessor**: `Bsp_Ra4m1Tle9563.c` shall initialize `Adc` **before** `Pwm` (`Gpio -> Tmr -> Adc -> Pwm -> Wdog`) so the 16 kHz GPT1 crest ISR never triggers an uninitialized ADC0. Because D5/D6/D7 have no RA4M1 ICU IRQ lines, it shall default to `HAL_BEMF_MODE_SW_XOR_3PIN` (overridable via `BLDCMTRDRV_USE_HW_XOR_1PIN`) and `HAL_BEMF_SAMPLE_PWM_16KHZ` (overridable via `BLDCMTRDRV_USE_EXT_IRQ_BEMF_SAMPLE`). In TLE956x builds, it shall export `TLE956x_Drv_t *Bsp_Ra4m1_GetTle956xDrv(void)` for bring-up diagnostics and live register inspection. | Code inspection + `bldcmtrdrv_ra4m1.elf` link and live E2 Lite debugger verification. |

### 2.4 STMicroelectronics NUCLEO-G431RB BSP (`Bsp_NucleoG431Pins.h`, `Bsp_NucleoG431Tle9563.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-BSP-FR-010** | P0 | **NUCLEO-G431RB Pin & Peripheral Map (`Bsp_NucleoG431Pins.h`)**: `Bsp_NucleoG431Pins.h` shall define the exact signal mapping for STM32G431RBT6 (`170 MHz` SYSCLK): TIM1 6-PWM AF6 (`PA8/PB13` CH1/CH1N = Phase A, `PA9/PB14` CH2/CH2N = Phase B, `PA10/PB15` CH3/CH3N = Phase C), distinct EXTI BEMF comparators (`PB4/EXTI4` = A/HW_XOR, `PB10/EXTI10` = B, `PB5/EXTI5` = C, `BSP_BEMF_COMP_INVERTED = 0U`), INTN fault (`PC7/EXTI7`), GateDrv EN (`PC6`), SPI1 (`PB6` SW CSN, `PA5/PA6/PA7` AF5), ADC1 (`PC0/IN6` = CSO, `PC1/IN7` = VBUS), USART2 ST-LINK VCP (`PA2/PA3` AF7, `115200` baud, `128`-byte TX ring), while preserving SWD (`PA13` SWDIO, `PA14` SWCLK). | Schematic review against MB1367 / UM2505 + `bldcmtrdrv_stm32g431.elf` build. |
| **REQ-BSP-FR-011** | P0 | **NUCLEO-G431RB Timing, 3.3 V ADC & 5 mOhm / 40 V/V CSA Calibration**: `Bsp_NucleoG431Pins.h` and `Bsp_NucleoG431Tle9563.c` shall define `BSP_SYSCLK_HZ = 170000000U`, `BSP_TMR_TICK_FREQ_HZ = 170000000U`, `BSP_PWM_FREQ_HZ = 16000U`, `BSP_PWM_DEAD_TIME_NS = 250U`, `BSP_PWM_PERIOD_COUNTS = 5312U` ($170\text{ MHz} / (2 \times 5312) = 16001.5\text{ Hz}$), `BSP_ADC_REF_MV = 3300`, `BSP_ADC_COUNTS_MAX = 4095U`, `BSP_HAS_VBUS_ADC = 0U`, `BSP_NOMINAL_VBUS_RAW = 2034U` (~18.0 V with `11/1` divider), `BSP_TLE9563_VCC1_MV = 5000`, `BSP_SHUNT_MOHM = 5`, `BSP_CSA_VOS_MV = 0`, and `BSP_CSA_INIT_GAIN_VV = 40U`. In discrete mode, bidirectional bias shall be `1650 mV` (`3.3 V / 2`). | Code inspection + `bldcmtrdrv_stm32g431.elf` build. |
| **REQ-BSP-FR-012** | P0 | **NUCLEO-G431RB Safe Init Sequencing, Default EXT_IRQ BEMF & GateDrv Enable**: `Bsp_NucleoG431Tle9563.c` shall initialize `Adc` before `Pwm` (`Gpio -> Tmr -> Adc -> Pwm -> Wdog`), default to `HAL_BEMF_MODE_HW_XOR` (overridable via `BLDCMTRDRV_USE_SW_XOR_3PIN`) and `HAL_BEMF_SAMPLE_EXT_IRQ` (overridable via `BLDCMTRDRV_USE_PWM_16KHZ_BEMF_SAMPLE`), and assert `HAL_PIN_GATEDRV_EN` (`PC6`) HIGH after peripheral initialization. | Code review + `bldcmtrdrv_stm32g431.elf` hardware/build check. |

---

## 3. Non-Functional Requirements (`REQ-BSP-NFR`)

| ID | Priority | Title & Requirement | Quantitative Target / Verification |
|---|---|---|---|
| **REQ-BSP-NFR-001** | P0 | **Zero Vendor Header Leakage**: No file under `CplxDrv/BldcMtrDrv/Bsp/` shall `#include` any MCU vendor header (`hal_data.h`, `r_*.h`, `stm32g4xx*.h`). Board pinout headers (`Bsp_Ra4m1Pins.h`, `Bsp_NucleoG431Pins.h`) shall depend only on `<stdint.h>` and shall never be included by `Core/`. | Static include audit + CMake `bldcmtrdrv_core` include isolation (excludes `Bsp/`). |
| **REQ-BSP-NFR-002** | P0 | **Strict ISO C99 Portability**: All BSP `.c` and `.h` files shall conform to ISO C99 (`CMAKE_C_STANDARD 99`, `CMAKE_C_EXTENSIONS OFF`) and compile with zero warnings under `-Wall -Wextra` (and `-Werror -Wpedantic` on `host_sim`). | CMake build across `host_sim`, `ra4m1_fsp`, and `stm32g431rb`. |
| **REQ-BSP-NFR-003** | P0 | **Static Memory Allocation Only**: All BSP gate-driver instance storage (`g_sim_*`, `g_bsp_*`) and configuration tables (`k_sim_*`, `k_bsp_*`) shall be statically allocated (`static` / `static const` in Flash), with zero heap usage. | Code inspection + linker `.map` review. |
| **REQ-BSP-NFR-004** | P1 | **Build-Time Target Selection (Zero `#ifdef MCU_*` in `Core/`)**: Selection between `Bsp_HostSim.c`, `Bsp_Ra4m1Tle9563.c`, and `Bsp_NucleoG431Tle9563.c` shall occur strictly at CMake build-configuration time (`BLDCMTRDRV_PORT`), keeping `Core/` and `BldcMtrDrv.c` completely board-agnostic. | `CMakeLists.txt` inspection. |
| **REQ-BSP-NFR-005** | P1 | **English-Only Policy**: All BSP source comments, pin-map tables, and documentation shall be written exclusively in English. | Static review per `AGENTS.md`. |

---

## 4. Traceability Matrix

| Requirement Range | Design Documentation (`Docs/MUD/`) | Build Targets (`CMakeLists.txt`) | Verification Targets |
|---|---|---|---|
| `REQ-BSP-FR-001..004` | `Docs/MUD/Bsp_HostSim/`, `Docs/MUD/Bsp_Ra4m1Tle9563/`, `Docs/MUD/Bsp_NucleoG431/` | `bldcmtrdrv_port` (all 3 ports) | `bldcmtrdrv_tests` (`ctest`) |
| `REQ-BSP-FR-005..006` | `Docs/MUD/Bsp_HostSim/` | `bldcmtrdrv_port` (`BLDCMTRDRV_PORT=host_sim`), `bldcmtrdrv_sim_server` | `bldcmtrdrv_tests` (`Tests/test_bldcmtrdrv.c`) |
| `REQ-BSP-FR-007..009` | `Docs/MUD/Bsp_Ra4m1Tle9563/` | `bldcmtrdrv_port`, `bldcmtrdrv_ra4m1.elf` (`BLDCMTRDRV_PORT=ra4m1_fsp`) | ARM GCC cross-compile + UNO R4 Minima bench test |
| `REQ-BSP-FR-010..012` | `Docs/MUD/Bsp_NucleoG431/` | `bldcmtrdrv_port`, `bldcmtrdrv_stm32g431.elf` (`BLDCMTRDRV_PORT=stm32g431rb`) | ARM GCC cross-compile + NUCLEO-G431RB bench test |
| `REQ-BSP-NFR-001..005` | `Docs/MUD/Bsp_*` | `bldcmtrdrv_core`, `bldcmtrdrv_port` | CMake build matrix + static include audit |
