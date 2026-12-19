# TLE956x SBC Driver — Functional and Non-Functional Requirements Specification

## 1. Scope and Purpose

This document defines the complete functional (`REQ-FUNC-xxx`) and non-functional (`REQ-NF-xxx`) requirements for the clean-room **TLE956x** System Basis Chip (SBC) and 3-Phase BLDC Gate Driver software stack located in `CplxDrv/BldcMtrDrv/GateDrv/tle9563/`.

The driver unifies support for both members of the Infineon TLE956x BLDC Motor System IC family:
- **TLE9563-3QX** (5 V / 3.3 V): Integrated High-Speed **CAN / CAN-FD** transceiver with **Selective Wake-Up (SWK)** and wake-up inputs `WK4` + `WK5`.
- **TLE9564-QX** (5 V / 3.3 V): Integrated **LIN 2.2 / SAE J2602** transceiver (Normal/Low-Slope/Flash modes, TXD dominant timeout) and wake-up input `WK4`.

All shared subsystems—32-bit LSB-first SPI with AUTOSAR CRC8-H2F (`0x2F`), Mode/Supply/Watchdog supervision, 3-Phase Bridge Driver (`BDRV`) with Adaptive Gate Control, Charge Pump (`CP`), Current Sense Amplifier (`CSA`), Drain-Source Overvoltage (`VDS`) monitoring, Active/Slam/Parking/OV Braking (`BRAKE`), auxiliary High-Side switches (`HS1..3`), internal PWM generators (`PWM1..4`), timers (`Timer1..2`), and `INTN` interrupt masking—are implemented in a single clean-room ISO C99 architecture with zero vendor bloat and fully non-blocking runtime SPI operation.

---

## 2. Functional Requirements (`REQ-FUNC`)

### 2.1 Non-Blocking SPI Transport, Command FIFO, and CRC Integrity

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-FUNC-001** | P0 | **Asynchronous SPI HAL**: `BldcMtrDrv_Hal_spi.h` shall provide a non-blocking full-duplex byte transfer API (`BldcMtrDrv_Hal_Spi_TransferAsync` with completion callback and busy-state query) alongside the legacy synchronous helper. On RA4M1 it shall use FSP IRQ/DTC without busy-wait; on STM32G431 it shall use SPI1 RXNE/TXE interrupt-driven 4-byte FIFO transfer without polling loops; on `host_sim` it shall support deterministic asynchronous completion. | Code review + hardware & `host_sim` unit tests verifying immediate return prior to transfer completion. |
| **REQ-FUNC-002** | P0 | **Non-Blocking `t_CSN(high)` Inter-Frame Spacing**: The SPI transport/HAL shall enforce the TLE956x minimum chip-select high time (`t_CSN(high) >= 3.5 us`) and `t_lead`/`t_lag >= 160 ns` between consecutive frames using hardware timer timestamps (`GPT0`/`TIM2` via `BldcMtrDrv_Hal_Tmr_GetTicks`) rather than blocking `DelayNs()` busy-waits in runtime. | Logic analyzer capture on `CSN`/`SCLK` + `host_sim` timing unit test. |
| **REQ-FUNC-003** | P0 | **Asynchronous SPI State Machine**: The TLE956x SPI state machine (`TLE956x_CyclicTask`) shall operate strictly asynchronously (`IDLE -> TX_IN_FLIGHT -> RX_READY -> IDLE`), processing received bytes, verifying CRC, updating the RAM register shadow, and dispatching the next queued frame without blocking the caller. | `host_sim` async state machine test verifying `BUSY` return while transfer is in flight. |
| **REQ-FUNC-004** | P0 | **Static Command FIFO Queue with Priority Support**: The driver shall implement a static ring-buffer command queue (minimum depth 16 entries) supporting multiple back-to-back register writes, clears, and reads. High-priority safety commands (bridge stage disable and watchdog service) shall support priority/front-of-queue insertion so they are never starved by configuration or diagnostic traffic. | `host_sim` stress test queueing 12+ frames and verifying FIFO order + priority preemption. |
| **REQ-FUNC-005** | P0 | **AUTOSAR CRC8-H2F (`0x2F`) and CRC Recovery**: Every 32-bit LSB-first SPI frame (7-bit address + R/W bit, 16-bit payload, 8-bit CRC) shall be protected by CRC8-H2F (poly `0x2F`, init `0xFF`, final XOR `0xFF`) when `TLE956X_CRC_EN == 1`, or static patterns (`0xA5` MOSI / `0x5A` MISO) when `TLE956X_CRC_EN == 0`. On CRC mismatch (`SPI_RECEIVE_ERR` or `SIF.SPI_CRC_FAIL`), the driver shall increment an error counter, reject the corrupted payload, and support issuing the static CRC recovery frame (`0xE6/0x55/0x55/0x70` to enable CRC, `0xE7/0x55/0x55/0xC3` to disable CRC). | `host_sim` bit-flip injection test verifying detection, rejection, counter increment, and recovery sequence. |

### 2.2 Device Identification, Configurable Initialization, and Register Batching

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-FUNC-006** | P0 | **Automatic TLE9563 / TLE9564 Detection (`FAM_PROD_STAT`)**: The driver shall read `FAM_PROD_STAT` (`0x70`) and decode `FAM[10:7]` (`0x08`) and `PROD[6:0]` (`0x02`/`0x12` = TLE9563-3QX 5V/3.3V; `0x03`/`0x13` = TLE9564-QX 5V/3.3V), allowing runtime variant detection or explicit profile selection in `TLE956x_AdapterCfg_t`. | Unit test verifying decoding of `0x0402`, `0x0412`, `0x0403`, and `0x0413`. |
| **REQ-FUNC-007** | P1 | **Profile-Driven Initialization**: `TLE956x_AdapterCfg_t` shall expose configurable parameters for gate charge/discharge currents, VDS threshold & filter time, `tCCP`/`tBLANK`, CSA gain/direction/capacitance/OC threshold, PWM input mode (3-PWM/6-PWM), watchdog mode/period, and bus variant (TLE9563 CAN vs TLE9564 LIN), eliminating hardcoded register constants in `Op_Init`. | Unit test initializing two distinct board profiles and verifying emitted register payloads. |
| **REQ-FUNC-008** | P1 | **Register-Level Write Batching**: Any multi-bitfield update targeting a single physical register (`CSA`, `HBMODE`, `LS_VDS`, `HS_VDS`, `GENCTRL`, `HB_ICHG_BNKx`, `BUS_CTRL`) shall assemble all fields in the shadow RAM and issue **exactly one SPI write frame per register**. | `host_sim` SPI frame count verification during `Init`, `SetStageEnable`, and `SetCsaConfig`. |
| **REQ-FUNC-009** | P1 | **Conditional Peripheral Initialization**: Initialization of CAN Selective Wake-Up registers (`0x30`–`0x3F`) shall be skipped automatically on TLE9564-QX and shall be compile-time/config optional on TLE9563-3QX (`enable_swk == 0` by default for BLDC-only applications). All register address-to-value mappings (including `SWK_ID0`/`SWK_ID1`) shall be verified defect-free. | Unit test checking emitted addresses for TLE9563 (SWK off/on) and TLE9564 (zero `0x30..0x3F`/`0x60..0x63` accesses). |

### 2.3 3-Phase Bridge Driver (`BDRV`), Gate Control, Charge Pump, VDS, and Braking

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-FUNC-010** | P0 | **Safe Atomic Power-Stage Enable/Disable**: Enabling or disabling the 3-phase bridge (`Op_SetStageEnable`) shall update all three half-bridges atomically via `HBMODE` (`0x15`) in at most 2 `HBMODE` frames (enabling PWM mode before `HSx_ON` on enable; setting `PASSIVE_OFF` before disabling PWM mode on disable) plus fault clear (`DSOV`, `SUP_STAT`). | Unit test verifying exact sequence of `HBMODE` writes on enable and disable. |
| **REQ-FUNC-011** | P1 | **3-PWM / 6-PWM Mode & Active Freewheeling**: The driver shall support switching between 3-PWM and 6-PWM input modes (`CSA.PWM_NB`) and independent per-phase active freewheeling (`HBMODE.HBx_AFW`) and half-bridge mode (`PASSIVE_OFF`, `LS_ON`, `HS_ON`, `ACTIVE_OFF`). | Unit test via `Mtr_SetPwmMode()` and direct `TLE956x_SetHbMode()` API. |
| **REQ-FUNC-012** | P1 | **Full Gate Control & Adaptive Gate Control**: The driver shall implement complete banked register support for active/freewheeling charge & discharge currents (`HB_ICHG` banks 0–2, 4–6, 64 steps 0.5–150 mA), static currents (`ST_ICHG`), max pre-charge currents & diagnostic pull-downs (`HB_ICHG_MAX`), initial pre-charge/pre-discharge currents (`HB_PCHG_INIT` banks 0–2), pre-charge/pre-discharge times (`TPRECHG` banks 0–1), cross-current protection and blanking times (`CCP_BLK` banks 0–2, 4–6), turn-on/turn-off delays (`TDON_HB_CTRL`, `TDOFF_HB_CTRL` banks 0–2), and `GENCTRL` (BDRV freq 18.75/37.5 MHz, MOSFET logic/normal level, Adaptive Gate Control, deep adapt, post-charge, filter, generator detection, hold current). | Unit tests covering banked register encoding (`[2:0]` bank bits) and shadow RAM synchronization. |
| **REQ-FUNC-013** | P1 | **Charge Pump (`CP`) Control**: The driver shall expose charge pump enable/disable, undervoltage threshold (`CPUV`), auto single/dual-stage switching, and frequency modulation (`GENCTRL`). | Unit test verifying `GENCTRL` bitfields and `SUP_STAT` CPUV/CPOT decoding. |
| **REQ-FUNC-014** | P1 | **Drain-Source Overvoltage (`VDS`) Monitoring**: The driver shall configure independent `VDS` thresholds (`0.16 V`–`2.0 V`) for `HS1..3` (`HS_VDS`) and `LS1..3` (`LS_VDS`) and filter time (`0.5`–`6 us`), and decode per-MOSFET faults from `DSOV` (`0x52`). | Unit test verifying `HS_VDS`, `LS_VDS`, and `DSOV` fault bit decoding. |
| **REQ-FUNC-015** | P2 | **Braking & Slam Mode (`BRAKE`)**: The driver shall support Slam Mode (with individual `LS1..3` enable/disable), Parking Brake, Overvoltage Brake (`VS` 27–34 V), and brake-specific `VDS` threshold (`0.8 V`/`0.22 V`) and blanking time (`7`/`11 us`) in `BRAKE` (`0x1D`). | Unit test verifying `BRAKE` register encoding and `DSOV` brake fault flags. |

### 2.4 Current Sense Amplifier (`CSA`) and Synchronized Calibration

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-FUNC-016** | P1 | **Single-Frame `CSA` Configuration**: The driver shall configure CSA enable/disable, gain (`10/20/40/60 V/V`), direction (unidirectional `VCC1/5` vs bidirectional `VCC1/2`), output capacitance compensation (`<400 pF` vs `<2.2 nF`), overcurrent threshold, filter time (`6/10/50/100 us`), and OC shutdown in a single `CSA` (`0x11`) SPI write. | Unit test verifying 1 SPI frame emitted for `Op_SetCsaConfig()`. |
| **REQ-FUNC-017** | P1 | **Atomic `Sense_Cal_t` Synchronization**: `TLE956x_Adapter_ComputeCal()` shall compute `current_vref_mV`, `current_vos_mV`, `current_scale_num`, and `current_scale_den` atomically with every CSA configuration change so software scaling matches silicon gain at all times. | Unit test validating all 4 gains x 2 directions. |

### 2.5 SBC Modes, Watchdog, Auxiliary Peripherals, CAN/SWK (TLE9563) and LIN (TLE9564)

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-FUNC-018** | P0 | **Non-Blocking Watchdog Service & Even-Parity Checksum**: `TLE956x_ServeWatchdog()` shall compute/preserve the even-parity `CHECKSUM` bit (bit 15 of `WD_CTRL` `0x03`) automatically and enqueue the write without blocking. It shall support Time-Out/Window mode, periods `10 ms`–`10 s`, Stop-Mode deactivation sequence (`WD_STM_EN_0`/`WD_STM_EN_1`), and Bus-Wake reactivation (`WD_EN_WK_BUS`). | Unit test verifying even parity for every period/mode combination and non-blocking enqueue. |
| **REQ-FUNC-019** | P2 | **Device Modes & Supply Supervision**: The driver shall support `Normal`, `Sleep`, `Stop`, and `Soft Reset` (`M_S_CTRL` `0x01`), resetting the shadow RAM copy automatically on Soft Reset (`MODE == 3`), plus `VCC1` reset/hysteresis/active-peak/OV reaction, `VS` OV threshold (`20/30 V`), `RSTN` delay (`2/10 ms`), `TSD2` wait time (`1/64 s`), BDRV S&H (`HW_CTRL` `0x02`), and `SYS_STAT_CTRL` (`0x0B`). | Unit test verifying Soft Reset shadow reset and `M_S_CTRL`/`HW_CTRL` bitfields. |
| **REQ-FUNC-020** | P2 | **Auxiliary High-Side Switches, Internal PWMs, Timers, Wake-Up, and `INTN`**: The driver shall support `HS1..3` (`HS_CTRL` `0x08`, `SW_SD_CTRL` `0x07`), `PWM1..4` (`PWM_CTRL` `0x0A` banks 0–3), `Timer1..2` (`TIMER_CTRL` `0x06`), `WK4` (and `WK5` on TLE9563; `WK_CTRL` `0x05` banks 3–4), and `INT_MASK` (`0x09`). | Unit tests verifying all register/bank addresses and bitfields. |
| **REQ-FUNC-021** | P1 | **TLE9563 CAN / CAN-FD & Selective Wake-Up (`SWK`)**: When configured for TLE9563, the driver shall support `BUS_CTRL[2:0]` CAN modes (`OFF`, `WAKE`, `RECEIVE`, `NORMAL`, with/without SWK), `BUS_STAT[4:0]` (`CANTO`, `SYSERR`, `CAN_FAIL`, `VCAN_UV`), `WK_STAT.CAN_WU` (bit 9), and full SWK control/status registers (`0x30`–`0x3F`, `0x60`, `0x61`, `0x63`). | Unit tests verifying TLE9563 CAN mode transitions and SWK ID/Mask/Data/FD/CDR helpers. |
| **REQ-FUNC-022** | P1 | **TLE9564 LIN 2.2 / SAE J2602 Transceiver**: When configured for TLE9564, the driver shall support `BUS_CTRL[7:3]` (`LIN_FLASH` bit 7 for up to 115 kBaud, `LIN_LSM` bit 6 for 10.4 vs 20 kBaud, `LIN_TXD_TO` bit 5, `LIN[4:3]` modes: `OFF`/`WAKE`/`RECEIVE`/`NORMAL`), `BUS_STAT[6:5]` (`LIN_FAIL`: `NO_FAIL`, `LIN_TSD`, `LIN_TXD_DOM_TO`, `LIN_BUS_DOM_TO`), and `WK_STAT.LIN_WU` (bit 10), while enforcing `WK5` and `SWK` registers as unsupported/no-op on TLE9564. | Unit tests verifying TLE9564 LIN configuration, slope/flash/timeout bits, `LIN_FAIL` decoding, and `LIN_WU` detection. |

### 2.6 SIF-Driven Diagnostics, Non-Blocking Debouncer, and Structured Fault Reporting

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-FUNC-023** | P0 | **SIF-Driven Event-Prioritized Status Polling**: On every valid SPI RX frame, the driver shall inspect `SIF` (byte 0) and schedule immediate reads for any active fault domain (`BD_STAT -> DSOV`, `TEMP_STAT -> THERM_STAT`, `SUPPLY_STAT -> SUP_STAT`, `DEV_STAT -> DEV_STAT`, `BUS_STAT -> BUS_STAT`, `HS_STAT -> HS_OL_OC_OT_STAT`, `WAKE_UP -> WK_STAT`). When `SIF == 0`, it shall round-robin only across the enabled status register mask. | `host_sim` test injecting `SIF.BD_STAT = 1` and verifying `DSOV` is polled on the very next SPI transaction. |
| **REQ-FUNC-024** | P1 | **Non-Blocking `SUP_STAT` Maturation/Dematuration Debouncer**: `TLE956x_DebounceSupStat()` shall preserve the 50 ms maturation / 100 ms dematuration / 100 ms re-probe behavior while enqueueing `SUP_STAT` clears asynchronously without blocking. | Unit test simulating transient vs persistent `SUP_STAT` faults. |
| **REQ-FUNC-025** | P1 | **Decoded Diagnostic Structure & `GateDrv_If_t` Compatibility**: The driver shall maintain full `GateDrv_If_t` compatibility (`Op_ReadFaults` returning packed `SIF | DSOV | THERM_STAT`) and additionally provide `TLE956x_GetDiagnostics()` returning a decoded struct (`vds_fault`, `csa_oc`, `overtemp`, `supply_fault`, `bus_fault`, `wd_fail`, `spi_crc_fail`, plus raw `sif`, `sup_stat`, `therm_stat`, `dev_stat`, `bus_stat`, `dsov`, `wk_stat`, `spi_err_cnt`, `queue_overflow_cnt`). | Unit test verifying decoded flags against injected register values. |
| **REQ-FUNC-026** | P1 | **Transactional Batch API**: The driver shall provide clean register-level helpers (`TLE956x_QueueWriteReg`, `TLE956x_QueueReadReg`, `TLE956x_QueueClearStatus`) and shadow-edit helpers so application/adapter code can batch arbitrary field modifications into single SPI frames. | Code review + unit tests. |

---

## 3. Non-Functional Requirements (`REQ-NF`)

### 3.1 Real-Time Performance & Efficiency

| ID | Priority | Requirement | Quantitative Target / Verification |
|---|---|---|---|
| **REQ-NF-001** | P0 | **Zero Runtime SPI Busy-Wait**: No runtime operation (`Op_CyclicTask`, `Op_ServiceWatchdog`, `Op_SetStageEnable`, `Op_ClearFaults`, `Op_SetCsaConfig`, `Op_ReadFaults`) shall busy-wait on SPI transfer completion. | `0 us` SPI busy-wait in runtime; verified via code inspection & `host_sim` async mock. |
| **REQ-NF-002** | P0 | **Bounded `CyclicTask` Execution Time**: A single step of `TLE956x_CyclicTask()` (RX processing + CRC verification + shadow update + next TX kick) shall have a strictly bounded WCET. | `<= 15 us` on RA4M1 (48 MHz) and `<= 5 us` on STM32G431 (170 MHz). |
| **REQ-NF-003** | P1 | **Optimized CRC8-H2F**: CRC8-H2F calculation shall avoid bit-by-bit reversal loops (`TLE9563_prepCRCdata`), using either a 256-byte bit-reflected LUT or single-cycle ARM `__RBIT` instruction so CRC computation takes O(3) table lookups per frame. | Verified bit-exact against reference CRC8-H2F (`0x2F`) on all test vectors including `host_sim`. |
| **REQ-NF-004** | P1 | **SPI Traffic Reduction**: Register batching and conditional SWK initialization shall significantly reduce startup and stage-toggle SPI bus traffic. | Init `<= 30` SPI frames (down from ~110); `SetStageEnable` `<= 4` frames (down from 8). |
| **REQ-NF-005** | P0 | **Critical Fault Detection Latency**: Any fault indicated in `SIF` (`DSOV`, `THERM_STAT`, `SUP_STAT`) shall be read into shadow RAM within at most 2 SPI cycles. | `<= 2` `CyclicTask` invocations after `SIF` bit assertion (down from up to 21). |

### 3.2 Functional Safety, Concurrency, and Robustness

| ID | Priority | Requirement | Quantitative Target / Verification |
|---|---|---|---|
| **REQ-NF-006** | P0 | **No Unbounded Loops**: Any synchronous wait permitted during `Op_Init` (startup only) shall enforce a finite poll/timeout limit and return `HAL_ERR_TIMEOUT` on stall. | `0` unbounded loops in `GateDrv/tle9563/`. |
| **REQ-NF-007** | P0 | **No Silent Command Drops**: Queueing APIs shall return `Hal_Status_t` (`HAL_OK`, `HAL_ERR_BUSY`, `HAL_ERR_PARAM`, `HAL_ERR_HW`) and increment `queue_overflow_cnt` if full; callers shall propagate errors rather than silently casting to `(void)`. | Unit test filling FIFO and asserting `HAL_ERR_BUSY` + `queue_overflow_cnt > 0`. |
| **REQ-NF-008** | P0 | **ISR-to-Task Concurrency Safety**: Shared state between SPI completion ISR and task context (FIFO head/tail, in-flight flags, RX buffer) shall be protected via `BldcMtrDrv_Hal_Irq_EnterCritical` / `ExitCritical` and `volatile` qualifiers. | Code inspection + concurrency stress tests. |
| **REQ-NF-009** | P0 | **Shoot-Through / Static-ON Prevention**: Stage enable/disable sequences shall guarantee that high-side MOSFETs are never statically turned ON between SPI frames. | Verified in `Op_SetStageEnable` unit test & hardware gate-drive capture. |
| **REQ-NF-010** | P1 | **SPI Bus Fault Recovery**: Upon SPI hardware error, timeout, or bad CRC, the driver shall deassert `CSN`, reset the in-flight state to `IDLE`, and resume normal operation on the next cycle without deadlocking. | Fault-injection test in `host_sim`. |

### 3.3 Portability, Clean-Room Architecture, and Maintainability

| ID | Priority | Requirement | Quantitative Target / Verification |
|---|---|---|---|
| **REQ-NF-011** | P1 | **Clean-Room Implementation**: All TLE956x driver source and header files shall be authored from scratch in clean-room ISO C99 based exclusively on the TLE9563-3QX and TLE9564-QX datasheets and this specification, replacing all legacy vendor files (`TLE9563*.c`, `TLE9563*.h`, and `docs/`). | Zero legacy Infineon vendor files remaining in `GateDrv/tle9563/`. |
| **REQ-NF-012** | P1 | **Multi-Target Portability & Endian Independence**: All 32-bit SPI frames shall be packed/unpacked using explicit byte shifts (`uint8_t[4]`). The driver shall build cleanly with `-Wall -Wextra -Werror -Wpedantic` on `host_sim`, `ra4m1_fsp`, and `stm32g431rb`. | All 3 CMake targets compile with zero warnings and zero errors. |
| **REQ-NF-013** | P1 | **Deterministic Static Memory Footprint**: Zero dynamic memory allocation (`malloc`/`free`). Total static RAM footprint for `TLE956x_Drv_t` (shadow registers + 16-entry FIFO + state) shall remain compact. | Static RAM `<= 512 bytes` per driver instance. |
| **REQ-NF-014** | P1 | **MISRA C:2012 & English-Only Policy**: All source code, comments, headers, and documentation in the repository shall be written exclusively in English, using fixed-width `<stdint.h>` types, explicit casts, null-pointer guards, and zero recursion. | Static review + strict C99 compiler flags. |
| **REQ-NF-015** | P1 | **Automated Unit & Integration Test Coverage**: Comprehensive automated tests in `Tests/test_bldcmtrdrv.c` shall verify TLE9563 CAN/SWK, TLE9564 LIN, `FAM_PROD_STAT` detection, non-blocking async SPI, FIFO queue & priority, CRC8-H2F + recovery, batching, SIF-driven polling, `SUP_STAT` debouncer, and full closed-loop motor integration. | 100% pass rate on `ctest` / `bldcmtrdrv_tests`. |
