# Architecture Changelog — BldcMtrDrv

Records architecture-relevant deltas detected in the source tree and reflected in
`static_architecture`, `dynamic_architecture` and `portability_map` (`.mmd`, `.html`, `.png`).

---

## Rev 2026-12-18 — Clean-Room Non-Blocking `TLE956x` SBC Driver (TLE9563 & TLE9564) & Async SPI HAL

Verified with `build/bldcmtrdrv_tests.exe` (**16/16 SIL suites PASS**), `build_ra4m1/bldcmtrdrv_ra4m1.elf` (**27,776 B Flash / 1,456 B RAM**, 0 warnings), `build_stm32g431` (0 warnings), and live closed-loop motor spin on Arduino UNO R4 Minima + TLE9563-3QX hardware.

- **Clean-Room Unified SBC Driver (`CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x*.{c,h}`)**:
  - Replaced legacy Infineon `TLE9563*.c/.h` stack and Doxygen `docs/` with a 5-file ISO C99 clean-room implementation (`TLE956x_Regs.h`, `TLE956x.h`, `TLE956x.c`, `TLE956x_Adapter.h`, `TLE956x_Adapter.c`) supporting both **TLE9563-3QX** (CAN/SWK) and **TLE9564-QX** (LIN 2.2) with runtime `FAM_PROD_STAT` auto-detection.
  - Added `Docs/TLE9563_Driver_Requirements.md` (26 functional + 15 non-functional requirements).
  - Implemented non-blocking runtime SPI transport via a priority FIFO ring buffer (urgent slots for watchdog & stage-disable + normal slots), register batching, reflected-LUT AUTOSAR CRC8-H2F, SIF-driven fault polling, `SUP_STAT` supply-fault debouncer (50/100/100 ms), and a zero-overhead live-debug pointer (`g_tle956x_dbg`) with bitfield unions in `TLE956x_Shadow_t`.
  - Audited all control register bit offsets (`CSA.PWM_NB`, `LS_VDS.TFVDS`, `HS_VDS.DEEP_ADAP`, `GENCTRL.CPUVTH`, `BRAKE`, `M_S_CTRL`, `HW_CTRL`) against the official Infineon TLE956x datasheets.
- **Async SPI HAL Contract (`CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_spi.h`)**:
  - Added `BldcMtrDrv_Hal_Spi_TransferAsync()`, `BldcMtrDrv_Hal_Spi_IsBusy()`, and `Hal_Spi_DoneCb_t`, implemented across `Bsw/host_sim/`, `Bsw/ra4m1_fsp/`, and `Bsw/stm32g431rb/` (`SPI1_IRQHandler`).
  - Updated `R_BldcMtrDrv_FastStep()` in `CplxDrv/BldcMtrDrv/BldcMtrDrv.c` to drain pending non-blocking gate-driver SPI frames every 50 µs with zero busy-wait.
- **STM32G431RB CMSIS/LL Alignment & Tests**:
  - Noted migration of `Bsw/stm32g431rb/` to official STMicroelectronics CMSIS + STM32G4 LL headers (`cmsis/`, `ll/`).
  - Added unit test suite #16 (`test_tle956x_cleanroom_features_and_lin`) in `Tests/test_bldcmtrdrv.c`.
- **Diagram & Guide updates**: updated `static_architecture`, `dynamic_architecture`, and `portability_map` (`.mmd`, `.html`, `.png`) plus `Docs/Build/RA4M1_Build_and_Flash_Guide.md`.

---

## Rev 2026-12-16 — Replace RH850/F1K Port with Standalone STMicroelectronics NUCLEO-G431RB (`stm32g431rb`)

- **Removed RH850/F1K artifacts**: deleted `Bsw/rh850_f1k/`, `CplxDrv/BldcMtrDrv/Bsp/rh850_f1k/`, and `Docs/RH850_F1K_HW_Manual.pdf`, and replaced all RH850 references across `CMakeLists.txt`, `Os/`, `Hal/BldcMtrDrv_Hal_irq.h`, `Tools/Export/`, `Tools/SimServer/web/schematic.js`, `README.md`, and `Docs/Arch/`.
- **Added standalone NUCLEO-G431RB (`STM32G431RBT6`, 170 MHz Cortex-M4F) BSW & BSP**:
  - `Bsw/stm32g431rb/{Stm32g431_Regs.h, Stm32g431_Startup.c, Stm32g431_BldcMtrDrv_Hal.c, Stm32g431_Main.c, linker/stm32g431rb_standalone.ld}` — self-contained RM0440 bare-metal implementation (`TIM1` 16 kHz center-aligned 6-PWM + hardware dead-time + update ISR, `ADC1` EOC on `PC0`, `TIM2` 170 MHz tick counter + `CCR1` commutation countdown, `SysTick` 1 ms OS tick, `EXTI4/5/7/10` BEMF & `INTN`, `SPI1` Mode 1 LSB-first, `USART2` ST-LINK VCP, `IWDG`).
  - `CplxDrv/BldcMtrDrv/Bsp/stm32g431rb/{Bsp_NucleoG431Pins.h, Bsp_NucleoG431Tle9563.c}` — NUCLEO-G431RB pinout and calibration supporting both `tle9563` and `discrete` gate drivers.
  - `Tools/Build/{arm-none-eabi-stm32g431.cmake, build_stm32g431.ps1, build_stm32g431.cmd}` — one-command cross-compilation generating `bldcmtrdrv_stm32g431.{elf,bin,hex,srec,map}`.
  - Updated `Tools/Export/export_target.py` to support `--target stm32g431`.

---

## Rev 2026-12-15 — AUTOSAR Application Layer (`App/SpeedController` Q15 PI) & Runtime Environment (`Rte/`)

Verified with `build/bldcmtrdrv_tests.exe` (**15/15 SIL suites PASS**) and `build_ra4m1/bldcmtrdrv_ra4m1.elf` (**32,180 B Flash / 1,320 B RAM** Debug, 0 warnings).

- **AUTOSAR Application SW-C (`App/SpeedController.c`, `App/SpeedController.h`, `App/SpeedController_Cfg.h`)**:
  - Mechanical speed PI controller (`0..8000 RPM` → `0..1000` permille duty, `0.1%` resolution) running at `5 ms` (`200 Hz`, `R_SpeedController_Cyclic_5ms`).
  - Pure ISO C99 Q15 fixed-point math (zero float/double), Q30 sub-LSB integrator accumulator (zero steady-state deadzone down to `1 RPM`), conditional-integration anti-windup, and bumpless startup feedforward (`[200..250]` permille) during `STANDSTILL`/`IPD`/`ALIGN`/`OPEN_LOOP`.
  - Tuned default Q15 gains (`Kp = 2.10` / `68813`, `Ki = 9.6 s⁻¹` / `ki_ts_q15 = 1573`) verified on closed-loop Maxon EC-i 40 SIL plant (`3000 → 2999 RPM`, `5000 → 4989 RPM`, `2000 → 2021 RPM`, `0 → STANDSTILL`).
  - Compile-time architectural isolation via dedicated `bldcmtrdrv_app` CMake target whose include paths contain ONLY `App/` and `Rte/`.
- **AUTOSAR Runtime Environment (`Rte/Rte_Type.h`, `Rte/Rte.h`, `Rte/Rte.c`, `Rte/Rte_SpeedController.h`, `Rte/Rte_BldcMtrDrv.h`)**:
  - Mediates all Sender-Receiver ports (`RP_SpeedTarget`, `PP/RP_MotorCmd`, `PP/RP_MotorFeedback`, `PP_SpeedCtrlDiag`) with IRQ critical-section Exclusive Areas and Client-Server BSW service (`Rte_Call_CS_BswWdog_Refresh`).
  - Centralizes OS-to-RTE task dispatch (`Rte_FastStep`, `Rte_Task_1ms`, `Rte_Task_2ms`, `Rte_Task_5ms`, `Rte_Task_10ms`) invoked by `Os/Os.c`, and exposes 32-bit aligned live-watch globals (`g_rte_target_rpm`, `g_rte_target_dir`, `g_rte_clear_fault`).
- **Diagram updates**: updated `static_architecture`, `dynamic_architecture`, and `portability_map` (`.mmd`, `.html`, `.png`) plus `README.md`.

---

## Rev 2026-12-14 — Architecture Audit & Code Alignment

Synchronized all architecture diagrams (`static_architecture`, `dynamic_architecture`, `portability_map`) and documentation with the current `CplxDrv/Bsw/Os` source tree:

- **OS 1 ms Tick Contract (`Os/Os_Port.h`)**: clarified that `Os_Port_StartTick1ms()` / `Os_Port_StopTick1ms()` are owned by `Os/Os_Port.h` (not `BldcMtrDrv_Hal_tmr.h`) and added the `Os_Port` port obligation to Tier 4 (RED) in `portability_map`.
- **TLE9563-3QX Adapter & RA4M1/RH850 BSP Alignment**: updated `static_architecture` and `dynamic_architecture` to reflect `TLE9563_Adapter.c` (`150 mA` gate drive, `400 mV` VDS threshold with `6 µs` filter, clearing `DSOV` + `SUP_STAT`) and `Bsp_Ra4m1Pins.h` (`40 V/V` CSA gain, non-inverted BEMF comparators `BSP_BEMF_COMP_INVERTED = 0`, nominal `18.0 V` VBUS when `BSP_HAS_VBUS_ADC = 0`).
- **Startup Parameters (`Cfg/Start_Cfg.h`)**: aligned `dynamic_architecture` IPD pulse (`15%`) and Align hold (`10%`) duties with `IPD_CFG_PULSE_DUTY = 150U` and `ALIGN_CFG_DUTY = 100U`.
- **Naming Consistency**: replaced remaining legacy `hal_spi` / `hal_gpio` / `<Mcu>_Hal.c` / `Interfaces/hal_tmr.h` references with `BldcMtrDrv_Hal_*` and `Os/Os_Port.h` across `portability_map`, `architecture_changelog.md`, and `README.md`.
- **RA4M1 Build & Flash Guide (`Docs/Build/RA4M1_Build_and_Flash_Guide.{md,html}`)**: updated all paths, links, and symbols from the pre-refactor layout (`Core/`, `Interfaces/`, `Drivers/GateDrv/`, `Bsp/`, `Ports/`, `App/BldcMtrDrv_Autosar.c`, `Ra4m1_Hal.c`) to the current `CplxDrv/BldcMtrDrv/`, `Bsw/ra4m1_fsp/`, and `Os/` layout, adding `Ra4m1_Startup.c`, `Os_Init()`/`Os_Start()`/`Os_Run()`, `BldcMtrDrv_Hal_*`, and the updated `~30.1 KB` Flash footprint.

---

## Rev 2026-12-13 — Portable Periodic OS Scheduler (`Os/`), MCU 1 ms OS Tick HAL & 1 ms / 10 ms Task Split

Verified with `build/bldcmtrdrv_tests.exe` (**14/14 SIL suites PASS**) and `build_ra4m1/bldcmtrdrv_ra4m1.elf` (**30,100 B Flash / 1,248 B RAM**, 0 warnings).

- **Portable OS Scheduler (`Os/Os.h`, `Os/Os.c`)**: added cooperative `1 ms`, `2 ms`, `5 ms`, and `10 ms` periodic task dispatcher with hook registration, run counters, overrun detection, and `50 us` fast sub-ms hook (`R_BldcMtrDrv_FastStep`).
  - `1 ms` task (`Os_Task_1ms`): executes the BLDC motor state machine (`R_BldcMtrDrv_Cyclic_1ms`).
  - `10 ms` task (`Os_Task_10ms`): executes the `TLE9563` / GateDrv driver cyclic task & external SBC watchdog (`R_BldcMtrDrv_Cyclic_10ms`).
- **MCU 1 ms OS Tick Port (`Os/Os_Port.h`)**: added `Os_Port_StartTick1ms()` / `Os_Port_StopTick1ms()` implemented on **RA4M1** (`SysTick` @ 1 kHz), **RH850/F1K** (`OSTM2` 1 ms interval timer @ 80 MHz PCLK), and **Host Sim** (virtual 1 ms tick accumulator in `HostSim_AdvanceTicks`).
- **Consolidated `CplxDrv/BldcMtrDrv/BldcMtrDrv.c`**: removed standalone `Dil/` folder; `BldcMtrDrv.c` lives at the root of `CplxDrv/BldcMtrDrv/`.
- **Collision-Free `BldcMtrDrv_Hal_*` API & Files**: kept the folder as `CplxDrv/BldcMtrDrv/Hal/`, named all 9 contract headers `BldcMtrDrv_Hal_*.h`, prefixed all 43 HAL functions with `BldcMtrDrv_Hal_*` (e.g., `BldcMtrDrv_Hal_Adc_Init`, `BldcMtrDrv_Hal_Tmr_GetUs`), and named BSW HAL files `{Ra4m1,Rh850,HostSim}_BldcMtrDrv_Hal.c` (exported without MCU prefix as `Bsw/BldcMtrDrv_Hal.c`).
- **Self-Contained `CplxDrv/BldcMtrDrv/` & `Bsw/` Layout**: moved `Bsp/` and `GateDrv/` inside `CplxDrv/BldcMtrDrv/` (`CplxDrv/BldcMtrDrv/{BldcMtrDrv.c,Cfg,Core,Hal,GateDrv,Bsp}`), removed `Drivers/`, and renamed `Ports/` to `Bsw/` (`Bsw/{host_sim,ra4m1_fsp,rh850_f1k}`).
- **Minimal Target & SBC Exporter (`Tools/Export/`)**: exports `CplxDrv/BldcMtrDrv/{BldcMtrDrv.c,Cfg,Core,Hal}`, `Os/`, `Bsw/` (MCU prefixes stripped: `BldcMtrDrv_Hal.c`, `Main.c`, `Startup.c`), `CplxDrv/BldcMtrDrv/Bsp/` (`Bsp_Board.c`, `Bsp_Pins.h`), and only the selected SBC (`tle9563` exported as **`CplxDrv/BldcMtrDrv/Sbc/tle9563/`**).

---

## Rev 2026-12-12 (b) — DIL Consolidated into `CplxDrv/BldcMtrDrv/`, Minimal Target/SBC Exporter & Crossing-Minimizing Curve Router

- **Consolidated DIL Entry Point**: moved `Dil/BldcMtrDrv_Dil.c` to `CplxDrv/BldcMtrDrv/BldcMtrDrv.c` and removed the standalone `Dil/` folder so the entire Complex Driver (`BldcMtrDrv.c` + `Cfg/` + `Core/` + `Interfaces/`) ships as a single self-contained directory.
- **Single-SBC Build Support**: updated `CMakeLists.txt`, all three BSPs (`Bsp_HostSim.c`, `Bsp_Ra4m1Tle9563.c`, `Bsp_Rh850Tle9563.c`), and `Ports/ra4m1_fsp/Ra4m1_Main.c` to compile cleanly with either `tle9563` or `discrete` alone.
- **Minimal Target & SBC Exporter (`Tools/Export/`)**: added `export_target.py` and `export_target.cmd` to export minimal standalone packages for `ra4m1`, `rh850`, or `host_sim` with either `tle9563` or `discrete`.
- **Reusable Offline Curve Router (`Tools/ArchRender/`)**: added `route_svg.py` / `edge_router.js` implementing angular bearing port ordering, crossing-penalized visibility-channel A* river routing, obstacle-verified Bezier curves (0 box collisions), and iterative same-face port untangling.

---

## Rev 2026-12-12 — Complex Driver Packaging (`CplxDrv/BldcMtrDrv/`), DIL (`Dil/`), Local RA4M1 Startup & SUP_STAT Debouncer

Baseline: architecture set dated 2026-12-10. Verified with `build/bldcmtrdrv_tests.exe` (**13/13 SIL suites PASS**) and `build_ra4m1/bldcmtrdrv_ra4m1.elf` (**29,556 B Flash / 1,184 B RAM**, 0 warnings).

### 1. Project Folder Restructuring (Below-RTE Complex Device Driver Layout)

- **Portable Complex Driver Package (`CplxDrv/BldcMtrDrv/`)**: consolidated all hardware- and SBC-agnostic layers (`Cfg/`, `Core/`, `Interfaces/`) under `CplxDrv/BldcMtrDrv/` with zero internal code changes.
- **Driver Interaction Layer (`Dil/BldcMtrDrv_Dil.c`)**: renamed `App/BldcMtrDrv_Autosar.c` to `Dil/BldcMtrDrv_Dil.c` to reflect its true AUTOSAR role below the RTE bridging RTE runnables to `Bsp/` and `CplxDrv/BldcMtrDrv/`.
- **Hardware-Dependent Layers Unchanged at Root**: `Drivers/GateDrv/`, `Bsp/`, `Ports/`, `Tests/`, and `Tools/` remain at the repository root.

### 2. Software Updates (Dec 10–12)

- **Local RA4M1 Startup (`Ports/ra4m1_fsp/Ra4m1_Startup.c`)**: local Cortex-M4F fixed vector table at `0x00000000` and `Reset_Handler` replacing precompiled `startup.o` in `libfsp.a` for clean source-level debugging in Renesas e2 studio / GDB.
- **TLE9563 `SUP_STAT` Fault Debouncer (`Drivers/GateDrv/tle9563/TLE9563_Adapter.h/.c`)**: added supply-fault maturation (50 ms), dematuration (100 ms), and re-probe (100 ms) debouncer evaluated in the 10 ms `ServiceWatchdog` cyclic call.

### Diagram updates

| File | Change |
|------|--------|
| `static_architecture.*` | Updated Layer 1 (`Dil/BldcMtrDrv_Dil.c`), `CplxDrv/BldcMtrDrv/{Cfg,Core,Interfaces}`, `TLE9563_Adapter` (`SUP_STAT` debouncer), and `Ports/ra4m1_fsp` (`Ra4m1_Startup.c` + footprint). |
| `dynamic_architecture.*` | Updated participant labels to `Dil/BldcMtrDrv_Dil.c` and `CplxDrv/Core/*`. |
| `portability_map.*` | Updated Tier 1 (`CplxDrv/BldcMtrDrv/{Core,Interfaces}`), Tier 2 (`CplxDrv/.../Cfg`, `Dil/`), Tier 4 (`Ra4m1_Startup.c`), and Playbook Steps 1–2. |

---

## Rev 2026-12-10 — Cycle-by-Cycle Current Limiter, ZC-Sync Startup, Polarity Self-Check & e2 studio Bring-Up

Baseline: architecture set dated 2026-12-08. Verified with `build/bldcmtrdrv_tests.exe`: **13/13 SIL suites PASS**.

### 1. Core Control & Startup (`Core/Ctn`, `Core/Strt`, `Core/Mtr`, `Cfg/`)

- **16 kHz Cycle-by-Cycle Integral Current Limiter (`Ctn_SetCurrentLimit()`)**: evaluated on every ADC EOC ISR (`STEP_DOWN = 8` permille/sample above limit; `STEP_UP = 1` permille/sample = 1.6 %/ms slew below limit) with per-state limits (`ALIGN_CFG_CURRENT_LIMIT_MA`, `START_CFG_CURRENT_LIMIT_MA`, `MOTOR_CFG_RUN_CURRENT_LIMIT_MA`).
- **ZC-Synchronized Open-Loop Startup (`START_CFG_ZC_SYNC_OPEN_LOOP`)**: `Ctn_StartupBegin()` and `Ctn_StartupForceStepIfDue()` let the rotor drive commutation from the first valid floating-phase ZC in 3-pin `SW_XOR` mode, using dwell timeout only as fallback (with Q15 proportional blanking `START_CFG_ZC_BLANK_FRAC_Q15` and optional `CTN_CFG_LEGACY_XOR_LEVEL_MODE` debounced XOR-level ZC mode).
- **Startup Diagnostics & Comparator Polarity Self-Check (`Ctn_StartupDiag_t`, `Ctn_GetStartupDiag()`, `Mtr_GetStartupDiag()`)**: 6-bin `sector_offset_hist[6]`, `forced_steps`, `zc_steps`, `floating_rejects`, and automatic `Ctn_PolarityVerdict_t` (`UNKNOWN`, `OK`, `INVERTED`, `UNCLEAR`).
- **Compile-time startup overrides (`Cfg/Start_Cfg.h`, `CMakeLists.txt`)**: optional `START_CFG_SKIP_IPD` and `START_CFG_SKIP_ALIGN` flags and RA4M1/RH850 per-target tuning overrides.

### 2. Application Adapter & RA4M1 Hardware Bring-Up (`App/BldcMtrDrv_Autosar.c`, `Ports/ra4m1_fsp/Ra4m1_Main.c`)

- Added **`R_BldcMtrDrv_FastStep()`** scheduled every **50 µs** in `Ra4m1_Main.c` for accurate 150 µs IPD pulses and open-loop dwell stepping (alongside 1 ms `R_BldcMtrDrv_Cyclic_1ms()` and 10 ms `R_BldcMtrDrv_Cyclic()`).
- Added e2 studio live-watch globals (`g_cmd_*`, `g_mon_*`, `g_mon_diag_*`), automatic `FAULT` recovery when duty returns `< 20`, direct TLE9563 silicon SPI register readbacks (`g_dbg_hw_*`), bare-metal `newlib-nano` syscall stubs (`_close`, `_lseek`, `_read`, `_write`), and a 2 Hz TX LED heartbeat.
- Verified end-to-end closed-loop `RUNNING (4)` operation on Arduino UNO R4 Minima + TLE9563-3QX hardware:
  - Corrected `PWM2` (`D4/P103/GPT2A`) and `PWM6` (`D0/P301/GPT4B`) pinout and RA4M1 `GTCCRE` single-buffer register index (`GTCCR[3] @ 0x58`).
  - Matched `bldc-legacy` TLE9563-3QX blocking initialization (`CSA_gain_40vv`, `VDS_filtTime_6us`, `400 mV`, `150 mA` gate drive, static CRC `0xA5`/`0x5A`, `HBMODE = 0x0BBB` active / `0x0222` passive-off).
  - Enabled `CTN_CFG_LEGACY_XOR_LEVEL_MODE=1U` with `START_CFG_SKIP_ALIGN=1U`, `5333 µs` open-loop step / `800 µs` ZC delay / 4-ZC handoff, `30.0°` phase advance (`MOTOR_CFG_PHASE_ADV_DEFAULT_DEG_X10=300U`), 30% period filter re-init, and ISR-safe monotonic stall watchdog (`Mtr.c` + 64-bit `Hal_Tmr_GetUs()`).
- Added Renesas e2 studio project metadata (`.project`, `.cproject`, `.settings/`).

### 3. Tests (`Tests/test_bldcmtrdrv.c`)

- Added suite #13 `test_ra4m1_zc_sync_startup_and_polarity_diag` verifying normal-polarity ZC-sync startup (`2449 rpm`, peak `3.94 A`) and inverted-comparator polarity verdict (`CTN_POLARITY_INVERTED`).

### Diagram updates

| File | Change |
|------|--------|
| `static_architecture.*` | Updated `AppSwc` (`FastStep 50µs`, e2 studio live-watch), `CfgMtr`/`CfgStrt` (I-limiter, ZC-sync, optional skip), `CoreMtr`/`CoreStrt`/`CoreCtn` (integral I-limiter, ZC-sync startup, polarity self-check, legacy XOR opt), and `PortSim` (13 SIL suites). |
| `dynamic_architecture.*` | Updated Phase 2 (ZC-sync vs blind open-loop + 6-bin polarity self-check), Phase 3 (16 kHz integral current limiter in ADC EOC), and Phase 4 (50 µs `FastStep` + 1 ms `Cyclic_1ms` + App FAULT auto-recovery). |
| `portability_map.*` | Updated `Tests/test_bldcmtrdrv.c` to 13 automated SIL suites. |

---

## Rev 2026-12-08 — Standalone Bare-Metal RA4M1 Hardware Target (UNO R4 Minima + TLE9563 Shield)

Baseline: architecture set dated 2026-12-07. Zero changes to `Core/`, `Interfaces/`, `Cfg/`, or `Drivers/GateDrv/` (proving full hardware decoupling).

### 1. Standalone RA4M1 Port & Boot (`Ports/ra4m1_fsp/`)

- **`Ra4m1_Main.c`**: bare-metal entry point booting directly from flash `0x00000000` (no Arduino bootloader; SWD `P108/P300` preserved for Renesas E2 Lite). Configures 1 ms Cortex-M4 SysTick scheduling `R_BldcMtrDrv_Cyclic_1ms()` and 10 ms `R_BldcMtrDrv_Cyclic()`.
- **`ra_gen/` + `fsp/` + `linker/ra4m1_standalone.ld`**: generated FSP config (`hal_data`, `pin_data`, `vector_data`, `bsp_clock_cfg`), vendored FSP/CMSIS headers + `libfsp.a`, and standalone linker script.
- **`Ra4m1_Hal.c`**: remapped to real Arduino UNO R4 Minima + Infineon BLDC Shield TLE9563-3QX peripherals:
  - Synchronized 16 kHz center-aligned 6-PWM on `GPT1/2/3/4/7` (`D3/D0`, `D9/D1`, `D10/D4`, 250 ns dead-time).
  - `GPT1` 16 kHz underflow ISR → `GPT5` 2 µs blanking → `ADC0` (`AN022` CSO + `AN016` VIN/8.33) and synchronous 3-pin BEMF sampling (`D5/D6/D7 = P102/P106/P107`, active-low LM339 inverted in HAL).
  - `GPT0` (32-bit, 48 MHz): free-running CPU-tick counter + `GTCCRA` one-shot commutation countdown timer.
  - `ICU IRQ0` (`D2/P105`) for `INTN`, `SPI1` (Mode 1, LSB-first, 4 MHz, SW `CSN` on `D8`), `SCI1` (115200 8N1 non-blocking TX ring on `P501/P502`), and `WDT0`.

### 2. RA4M1 BSP (`Bsp/ra4m1_tle9563/`)

- Updated `Bsp_Ra4m1Pins.h` and `Bsp_Ra4m1Tle9563.c` for UNO R4 Minima 5.0 V `AVCC0`, `5 mΩ` shunt (`R33`), `VIN/8.33` divider, and `BSP_BEMF_COMP_INVERTED = 1`.

### 3. Build System (`CMakeLists.txt`)

- `BLDCMTRDRV_PORT=ra4m1_fsp` now links `bldcmtrdrv_ra4m1.elf` against `libfsp.a` + `ra4m1_standalone.ld` and generates `.bin`, `.hex`, `.srec`, `.map`, and Flash/RAM footprint report (`build_ra4m1/`).

### Diagram updates

| File | Change |
|------|--------|
| `static_architecture.*` | Updated `Bsp/ra4m1_tle9563/` (UNO R4 Minima 5 V / 5 mΩ / LM339) and `Ports/ra4m1_fsp/` (standalone flash 0x0, `GPT1/2/3/4/7`, `GPT0`, `GPT5→ADC0`, `SPI1`, `SCI1`, `.elf/.bin/.hex/.srec`). |
| `portability_map.*` | Updated RED tier `Ports/<mcu>/` inventory with `Ra4m1_Main.c`, `ra_gen/`, `fsp/libfsp.a`, and `linker/ra4m1_standalone.ld`. |

---

## Rev 2026-12-07 — Synchronous 16 kHz BEMF Sampling Hardening

Baseline: architecture set dated 2026-12-05. Verified with
`build/bldcmtrdrv_tests.exe`: **12/12 SIL suites PASS**.

### 1. Interfaces (`Interfaces/hal_gpio.h`) — new contract

| API | Purpose |
|-----|---------|
| `void Hal_Gpio_RejectZcEdge(void)` | Called by Core from inside the ZC callback when an edge fell inside the post-commutation blanking window or produced an invalid 3-pin code. In `HAL_BEMF_SAMPLE_PWM_16KHZ` mode the HAL rolls back its last sampled token so the next 16 kHz PWM period re-evaluates the pin state instead of permanently swallowing a persistent ZC. No-op in `EXT_IRQ` mode. |

**Porting impact:** every `Ports/<mcu>/` must implement this function
(see the RED tier in `portability_map`).

### 2. MCU HAL Ports (`Ports/ra4m1_fsp`, `Ports/rh850_f1k`, `Ports/host_sim`)

- 16 kHz master PWM ISR now detects changes in a **sample token**
  (3-bit `COMP_A/B/C` code in `SW_XOR_3PIN`, XOR level in `HW_XOR`) rather
  than just the XOR level. Mid-period switching glitches that recover before the
  sample point are never reported.
- On every reported change the port stores `rollback = prev_token`;
  `Hal_Gpio_RejectZcEdge()` restores it.
- `HostSim_Hal.c` emulates the 16 kHz ISR every 3000 ticks (62.5 µs) and fires
  the PWM-triggered ADC EOC in the same loop.

### 3. Core (`Core/Ctn/Ctn.c`) — closed-loop ZC ISR

1. **Reject feedback:** blanked edges and invalid 3-pin codes (0 or 7) call
   `Hal_Gpio_RejectZcEdge()` before returning.
2. **Latency compensation:** in `PWM_16KHZ` mode the commutation countdown is
   reduced by ½ PWM period (31.25 µs mean sampling latency, floored at 0), so
   the commutation phase stays zero-mean.
3. **Quantized-poll guard (SW_XOR_3PIN):** if the countdown timer already advanced
   the sector to `ZcSector ± 1` before the quantized ZC poll, the ISR stops the
   countdown and returns, so the sector is never rolled backwards (0→5→0).
4. **Direction / skip handling:** wrong-direction 3-pin steps reset the open-loop
   handoff counter; a single skipped ZC in closed-loop resynchronizes and feeds
   half of the 120° interval into the period IIR.

### 4. Host SIL Workbench (`Tools/SimServer/`)

- Scope trigger locks to the **continuous rotor electrical angle** (circularly
  smoothed sector-0 reference) with sub-knot interpolation, which removes 62.5 µs
  ZC quantization jitter and double-triggers.
- Runtime `bemfSample` control (`EXT IRQ` / `16kHz` segmented toggle in the UI),
  carried in the `/api/frame` binary header (`f[55]`).

### 5. Tests (`Tests/test_bldcmtrdrv.c`)

`test_pwm_16khz_bemf_sampling_mode` extended to four parts:
A) glitch immunity and synchronous capture (3-pin and 1-pin),
B) 85 % duty high-RPM run with strictly monotonic sectors and FW speed within ±15 %,
C) sustained 15 % duty for 8 s with no false STALL,
D) cold start from STANDSTILL at 15 % duty.

### Diagram updates

| File | Change |
|------|--------|
| `static_architecture.*` | `hal_gpio.h` (RejectZcEdge), `Core/Ctn` (latency comp, poll guard), all three ports (token detect + rollback), SimServer (rotor-angle trigger, sampling toggle), labelled `Ctn → hal_gpio` edge. |
| `dynamic_architecture.*` | Phase 3: EXT_IRQ vs PWM_16KHZ trigger branch, RejectZcEdge on blank/invalid, quantized-poll guard, −½ PWM countdown compensation. |
| `portability_map.*` | RED tier: new port obligation for `Hal_Gpio_RejectZcEdge()`. |

Renders regenerated with Mermaid 10.9.1 (HTML viewer embeds the SVG; PNG at 2× scale).
