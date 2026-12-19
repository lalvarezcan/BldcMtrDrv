# BldcMtrDrv — System Features Overview

## 1. Purpose and Scope

**BldcMtrDrv** is a modular, hardware- and SBC-agnostic ISO C99 **sensorless 6-step trapezoidal BLDC motor drive stack** engineered around strict unidirectional AUTOSAR-aligned layer boundaries. It combines deterministic fixed-point Q15 motor control, pluggable gate-driver / System Basis Chip (SBC) adapters, standalone bare-metal MCU ports (**Renesas RA4M1** and **STMicroelectronics NUCLEO-G431RB**), an automated 16-suite Software-in-the-Loop (SIL) verification harness, and a **60 FPS real-time SIL Studio**.

This catalog enumerates **all implemented features across every architectural layer** of the repository and maps each capability to its implementing modules, source files, and verification status.

---

## 2. Layered Feature Catalog

### Layer 1 — AUTOSAR Application Layer (`App/`)

The Application Layer is compile-time isolated in its own CMake static library (`bldcmtrdrv_app`) whose include directories contain **only** `App/` and `Rte/`—zero headers from `CplxDrv/` or `Bsw/` are visible.

- **Fixed-Point Q15 Mechanical Speed PI Controller (`App/SpeedController.c`, `App/SpeedController.h`, `App/SpeedController_Cfg.h`)**:
  - Regulates mechanical rotor speed across `0..8000 RPM` (`SPEEDCTRL_MAX_RPM`) into `0..1000` permille PWM duty (`0.1%` resolution) in a `5 ms` (`200 Hz`) periodic runnable (`R_SpeedController_Cyclic_5ms`).
  - Pure ISO C99 fixed-point integer arithmetic (zero `float`/`double` in control paths) using a **Q30 sub-LSB integrator accumulator** that eliminates steady-state quantization deadzone down to `1 RPM`.
  - **Conditional-integration anti-windup**: freezes the integrator whenever the output saturates at `[0, 1000]` permille and error pushes further into saturation, allowing immediate desaturation on error reversal.
  - **Bumpless startup feedforward**: applies bounded open-loop startup duty (`[200..250]` permille) during `STANDSTILL` / `IPD` / `ALIGN` / `OPEN_LOOP` and preloads the PI integrator cleanly upon transition into closed-loop `RUNNING`.
  - Tuned default gains (`Kp = 2.10` / `68813` Q15, `Ki = 9.6 s⁻¹` / `ki_ts_q15 = 1573`), verified across `3000 → 5000 → 2000 → 0 RPM` closed-loop step transients on the Maxon EC-i 40 plant.
  - Communicates exclusively through AUTOSAR Sender-Receiver ports declared in `Rte/Rte_SpeedController.h`.

---

### Layer 2 — AUTOSAR Runtime Environment (`Rte/`)

- **Sender-Receiver & Client-Server Port Mediation (`Rte/Rte.c`, `Rte/Rte.h`, `Rte/Rte_Type.h`, `Rte/Rte_SpeedController.h`, `Rte/Rte_BldcMtrDrv.h`)**:
  - Mediates all cross-layer data contracts: `RP_SpeedTarget`, `PP/RP_MotorCmd`, `PP/RP_MotorFeedback`, and `PP_SpeedCtrlDiag`.
  - Protects shared multi-byte port buffers with IRQ-masking **Exclusive Areas** so ISR/fast-step producers and periodic task consumers never observe torn structures.
  - Provides Client-Server BSW service routing (`Rte_Call_CS_BswWdog_Refresh`).
- **Centralized Task Dispatch & Lifecycle (`Rte_Start`, `Rte_Stop`, `Rte_IsStarted`)**:
  - Maps OS periodic slots to SW-C and CDD runnables: `Rte_FastStep` (`50 µs` / sub-ms), `Rte_Task_1ms`, `Rte_Task_2ms`, `Rte_Task_5ms`, and `Rte_Task_10ms`.
- **Live-Watch & Calibration Globals**:
  - Exposes 32-bit aligned globals (`g_rte_target_rpm`, `g_rte_target_dir`, `g_rte_clear_fault`) for non-intrusive live debugger control in Renesas e² studio / GDB.

---

### Layer 3 — Cooperative Periodic OS Scheduler (`Os/`)

- **Portable Multi-Rate Cooperative Scheduler (`Os/Os.c`, `Os/Os.h`)**:
  - Dispatches `1 ms`, `2 ms`, `5 ms`, and `10 ms` periodic tasks from a single 1 ms hardware tick interrupt.
  - `1 ms` task (`OS_TASK_1MS`) drives `R_BldcMtrDrv_Cyclic_1ms` (motor FSM & monitoring); `5 ms` task (`OS_TASK_5MS`) drives `R_SpeedController_Cyclic_5ms`; `10 ms` task (`OS_TASK_10MS`) drives `R_BldcMtrDrv_Cyclic_10ms` (gate-driver / SBC cyclic task, watchdog servicing, and telemetry); `2 ms` (`OS_TASK_2MS`) provides an extensible periodic slot.
  - Supports user hook registration (`Os_RegisterTaskHook`), per-task execution counters (`run_cnt[]`), overrun detection (`overrun_cnt[]`), and monotonic `tick_ms` telemetry via `Os_GetStats()`.
  - Supports sub-millisecond fast stepping (`R_BldcMtrDrv_FastStep`) for 50 µs IPD pulse timing, open-loop dwell control, and non-blocking SPI FIFO draining.
- **MCU 1 ms OS Tick Port Contract (`Os/Os_Port.h`)**:
  - Defines `Os_Port_StartTick1ms()` and `Os_Port_StopTick1ms()` implemented by each BSW port: Renesas RA4M1 SysTick (`1 kHz`), STM32G431RB SysTick (`1 kHz`), and Host Sim virtual 1 ms tick accumulator.

---

### Layer 4 — Complex Device Driver (`CplxDrv/BldcMtrDrv/`)

A self-contained, 100% portable ISO C99 package compiled with `-Wall -Wextra -Werror -Wpedantic`, zero MCU registers, zero vendor SDK headers, and zero floating-point arithmetic in real-time control paths.

#### 4.1 Driver Interaction Layer (`BldcMtrDrv.c`)
- Bridges RTE/OS runnables (`R_BldcMtrDrv_Init`, `R_BldcMtrDrv_FastStep`, `R_BldcMtrDrv_Cyclic_1ms`, `R_BldcMtrDrv_Cyclic_10ms`, `R_BldcMtrDrv_Cyclic`) to `Bsp/`, `Core/Mtr/`, and `Core/Telemetry/`.
- Drains pending non-blocking gate-driver SPI frames inside `R_BldcMtrDrv_FastStep()` every `50 µs` with zero busy-wait.

#### 4.2 Deterministic 7-State Motor FSM (`Core/Mtr/Mtr.c`, `Mtr.h`)
- Implements the 7-state sensorless lifecycle:
  - **State 0 (`MTR_STATE_STANDSTILL`)**: Power stage Hi-Z; starts when commanded duty `>= 20` (`>= 2.0%`).
  - **State 1 (`MTR_STATE_INDUCTANCE_SENSE`)**: Diagnostic IPD pulse sequence to identify initial rotor sector.
  - **State 2 (`MTR_STATE_ALIGN`)**: Automatic fallback when IPD contrast is inconclusive; supports both **Fixed-sector** (`ALIGN_CFG_MODE_FIXED`) and **Random PRNG** (`ALIGN_CFG_MODE_RANDOM`) alignment modes.
  - **State 3 (`MTR_STATE_OPEN_LOOP`)**: Forced/ZC-synchronized 6-step acceleration ramp until consecutive valid BEMF zero-crossings lock speed.
  - **State 4 (`MTR_STATE_RUNNING`)**: Closed-loop sensorless 6-step commutation with live `0.1%` duty (`0..1000`) and bidirectional (`FORWARD` / `REVERSE`) support including live reversal.
  - **State 5 (`MTR_STATE_STALL`)**: Entered on ZC loss (`MOTOR_CFG_STALL_MISS_COUNT`) or startup timeout (`MOTOR_CFG_START_TIMEOUT_MS`); automatically recovers to `STANDSTILL` strictly when duty `< 20` (`< 2.0%`).
  - **State 6 (`MTR_STATE_FAULT`)**: Latched hardware/electrical protection (sub-cycle ADC EOC overcurrent, DC-bus OV/UV, `INTN` gate-driver fault, SPI CRC error); requires duty `< 20` and safe VBUS before `Mtr_ClearFault()` succeeds.
- Synchronized CSA gain/direction updates (`Mtr_SetCsaConfig`), 6-PWM / 3-PWM mode switching at standstill (`Mtr_SetPwmMode`), and ISR-safe monotonic stall watchdog.

#### 4.3 Fixed-Point Q15 Commutation & BEMF Engine (`Core/Ctn/Ctn.c`, `Ctn.h`)
- High-resolution CPU-tick sector period measurement with Q15 exponential IIR filtering and 30% period re-initialization guard.
- Configurable `0.0°e – 30.0°e` (`0..300` deg×10) phase-advance / comparator-lag compensation computing exact `(30°e − phaseAdvance)` CPU-tick countdowns.
- Dual BEMF zero-crossing topologies:
  - **1-pin physical XOR (`HAL_BEMF_MODE_HW_XOR`)**.
  - **3-pin software XOR (`HAL_BEMF_MODE_SW_XOR_3PIN`)** with direction-aware 6-state comparator sequence validation and optional debounced XOR-level mode (`CTN_CFG_LEGACY_XOR_LEVEL_MODE`).
- Dual BEMF sampling modes:
  - **Asynchronous external pin IRQ (`HAL_BEMF_SAMPLE_EXT_IRQ`)**.
  - **Synchronous 16 kHz PWM ISR sampling (`HAL_BEMF_SAMPLE_PWM_16KHZ`)** with mid-period switching glitch immunity, blanking-window edge rollback (`BldcMtrDrv_Hal_Gpio_RejectZcEdge()`), and half-period (`31.25 µs`) sampling-latency phase compensation.
- **16 kHz Cycle-by-Cycle Integral Current Limiter (`Ctn_SetCurrentLimit`)**: evaluated on every ADC EOC ISR (`STEP_DOWN = 8` permille/sample above limit, `STEP_UP = 1` permille/sample slew below limit) with per-state current limits.
- **Startup Diagnostics & Comparator Polarity Self-Check (`Ctn_StartupDiag_t`, `Ctn_GetStartupDiag`)**: 6-bin `sector_offset_hist[6]`, `forced_steps`, `zc_steps`, `floating_rejects`, and automatic `Ctn_PolarityVerdict_t` (`UNKNOWN`, `OK`, `INVERTED`, `UNCLEAR`).

#### 4.4 Inductance Position Detection & Startup (`Core/Ipd/`, `Core/Strt/`)
- **Inductance Position Detection (`Ipd.c`, `Ipd.h`)**: injects 6 short diagnostic voltage vectors (`IPD_CFG_PULSE_US`, `IPD_CFG_SETTLE_US`, `IPD_CFG_PULSE_DUTY`), measures peak saturation current via ADC EOC, and identifies the initial rotor sector when contrast exceeds threshold—skipping `ALIGN` on success.
- **Open-Loop Acceleration & ZC-Synchronized Startup (`Strt.c`, `Strt.h`)**: supports blind ramp (`START_CFG_DWELL_INIT_US` → `START_CFG_DWELL_MIN_US`) and ZC-synchronized open-loop stepping (`START_CFG_ZC_SYNC_OPEN_LOOP`) with Q15 proportional blanking (`START_CFG_ZC_BLANK_FRAC_Q15`) and compile-time skip flags (`START_CFG_SKIP_IPD`, `START_CFG_SKIP_ALIGN`).

#### 4.5 Sensing, Q15 Math, Telemetry & Configuration (`Core/Sense/`, `Core/Math/`, `Core/Telemetry/`, `Cfg/`)
- **Current & VBUS Scaling (`Sense.c`, `Sense.h`)**: integer-only raw ADC conversion for unidirectional/bidirectional shunt CSAs and VBUS dividers with atomic runtime recalibration (`Sense_UpdateCal`).
- **Q15 Fixed-Point Math (`Core/Math/Q15.h`)**: inline Q15 multiplication (`Q15_MulU32`), phase-advance fraction mapping (`Q15_CommDelayFracFromAdvDegX10`), and Q15 IIR filtering (`Q15_IirFilterU32`).
- **Non-Blocking Binary Telemetry (`Telemetry.c`, `Telemetry.h`)**: frames 7 structured telemetry packets totaling **51 bytes** (speed, current, VBUS, state, duty, faults, sector) onto the non-blocking UART TX ring buffer.
- **Hardware-Agnostic Configuration (`Cfg/Motor_Cfg.h`, `Start_Cfg.h`, `Telemetry_Cfg.h`)**: centralizes motor pole pairs, OC/OV/UV thresholds, dead-time (`250 ns`), stall timeout, IPD/Align/Open-Loop parameters, and telemetry intervals with CMake target-override support.

---

### Layer 5 — Hardware-Agnostic HAL & Gate-Driver Contracts (`CplxDrv/BldcMtrDrv/Hal/`)

Nine collision-free `BldcMtrDrv_Hal_*` header contracts plus `gatedrv_if.h` decouple `Core/` and `GateDrv/` completely from MCU silicon:

| Contract Header | Scope & Key Capabilities |
|---|---|
| `BldcMtrDrv_Hal_types.h` | Common `Hal_Status_t` (`HAL_OK`, `HAL_ERR_PARAM`, `HAL_ERR_HW`, `HAL_ERR_BUSY`, `HAL_ERR_TIMEOUT`) and fixed-width types |
| `BldcMtrDrv_Hal_pwm.h` | 6-PWM / 3-PWM mode switching, per-phase half-bridge states (`HAL_HB_PWM`, `HAL_HB_LOW`, `HAL_HB_FLOAT`), `0..1000` permille duty, hardware dead-time (`ns`), 16 kHz PWM ISR callback |
| `BldcMtrDrv_Hal_adc.h` | Sub-cycle ADC EOC callback registration for shunt current and DC-bus voltage |
| `BldcMtrDrv_Hal_tmr.h` | 32-bit/64-bit monotonic tick and microsecond timestamps, one-shot CPU-tick commutation countdown timer |
| `BldcMtrDrv_Hal_gpio.h` | BEMF mode (`HW_XOR` / `SW_XOR_3PIN`), sampling mode (`EXT_IRQ` / `PWM_16KHZ`), edge callback, blanking-window edge rollback (`RejectZcEdge`), `INTN` fault IRQ |
| `BldcMtrDrv_Hal_spi.h` | Blocking helper + non-blocking async SPI (`BldcMtrDrv_Hal_Spi_TransferAsync`, `IsBusy`, `Hal_Spi_DoneCb_t`) |
| `BldcMtrDrv_Hal_uart.h` | Non-blocking UART TX ring-buffer write for telemetry |
| `BldcMtrDrv_Hal_wdog.h` | MCU watchdog initialization and refresh |
| `BldcMtrDrv_Hal_irq.h` | Portable interrupt critical sections (`DisableAll` / `Restore`) |
| `gatedrv_if.h` | Pluggable vtable (`GateDrv_If_t`: `Init`, `SetStageEnable`, `SetPwmMode`, `SetCsaConfig`, `ServiceWatchdog`, `ReadFaults`, `ClearFaults`, `CyclicTask`) |

---

### Layer 6 — Pluggable Gate Drivers / SBCs (`CplxDrv/BldcMtrDrv/GateDrv/`)

#### 6.1 Clean-Room Unified `TLE956x` SBC Driver (`GateDrv/tle9563/TLE956x*.{c,h}`)
- Unified 5-file ISO C99 clean-room stack (`TLE956x_Regs.h`, `TLE956x.h`, `TLE956x.c`, `TLE956x_Adapter.h`, `TLE956x_Adapter.c`) supporting both **Infineon TLE9563-3QX** (CAN-FD / Selective Wake-Up + `WK4`/`WK5`) and **TLE9564-QX** (LIN 2.2 / SAE J2602 + `WK4`) with runtime `FAM_PROD_STAT` (`0x70`) auto-detection and variant API guards.
- **Non-blocking async SPI transport**: static priority FIFO ring buffer (urgent slots for watchdog servicing and power-stage disable + normal slots), register-level write batching (`<= 30` frames during init), and zero busy-wait in runtime.
- **AUTOSAR CRC8-H2F (`0x2F`)** via reflected LUT when `TLE956X_CRC_EN=1` (or static `0xA5`/`0x5A` when disabled), plus CRC mismatch counting and recovery frame support.
- **3-Phase Bridge & Safety Supervision**: atomic `HBMODE` power-stage enable/disable, 3-PWM / 6-PWM switching (`CSA.PWM_NB`), banked Adaptive Gate Control (`HB_ICHG`, `ST_ICHG`, `HB_PCHG_INIT`, `TPRECHG`, `CCP_BLK`, `TDON`/`TDOFF`, `GENCTRL`), Charge Pump control, independent `HS`/`LS` VDS thresholds (`0.16–2.0 V`) and filter times, Braking (`BRAKE`: Slam, Parking, OV Brake), even-parity watchdog servicing, SIF-driven prioritized fault polling (`<= 2` cycles), and `SUP_STAT` supply-fault debouncer (`50 ms` maturation / `100 ms` dematuration / `100 ms` re-probe).
- **Zero-Overhead Live Debugging**: global `g_tle956x_dbg` pointer exposing bitfield-union register shadows (`TLE956x_Shadow_t`) synchronized with Soft Reset POR defaults.
- Full specification in [`Docs/TLE9563_Driver_Requirements.md`](../TLE9563_Driver_Requirements.md).

#### 6.2 Discrete 6-MOSFET Bridge Reference Adapter (`GateDrv/discrete/Discrete_GateDrv.{c,h}`)
- Zero-SPI drop-in `GateDrv_If_t` implementation for discrete 3-phase half-bridge gate drivers, supporting GPIO enable/fault signaling and fixed/configurable shunt CSA calibration.

---

### Layer 7 — Board Support Packages (`CplxDrv/BldcMtrDrv/Bsp/`)

All BSPs implement the common `Bsp_Board.h` contract (`Bsp_Init`) and compile cleanly with either `tle9563` or `discrete` gate drivers alone:

- **`Bsp/host_sim/Bsp_HostSim.c`**: Host PC SIL board profile (3.3 V 12-bit ADC, 10 mΩ shunt, G=20 unidirectional CSA, 11:1 VBUS divider, selectable TLE9563 or Discrete gate driver).
- **`Bsp/ra4m1_tle9563/Bsp_Ra4m1Tle9563.c` & `Bsp_Ra4m1Pins.h`**: Arduino UNO R4 Minima (`R7FA4M1AB3CFM`) + Infineon BLDC Shield TLE9563-3QX (5 mΩ shunt, 40 V/V CSA, non-inverted LM339 BEMF comparators `P102/P106/P107`, `BSP_HAS_VBUS_ADC=0` with nominal 18.0 V and SBC VS supervision, 150 mA gate drive, 400 mV / 6 µs VDS filter).
- **`Bsp/stm32g431rb/Bsp_NucleoG431Tle9563.c` & `Bsp_NucleoG431Pins.h`**: STMicroelectronics NUCLEO-G431RB (`STM32G431RBT6`) pinout, ADC/shunt calibration, and TLE9563/Discrete adapter wiring.

---

### Layer 8 — MCU Basic Software Ports (`Bsw/`)

- **Renesas RA4M1 Standalone Bare-Metal BSW (`Bsw/ra4m1_fsp/`)**:
  - Targets `R7FA4M1AB3CFM` (Arm Cortex-M4F @ `48 MHz`, `256 KB` Flash @ `0x00000000`, `32 KB` SRAM), preserving SWD pins (`P108`/`P300`) for Renesas E2 Lite.
  - Peripherals: `GPT1/2/3/4/7` 16 kHz 6-PWM with 250 ns dead-time and `GTCCRE` buffering, `ADC0 AN022` current sense, `GPT0` free-running ticks & commutation countdown, `SysTick` 1 ms OS tick, `ICU IRQ0` (`INTN`) & 3-pin BEMF comparators, `SPI1` Mode 1 LSB-first 4 MHz with async IRQ/DTC, `SCI1` 115200 8N1 telemetry, local `Ra4m1_Startup.c` vector table, and `Ra4m1_Main.c` with e² studio live-watch globals and 2 Hz heartbeat LED.
  - Verified footprint: **27,776 B Flash / 1,456 B RAM** (0 warnings) with live closed-loop motor spin on UNO R4 Minima + TLE9563-3QX hardware.
- **STMicroelectronics NUCLEO-G431RB Standalone Bare-Metal BSW (`Bsw/stm32g431rb/`)**:
  - Targets `STM32G431RBT6` (Arm Cortex-M4F @ `170 MHz`, `128 KB` Flash @ `0x08000000`, `32 KB` SRAM) using official STMicroelectronics CMSIS + STM32G4 LL headers (`cmsis/`, `ll/`).
  - Peripherals: `TIM1` 16 kHz center-aligned 6-PWM with hardware dead-time + update ISR, `ADC1` EOC (`PC0`), `TIM2` 32-bit 170 MHz tick counter + `CCR1` commutation countdown, `SysTick` 1 ms OS tick, `EXTI4/5/7/10` BEMF comparators & `INTN`, `SPI1` Mode 1 LSB-first with `SPI1_IRQHandler` async 4-byte FIFO, `USART2` ST-LINK VCP telemetry, `IWDG` watchdog, `Stm32g431_Startup.c`, and `Stm32g431_Main.c`.
- **Host SIL BSW & Electromechanical Plant (`Bsw/host_sim/`)**:
  - `HostSim_BldcMtrDrv_Hal.c`: deterministic software HAL implementing all 9 `BldcMtrDrv_Hal_*` contracts, virtual 1 ms OS tick, SPI responder simulating TLE9563/TLE9564 registers (including deferred async SPI, CRC8-H2F, SIF injection, device ID override), UART TX ring buffer, and watchdog counters.
  - `MotorPlant_Sim.c`: physical electromechanical ODE model of a 6-MOSFET inverter (`NVMFWS2D9N04XM`, turn-off + fall time `23.6 ns`, shoot-through & VDS fault detection) driving a **Maxon EC-i 40** (7 pole pairs, 18 V nominal, 70 W, `Rpp = 0.367 Ω`) at `5 µs` resolution, with terminal-voltage BEMF comparator modeling and configurable comparator phase lag / polarity inversion.

---

### Layer 9 — Verification, SIL Studio & Engineering Tooling (`Tests/`, `Tools/`)

- **16-Suite Automated Unit, Integration & Closed-Loop SIL Harness (`Tests/test_bldcmtrdrv.c`)**:
  - Registered with CTest (`BldcMtrDrvUnitAndIntegrationTests`) and compiled with strict ISO C99 warnings; covers Q15 math, TLE956x SPI/CRC/LIN/CAN/SWK/async FIFO, IPD & Fixed/Random Align, open-loop to closed-loop handoff, stall recovery, Discrete GateDrv + telemetry + protections, 3-pin SW XOR, 6-PWM/3-PWM & dead-time shoot-through, closed-loop Maxon EC-i 40 forward/reverse/reversal, 16 kHz synchronous BEMF sampling, RA4M1 polarity self-check, OS cooperative scheduler, and full AUTOSAR Q15 PI + RTE stack.
- **60 FPS Real-Time SIL Studio (`Tools/SimServer/`)**:
  - `SimServer_Main.c`: native C99 HTTP/1.1 Keep-Alive server (`127.0.0.1:8080`, up to 16 `TCP_NODELAY` clients) running a concurrent physics thread with a `32768`-knot `5 µs` rolling history (`~163.84 ms`), binary `Float64Array` streaming (`POST /api/frame`), deterministic single-stepping (`POST /api/step`), reset/fault-clear APIs, and static web asset serving (`Tools/SimServer/web/`, Web Worker RL/PWM ODE synthesis + WebGL2 anti-aliased multi-channel oscilloscope).
  - `DesktopLauncher_Win32.c` + `BldcMtrDrv_Studio.cmd`: chromeless Windows desktop launcher spawning the SIL server invisibly inside a Win32 Job Object on an auto-selected loopback port and opening a dedicated Edge/Chromium app window that cleanly terminates the backend on close.
- **Minimal Target & SBC Exporter (`Tools/Export/`)**:
  - Interactive/CLI exporter (`export_target.py` / `export_target.cmd`) producing standalone, minimal buildable repositories for `(ra4m1 | stm32g431 | host_sim) × (tle9563 | discrete)`, stripping MCU filename prefixes for embedded targets, relocating `tle9563` under `CplxDrv/BldcMtrDrv/Sbc/tle9563/`, and emitting `EXPORT_MANIFEST.txt`.
- **Offline Architecture Renderer & Curve Router (`Tools/ArchRender/`)**:
  - Zero-network Mermaid v11 renderer (`render_arch.py`) and pure-Python obstacle-avoiding, crossing-minimizing curved SVG edge router (`route_svg.py` / `edge_router.js`) maintaining `Docs/Arch/{static_architecture,dynamic_architecture,portability_map}.{mmd,html,png}`.
- **Module Unit Design Flowchart Generator (`Tools/MudGen/generate_mud.py`)**:
  - Parses every C module in the repository (`21` modules, `553` functions) into per-function Mermaid `.mmd` flowcharts and batch-renders high-DPI `.png` diagrams offline via local `mermaid.min.js` + headless Edge/Chromium CDP into `Docs/MUD/`.
- **Multi-Target Build & Flash Automation (`CMakeLists.txt`, `Tools/Build/`)**:
  - Single CMake build graph supporting `BLDCMTRDRV_PORT`, `BLDCMTRDRV_GATEDRV`, `BLDCMTRDRV_BEMF_MODE`, and `BLDCMTRDRV_BEMF_SAMPLE`; automated PowerShell cross-compile & E2 Lite flashing scripts (`build_ra4m1.ps1`, `build_stm32g431.ps1`, `flash_e2lite.ps1`).

---

## 3. Feature Summary Matrix

| Layer | Feature | Implementing Module(s) | Primary Source Files | Verification Status |
|---|---|---|---|---|
| **1. App** | Fixed-point Q15 speed PI (`0..8000 RPM`, Q30 acc, anti-windup, bumpless start) | `App_SpeedController` | `App/SpeedController.{c,h}`, `App/SpeedController_Cfg.h` | **SIL** (Suite #15) / **RA4M1 HW** / **STM32G431 Build** |
| **2. RTE** | SR/CS port mediation, Exclusive Areas, periodic task dispatch, live-watch globals | `Rte` | `Rte/Rte.{c,h}`, `Rte_Type.h`, `Rte_SpeedController.h`, `Rte_BldcMtrDrv.h` | **SIL** (Suite #15) / **RA4M1 HW** / **STM32G431 Build** |
| **3. OS** | Cooperative `1/2/5/10 ms` scheduler, hooks, overrun counters, `Os_Port` 1 ms tick | `Os` | `Os/Os.{c,h}`, `Os/Os_Port.h` | **SIL** (Suite #14, #15) / **RA4M1 HW** / **STM32G431 Build** |
| **4. CDD** | Driver Interaction Layer (`Init`, `FastStep` 50 µs, `Cyclic_1ms`, `Cyclic_10ms`) | `CplxDrv_BldcMtrDrv` | `CplxDrv/BldcMtrDrv/BldcMtrDrv.c` | **SIL** (Suite #7, #14, #15) / **RA4M1 HW** / **STM32G431 Build** |
| **4. CDD** | Deterministic 7-state motor FSM, stall auto-recovery (`< 2.0%`), latched FAULT & protections | `Core_Mtr` | `CplxDrv/BldcMtrDrv/Core/Mtr/Mtr.{c,h}` | **SIL** (Suites #2–#13) / **RA4M1 HW** / **STM32G431 Build** |
| **4. CDD** | Q15 `(30°e − adv)` countdown, `HW_XOR`/`SW_XOR`, `EXT_IRQ`/`16 kHz PWM`, 16 kHz I-limiter, polarity self-check | `Core_Ctn`, `Core_Math_Q15` | `Core/Ctn/Ctn.{c,h}`, `Core/Math/Q15.h` | **SIL** (Suites #1, #5, #8, #10–#13) / **RA4M1 HW** / **STM32G431 Build** |
| **4. CDD** | Inductance Position Detection (IPD), Fixed/Random Align fallback, blind & ZC-sync open-loop ramp | `Core_Ipd`, `Core_Strt` | `Core/Ipd/Ipd.{c,h}`, `Core/Strt/Strt.{c,h}`, `Cfg/Start_Cfg.h` | **SIL** (Suites #3, #4, #5, #10–#13) / **RA4M1 HW** / **STM32G431 Build** |
| **4. CDD** | Integer CSA/VBUS scaling, atomic recalibration, 51-byte non-blocking UART telemetry | `Core_Sense`, `Core_Telemetry` | `Core/Sense/Sense.{c,h}`, `Core/Telemetry/Telemetry.{c,h}` | **SIL** (Suites #2, #7, #10) / **RA4M1 HW** / **STM32G431 Build** |
| **5. HAL** | 9 collision-free `BldcMtrDrv_Hal_*` contracts (incl. async SPI) + `GateDrv_If_t` vtable | `Hal` | `CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_*.h`, `gatedrv_if.h` | **SIL** (All 16 suites) / **RA4M1 HW** / **STM32G431 Build** |
| **6. GateDrv** | Clean-room unified `TLE956x` SBC driver (TLE9563 CAN/SWK & TLE9564 LIN, async priority FIFO, CRC8-H2F, `SUP_STAT` debouncer) | `GateDrv_TLE956x` | `GateDrv/tle9563/TLE956x*.{c,h}` | **SIL** (Suites #2, #14, #16) / **RA4M1 HW** / **STM32G431 Build** |
| **6. GateDrv** | Discrete 6-MOSFET half-bridge reference adapter (zero SPI) | `GateDrv_Discrete` | `GateDrv/discrete/Discrete_GateDrv.{c,h}` | **SIL** (Suite #7) / **RA4M1 Build** / **STM32G431 Build** |
| **7. BSP** | Board pinout, shunt/VBUS calibration, and SBC/Discrete wiring for 3 targets | `Bsp_HostSim`, `Bsp_Ra4m1Tle9563`, `Bsp_NucleoG431` | `Bsp/Bsp_Board.h`, `Bsp/{host_sim,ra4m1_tle9563,stm32g431rb}/*` | **SIL** (HostSim) / **RA4M1 HW** / **STM32G431 Build** |
| **8. BSW** | Renesas RA4M1 standalone bare-metal BSW (48 MHz, GPT, ADC0, SysTick, async SPI1, SCI1, SWD) | `Bsw_Ra4m1` | `Bsw/ra4m1_fsp/{Ra4m1_BldcMtrDrv_Hal.c,Ra4m1_Main.c,Ra4m1_Startup.c,ra_gen/*}` | **RA4M1 HW** (live spin, 27.8 KB Flash / 1.46 KB RAM) |
| **8. BSW** | STMicroelectronics NUCLEO-G431RB standalone bare-metal BSW (170 MHz, CMSIS/LL, TIM1/2, ADC1, async SPI1, USART2, IWDG) | `Bsw_Stm32g431` | `Bsw/stm32g431rb/{Stm32g431_BldcMtrDrv_Hal.c,Stm32g431_Main.c,Stm32g431_Startup.c}` | **STM32G431 Build** (0 warnings, `.elf/.bin/.hex/.srec`) |
| **8. BSW** | Host SIL HAL + 6-MOSFET (`NVMFWS2D9N04XM`) & Maxon EC-i 40 `5 µs` plant model | `Bsw_HostSim` | `Bsw/host_sim/{HostSim_BldcMtrDrv_Hal.c,MotorPlant_Sim.c}` | **SIL** (All 16 suites + Studio) |
| **9. Tools** | 16-suite C99 SIL test harness & CTest integration | `Tests` | `Tests/test_bldcmtrdrv.c` | **SIL** (16/16 PASS) |
| **9. Tools** | 60 FPS SIL Studio server (`Float64Array` binary streaming, WebGL2 scope) + Win32 Job-Object desktop launcher | `Tools_SimServer` | `Tools/SimServer/{SimServer_Main.c,DesktopLauncher_Win32.c,web/*}`, `BldcMtrDrv_Studio.cmd` | **SIL** (Host Windows/POSIX) |
| **9. Tools** | Minimal target & SBC project exporter (`ra4m1`/`stm32g431`/`host_sim` × `tle9563`/`discrete`) | `Tools_Export` | `Tools/Export/{export_target.py,export_target.cmd}` | **SIL / Build Verified** |
| **9. Tools** | Offline Mermaid renderer + pure-Python obstacle-avoiding SVG curve router | `Tools_ArchRender` | `Tools/ArchRender/{render_arch.py,route_svg.py,edge_router.js,mermaid.min.js}` | **Verified** (`Docs/Arch/*.{html,png}`) |
| **9. Tools** | C-to-Mermaid Module Unit Design (MUD) flowchart generator & CDP PNG batch renderer | `Tools_MudGen` | `Tools/MudGen/generate_mud.py` | **Verified** (21 modules / 553 flowcharts in `Docs/MUD/`) |
| **9. Build** | Multi-target CMake build system + RA4M1/STM32G431 build & E2 Lite flash scripts | `CMake`, `Tools_Build` | `CMakeLists.txt`, `Tools/Build/{build_ra4m1.ps1,build_stm32g431.ps1,flash_e2lite.ps1,*.cmake}` | **SIL** / **RA4M1 HW** / **STM32G431 Build** |

---

## 4. Related Documentation

- **Master Requirements Index & Traceability Hub**: [`Docs/Requirements/README.md`](../Requirements/README.md)
- **Architecture Changelog & Diagrams**: [`Docs/Arch/architecture_changelog.md`](../Arch/architecture_changelog.md)
- **Module Unit Design (MUD) Flowcharts**: [`Docs/MUD/README.md`](../MUD/README.md)
- **TLE956x SBC Driver Requirements**: [`Docs/TLE9563_Driver_Requirements.md`](../TLE9563_Driver_Requirements.md)
- **RA4M1 Build & Flash Guide**: [`Docs/Build/RA4M1_Build_and_Flash_Guide.md`](../Build/RA4M1_Build_and_Flash_Guide.md)
