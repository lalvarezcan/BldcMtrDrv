# Software Requirements Specification — CplxDrv/BldcMtrDrv (AUTOSAR CDD Adapter)

## Document Control

| Attribute | Value |
| :--- | :--- |
| **Module** | `CplxDrv/BldcMtrDrv` (Driver Interaction Layer / AUTOSAR Complex Device Driver Adapter) |
| **AUTOSAR Layer** | Complex Device Driver (`CplxDrv/`) |
| **Source File** | `CplxDrv/BldcMtrDrv/BldcMtrDrv.c` |
| **RTE Contract** | `Rte/Rte_BldcMtrDrv.h`, `Rte/Rte_Type.h` (when `BLDCMTRDRV_AUTOSAR_RTE` is defined) |
| **CMake Target** | Compiled into `bldcmtrdrv_port` across `host_sim`, `ra4m1_fsp`, and `stm32g431rb` |
| **Scope** | Lifecycle orchestration of BSP, Motor FSM (`Mtr`), and UART Telemetry (`Telemetry`); RTE/live-watch command ingestion and feedback publication; fast 50 us SPI/IPD/open-loop stepping; 1 ms cyclic control, fault recovery, telemetry, and MCU watchdog refresh; 10 ms gate-driver and external SBC watchdog servicing |
| **Target Standard** | ISO/IEC 9899:1999 (ISO C99), AUTOSAR Classic Platform style, MISRA-C aligned |

---

## 1. Module Overview & Runnable Summary

`CplxDrv/BldcMtrDrv/BldcMtrDrv.c` is the Driver Interaction Layer (DIL) adapter sitting directly below the AUTOSAR RTE (or operating standalone when `BLDCMTRDRV_AUTOSAR_RTE` is undefined). It owns the singleton `Mtr_t g_motor` and `Telemetry_t g_telemetry` instances and exposes live-watch debugger globals for SWD triage.

### 1.1 AUTOSAR CDD Runnables

| Runnable | Cadence | Primary Responsibility |
| :--- | :---: | :--- |
| `R_BldcMtrDrv_Init(void)` | Startup (once) | Initializes BSP, UART Telemetry, and Motor/GateDrv FSM with SWD breadcrumb status |
| `R_BldcMtrDrv_FastStep(void)` | 50 us | Non-blocking gate-driver SPI drain, microsecond-accurate `Mtr_Step()`, peak current & pre-fault state latching |
| `R_BldcMtrDrv_Cyclic_1ms(void)` | 1 ms | Heartbeat, command ingestion (RTE/SWD), duty clamping, fault clear/auto-recovery, `Mtr_Step()`, live-watch & RTE feedback mirroring, UART telemetry, MCU watchdog refresh |
| `R_BldcMtrDrv_Cyclic_10ms(void)` | 10 ms | Gate-driver / SBC cyclic SPI service (`Mtr_ServiceGateDriver`) and external SBC watchdog refresh (`Mtr_ServiceWatchdog`) |
| `R_BldcMtrDrv_Cyclic(void)` | 10 ms (legacy alias) | Delegates directly to `R_BldcMtrDrv_Cyclic_10ms()` |

---

## 2. Functional Requirements (FR)

| ID | Title | Specification & Exact Values | Verification Method |
| :--- | :--- | :--- | :--- |
| **REQ-CDD-FR-001** | Singleton Instance Ownership & SWD Live-Watch Globals | `BldcMtrDrv.c` shall own static instances `Mtr_t g_motor` and `Telemetry_t g_telemetry`, and expose `volatile` live-watch globals for control (`g_cmd_duty_permille`, `g_cmd_direction`, `g_cmd_clear_fault`), runtime telemetry (`g_mon_speed_rpm`, `g_mon_current_mA`, `g_mon_vbus_mV`, `g_mon_state`, `g_mon_fault_flags`, `g_mon_heartbeat_1ms`, `g_mon_init_status`, `g_mon_peak_curr_mA`, `g_mon_prev_state`, `g_mon_sector`, `g_mon_zc_count`), and open-loop startup diagnostics (`g_mon_diag_offset_hist[6]`, `g_mon_diag_forced_steps`, `g_mon_diag_zc_steps`, `g_mon_diag_floating_rejects`, `g_mon_diag_polarity`). | Inspection / HW |
| **REQ-CDD-FR-002** | Ordered Initialization Sequence (`R_BldcMtrDrv_Init`) | `R_BldcMtrDrv_Init()` shall initialize hardware and core modules in strict order:<br>1. `Bsp_Init(&gatedrv, &initial_cal)` (abort if `!= HAL_OK`)<br>2. `Telemetry_Init(&g_telemetry, HAL_UART_PORT_TELEMETRY)`<br>3. `Mtr_Init(&g_motor, &gatedrv, &initial_cal)` (abort if `!= HAL_OK`) | Unit / SIL / HW |
| **REQ-CDD-FR-003** | Initialization Breadcrumbs & Failure Triage (`g_mon_init_status`) | `R_BldcMtrDrv_Init()` shall update `g_mon_init_status` at each milestone: `0x10U` (entry) -> `0x20U` (`Bsp_Init` OK) -> `0x30U` (before `Mtr_Init`) -> `1U` (full init succeeded). On `Bsp_Init` failure, it shall set `g_mon_init_status = 0xE1U` and return. On `Mtr_Init` failure, it shall set `g_mon_init_status = 0xE2U`, immediately snapshot `g_mon_state` and `g_mon_fault_flags` from `g_motor`, and return. | Unit / HW |
| **REQ-CDD-FR-004** | Sub-Millisecond Fast Step (`R_BldcMtrDrv_FastStep`) | `R_BldcMtrDrv_FastStep()` shall execute:<br>1. Non-blocking gate-driver SPI queue drain via `Mtr_ServiceGateDriver(&g_motor)`.<br>2. Motor FSM step via `Mtr_Step(&g_motor)` for microsecond IPD (150 us pulse) and open-loop commutation timing.<br>3. Update `g_mon_prev_state` whenever the active state is neither `MTR_STATE_FAULT` nor `MTR_STATE_STANDSTILL`.<br>4. Read `Mtr_GetMeasurements(&g_motor, &meas)` and latch `g_mon_peak_curr_mA = max(g_mon_peak_curr_mA, |meas.current_mA|)`. | SIL / HW |
| **REQ-CDD-FR-005** | 1 ms Heartbeat & Dual-Mode Command Ingestion | `R_BldcMtrDrv_Cyclic_1ms()` shall increment `g_mon_heartbeat_1ms`.<br>- When `BLDCMTRDRV_AUTOSAR_RTE` is defined: read `cmd_duty`, `cmd_dir_raw`, and `cmd_clear_fault` from `Rte_Read_RP_MotorCmd_DutyPermille()`, `Rte_Read_RP_MotorCmd_Direction()`, and `Rte_Read_RP_MotorCmd_ClearFault()`; mirror `cmd_duty` and `cmd_dir_raw` to `g_cmd_duty_permille` and `g_cmd_direction`; and logically OR any non-zero SWD live-watch `g_cmd_clear_fault` into `cmd_clear_fault` while clearing `g_cmd_clear_fault = 0U`.<br>- When standalone (non-RTE): consume `g_cmd_duty_permille`, `g_cmd_direction`, and one-shot `g_cmd_clear_fault` (clearing `g_cmd_clear_fault = 0U`). | Unit / SIL / HW |
| **REQ-CDD-FR-006** | Direction Normalization & PWM Duty Clamping | In `R_BldcMtrDrv_Cyclic_1ms()`, `cmd_dir_raw` shall be normalized to `CTN_DIR_REVERSE` (if `!= 0U`) or `CTN_DIR_FORWARD` (if `0U`). If `cmd_duty > HAL_PWM_DUTY_MAX` (`1000U`), both `cmd_duty` and `g_cmd_duty_permille` shall be clamped to `HAL_PWM_DUTY_MAX` before invoking `Mtr_SetCommand(&g_motor, cmd_duty, cmd_dir)`. | Unit / SIL |
| **REQ-CDD-FR-007** | Explicit Fault-Clear Handling | In `R_BldcMtrDrv_Cyclic_1ms()`, if `cmd_clear_fault != 0U`, the adapter shall reset `g_mon_peak_curr_mA = 0` and invoke `Mtr_ClearFault(&g_motor)`. | Unit / SIL / HW |
| **REQ-CDD-FR-008** | Automatic Fault Recovery Below Stop Threshold | In `R_BldcMtrDrv_Cyclic_1ms()`, if `cmd_duty < 20U` and `Mtr_GetState(&g_motor) == MTR_STATE_FAULT`, the adapter shall automatically reset `g_mon_peak_curr_mA = 0` and invoke `Mtr_ClearFault(&g_motor)`. | Unit / SIL / HW |
| **REQ-CDD-FR-009** | 1 ms Motor FSM Step & Live-Watch Telemetry Mirroring | `R_BldcMtrDrv_Cyclic_1ms()` shall invoke `Mtr_Step(&g_motor)`, update `g_mon_prev_state` (for non-`FAULT`/non-`STANDSTILL` states), latch `g_mon_peak_curr_mA`, and mirror `meas.speed_rpm`, `meas.current_mA`, `meas.vbus_mV`, `Mtr_GetState()`, `Mtr_GetFaultFlags()`, `meas.sector`, `meas.valid_zc_count`, and all fields of `Ctn_StartupDiag_t` (`sector_offset_hist[0..5]`, `forced_steps`, `zc_steps`, `floating_rejects`, `polarity`) into the corresponding `g_mon_*` globals. | SIL / HW |
| **REQ-CDD-FR-010** | AUTOSAR RTE Feedback Publication | When `BLDCMTRDRV_AUTOSAR_RTE` is defined, `R_BldcMtrDrv_Cyclic_1ms()` shall publish `meas.speed_rpm`, `meas.current_mA`, `meas.vbus_mV`, `g_mon_state`, and `g_mon_fault_flags` to `PP_MotorFeedback` via `Rte_Write_PP_MotorFeedback_*()`. | SIL |
| **REQ-CDD-FR-011** | Non-Blocking UART Telemetry Framing | `R_BldcMtrDrv_Cyclic_1ms()` shall invoke `Telemetry_SendAll(&g_telemetry, meas.speed_rpm, meas.current_mA, meas.vbus_mV, g_mon_state, Mtr_GetCommandDuty(&g_motor), g_mon_fault_flags, meas.sector)` once per 1 ms cycle, enqueuing 7 frames (51 bytes total) onto the UART TX ring buffer. | Unit / SIL / HW |
| **REQ-CDD-FR-012** | MCU Hardware Watchdog Refresh | At the end of every `R_BldcMtrDrv_Cyclic_1ms()` execution, the adapter shall refresh the MCU hardware watchdog via `Rte_Call_CS_BswWdog_Refresh()` when `BLDCMTRDRV_AUTOSAR_RTE` is defined, or directly via `BldcMtrDrv_Hal_Wdog_Refresh()` in standalone mode. | Unit / SIL / HW |
| **REQ-CDD-FR-013** | 10 ms Gate Driver & External SBC Watchdog Service | `R_BldcMtrDrv_Cyclic_10ms()` shall invoke `Mtr_ServiceGateDriver(&g_motor)` and `Mtr_ServiceWatchdog(&g_motor)` to service gate-driver SPI registers/diagnostics and the external SBC watchdog. Legacy alias `R_BldcMtrDrv_Cyclic()` shall delegate directly to `R_BldcMtrDrv_Cyclic_10ms()`. | Unit / SIL / HW |

---

## 3. Non-Functional Requirements (NFR)

| ID | Category | Requirement Specification | Verification Method |
| :--- | :--- | :--- | :--- |
| **REQ-CDD-NFR-001** | DIL Architectural Isolation | `CplxDrv/BldcMtrDrv/BldcMtrDrv.c` shall include ONLY `Bsp_Board.h`, `Mtr.h`, `Telemetry.h`, `BldcMtrDrv_Hal_wdog.h`, and (under `BLDCMTRDRV_AUTOSAR_RTE`) `Rte_BldcMtrDrv.h`. It shall contain zero direct MCU register accesses or SBC-specific headers (e.g. TLE956x or discrete driver headers). | Inspection / Build |
| **REQ-CDD-NFR-002** | Real-Time Determinism & Zero Busy-Wait | `R_BldcMtrDrv_FastStep()` shall perform strictly non-blocking SPI draining (zero busy-wait loops). `R_BldcMtrDrv_Cyclic_1ms()` and `R_BldcMtrDrv_Cyclic_10ms()` shall execute in bounded $O(1)$ time (only a fixed 6-element copy loop for `g_mon_diag_offset_hist[6]`). | Inspection / SIL |
| **REQ-CDD-NFR-003** | Zero Floating-Point | `BldcMtrDrv.c` shall contain zero `float` or `double` operations; all physical signals shall use integer units (RPM, mA, mV, permille). | Inspection / Build |
| **REQ-CDD-NFR-004** | Dual-Mode Build Compatibility | `BldcMtrDrv.c` shall compile and operate cleanly both with `BLDCMTRDRV_AUTOSAR_RTE=1` (full AUTOSAR stack) and without `BLDCMTRDRV_AUTOSAR_RTE` (standalone mode, supplying a local `#define FUNC(rettype, memclass) rettype` fallback). | Build / Unit |
| **REQ-CDD-NFR-005** | ISO C99 & Strict Compiler Compliance | `BldcMtrDrv.c` shall conform to ISO C99 (`CMAKE_C_STANDARD 99`, `CMAKE_C_EXTENSIONS OFF`) and compile with zero warnings under `-Wall -Wextra -Werror -Wpedantic` on the host build. | Build |
| **REQ-CDD-NFR-006** | Static Memory & Debugger Observability | `BldcMtrDrv.c` shall perform zero dynamic memory allocation (`malloc`/`free` prohibited). All live-watch monitor variables shall be qualified `volatile` so compiler optimizations never elide updates observed over SWD. | Inspection / HW |

---

## 4. Verification & Design Traceability

### 4.1 Test Suite Traceability (`Tests/test_bldcmtrdrv.c`)

| Test Suite | Covered Requirements |
| :--- | :--- |
| `test_protections_discrete_telemetry_autosar` (Part 7c — `R_BldcMtrDrv_Init`, `Cyclic_1ms`, `Cyclic`, watchdog & 51 B UART telemetry) | `REQ-CDD-FR-002`, `REQ-CDD-FR-011`, `REQ-CDD-FR-012`, `REQ-CDD-FR-013` |
| `test_os_periodic_scheduler` (1 ms & 10 ms cyclic dispatch + live TLE9563 SPI servicing) | `REQ-CDD-FR-005`, `REQ-CDD-FR-013`, `REQ-CDD-NFR-002` |
| `test_speed_controller_q15_pi_and_rte` (Part b — Full AUTOSAR closed-loop SIL: `R_BldcMtrDrv_Init`, `FastStep`, `Cyclic_1ms`, `Cyclic_10ms`) | `REQ-CDD-FR-001` .. `REQ-CDD-FR-013`, `REQ-CDD-NFR-001`, `REQ-CDD-NFR-002`, `REQ-CDD-NFR-004` |
| `test_stall_and_duty_lt_20_recovery` (Fault/stall recovery semantics below duty 20) | `REQ-CDD-FR-007`, `REQ-CDD-FR-008` |
| Multi-port CMake builds (`host_sim`, `ra4m1_fsp`, `stm32g431rb`) | `REQ-CDD-NFR-001`, `REQ-CDD-NFR-003`, `REQ-CDD-NFR-004`, `REQ-CDD-NFR-005`, `REQ-CDD-NFR-006` |

### 4.2 Detailed Design Flowchart Traceability (`Docs/MUD/CplxDrv_BldcMtrDrv/`)

| Runnable | MUD Flowchart | Covered Requirements |
| :--- | :--- | :--- |
| `R_BldcMtrDrv_Init` | `Docs/MUD/CplxDrv_BldcMtrDrv/R_BldcMtrDrv_Init.mmd` | `REQ-CDD-FR-002`, `REQ-CDD-FR-003` |
| `R_BldcMtrDrv_FastStep` | `Docs/MUD/CplxDrv_BldcMtrDrv/R_BldcMtrDrv_FastStep.mmd` | `REQ-CDD-FR-004`, `REQ-CDD-NFR-002` |
| `R_BldcMtrDrv_Cyclic_1ms` | `Docs/MUD/CplxDrv_BldcMtrDrv/R_BldcMtrDrv_Cyclic_1ms.mmd` | `REQ-CDD-FR-005` .. `REQ-CDD-FR-012` |
| `R_BldcMtrDrv_Cyclic_10ms` | `Docs/MUD/CplxDrv_BldcMtrDrv/R_BldcMtrDrv_Cyclic_10ms.mmd` | `REQ-CDD-FR-013` |
| `R_BldcMtrDrv_Cyclic` | `Docs/MUD/CplxDrv_BldcMtrDrv/R_BldcMtrDrv_Cyclic.mmd` | `REQ-CDD-FR-013` |
