# Software Requirements Specification — Rte (AUTOSAR Runtime Environment)

## Document Control

| Attribute | Value |
| :--- | :--- |
| **Module** | `Rte` (AUTOSAR Runtime Environment) |
| **AUTOSAR Layer** | Runtime Environment (`Rte/`) |
| **Source Files** | `Rte/Rte_Type.h`, `Rte/Rte.h`, `Rte/Rte_SpeedController.h`, `Rte/Rte_BldcMtrDrv.h`, `Rte/Rte.c` |
| **CMake Target** | Compiled into `bldcmtrdrv_port` when `BLDCMTRDRV_HAS_APP_RTE` is `TRUE` (`BLDCMTRDRV_AUTOSAR_RTE=1`) |
| **Scope** | Lifecycle management, OS-to-runnable task dispatching, IRQ-protected Sender-Receiver port buffering, Client-Server BSW service routing, and debugger live-watch target control |
| **Target Standard** | ISO/IEC 9899:1999 (ISO C99), AUTOSAR Classic Platform style, MISRA-C aligned |

---

## 1. Module Overview & Interface Summary

`Rte/` forms the communication and scheduling contract boundary mediating all data exchange between `App/SpeedController`, `CplxDrv/BldcMtrDrv`, `Os/`, and `Bsw/` HAL services.

### 1.1 Architectural Data Flow

- **OS -> RTE Dispatchers**: `Rte_FastStep()`, `Rte_Task_1ms()`, `Rte_Task_2ms()`, `Rte_Task_5ms()`, `Rte_Task_10ms()`.
- **System / Debugger -> RTE**: `Rte_SetSpeedTarget()`, `Rte_RequestClearFault()`, live-watch globals (`g_rte_target_rpm`, `g_rte_target_dir`, `g_rte_clear_fault`), and atomic snapshot getters (`Rte_GetSpeedTarget`, `Rte_GetMotorCmd`, `Rte_GetMotorFeedback`, `Rte_GetSpeedCtrlDiag`).
- **Sender-Receiver Channels**:
  - `RP_SpeedTarget` -> `App/SpeedController`
  - `PP_MotorCmd` (`App/SpeedController`) -> `RP_MotorCmd` (`CplxDrv/BldcMtrDrv`)
  - `PP_MotorFeedback` (`CplxDrv/BldcMtrDrv`) -> `RP_MotorFeedback` (`App/SpeedController`)
  - `PP_SpeedCtrlDiag` (`App/SpeedController`) -> System / Diagnostics
- **Client-Server Channel**:
  - `CS_BswWdog_Refresh` (`CplxDrv/BldcMtrDrv`) -> `BldcMtrDrv_Hal_Wdog_Refresh()` (`Bsw/`)

---

## 2. Functional Requirements (FR)

| ID | Title | Specification & Exact Values | Verification Method |
| :--- | :--- | :--- | :--- |
| **REQ-RTE-FR-001** | AUTOSAR Standard Return & Compiler Abstraction Macros | `Rte/Rte_Type.h` shall define `Std_ReturnType` (`typedef uint8_t`), status codes `E_OK` (`0x00U`), `E_NOT_OK` (`0x01U`), `RTE_E_OK` (`0x00U`), `RTE_E_INVALID` (`0x01U`), and flat-memory compiler abstraction macros `FUNC(rettype, memclass)`, `P2VAR(ptrtype, memclass, ptrclass)`, and `P2CONST(ptrtype, memclass, ptrclass)` guarded with `#ifndef`. | Inspection / Build |
| **REQ-RTE-FR-002** | Shared Port Data Types & Enumerations | `Rte/Rte_Type.h` shall define fixed-width Sender-Receiver data types:<br>- `Rte_MotorDir_t` (`uint8_t`): `RTE_MOTOR_DIR_FORWARD` (`0U`), `RTE_MOTOR_DIR_REVERSE` (`1U`).<br>- `Rte_MotorState_t` (`uint8_t`): `RTE_MTR_STATE_STANDSTILL` (`0U`), `RTE_MTR_STATE_IPD` (`1U`), `RTE_MTR_STATE_ALIGN` (`2U`), `RTE_MTR_STATE_OPEN_LOOP` (`3U`), `RTE_MTR_STATE_RUNNING` (`4U`), `RTE_MTR_STATE_STALL` (`5U`), `RTE_MTR_STATE_FAULT` (`6U`) mirroring `Mtr_State_t`.<br>- Structures: `Rte_SpeedTarget_t` (`target_rpm`, `direction`), `Rte_MotorCmd_t` (`duty_permille`, `direction`, `clear_fault`), `Rte_MotorFeedback_t` (`speed_rpm`, `current_mA`, `vbus_mV`, `state`, `fault_flags`), and `Rte_SpeedCtrlDiag_t` (`error_rpm`, `output_duty_permille`, `saturated`). | Inspection / Unit |
| **REQ-RTE-FR-003** | Atomic Buffer Initialization (`Rte_InitBuffers`) | `Rte_InitBuffers()` shall reset all live-watch globals and internal S-R buffers (`g_rte_target_rpm`, `g_rte_target_dir`, `g_rte_clear_fault`, `g_rte_motor_cmd`, `g_rte_motor_fb`, `g_rte_speed_diag`) to safe defaults (`0`, `RTE_MOTOR_DIR_FORWARD`, `RTE_MTR_STATE_STANDSTILL`) inside an IRQ critical section (`BldcMtrDrv_Hal_Irq_EnterCritical`/`ExitCritical`) without starting SW-C runnables. | Unit / SIL |
| **REQ-RTE-FR-004** | RTE Startup Sequence (`Rte_Start`) | `Rte_Start()` shall invoke `Rte_InitBuffers()`, then initialize the Complex Device Driver first via `R_BldcMtrDrv_Init()`, then initialize the Application SW-C via `R_SpeedController_Init()`, set `g_rte_started = 1U`, and return `RTE_E_OK`. | SIL / HW |
| **REQ-RTE-FR-005** | RTE Stop Sequence & Lifecycle Query (`Rte_Stop`, `Rte_IsStarted`) | `Rte_Stop()` shall enter an IRQ critical section, set `g_rte_started = 0U`, `g_rte_target_rpm = 0U`, and `g_rte_motor_cmd.duty_permille = 0U`, exit the critical section, and return `RTE_E_OK`. `Rte_IsStarted()` shall return `1U` when `Rte_Start()` has completed and `Rte_Stop()` has not been called, else `0U`. | Unit / SIL |
| **REQ-RTE-FR-006** | OS-to-RTE Task Dispatchers | `Rte/Rte.c` shall implement the following task dispatchers invoked by `Os/`:<br>- `Rte_FastStep()` -> `R_BldcMtrDrv_FastStep()` (50 us)<br>- `Rte_Task_1ms()` -> `R_BldcMtrDrv_Cyclic_1ms()` (1 ms)<br>- `Rte_Task_2ms()` -> reserved empty slot (2 ms)<br>- `Rte_Task_5ms()` -> `R_SpeedController_Cyclic_5ms()` (5 ms)<br>- `Rte_Task_10ms()` -> `R_BldcMtrDrv_Cyclic_10ms()` (10 ms) | SIL / HW |
| **REQ-RTE-FR-007** | Top-Level Stimulus APIs & Live-Watch Globals | `Rte/Rte.c` shall expose 32-bit aligned `volatile uint32_t` globals `g_rte_target_rpm`, `g_rte_target_dir`, and `g_rte_clear_fault`. `Rte_SetSpeedTarget(target_rpm, direction)` shall atomically update `g_rte_target_rpm` and normalize `g_rte_target_dir` (`!= 0U ? RTE_MOTOR_DIR_REVERSE : RTE_MOTOR_DIR_FORWARD`) as a coherent pair. `Rte_RequestClearFault(clear_fault)` shall atomically set `g_rte_clear_fault` to `1U` (non-zero) or `0U`. | Unit / SIL / HW |
| **REQ-RTE-FR-008** | Atomic System Snapshot Getters | `Rte_GetSpeedTarget()`, `Rte_GetMotorCmd()`, `Rte_GetMotorFeedback()`, and `Rte_GetSpeedCtrlDiag()` shall return safely without dereferencing if `p_out == NULL`, and otherwise copy a coherent snapshot of the corresponding RTE buffer inside an IRQ critical section. | Unit / SIL |
| **REQ-RTE-FR-009** | `App/SpeedController` Required Port Reads | `Rte/Rte.c` shall implement `Rte_Read_RP_SpeedTarget_TargetRpm()`, `Rte_Read_RP_SpeedTarget_Direction()`, `Rte_Read_RP_MotorFeedback_SpeedRpm()`, `Rte_Read_RP_MotorFeedback_State()`, and `Rte_Read_RP_MotorFeedback_FaultFlags()`. Each shall return `RTE_E_INVALID` if `p_data == NULL`, read the signal inside an IRQ critical section, and return `RTE_E_OK`. `TargetRpm` shall saturate `g_rte_target_rpm > 65535U` to `65535U` prior to narrowing to `uint16_t`; `Direction` shall normalize non-zero values to `RTE_MOTOR_DIR_REVERSE`. | Unit / SIL |
| **REQ-RTE-FR-010** | `App/SpeedController` Provided Port Writes | `Rte/Rte.c` shall implement `Rte_Write_PP_MotorCmd_DutyPermille()`, `Rte_Write_PP_MotorCmd_Direction()`, `Rte_Write_PP_SpeedCtrlDiag_ErrorRpm()`, `Rte_Write_PP_SpeedCtrlDiag_OutputDuty()`, and `Rte_Write_PP_SpeedCtrlDiag_Saturated()`. Each shall update its target field inside an IRQ critical section and return `RTE_E_OK`. | Unit / SIL |
| **REQ-RTE-FR-011** | `CplxDrv/BldcMtrDrv` Required Port Reads | `Rte/Rte.c` shall implement `Rte_Read_RP_MotorCmd_DutyPermille()` and `Rte_Read_RP_MotorCmd_Direction()`, returning `RTE_E_INVALID` if `p_data == NULL`, reading the buffered `g_rte_motor_cmd` field inside an IRQ critical section, and returning `RTE_E_OK`. | Unit / SIL |
| **REQ-RTE-FR-012** | Atomic One-Shot Fault-Clear Consumption | `Rte_Read_RP_MotorCmd_ClearFault(uint8_t *p_data)` shall return `RTE_E_INVALID` if `p_data == NULL`. Inside an IRQ critical section, if `g_rte_clear_fault != 0U`, it shall set `*p_data = 1U` and atomically clear `g_rte_clear_fault = 0U`; otherwise it shall set `*p_data = 0U`. It shall return `RTE_E_OK`. | Unit / SIL |
| **REQ-RTE-FR-013** | `CplxDrv/BldcMtrDrv` Provided Port Writes | `Rte/Rte.c` shall implement `Rte_Write_PP_MotorFeedback_SpeedRpm()`, `Rte_Write_PP_MotorFeedback_CurrentMa()`, `Rte_Write_PP_MotorFeedback_VbusMv()`, `Rte_Write_PP_MotorFeedback_State()`, and `Rte_Write_PP_MotorFeedback_FaultFlags()`. Each shall write its `g_rte_motor_fb` field inside an IRQ critical section and return `RTE_E_OK`. | Unit / SIL |
| **REQ-RTE-FR-014** | BSW Watchdog Client-Server Port | `Rte_Call_CS_BswWdog_Refresh()` shall invoke `BldcMtrDrv_Hal_Wdog_Refresh()` and return `RTE_E_OK`. | Unit / SIL / HW |

---

## 3. Non-Functional Requirements (NFR)

| ID | Category | Requirement Specification | Verification Method |
| :--- | :--- | :--- | :--- |
| **REQ-RTE-NFR-001** | Concurrency & IRQ Safety | Every read/write to multi-byte S-R buffers (`g_rte_motor_cmd`, `g_rte_motor_fb`, `g_rte_speed_diag`) and paired target signals (`g_rte_target_rpm`, `g_rte_target_dir`, `g_rte_clear_fault`) shall be wrapped in an AUTOSAR Exclusive Area using `BldcMtrDrv_Hal_Irq_EnterCritical()` / `BldcMtrDrv_Hal_Irq_ExitCritical()` to prevent torn reads/writes across 1 ms / 5 ms / 10 ms tasks and ISRs. | Inspection / SIL |
| **REQ-RTE-NFR-002** | Debugger Live-Watch Coherence | Top-level target globals (`g_rte_target_rpm`, `g_rte_target_dir`, `g_rte_clear_fault`) shall be typed as 32-bit aligned `volatile uint32_t` to avoid 1-byte SWD read-modify-write races and ensure decimal display in e2 studio / GDB Expressions. | Inspection / HW |
| **REQ-RTE-NFR-003** | Component Contract Isolation | `Rte/Rte_SpeedController.h` and `Rte/Rte_BldcMtrDrv.h` shall include ONLY `Rte_Type.h` and declare strictly the ports and runnables belonging to their respective component, preventing cross-layer header leakage. | Inspection / Build |
| **REQ-RTE-NFR-004** | Real-Time Determinism | All RTE port accessors, lifecycle APIs, and dispatchers shall execute in bounded $O(1)$ time with zero loops, zero blocking waits, and zero dynamic memory allocation. | Inspection |
| **REQ-RTE-NFR-005** | Zero Floating-Point & ISO C99 Compliance | `Rte/` shall contain zero floating-point types or operations and shall compile cleanly under ISO C99 (`CMAKE_C_STANDARD 99`, `CMAKE_C_EXTENSIONS OFF`) with `-Wall -Wextra -Werror -Wpedantic` on the host build. | Build / Inspection |
| **REQ-RTE-NFR-006** | Static Memory Footprint | `Rte/Rte.c` shall allocate zero heap memory; internal state shall be limited to `g_rte_motor_cmd`, `g_rte_motor_fb`, `g_rte_speed_diag`, `g_rte_started`, and the three `volatile uint32_t` live-watch globals. | Inspection |

---

## 4. Verification & Design Traceability

### 4.1 Test Suite Traceability (`Tests/test_bldcmtrdrv.c`)

| Test Suite | Covered Requirements |
| :--- | :--- |
| `test_speed_controller_q15_pi_and_rte` (Part b — Full AUTOSAR Closed-Loop SIL) | `REQ-RTE-FR-003` .. `REQ-RTE-FR-014`, `REQ-RTE-NFR-001`, `REQ-RTE-NFR-004` |
| `test_protections_discrete_telemetry_autosar` (Part 7c — AUTOSAR runnables & watchdog) | `REQ-RTE-FR-014` |
| `test_os_periodic_scheduler` (OS -> RTE task dispatch verification) | `REQ-RTE-FR-006` |
| CMake `bldcmtrdrv_port` / `bldcmtrdrv_app` build | `REQ-RTE-FR-001`, `REQ-RTE-FR-002`, `REQ-RTE-NFR-003`, `REQ-RTE-NFR-005`, `REQ-RTE-NFR-006` |

### 4.2 Detailed Design Flowchart Traceability (`Docs/MUD/Rte/`)

| Function Group | MUD Flowcharts | Covered Requirements |
| :--- | :--- | :--- |
| Lifecycle | `Rte_InitBuffers.mmd`, `Rte_Start.mmd`, `Rte_Stop.mmd`, `Rte_IsStarted.mmd` | `REQ-RTE-FR-003` .. `REQ-RTE-FR-005` |
| OS Task Dispatchers | `Rte_FastStep.mmd`, `Rte_Task_1ms.mmd`, `Rte_Task_2ms.mmd`, `Rte_Task_5ms.mmd`, `Rte_Task_10ms.mmd` | `REQ-RTE-FR-006` |
| System / Debugger Helpers | `Rte_SetSpeedTarget.mmd`, `Rte_RequestClearFault.mmd`, `Rte_GetSpeedTarget.mmd`, `Rte_GetMotorCmd.mmd`, `Rte_GetMotorFeedback.mmd`, `Rte_GetSpeedCtrlDiag.mmd` | `REQ-RTE-FR-007`, `REQ-RTE-FR-008` |
| App/SpeedController S-R Ports | `Rte_Read_RP_SpeedTarget_*.mmd`, `Rte_Read_RP_MotorFeedback_*.mmd`, `Rte_Write_PP_MotorCmd_*.mmd`, `Rte_Write_PP_SpeedCtrlDiag_*.mmd` | `REQ-RTE-FR-009`, `REQ-RTE-FR-010` |
| CplxDrv/BldcMtrDrv S-R & C-S Ports | `Rte_Read_RP_MotorCmd_*.mmd`, `Rte_Write_PP_MotorFeedback_*.mmd`, `Rte_Call_CS_BswWdog_Refresh.mmd` | `REQ-RTE-FR-011` .. `REQ-RTE-FR-014` |
