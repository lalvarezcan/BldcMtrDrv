# Software Requirements Specification — App/SpeedController (AUTOSAR SW-C)

## Document Control

| Attribute | Value |
| :--- | :--- |
| **Module** | `App/SpeedController` (Mechanical Speed PI Controller SW-C) |
| **AUTOSAR Layer** | Application Layer (`App/`) |
| **Source Files** | `App/SpeedController_Cfg.h`, `App/SpeedController.h`, `App/SpeedController.c` |
| **RTE Contract** | `Rte/Rte_SpeedController.h`, `Rte/Rte_Type.h` |
| **CMake Target** | `bldcmtrdrv_app` (static library) |
| **Scope** | Closed-loop mechanical speed regulation via pure-integer Q15/Q30 PI control, bumpless startup feedforward, conditional-integration anti-windup, and AUTOSAR Sender-Receiver communication |
| **Target Standard** | ISO/IEC 9899:1999 (ISO C99), AUTOSAR Classic Platform style, MISRA-C aligned |

---

## 1. Module Overview & Interface Summary

`App/SpeedController` is an isolated AUTOSAR Application Software Component (SW-C) executing at a nominal 5 ms (200 Hz) cyclic period. It regulates motor mechanical speed (`0 .. 8000 RPM`) by outputting a PWM duty-cycle command (`0 .. 1000` permille, 0.1% resolution) and rotation direction through the AUTOSAR Runtime Environment (`Rte/`).

### 1.1 AUTOSAR Ports & Runnables

| Interface Type | Port / Runnable Symbol | Direction / Cadence | Data Type / Range |
| :--- | :--- | :--- | :--- |
| **Required Port** | `RP_SpeedTarget` (`TargetRpm`, `Direction`) | Read (5 ms) | `uint16_t` `[0..8000]` RPM, `Rte_MotorDir_t` (`0U`/`1U`) |
| **Required Port** | `RP_MotorFeedback` (`SpeedRpm`, `State`, `FaultFlags`) | Read (5 ms) | `uint16_t` RPM, `Rte_MotorState_t` `[0..6]`, `uint16_t` bitmask |
| **Provided Port** | `PP_MotorCmd` (`DutyPermille`, `Direction`) | Write (Init, 5 ms) | `uint16_t` `[0..1000]` permille, `Rte_MotorDir_t` (`0U`/`1U`) |
| **Provided Port** | `PP_SpeedCtrlDiag` (`ErrorRpm`, `OutputDuty`, `Saturated`) | Write (Init, 5 ms) | `int16_t` RPM, `uint16_t` `[0..1000]`, `uint8_t` (`0U`/`1U`) |
| **Init Runnable** | `R_SpeedController_Init(void)` | Startup (once) | Called by `Rte_Start()` |
| **Cyclic Runnable** | `R_SpeedController_Cyclic_5ms(void)` | Periodic (5 ms) | Called by `Rte_Task_5ms()` via `Os_Task_5ms()` |

### 1.2 Diagnostic & Calibration API (`App/SpeedController.h`)

- `SpeedController_SetGains(int32_t kp_q15, int32_t ki_ts_q15)`
- `SpeedController_Reset(void)`
- `SpeedController_GetState(SpeedController_State_t *p_out)`
- `SpeedController_ComputePiStep(SpeedController_State_t *p_state, uint16_t target_rpm, uint16_t meas_rpm, uint16_t duty_min, uint16_t duty_max)`

---

## 2. Functional Requirements (FR)

| ID | Title | Specification & Exact Values | Verification Method |
| :--- | :--- | :--- | :--- |
| **REQ-SC-FR-001** | Compile-Time Configuration Constants | `App/SpeedController_Cfg.h` shall define the following pure-integer compile-time macros: `SPEEDCTRL_MAX_RPM` (`8000U`), `SPEEDCTRL_DUTY_MIN` (`0U`), `SPEEDCTRL_DUTY_MAX` (`1000U`), `SPEEDCTRL_RUN_DUTY_MIN` (`20U`, 2.0%), `SPEEDCTRL_START_DUTY_MIN` (`200U`, 20.0%), `SPEEDCTRL_START_DUTY_MAX` (`250U`, 25.0%), and `SPEEDCTRL_SAMPLE_PERIOD_MS` (`5U`). Default Q15 PI gains `SPEEDCTRL_KP_Q15_DEFAULT` (`68813`, representing $2.10 \times 32768$) and `SPEEDCTRL_KI_TS_Q15_DEFAULT` (`1573`, representing $9.6\text{ s}^{-1} \times 0.005\text{ s} \times 32768$) shall be guarded with `#ifndef` so they can be overridden via compiler `-D` flags. | Inspection / Unit |
| **REQ-SC-FR-002** | Pure-Integer Q15/Q30 Fixed-Point Scaling Helpers | `App/SpeedController.c` shall implement local pure-integer scaling helpers using `SC_Q15_SHIFT = 15U`, `SC_Q15_SCALE = 32768L`, and `SC_Q15_ROUND = 16384LL` with symmetric round-to-nearest away from zero:<br>- `SC_Q15Mul(a_q15, b_q15)`: widens product to `int64_t` and rounds by `±SC_Q15_ROUND` before shifting right by `15U`.<br>- `SC_RpmErrToQ15(err_rpm)`: computes `(err_rpm * 32768 ± (SPEEDCTRL_MAX_RPM / 2)) / SPEEDCTRL_MAX_RPM` in `int64_t`.<br>- `SC_DutyToQ15(duty_permille)`: clamps input to `SPEEDCTRL_DUTY_MAX` and computes `(d * 32768 + 500) / 1000` in `uint64_t`.<br>- `SC_Q15ToDuty(u_q15)`: clamps `u_q15 <= 0` to `SPEEDCTRL_DUTY_MIN`, `u_q15 >= 32768` to `SPEEDCTRL_DUTY_MAX`, and scales intermediate values via `((u_q15 * 1000 + 16384) >> 15)` clamped to `SPEEDCTRL_DUTY_MAX`.<br>- `SC_Q30ToQ15(val_q30)`: rounds `val_q30` by `±SC_Q15_ROUND` before shifting right by `15U`. | Unit |
| **REQ-SC-FR-003** | PI Step Input Validation & Clamping | `SpeedController_ComputePiStep()` shall return `SPEEDCTRL_DUTY_MIN` (`0U`) immediately if `p_state == NULL`. Otherwise, it shall clamp `duty_max` to `SPEEDCTRL_DUTY_MAX` (`1000U`), clamp `duty_min` to `duty_max` if `duty_min > duty_max`, and clamp both `target_rpm` and `meas_rpm` to `[0 .. SPEEDCTRL_MAX_RPM]` (`8000U`) prior to error computation. | Unit |
| **REQ-SC-FR-004** | Discrete Q15 PI Control Law & Sub-LSB Q30 Integrator | `SpeedController_ComputePiStep()` shall compute:<br>1. `err_rpm = clamped_target - clamped_meas`<br>2. `err_q15 = SC_RpmErrToQ15(err_rpm)`<br>3. `p_term_q15 = SC_Q15Mul(p_state->kp_q15, err_q15)`<br>4. `delta_i_q30 = (int64_t)p_state->ki_ts_q15 * (int64_t)err_q15`<br>5. `i_cand_q30 = p_state->i_acc_q30 + delta_i_q30`<br>6. `i_cand_q15 = SC_Q30ToQ15(i_cand_q30)`<br>7. `u_unsat_q15 = p_term_q15 + i_cand_q15`<br>Maintaining the integrator accumulator in `int64_t` Q30 format shall eliminate steady-state quantization deadzone down to a 1 RPM error. | Unit / SIL |
| **REQ-SC-FR-005** | Output Saturation & Conditional-Integration Anti-Windup | `SpeedController_ComputePiStep()` shall convert `[duty_min, duty_max]` to `[u_min_q15, u_max_q15]` via `SC_DutyToQ15()` and apply conditional-integration anti-windup:<br>- If `u_unsat_q15 > u_max_q15`: clamp `u_sat_q15 = u_max_q15`, set `sat_flag = 1U`, and update `p_state->i_acc_q30 = i_cand_q30` **only if** `err_q15 < 0`.<br>- Else if `u_unsat_q15 < u_min_q15`: clamp `u_sat_q15 = u_min_q15`, set `sat_flag = 1U`, and update `p_state->i_acc_q30 = i_cand_q30` **only if** `err_q15 > 0`.<br>- Else: set `u_sat_q15 = u_unsat_q15`, `sat_flag = 0U`, and commit `p_state->i_acc_q30 = i_cand_q30`. | Unit / SIL |
| **REQ-SC-FR-006** | Q30 Integrator Hard Clamping & Diagnostic State Persistence | After conditional integration, `SpeedController_ComputePiStep()` shall hard-clamp `p_state->i_acc_q30` to `[((int64_t)u_min_q15) << 15, ((int64_t)u_max_q15) << 15]`. It shall then update `p_state->last_error_rpm`, `p_state->last_error_q15`, `p_state->saturated`, and `p_state->out_duty_permille = SC_Q15ToDuty(u_sat_q15)`, returning `p_state->out_duty_permille`. | Unit |
| **REQ-SC-FR-007** | Runtime Gain Calibration (`SpeedController_SetGains`) | `SpeedController_SetGains(kp_q15, ki_ts_q15)` shall update `g_speed_ctrl.kp_q15` and `g_speed_ctrl.ki_ts_q15`. Negative input values for either gain shall be clamped to `0`. | Unit |
| **REQ-SC-FR-008** | State Reset (`SpeedController_Reset`) | `SpeedController_Reset()` shall reset `i_acc_q30 = 0`, `last_error_q15 = 0`, `last_error_rpm = 0`, `out_duty_permille = SPEEDCTRL_DUTY_MIN`, and `saturated = 0U` on `g_speed_ctrl`, while preserving configured gains (`kp_q15`, `ki_ts_q15`) and the `initialized` flag. | Unit |
| **REQ-SC-FR-009** | Diagnostic State Snapshot (`SpeedController_GetState`) | `SpeedController_GetState(p_out)` shall copy the entire `g_speed_ctrl` (`SpeedController_State_t`) structure to `*p_out` when `p_out != NULL`, and perform a safe no-op when `p_out == NULL`. | Unit |
| **REQ-SC-FR-010** | AUTOSAR Init Runnable (`R_SpeedController_Init`) | `R_SpeedController_Init()` shall load `SPEEDCTRL_KP_Q15_DEFAULT` and `SPEEDCTRL_KI_TS_Q15_DEFAULT`, set `g_speed_ctrl.initialized = 1U`, call `SpeedController_Reset()`, and publish safe initial values to all Provided Ports: `PP_MotorCmd_DutyPermille(0U)`, `PP_MotorCmd_Direction(RTE_MOTOR_DIR_FORWARD)`, `PP_SpeedCtrlDiag_ErrorRpm(0)`, `PP_SpeedCtrlDiag_OutputDuty(0U)`, and `PP_SpeedCtrlDiag_Saturated(0U)`. | Unit / SIL |
| **REQ-SC-FR-011** | Cyclic Lazy-Init Safeguard & RTE Input Acquisition | `R_SpeedController_Cyclic_5ms()` shall invoke `R_SpeedController_Init()` if `g_speed_ctrl.initialized == 0U`. It shall then read `target_rpm`, `target_dir`, `meas_rpm`, and `motor_state` exclusively via `Rte_Read_RP_SpeedTarget_TargetRpm()`, `Rte_Read_RP_SpeedTarget_Direction()`, `Rte_Read_RP_MotorFeedback_SpeedRpm()`, and `Rte_Read_RP_MotorFeedback_State()`, clamping `target_rpm` to `SPEEDCTRL_MAX_RPM` (`8000U`). | Unit / SIL |
| **REQ-SC-FR-012** | Safe-Stop & Fault/Stall Reset Behavior | In `R_SpeedController_Cyclic_5ms()`, if `target_rpm == 0U`, `motor_state == RTE_MTR_STATE_STALL`, or `motor_state == RTE_MTR_STATE_FAULT`, the controller shall invoke `SpeedController_Reset()` and command `duty_cmd = SPEEDCTRL_DUTY_MIN` (`0U`). | SIL / HW |
| **REQ-SC-FR-013** | Bumpless Startup Feedforward & Integrator Preload | In `R_SpeedController_Cyclic_5ms()`, when `target_rpm > 0U` and `motor_state` is a non-fault, non-running startup state (`STANDSTILL`, `IPD`, `ALIGN`, or `OPEN_LOOP`), the controller shall compute a linear feedforward duty `ff_duty = (target_rpm * SPEEDCTRL_DUTY_MAX) / SPEEDCTRL_MAX_RPM`, clamp `ff_duty` to `[SPEEDCTRL_START_DUTY_MIN (200U) .. SPEEDCTRL_START_DUTY_MAX (250U)]`, preload `g_speed_ctrl.i_acc_q30 = ((int64_t)SC_DutyToQ15(ff_duty)) << 15` for bumpless transfer into `RUNNING`, update error diagnostics, clear `saturated = 0U`, and output `duty_cmd = ff_duty`. | SIL / HW |
| **REQ-SC-FR-014** | Closed-Loop Running Execution (`RTE_MTR_STATE_RUNNING`) | In `R_SpeedController_Cyclic_5ms()`, when `target_rpm > 0U` and `motor_state == RTE_MTR_STATE_RUNNING`, the controller shall execute `SpeedController_ComputePiStep(&g_speed_ctrl, target_rpm, meas_rpm, SPEEDCTRL_RUN_DUTY_MIN, SPEEDCTRL_DUTY_MAX)` with lower duty bound `20U` (2.0%) so deceleration transients remain above the motor FSM stop threshold and do not prematurely trigger `STANDSTILL`. | SIL / HW |
| **REQ-SC-FR-015** | Cyclic RTE Provided Port Publication | At the conclusion of every `R_SpeedController_Cyclic_5ms()` execution, the controller shall publish `target_dir` to `PP_MotorCmd_Direction`, `duty_cmd` to `PP_MotorCmd_DutyPermille`, `g_speed_ctrl.last_error_rpm` to `PP_SpeedCtrlDiag_ErrorRpm`, `duty_cmd` to `PP_SpeedCtrlDiag_OutputDuty`, and `g_speed_ctrl.saturated` to `PP_SpeedCtrlDiag_Saturated`. | Unit / SIL |

---

## 3. Non-Functional Requirements (NFR)

| ID | Category | Requirement Specification | Verification Method |
| :--- | :--- | :--- | :--- |
| **REQ-SC-NFR-001** | Zero Floating-Point | `App/SpeedController` shall contain zero `float` or `double` variables, literals, or math library calls. All arithmetic shall use ISO C99 fixed-width integer types (`int16_t`, `uint16_t`, `int32_t`, `uint32_t`, `int64_t`, `uint64_t`). | Inspection / Build |
| **REQ-SC-NFR-002** | Architectural Isolation | `App/SpeedController` shall have zero direct `#include` or link dependencies on `CplxDrv/`, `Bsp/`, `Bsw/`, or `Os/`. In `CMakeLists.txt`, the `bldcmtrdrv_app` static library target shall expose ONLY `${CMAKE_CURRENT_SOURCE_DIR}/App` and `${CMAKE_CURRENT_SOURCE_DIR}/Rte` as include directories, enforcing compile-time AUTOSAR layer isolation. | Inspection / Build |
| **REQ-SC-NFR-003** | Real-Time Determinism | `R_SpeedController_Cyclic_5ms()` and `SpeedController_ComputePiStep()` shall execute in constant $O(1)$ time with zero unbounded loops, zero recursion, zero blocking calls, and deterministic 5 ms (200 Hz) execution cadence. | Inspection / SIL |
| **REQ-SC-NFR-004** | ISO C99 & MISRA-C Alignment | All `App/SpeedController` sources shall compile cleanly under strict ISO C99 (`CMAKE_C_STANDARD 99`, `CMAKE_C_EXTENSIONS OFF`) with `-Wall -Wextra -Werror -Wpedantic`, zero warnings, explicit width conversions, and NULL-pointer guards on all pointer-accepting APIs. | Build / Inspection |
| **REQ-SC-NFR-005** | Static Memory Footprint | `App/SpeedController` shall use zero dynamic memory allocation (`malloc`/`free` prohibited). Persistent state shall be bounded to a single static `SpeedController_State_t g_speed_ctrl` instance (32 bytes on 32-bit/64-bit aligned targets). | Inspection |
| **REQ-SC-NFR-006** | Closed-Loop Regulation Accuracy | When integrated in the full AUTOSAR SIL stack with the Maxon EC-i 40 plant (`18 V`, `0.01 N·m` load), the controller shall achieve steady-state speed tracking within `±150 RPM` across step targets `3000 -> 5000 -> 2000 RPM` without dropping out of `RTE_MTR_STATE_RUNNING`, and coast cleanly to `RTE_MTR_STATE_STANDSTILL` with `0U` duty when commanded to `0 RPM`. | SIL |
| **REQ-SC-NFR-007** | Pure-Function Testability | `SpeedController_ComputePiStep()` shall be deterministic and free of side effects on global state or RTE buffers, operating exclusively on the caller-supplied `p_state` pointer. | Unit / Inspection |

---

## 4. Verification & Design Traceability

### 4.1 Test Suite Traceability (`Tests/test_bldcmtrdrv.c`)

| Test Suite | Covered Requirements |
| :--- | :--- |
| `test_speed_controller_q15_pi_and_rte` (Part a — Pure Q15 PI Unit & Anti-Windup) | `REQ-SC-FR-001`, `REQ-SC-FR-002`, `REQ-SC-FR-003`, `REQ-SC-FR-004`, `REQ-SC-FR-005`, `REQ-SC-FR-006`, `REQ-SC-NFR-001`, `REQ-SC-NFR-007` |
| `test_speed_controller_q15_pi_and_rte` (Part b — Full AUTOSAR Closed-Loop SIL) | `REQ-SC-FR-010`, `REQ-SC-FR-011`, `REQ-SC-FR-012`, `REQ-SC-FR-013`, `REQ-SC-FR-014`, `REQ-SC-FR-015`, `REQ-SC-NFR-003`, `REQ-SC-NFR-006` |
| CMake `bldcmtrdrv_app` strict build (`-Wall -Wextra -Werror -Wpedantic`) | `REQ-SC-NFR-001`, `REQ-SC-NFR-002`, `REQ-SC-NFR-004`, `REQ-SC-NFR-005` |

### 4.2 Detailed Design Flowchart Traceability (`Docs/MUD/App_SpeedController/`)

| Function / Runnable | MUD Flowchart | Covered Requirements |
| :--- | :--- | :--- |
| `SC_Q15Mul` | `Docs/MUD/App_SpeedController/SC_Q15Mul.mmd` | `REQ-SC-FR-002`, `REQ-SC-NFR-001` |
| `SC_RpmErrToQ15` | `Docs/MUD/App_SpeedController/SC_RpmErrToQ15.mmd` | `REQ-SC-FR-002`, `REQ-SC-NFR-001` |
| `SC_DutyToQ15` | `Docs/MUD/App_SpeedController/SC_DutyToQ15.mmd` | `REQ-SC-FR-002`, `REQ-SC-NFR-001` |
| `SC_Q15ToDuty` | `Docs/MUD/App_SpeedController/SC_Q15ToDuty.mmd` | `REQ-SC-FR-002`, `REQ-SC-NFR-001` |
| `SC_Q30ToQ15` | `Docs/MUD/App_SpeedController/SC_Q30ToQ15.mmd` | `REQ-SC-FR-002`, `REQ-SC-NFR-001` |
| `SpeedController_ComputePiStep` | `Docs/MUD/App_SpeedController/SpeedController_ComputePiStep.mmd` | `REQ-SC-FR-003` .. `REQ-SC-FR-006`, `REQ-SC-NFR-003`, `REQ-SC-NFR-007` |
| `SpeedController_SetGains` | `Docs/MUD/App_SpeedController/SpeedController_SetGains.mmd` | `REQ-SC-FR-007` |
| `SpeedController_Reset` | `Docs/MUD/App_SpeedController/SpeedController_Reset.mmd` | `REQ-SC-FR-008` |
| `SpeedController_GetState` | `Docs/MUD/App_SpeedController/SpeedController_GetState.mmd` | `REQ-SC-FR-009` |
| `R_SpeedController_Init` | `Docs/MUD/App_SpeedController/R_SpeedController_Init.mmd` | `REQ-SC-FR-010` |
| `R_SpeedController_Cyclic_5ms` | `Docs/MUD/App_SpeedController/R_SpeedController_Cyclic_5ms.mmd` | `REQ-SC-FR-011` .. `REQ-SC-FR-015` |
