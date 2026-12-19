# Core Motor State Machine (`Core/Mtr`) — Software Requirements Specification

| Field | Value |
|---|---|
| **Module** | `Core/Mtr` (Sensorless BLDC Motor Controller State Machine) |
| **Source Files** | `CplxDrv/BldcMtrDrv/Core/Mtr/Mtr.h`, `CplxDrv/BldcMtrDrv/Core/Mtr/Mtr.c`, `CplxDrv/BldcMtrDrv/Cfg/Motor_Cfg.h`, `CplxDrv/BldcMtrDrv/Cfg/Start_Cfg.h` |
| **Scope** | 7-state sensorless BLDC lifecycle FSM (States 0..6), initialization & POR CSA settling sequencing, electrical protection supervision (OV, UV, OC, external gate-driver INTN), coast-to-stop and direction-reversal handling, stall detection & automatic/manual recovery, runtime configuration (command, alignment, phase advance, PWM mode, CSA gain/direction), and gate-driver/watchdog delegation. |
| **Design Traceability** | `Docs/MUD/Core_Mtr/` (`Mtr_*.mmd`, `Mtr_*.png`), `Docs/MUD/CplxDrv_BldcMtrDrv/` |
| **Verification Traceability** | `Tests/test_bldcmtrdrv.c` |

---

## 1. Functional Requirements

### `REQ-MTR-FR-001`: Seven-State Sensorless BLDC Lifecycle Enumeration
- **Title**: Motor Controller State Encoding (`Mtr_State_t`)
- **Specification**: The `Core/Mtr` module shall define a 7-state finite state machine (`Mtr_State_t`) with exact numeric assignments:
  - `0` = `MTR_STATE_STANDSTILL` (stopped, power stage off)
  - `1` = `MTR_STATE_INDUCTANCE_SENSE` (IPD initial rotor sector detection)
  - `2` = `MTR_STATE_ALIGN` (forced alignment to fixed or pseudo-random sector)
  - `3` = `MTR_STATE_OPEN_LOOP` (open-loop startup ramp monitoring BEMF ZCs)
  - `4` = `MTR_STATE_RUNNING` (closed-loop BEMF ZC + Q15 phase-advance commutation)
  - `5` = `MTR_STATE_STALL` (loss of ZC sync or start timeout; auto-recovers on low duty)
  - `6` = `MTR_STATE_FAULT` (latched hardware or electrical fault; requires explicit clear)
- **Verification Method**: Inspection (`Mtr.h`), Unit Test (`test_ipd_success_skips_align`, `test_stall_and_duty_lt_20_recovery`, `test_protections_discrete_telemetry_autosar`).

### `REQ-MTR-FR-002`: Initialization Sequencing, CSA Settling, and Dependency Inversion
- **Title**: Safe Power-Up Initialization (`Mtr_Init`)
- **Specification**: `Mtr_Init(p_ctx, p_gatedrv, p_initial_cal)` shall:
  1. Return `HAL_ERR_PARAM` if `p_ctx`, `p_gatedrv`, `p_gatedrv->p_ops`, or `p_initial_cal` is `NULL`.
  2. Initialize default state fields: `state = MTR_STATE_STANDSTILL`, `cmd_duty = 0`, `cmd_dir = active_dir = CTN_DIR_FORWARD`, `align_mode = ALIGN_CFG_DEFAULT_MODE` (`ALIGN_CFG_MODE_FIXED`), `align_fixed_sector = ALIGN_CFG_FIXED_SECTOR` (`0`), `align.prng_state = 0x13579BDFUL`, `fault_flags = MTR_FAULT_NONE`, `isr_fault_pending = MTR_FAULT_NONE`.
  3. Stop the commutation countdown timer, force all PWM outputs off (`BldcMtrDrv_Hal_Pwm_AllOff`), set dead-time to `MOTOR_CFG_PWM_DEAD_TIME_NS` (`250 ns`), and set PWM mode to `MOTOR_CFG_DEFAULT_PWM_MODE` (`HAL_PWM_MODE_6PWM`).
  4. Initialize `Sense_Init(&p_ctx->sense, p_initial_cal)` and `Ctn_Init(&p_ctx->ctn, &p_ctx->sense, MOTOR_CFG_OC_THRESH_MA, Mtr_OnCtnFaultIsr, p_ctx)` (`MOTOR_CFG_OC_THRESH_MA = 15000 mA`). On failure, transition to `MTR_STATE_FAULT` and return the error status.
  5. Initialize the pluggable gate driver (`p_gatedrv->p_ops->init`) **before** registering the 16 kHz ADC EOC callback so power-on-reset CSA bias transitions cannot false-trip overcurrent. On failure, latch `MTR_FAULT_GATEDRV_INIT` (`1U << 3U`), enter `MTR_STATE_FAULT`, and return the error status.
  6. Wait `200000 ns` (`200 us`) via `BldcMtrDrv_Hal_Tmr_DelayNs(200000U)` for CSA output filter settling, then clear `isr_fault_pending`.
  7. Register all event-driven HAL callbacks (`BldcMtrDrv_Hal_Adc_RegisterEocCb`, `BldcMtrDrv_Hal_Gpio_RegisterZcCb` on `HAL_PIN_BEMF_XOR`, `BldcMtrDrv_Hal_Tmr_RegisterCommCb`, `BldcMtrDrv_Hal_Gpio_RegisterFaultCb` on `HAL_PIN_GATEDRV_FAULT`), enable the gate-driver fault IRQ (`BldcMtrDrv_Hal_Gpio_EnableFaultIrq`), and enter `MTR_STATE_STANDSTILL`.
- **Verification Method**: Unit Test (`test_ipd_success_skips_align`, `test_protections_discrete_telemetry_autosar`), Code Inspection (`Mtr.c`).

### `REQ-MTR-FR-003`: Deferred ISR Fault Draining in `Mtr_Step`
- **Title**: Atomic ISR Fault Consumption
- **Specification**: On every invocation of `Mtr_Step(p_ctx)` (returning immediately if `p_ctx == NULL`), the FSM shall atomically read and clear `p_ctx->isr_fault_pending`, and snapshot `cmd_duty` and `cmd_dir`, inside a single `BldcMtrDrv_Hal_Irq_EnterCritical()` / `ExitCritical()` section. If `pending_faults != MTR_FAULT_NONE`, `Mtr_Step` shall OR `pending_faults` into `p_ctx->fault_flags`, immediately disable the power stage and enter `MTR_STATE_FAULT`, and return without executing state transitions.
- **Verification Method**: Unit Test (`test_protections_discrete_telemetry_autosar`).

### `REQ-MTR-FR-004`: Power Stage Safe De-Energization Sequence
- **Title**: Ordered Bridge Shutdown (`Mtr_DisablePowerStage`)
- **Specification**: Whenever entering `MTR_STATE_STANDSTILL`, `MTR_STATE_STALL`, or `MTR_STATE_FAULT`, `Core/Mtr` shall disarm the bridge in strict order:
  1. `Ctn_SetCurrentLimit(&p_ctx->ctn, 0)` (prevent limiter from re-enabling PWM),
  2. `Ctn_SetClosedLoop(&p_ctx->ctn, 0U)`,
  3. `Ctn_SetZcMonitoring(&p_ctx->ctn, 0U)`,
  4. `BldcMtrDrv_Hal_Tmr_StopCommCountdown()`,
  5. `BldcMtrDrv_Hal_Pwm_AllOff()`,
  6. `p_ctx->gatedrv.p_ops->set_stage_enable(p_ctx->gatedrv.p_ctx, 0U)` (if non-NULL).
- **Verification Method**: Unit Test (`test_stall_and_duty_lt_20_recovery`, `test_protections_discrete_telemetry_autosar`), Inspection (`Mtr.c`).

### `REQ-MTR-FR-005`: Standstill-to-Startup Routing (`MTR_STATE_STANDSTILL`)
- **Title**: Start Trigger and Compile-Time Startup Path Selection
- **Specification**: In `MTR_STATE_STANDSTILL`, when `cmd_duty >= MOTOR_CFG_MIN_RUN_DUTY` (`20`, i.e., `2.0%`), the FSM shall latch `active_dir = cmd_dir` and transition according to `Start_Cfg.h`:
  - Default (`START_CFG_SKIP_IPD == 0U`): enable power stage, set `Ctn` direction, disable closed-loop/ZC/current-limit (`0` for exact IPD pulse duty), call `Ipd_Init`, and enter `MTR_STATE_INDUCTANCE_SENSE` (State 1).
  - If `START_CFG_SKIP_IPD != 0U` and `START_CFG_SKIP_ALIGN == 0U`: set direction and enter `MTR_STATE_ALIGN` (State 2) with power stage enabled and `ALIGN_CFG_CURRENT_LIMIT_MA` (`6000 mA`).
  - If `START_CFG_SKIP_IPD != 0U` and `START_CFG_SKIP_ALIGN != 0U`: enable power stage and enter `MTR_STATE_OPEN_LOOP` (State 3) starting at `ALIGN_CFG_FIXED_SECTOR` (`0`) with `START_CFG_CURRENT_LIMIT_MA` (`8000 mA`).
- **Verification Method**: Unit Test (`test_ipd_success_skips_align`, `test_ipd_fail_fallback_to_align_fixed_and_random`).

### `REQ-MTR-FR-006`: Inductance Sense and Forced Alignment Supervision
- **Title**: States 1 & 2 Progression and Fallback
- **Specification**:
  - In `MTR_STATE_INDUCTANCE_SENSE` (State 1): evaluate protections (`Mtr_CheckProtections`); abort to `MTR_STATE_STANDSTILL` if `cmd_duty < MOTOR_CFG_STALL_RESET_DUTY` (`20`). Step `Ipd_Step(&p_ctx->ipd, &sector)`:
    - On `IPD_RESULT_OK`: transition directly to `MTR_STATE_OPEN_LOOP` (State 3) with `sector`, skipping `MTR_STATE_ALIGN`.
    - On `IPD_RESULT_FAIL`: OR `MTR_FAULT_IPD_INCONCLUSIVE` (`1U << 2U`) into `fault_flags` and transition to `MTR_STATE_ALIGN` (State 2) with current limit `ALIGN_CFG_CURRENT_LIMIT_MA` (`6000 mA`).
  - In `MTR_STATE_ALIGN` (State 2): evaluate protections; abort to `MTR_STATE_STANDSTILL` if `cmd_duty < MOTOR_CFG_STALL_RESET_DUTY` (`20`). When `Align_Step(&p_ctx->align, &sector)` returns non-zero, transition to `MTR_STATE_OPEN_LOOP` (State 3) with `sector`.
- **Verification Method**: Unit Test (`test_ipd_success_skips_align`, `test_ipd_fail_fallback_to_align_fixed_and_random`).

### `REQ-MTR-FR-007`: Open-Loop Ramp Supervision and Timeout (`MTR_STATE_OPEN_LOOP`)
- **Title**: Open-Loop Timeout and Closed-Loop Handoff
- **Specification**: On entering `MTR_STATE_OPEN_LOOP` (State 3), `Core/Mtr` shall set `Ctn` direction to `active_dir`, disable closed-loop, set current limit to `START_CFG_CURRENT_LIMIT_MA` (`8000 mA`), call `Strt_Init(&p_ctx->strt, &p_ctx->ctn, initial_sector, p_ctx->active_dir)`, and record `open_loop_start_us = BldcMtrDrv_Hal_Tmr_GetUs()`. During State 3:
  1. Evaluate `Mtr_CheckProtections`; abort to `MTR_STATE_STANDSTILL` if `cmd_duty < MOTOR_CFG_STALL_RESET_DUTY` (`20`).
  2. If `(BldcMtrDrv_Hal_Tmr_GetUs() - p_ctx->open_loop_start_us) > (MOTOR_CFG_START_TIMEOUT_MS * 1000UL)` (`2000 ms` = `2,000,000 us`), enter `MTR_STATE_STALL` with `MTR_FAULT_START_TIMEOUT` (`1U << 8U`).
  3. When `Strt_Step(&p_ctx->strt)` returns non-zero, enter `MTR_STATE_RUNNING` (State 4) with current limit `MOTOR_CFG_RUN_CURRENT_LIMIT_MA` (`12000 mA`), initial duty `cmd_duty`, ZC monitoring enabled, closed-loop enabled, `stall_miss_counter = 0`, and `stall_last_check_us = BldcMtrDrv_Hal_Tmr_GetUs()`.
- **Verification Method**: Unit Test (`test_open_loop_to_running_and_q15_countdown`, `test_ra4m1_zc_sync_startup_and_polarity_diag`).

### `REQ-MTR-FR-008`: Running Supervision, Coast-to-Stop, and Direction Reversal (`MTR_STATE_RUNNING`)
- **Title**: Closed-Loop Running Control, Safe Coasting, and Reversal
- **Specification**: In `MTR_STATE_RUNNING` (State 4), after evaluating `Mtr_CheckProtections`:
  1. If `cmd_duty < MOTOR_CFG_STALL_RESET_DUTY` (`20`) OR `cmd_dir != p_ctx->active_dir`:
     - In `CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U`: transition immediately to `MTR_STATE_STANDSTILL`.
     - In standard mode (`CTN_CFG_LEGACY_XOR_LEVEL_MODE == 0U`): compute `coast_since_zc_us = BldcMtrDrv_Hal_Tmr_GetUs() - Ctn_GetLastZcUs(&p_ctx->ctn)`. If `meas.speed_rpm <= MOTOR_CFG_COAST_STOP_RPM` (`50 RPM`) OR `coast_since_zc_us >= 40000UL` (`40 ms`, corresponding to `< 35 RPM` on 7 pole pairs), transition to `MTR_STATE_STANDSTILL` (allowing clean restart in the new direction if `cmd_duty >= 20`); otherwise set duty to `0` (`Ctn_SetDuty(&p_ctx->ctn, 0U)`) to coast.
  2. Otherwise, propagate live duty via `Ctn_SetDuty(&p_ctx->ctn, cmd_duty)`.
- **Verification Method**: Unit Test (`test_closed_loop_sil_maxon_eci40`, `test_closed_loop_sil_reverse_and_reversal`).

### `REQ-MTR-FR-009`: Closed-Loop Stall Detection Watchdog
- **Title**: Missed-Sector Counter and Absolute ZC Timeout Stall Detection
- **Specification**: While in `MTR_STATE_RUNNING` with valid run command:
  1. If `Ctn_ConsumeZcSeen(&p_ctx->ctn)` returns non-zero, reset `stall_miss_counter = 0` and update `stall_last_check_us = BldcMtrDrv_Hal_Tmr_GetUs()`.
  2. Otherwise, read `last_zc_us = Ctn_GetLastZcUs(&p_ctx->ctn)` **before** reading `now_us = BldcMtrDrv_Hal_Tmr_GetUs()` to prevent unsigned underflow if a ZC ISR fires in between. Compute expected sector duration `exp_sec_us = (meas.sector_period_ticks * 1000000ULL) / tick_hz` (default `5000 us` if zero, floored to `1000 us`).
  3. Whenever `(now_us - stall_last_check_us) >= exp_sec_us`, advance `stall_last_check_us = now_us` and increment `stall_miss_counter` (saturating at `0xFFFFU`).
  4. If `stall_miss_counter >= MOTOR_CFG_STALL_MISS_COUNT` (`6`) OR `(now_us - last_zc_us) >= (MOTOR_CFG_STALL_TIMEOUT_MS * 1000UL)` (`250 ms`), transition to `MTR_STATE_STALL` with `MTR_FAULT_STALL` (`1U << 1U`).
- **Verification Method**: Unit Test (`test_stall_and_duty_lt_20_recovery`).

### `REQ-MTR-FR-010`: Automatic Stall Recovery (`MTR_STATE_STALL`)
- **Title**: Low-Duty Reset from Stall to Standstill
- **Specification**: In `MTR_STATE_STALL` (State 5), when `cmd_duty < MOTOR_CFG_STALL_RESET_DUTY` (`20`, i.e., `< 2.0%`), `Mtr_Step` shall clear only the recoverable stall/startup bits (`MTR_FAULT_STALL | MTR_FAULT_START_TIMEOUT | MTR_FAULT_IPD_INCONCLUSIVE`) from `fault_flags` and transition to `MTR_STATE_STANDSTILL` (State 0).
- **Verification Method**: Unit Test (`test_stall_and_duty_lt_20_recovery`).

### `REQ-MTR-FR-011`: Electrical Protection Supervision (`Mtr_CheckProtections`)
- **Title**: Over-Voltage, Under-Voltage, and Bidirectional Overcurrent Supervision
- **Specification**: During active states (`INDUCTANCE_SENSE`, `ALIGN`, `OPEN_LOOP`, `RUNNING`), `Mtr_CheckProtections` shall evaluate live measurements against `Motor_Cfg.h` thresholds and immediately latch the corresponding fault bit and enter `MTR_STATE_FAULT` upon violation:
  - `vbus_mV > MOTOR_CFG_VBUS_OV_THRESH_MV` (`26000 mV`) -> `MTR_FAULT_VBUS_OV` (`1U << 5U`).
  - `vbus_mV < MOTOR_CFG_VBUS_UV_THRESH_MV` (`12000 mV`) -> `MTR_FAULT_VBUS_UV` (`1U << 6U`).
  - `current_mA > MOTOR_CFG_OC_THRESH_MA` (`+15000 mA`) OR `current_mA < -MOTOR_CFG_OC_THRESH_MA` (`-15000 mA`) -> `MTR_FAULT_OVERCURRENT` (`1U << 0U`).
- **Verification Method**: Unit Test (`test_protections_discrete_telemetry_autosar`).

### `REQ-MTR-FR-012`: External Hardware Fault ISR (`Mtr_NotifyExternalFault`) and Software Fault Request (`Mtr_RequestFault`)
- **Title**: Immediate Bridge Shutoff on INTN / Software Fault
- **Specification**:
  - `Mtr_NotifyExternalFault(p_ctx)` shall be ISR-safe: it shall immediately call `BldcMtrDrv_Hal_Tmr_StopCommCountdown()` and `BldcMtrDrv_Hal_Pwm_AllOff()` (even if `p_ctx == NULL`), and if `p_ctx != NULL`, zero `ctn.closed_loop_en`, `ctn.startup_sync_en`, and `ctn.ilim_mA`, and OR `MTR_FAULT_GATEDRV_HW` (`1U << 4U`) into `p_ctx->isr_fault_pending`.
  - `Mtr_RequestFault(p_ctx, fault_flags)` shall OR `fault_flags` into `p_ctx->fault_flags` and immediately enter `MTR_STATE_FAULT`.
- **Verification Method**: Unit Test (`test_protections_discrete_telemetry_autosar`).

### `REQ-MTR-FR-013`: Explicit Latched Fault Recovery (`Mtr_ClearFault`)
- **Title**: Guarded Recovery from `MTR_STATE_FAULT`
- **Specification**: `Mtr_ClearFault(p_ctx)` shall:
  1. Return `HAL_ERR_PARAM` if `p_ctx == NULL`; return `HAL_OK` immediately if `p_ctx->state != MTR_STATE_FAULT`.
  2. Return `HAL_ERR_BUSY` if `Mtr_GetCommandDuty(p_ctx) >= MOTOR_CFG_STALL_RESET_DUTY` (`20`).
  3. Return `HAL_ERR_HW` if live `vbus_mV > MOTOR_CFG_VBUS_OV_THRESH_MV` (`26000 mV`) or `vbus_mV < MOTOR_CFG_VBUS_UV_THRESH_MV` (`12000 mV`).
  4. Invoke `p_ctx->gatedrv.p_ops->clear_faults` (if non-NULL) and propagate any non-`HAL_OK` error.
  5. Atomically clear `isr_fault_pending` and `fault_flags` to `MTR_FAULT_NONE` inside a critical section, transition to `MTR_STATE_STANDSTILL`, and return `HAL_OK`.
- **Verification Method**: Unit Test (`test_protections_discrete_telemetry_autosar`).

### `REQ-MTR-FR-014`: Runtime Command, Alignment, Phase Advance, PWM Mode, CSA, and Service APIs
- **Title**: Control, Configuration, and Gate-Driver Delegation Interfaces
- **Specification**:
  - `Mtr_SetCommand(p_ctx, duty_permille, dir)`: ignore if `p_ctx == NULL` or `dir == CTN_DIR_UNKNOWN`; clamp `duty_permille` to `HAL_PWM_DUTY_MAX` (`1000`); update `cmd_duty` and `cmd_dir` atomically inside a critical section.
  - `Mtr_SetAlignConfig(p_ctx, align_mode, fixed_sector)`: normalize `align_mode` to `ALIGN_CFG_MODE_RANDOM` or `ALIGN_CFG_MODE_FIXED`, and `fixed_sector` modulo `6`.
  - `Mtr_SetPhaseAdvanceDegX10(p_ctx, deg_x10)`: delegate to `Ctn_SetPhaseAdvanceDegX10` (`0..300`).
  - `Mtr_SetPwmMode(p_ctx, mode)`: return `HAL_ERR_BUSY` if `state != MTR_STATE_STANDSTILL`; otherwise update `BldcMtrDrv_Hal_Pwm_SetMode(mode)` and delegate to `gatedrv.p_ops->set_pwm_mode` if present.
  - `Mtr_SetCsaConfig(p_ctx, gain_vv, dir)`: return `HAL_ERR_UNSUPPORTED` if `set_csa_config` is NULL; otherwise update hardware via `gatedrv.p_ops->set_csa_config(..., &updated_cal)` and atomically apply `Sense_UpdateCal(&p_ctx->sense, &updated_cal)`.
  - `Mtr_ServiceGateDriver` / `Mtr_ServiceWatchdog`: return `HAL_ERR_PARAM` if `p_ctx` or `p_ops` is NULL, `HAL_OK` if the respective function pointer is NULL, otherwise return its call result.
  - Readout APIs: `Mtr_GetState` (returns `MTR_STATE_FAULT` on NULL), `Mtr_GetFaultFlags` (`0` on NULL), `Mtr_GetCommandDuty` (critical-section atomic read, `0` on NULL), `Mtr_GetMeasurements`, and `Mtr_GetStartupDiag`.
- **Verification Method**: Unit Test (`test_6pwm_3pwm_and_halfbridge_deadtime`, `test_sense_and_tle9563_spi`, `test_ra4m1_zc_sync_startup_and_polarity_diag`).

---

## 2. Non-Functional Requirements

### `REQ-MTR-NFR-001`: Zero MCU and SBC Dependencies
- **Specification**: `Mtr.h`, `Mtr.c`, `Motor_Cfg.h`, and `Start_Cfg.h` shall contain zero MCU vendor headers, zero register definitions, and zero SBC-specific symbols. All hardware access shall pass exclusively through `BldcMtrDrv_Hal_*.h` and `GateDrv_If_t`.
- **Verification Method**: Static Analysis / Build Inspection (host SIL compilation without MCU SDKs).

### `REQ-MTR-NFR-002`: Zero Floating-Point Arithmetic
- **Specification**: `Core/Mtr` shall not use `float`, `double`, or floating-point standard library routines. All timing, voltage, current, duty, and stall calculations shall use fixed-width integer arithmetic (`stdint.h`).
- **Verification Method**: Compiler Flags / Static Inspection (`-Wdouble-promotion`, symbol audit).

### `REQ-MTR-NFR-003`: Handle-Based Multi-Instance Reentrancy
- **Specification**: `Core/Mtr` shall store all runtime state inside the caller-allocated `Mtr_t` handle with zero file-scope mutable global variables, enabling multi-motor ECU instantiation and deterministic unit testing.
- **Verification Method**: Static Inspection (`Mtr.c`).

### `REQ-MTR-NFR-004`: ISR Determinism and Critical-Section Bounding
- **Specification**: ISR callbacks (`Mtr_OnCtnFaultIsr`, `Mtr_OnGpioFaultIsr`, `Mtr_NotifyExternalFault`) shall execute in O(1) bounded time with zero blocking waits or SPI/UART I/O. Critical sections in `Mtr_Step`, `Mtr_SetCommand`, `Mtr_GetCommandDuty`, and `Mtr_ClearFault` shall guard only scalar/flag updates.
- **Verification Method**: Code Review and Host SIL / Target Profiling.

### `REQ-MTR-NFR-005`: Strict ISO C99 Compliance
- **Specification**: `Core/Mtr` shall compile cleanly under ISO C99 (`-std=c99 -Wall -Wextra -Werror`) with zero warnings and explicit handling of `NULL` pointers and default `switch` cases (`default: Mtr_EnterFault(p_ctx)`).
- **Verification Method**: Automated Build (`gcc`/`clang`/`arm-none-eabi-gcc`).

---

## 3. Traceability Matrix

| Requirement ID | Implementation (`Core/Mtr` / `Cfg`) | MUD Design (`Docs/MUD/Core_Mtr/`) | Verification (`Tests/test_bldcmtrdrv.c`) |
|---|---|---|---|
| `REQ-MTR-FR-001` | `Mtr.h` (`Mtr_State_t`) | `Mtr_Step.mmd` | `test_ipd_success_skips_align`, `test_stall_and_duty_lt_20_recovery` |
| `REQ-MTR-FR-002` | `Mtr_Init`, `Motor_Cfg.h` | `Mtr_Init.mmd` | `test_ipd_success_skips_align`, `test_protections_discrete_telemetry_autosar` |
| `REQ-MTR-FR-003` | `Mtr_Step`, `Mtr_OnCtnFaultIsr` | `Mtr_Step.mmd`, `Mtr_OnCtnFaultIsr.mmd` | `test_protections_discrete_telemetry_autosar` |
| `REQ-MTR-FR-004` | `Mtr_DisablePowerStage` | `Mtr_DisablePowerStage.mmd` | `test_stall_and_duty_lt_20_recovery`, `test_protections_discrete_telemetry_autosar` |
| `REQ-MTR-FR-005` | `Mtr_Step` (State 0), `Start_Cfg.h` | `Mtr_Step.mmd`, `Mtr_EnterInductanceSense.mmd` | `test_ipd_success_skips_align`, `test_ipd_fail_fallback_to_align_fixed_and_random` |
| `REQ-MTR-FR-006` | `Mtr_Step` (States 1..2), `Mtr_EnterAlign` | `Mtr_Step.mmd`, `Mtr_EnterAlign.mmd` | `test_ipd_success_skips_align`, `test_ipd_fail_fallback_to_align_fixed_and_random` |
| `REQ-MTR-FR-007` | `Mtr_Step` (State 3), `Mtr_EnterOpenLoop`, `Mtr_EnterRunning` | `Mtr_EnterOpenLoop.mmd`, `Mtr_EnterRunning.mmd` | `test_open_loop_to_running_and_q15_countdown`, `test_ra4m1_zc_sync_startup_and_polarity_diag` |
| `REQ-MTR-FR-008` | `Mtr_Step` (State 4) | `Mtr_Step.mmd`, `Mtr_EnterStandstill.mmd` | `test_closed_loop_sil_maxon_eci40`, `test_closed_loop_sil_reverse_and_reversal` |
| `REQ-MTR-FR-009` | `Mtr_Step` (State 4 stall watchdog), `Mtr_EnterStall` | `Mtr_Step.mmd`, `Mtr_EnterStall.mmd` | `test_stall_and_duty_lt_20_recovery` |
| `REQ-MTR-FR-010` | `Mtr_Step` (State 5) | `Mtr_Step.mmd` | `test_stall_and_duty_lt_20_recovery` |
| `REQ-MTR-FR-011` | `Mtr_CheckProtections`, `Motor_Cfg.h` | `Mtr_CheckProtections.mmd` | `test_protections_discrete_telemetry_autosar` |
| `REQ-MTR-FR-012` | `Mtr_NotifyExternalFault`, `Mtr_RequestFault`, `Mtr_OnGpioFaultIsr` | `Mtr_NotifyExternalFault.mmd`, `Mtr_RequestFault.mmd` | `test_protections_discrete_telemetry_autosar` |
| `REQ-MTR-FR-013` | `Mtr_ClearFault` | `Mtr_ClearFault.mmd` | `test_protections_discrete_telemetry_autosar` |
| `REQ-MTR-FR-014` | `Mtr_SetCommand`, `Mtr_SetAlignConfig`, `Mtr_SetPhaseAdvanceDegX10`, `Mtr_SetPwmMode`, `Mtr_SetCsaConfig`, `Mtr_Service*`, `Mtr_Get*` | `Mtr_SetCommand.mmd`, `Mtr_SetPwmMode.mmd`, `Mtr_SetCsaConfig.mmd` | `test_6pwm_3pwm_and_halfbridge_deadtime`, `test_sense_and_tle9563_spi`, `test_ra4m1_zc_sync_startup_and_polarity_diag` |
| `REQ-MTR-NFR-001..005` | `Mtr.h`, `Mtr.c`, `Motor_Cfg.h`, `Start_Cfg.h` | `Docs/MUD/Core_Mtr/` | Host SIL build & full `test_bldcmtrdrv.c` suite |
