# Core Commutation Engine (`Core/Ctn`) — Software Requirements Specification

| Field | Value |
|---|---|
| **Module** | `Core/Ctn` (Sensorless 6-Step Trapezoidal Commutation, BEMF XOR Zero-Crossing Tracker, Q15 Phase-Advance Countdown, and 16 kHz Current Limiter) |
| **Source Files** | `CplxDrv/BldcMtrDrv/Core/Ctn/Ctn.h`, `CplxDrv/BldcMtrDrv/Core/Ctn/Ctn.c`, `CplxDrv/BldcMtrDrv/Cfg/Motor_Cfg.h`, `CplxDrv/BldcMtrDrv/Cfg/Start_Cfg.h` |
| **Scope** | 6-step half-bridge sector table, forward/reverse modulo-6 sector stepping, 1-pin HW XOR and 3-pin SW XOR BEMF zero-crossing validation, demagnetization blanking, Q15 IIR period filtering and RPM estimation, Q15 phase-advance commutation countdown with `-1/2 PWM` latency compensation, 16 kHz ADC EOC overcurrent trip and integral current limiter, IPD peak current capture, ZC-synchronized open-loop startup, comparator polarity diagnostics, and optional legacy XOR-level mode. |
| **Design Traceability** | `Docs/MUD/Core_Ctn/` (`Ctn_*.mmd`, `Ctn_*.png`) |
| **Verification Traceability** | `Tests/test_bldcmtrdrv.c` |

---

## 1. Functional Requirements

### `REQ-CTN-FR-001`: 6-Step Trapezoidal Half-Bridge Sector Table and Safe Switching Order
- **Title**: 6-Step Commutation Table (`k_Ctn_SectorTable`) and Shoot-Through-Safe Application
- **Specification**: `Core/Ctn` shall implement a 6-sector trapezoidal commutation table (`sector` in `0..5`):
  - Sector `0`: HS = Phase A (`HAL_HB_PWM`), LS = Phase B (`HAL_HB_LOW`), Off = Phase C (`HAL_HB_FLOAT`)
  - Sector `1`: HS = Phase A (`HAL_HB_PWM`), LS = Phase C (`HAL_HB_LOW`), Off = Phase B (`HAL_HB_FLOAT`)
  - Sector `2`: HS = Phase B (`HAL_HB_PWM`), LS = Phase C (`HAL_HB_LOW`), Off = Phase A (`HAL_HB_FLOAT`)
  - Sector `3`: HS = Phase B (`HAL_HB_PWM`), LS = Phase A (`HAL_HB_LOW`), Off = Phase C (`HAL_HB_FLOAT`)
  - Sector `4`: HS = Phase C (`HAL_HB_PWM`), LS = Phase A (`HAL_HB_LOW`), Off = Phase B (`HAL_HB_FLOAT`)
  - Sector `5`: HS = Phase C (`HAL_HB_PWM`), LS = Phase B (`HAL_HB_LOW`), Off = Phase A (`HAL_HB_FLOAT`)
  When applying a sector (`Ctn_ApplySector`), `Core/Ctn` shall clamp duty to `HAL_PWM_DUTY_MAX` (`1000`), ignore `sector >= 6`, and always command half-bridges in the strict order: (1) floating leg -> `HAL_HB_FLOAT` (`0`), (2) return leg -> `HAL_HB_LOW` (`0`), (3) active leg -> `HAL_HB_PWM` (`duty_permille`), preventing momentary short-braking or shoot-through.
- **Verification Method**: Unit Test (`test_6pwm_3pwm_and_halfbridge_deadtime`, `test_open_loop_to_running_and_q15_countdown`).

### `REQ-CTN-FR-002`: Modulo-6 Directional Sector Stepping
- **Title**: Underflow-Free Forward and Reverse Sector Advancement (`Ctn_AdvanceSectorAndApply`)
- **Specification**: When advancing a sector, `Core/Ctn` shall compute `next_sector = (sector + 1U) % 6U` for `CTN_DIR_FORWARD` and `next_sector = (sector + 5U) % 6U` for `CTN_DIR_REVERSE` (avoiding unsigned underflow), update `sector = next_sector`, stamp `last_comm_ticks = BldcMtrDrv_Hal_Tmr_GetTicks()`, increment wrapping `comm_count`, and apply `Ctn_ApplySector(next_sector, p_ctx->duty_out)`.
- **Verification Method**: Unit Test (`test_closed_loop_sil_maxon_eci40`, `test_closed_loop_sil_reverse_and_reversal`).

### `REQ-CTN-FR-003`: Initialization and Atomic Measurement Snapshots
- **Title**: Instance Initialization (`Ctn_Init`) and Atomic Readout (`Ctn_GetMeasurements`)
- **Specification**:
  - `Ctn_Init(p_ctx, p_sense, oc_thresh_mA, fault_cb, p_fault_ctx)` shall return `HAL_ERR_PARAM` if `p_ctx` or `p_sense` is `NULL`; otherwise reset all runtime fields, diagnostic histograms, and set `phase_adv_deg_x10 = MOTOR_CFG_PHASE_ADV_DEFAULT_DEG_X10` (`0`) and `delay_frac_q15 = Q15_CommDelayFracFromAdvDegX10(0)` (`16384`).
  - `Ctn_GetMeasurements(p_ctx, p_out)` shall copy `current_mA`, `vbus_mV`, `speed_rpm`, `sector`, `direction`, `sector_period_ticks`, `last_countdown_ticks`, and `valid_zc_count` atomically inside a critical section.
- **Verification Method**: Unit Test (`test_open_loop_to_running_and_q15_countdown`).

### `REQ-CTN-FR-004`: Phase-Advance Precomputation and Q15 Commutation Countdown
- **Title**: Electrical Phase Advance (`0.0..30.0 deg`) and Countdown Reload Calculation
- **Specification**:
  - `Ctn_SetPhaseAdvanceDegX10(p_ctx, deg_x10)` shall clamp `deg_x10` to `MOTOR_CFG_PHASE_ADV_MAX_DEG_X10` (`300`, i.e., `30.0 deg`), precompute `delay_frac_q15 = Q15_CommDelayFracFromAdvDegX10(deg_x10)` representing `(30.0 deg - phaseAdvance) / 60.0 deg` outside the critical section, and commit both fields atomically.
  - On every valid closed-loop ZC, `Core/Ctn` shall compute `countdown_ticks = Q15_MulU32(p_ctx->sector_period_ticks, p_ctx->delay_frac_q15)`.
  - If `countdown_ticks == 0U` (e.g., `30.0 deg` phase advance), `Core/Ctn` shall commutate immediately via `Ctn_AdvanceSectorAndApply(p_ctx)`; otherwise it shall arm `BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(countdown_ticks)`.
- **Verification Method**: Unit Test (`test_q15_math_and_phase_advance`, `test_open_loop_to_running_and_q15_countdown`).

### `REQ-CTN-FR-005`: Synchronous 16 kHz BEMF Sampling Latency Compensation (`-1/2 PWM`)
- **Title**: Half-PWM Period Latency Subtraction
- **Specification**: When `BldcMtrDrv_Hal_Gpio_GetBemfSampleMode() == HAL_BEMF_SAMPLE_PWM_16KHZ` (62.5 us PWM sampling period), both closed-loop (`Ctn_OnBemfZcIsr`) and ZC-synchronized startup (`Ctn_OnStartupZcEvent`) paths shall subtract mean sampling latency `half_pwm_ticks = tick_hz / 32000U` (`31.25 us`) from `countdown_ticks`, saturating at `0U`:
  `countdown_ticks = (countdown_ticks > half_pwm_ticks) ? (countdown_ticks - half_pwm_ticks) : 0U`.
- **Verification Method**: Unit Test (`test_pwm_16khz_bemf_sampling_mode`).

### `REQ-CTN-FR-006`: Post-Commutation Demagnetization Blanking Window
- **Title**: Adaptive Closed-Loop and Minimum Open-Loop Blanking with Edge Rollback
- **Specification**: In standard `Ctn_OnBemfZcIsr`, when `last_comm_ticks != 0U`:
  - Compute `min_blank_ticks = MOTOR_CFG_ZC_BLANKING_MIN_US * (tick_hz / 1000000U)` (`25 us`) and `max_blank_ticks = 300U * (tick_hz / 1000000U)` (`300 us`).
  - In closed-loop (`closed_loop_en != 0U`): compute `frac_blank_ticks = Q15_MulU32(sector_period_ticks, MOTOR_CFG_ZC_BLANKING_FRAC_Q15)` (`0.15` = `4915` Q15), then clamp `blank_ticks` to `[min_blank_ticks, max_blank_ticks]`.
  - In open-loop blind ramp (`closed_loop_en == 0U`): use `blank_ticks = min_blank_ticks` (`25 us`).
  - If `(timestamp_ticks - last_comm_ticks) < blank_ticks`, call `BldcMtrDrv_Hal_Gpio_RejectZcEdge()` and return without updating ZC state.
- **Verification Method**: Unit Test (`test_open_loop_to_running_and_q15_countdown`, `test_pwm_16khz_bemf_sampling_mode`).

### `REQ-CTN-FR-007`: 3-Pin SW XOR Sequence Validation, Missed-ZC Resync, and Quantized-Poll Guard
- **Title**: 3-Bit Comparator Code Validation (`HAL_BEMF_MODE_SW_XOR_3PIN`)
- **Specification**: In `HAL_BEMF_MODE_SW_XOR_3PIN` mode, `Core/Ctn` shall read `(cA << 2) | (cB << 1) | cC` from `HAL_PIN_BEMF_COMP_A/B/C`:
  1. Reject invalid codes `0` and `7` via `BldcMtrDrv_Hal_Gpio_RejectZcEdge()`.
  2. Validate code progression against `k_Ctn_NextCodeFwd` (`4->6->2->3->1->5->4`) and `k_Ctn_NextCodeRev` (`6->4->5->1->3->2->6`):
     - Wrong-direction step (`code == bad_next`): update `prev_comp_code`; in open-loop reset `valid_zc_count = 0`, `last_zc_ticks = 0`, `edge_locked = 0`; return.
     - Skipped step (`code != exp_next`): in open-loop reject and reset counters; in closed-loop set `step_exact = 2U` if `code == exp_skip1` (2-sector / 120 deg interval, halving `delta_ticks >>= 1U` for IIR update) else `step_exact = 0U`, and clear `edge_locked = 0U`.
  3. Enforce alternating edge polarity (`edge == expected_edge`) once `edge_locked != 0U`, flipping `expected_edge` on each accepted ZC.
  4. In closed-loop 3-pin mode, decode `zc_sec` from `k_Ctn_CompToZcSectorFwd/Rev[code]`. If `p_ctx->sector == exp_after_comm` (timer already commutated ahead of a quantized 16 kHz poll), stop the countdown timer and return without rolling the sector backwards. Otherwise, if `p_ctx->sector != zc_sec`, resync `p_ctx->sector = zc_sec` and apply `Ctn_ApplySector(zc_sec, p_ctx->duty)`.
- **Verification Method**: Unit Test (`test_sw_xor_3pin_mode_identical_behavior`, `test_closed_loop_sil_maxon_eci40`, `test_pwm_16khz_bemf_sampling_mode`).

### `REQ-CTN-FR-008`: Q15 IIR Sector Period Filtering and Mechanical RPM Computation
- **Title**: Smoothed 60-Degree Period and Integer RPM Estimation
- **Specification**:
  - On each valid ZC with `last_zc_ticks != 0U` and `step_exact != 0U`, compute `delta_ticks = timestamp_ticks - last_zc_ticks` (halved if `step_exact == 2U`). Seed `sector_period_ticks = delta_ticks` if previously zero; otherwise filter via `Q15_IirFilterU32(sector_period_ticks, delta_ticks, MOTOR_CFG_PERIOD_IIR_ALPHA_Q15)` (`alpha = 28672 = 0.875`).
  - Compute mechanical speed in `Ctn_ComputeRpmFromTicks(sector_ticks)` using 64-bit integer division:
    `RPM = (10ULL * tick_hz) / (sector_ticks * MOTOR_CFG_POLE_PAIRS)` (where `MOTOR_CFG_POLE_PAIRS = 7U`), returning `0` if `sector_ticks == 0` or `tick_hz == 0`, and saturating at `UINT16_MAX` (`65535`).
- **Verification Method**: Unit Test (`test_open_loop_to_running_and_q15_countdown`, `test_closed_loop_sil_maxon_eci40`).

### `REQ-CTN-FR-009`: ZC-Synchronized Open-Loop Startup and Polarity Diagnostics
- **Title**: Startup ZC Engine (`Ctn_StartupBegin`, `Ctn_OnStartupZcEvent`, `Ctn_StartupForceStepIfDue`, `Ctn_GetStartupDiag`)
- **Specification**:
  - `Ctn_StartupBegin(p_ctx, aligned_sector, duty_permille)` shall clear diagnostics (`diag_forced_steps = 1`, `diag_hist[0..5] = 0`), set `startup_sync_en = 1`, force `first_sector` one step ahead of `aligned_sector` in the active direction for maximum starting torque, seed `startup_ref_ticks = sector_period_ticks`, and enable ZC monitoring.
  - `Ctn_OnStartupZcEvent` (3-pin SW_XOR):
    1. Apply blanking `max(Q15_MulU32(startup_ref_ticks, START_CFG_ZC_BLANK_FRAC_Q15 [8192 = 0.25]), START_CFG_ZC_BLANK_MIN_US [100 us] * ticks_per_us)`; reject early edges via `BldcMtrDrv_Hal_Gpio_RejectZcEdge()`.
    2. Compute directed sector offset `offset` (`0..5`) of decoded `zc_sec` relative to `p_ctx->sector` and increment `diag_hist[offset]` once per distinct code change.
    3. Reject `offset > 1U` (incrementing `diag_floating_rejects` on new codes and calling `RejectZcEdge()`). Accept `offset == 0` (active sector ZC) or `offset == 1` (rotor leading; `countdown_ticks = 0U` for immediate catch-up).
    4. Compute `countdown_ticks` from `Q15_MulU32(sector_period_ticks, delay_frac_q15)` if `last_zc_ticks != 0U`, else `Q15_MulU32(elapsed, START_CFG_FIRST_ZC_DELAY_FRAC_Q15 [16384 = 0.5])`; apply `-1/2 PWM` compensation in 16 kHz mode; advance immediately if `countdown_ticks == 0U` or set `step_zc_pending = 1U` and arm countdown timer.
  - `Ctn_StartupForceStepIfDue(p_ctx, timeout_ticks)`: if `startup_sync_en != 0`, `closed_loop_en == 0`, `step_zc_pending == 0`, and `(GetTicks() - last_comm_ticks) >= timeout_ticks`, reset `valid_zc_count = 0` and `last_zc_ticks = 0`, update `startup_ref_ticks = elapsed`, increment `diag_forced_steps`, advance sector, and return `1U`.
  - `Ctn_GetStartupDiag`: sum `good = hist[5] + hist[0] + hist[1]` and `inverted = hist[2] + hist[3] + hist[4]`. Classify `polarity`: `< 12` total -> `CTN_POLARITY_UNKNOWN`; `good > 2 * inverted` -> `CTN_POLARITY_OK`; `inverted > 2 * good` -> `CTN_POLARITY_INVERTED`; else `CTN_POLARITY_UNCLEAR`.
- **Verification Method**: Unit Test (`test_ra4m1_zc_sync_startup_and_polarity_diag`).

### `REQ-CTN-FR-010`: Seamless Open-Loop to Closed-Loop Handoff (`Ctn_SetClosedLoop`)
- **Title**: Bumpless Closed-Loop Transition
- **Specification**:
  - When `enabled == 0U`: stop countdown timer and clear `startup_sync_en`, `step_zc_pending`, and `closed_loop_en`.
  - When `enabled != 0U` and `startup_sync_en != 0U`: transition bumplessly by clearing `startup_sync_en = 0U` and `edge_locked = 0U`, setting `closed_loop_en = 1U`, preserving the active sector and any pending countdown timer without skipping a sector.
  - When `enabled != 0U`, `startup_sync_en == 0U`, and `HAL_BEMF_MODE_SW_XOR_3PIN`: read current 3-pin comparator code, map to `k_Ctn_CompToNextSectorFwd/Rev[code]`, and align `p_ctx->sector` immediately.
- **Verification Method**: Unit Test (`test_ra4m1_zc_sync_startup_and_polarity_diag`, `test_sw_xor_3pin_mode_identical_behavior`).

### `REQ-CTN-FR-011`: 16 kHz ADC EOC ISR — Sub-Cycle Overcurrent Trip, IPD Peak Capture, and Integral Current Limiter
- **Title**: Event-Driven ADC EOC Handler (`Ctn_OnAdcCompleteIsr`, `Ctn_SetCurrentLimit`, `Ctn_IpdStartCapture`, `Ctn_IpdStopAndGetPeak_mA`)
- **Specification**: On every ADC EOC ISR (`Ctn_OnAdcCompleteIsr(raw_current, raw_vbus, p_user_ctx)`):
  1. Convert `current_mA = Sense_RawToCurrent_mA(p_sense, raw_current)` and `vbus_mV = Sense_RawToVbus_mV(p_sense, raw_vbus)` with zero busy-waiting; compute `abs_i_mA = |current_mA|`.
  2. If `ipd_capture_en != 0U` and `abs_i_mA > ipd_peak_mA`, latch `ipd_peak_mA = abs_i_mA`.
  3. If `oc_thresh_mA > 0` and `abs_i_mA > oc_thresh_mA`: immediately stop countdown timer, call `BldcMtrDrv_Hal_Pwm_AllOff()`, clear `closed_loop_en = 0U`, `startup_sync_en = 0U`, and `ilim_mA = 0` (preventing limiter from re-enabling PWM), invoke `fault_cb(MTR_FAULT_OVERCURRENT, p_fault_ctx)` if non-NULL, and return.
  4. If `ilim_mA > 0`, execute the cycle-by-cycle integral current limiter inside a critical section:
     - If `abs_i_mA > ilim_mA`: decrement `duty_out` by `MOTOR_CFG_ILIM_STEP_DOWN_PERMILLE` (`8` permille/sample, floored at `0`).
     - Else if `duty_out < duty`: increment `duty_out` by `MOTOR_CFG_ILIM_STEP_UP_PERMILLE` (`1` permille/sample = `1.6 %/ms` at 16 kHz, capped at `duty`).
     - Else if `duty_out > duty`: clamp `duty_out = duty`.
     - If `duty_out` changed and `sector < 6U`, update active HS leg via `BldcMtrDrv_Hal_Pwm_SetHalfBridge(k_Ctn_SectorTable[sec].hs, HAL_HB_PWM, new_out)`.
  5. `Ctn_SetCurrentLimit(p_ctx, limit_mA)` shall clamp negative values to `0`; when `limit_mA == 0`, set `duty_out = duty`; when enabling from disabled (`prev ilim_mA <= 0`), soft-start `duty_out = 0U`; when changing between two non-zero limits, keep `duty_out` continuous.
- **Verification Method**: Unit Test (`test_ipd_success_skips_align`, `test_protections_discrete_telemetry_autosar`, `test_closed_loop_sil_maxon_eci40`).

### `REQ-CTN-FR-012`: One-Shot Commutation Timer Expiry ISR (`Ctn_OnCommTimerIsr`)
- **Title**: Countdown Timer Commutation Dispatch
- **Specification**: In standard mode (`CTN_CFG_LEGACY_XOR_LEVEL_MODE == 0U`), `Ctn_OnCommTimerIsr(p_user_ctx)` shall:
  - If `closed_loop_en != 0U`: advance sector via `Ctn_AdvanceSectorAndApply(p_ctx)`.
  - Else if `startup_sync_en != 0U` and `step_zc_pending != 0U`: clear `step_zc_pending = 0U`, increment `diag_zc_steps`, and advance sector.
  - Otherwise ignore stale timer expiries after mode changes.
- **Verification Method**: Unit Test (`test_open_loop_to_running_and_q15_countdown`, `test_ra4m1_zc_sync_startup_and_polarity_diag`).

### `REQ-CTN-FR-013`: Optional Legacy Debounced XOR-Level Mode (`CTN_CFG_LEGACY_XOR_LEVEL_MODE`)
- **Title**: Legacy 16 kHz Debounced XOR-Level Compatibility Mode
- **Specification**: When compiled with `CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U`, `Core/Ctn` shall match the legacy debounced XOR-level algorithm: `expected = (sector & 1)` (inverted in reverse), open-loop 20% blanking of `START_CFG_DWELL_INIT_US` with `800 us` commutation delay and `START_CFG_DWELL_INIT_US` forced reload, closed-loop blanking `sector_period_ticks >> 2` clamped to `[60 us, 300 us]`, 30% period filter re-init threshold (`(diff_t * 100) > (sector_period_ticks * 30)`), 3/4 + 1/4 IIR smoothing, and `6400 us` closed-loop timeout reload.
- **Verification Method**: Code Inspection (`Ctn.c`), Conditional Build Test.

---

## 2. Non-Functional Requirements

### `REQ-CTN-NFR-001`: Zero MCU/SBC Hardware Dependencies
- **Specification**: `Ctn.h` and `Ctn.c` shall include only portable Core/Cfg headers, `<stddef.h>`, and `BldcMtrDrv_Hal_*.h`, with zero MCU or SBC register references.
- **Verification Method**: Static Analysis / Host SIL Build.

### `REQ-CTN-NFR-002`: Zero Floating-Point Arithmetic
- **Specification**: All period filtering, RPM calculation, blanking, phase-advance countdown, and current limiting shall use pure integer and Q15 fixed-point arithmetic (`Q15.h`); `float` and `double` are strictly forbidden.
- **Verification Method**: Compiler Flags / Static Inspection.

### `REQ-CTN-NFR-003`: ISR Execution Determinism and Zero Busy-Waiting
- **Specification**: `Ctn_OnAdcCompleteIsr`, `Ctn_OnBemfZcIsr`, and `Ctn_OnCommTimerIsr` shall execute in deterministic O(1) time with zero polling loops, zero dynamic allocation, and zero blocking HAL calls.
- **Verification Method**: Code Review and Timing Analysis.

### `REQ-CTN-NFR-004`: Handle-Based Reentrancy and Race-Free Shared State
- **Specification**: All mutable state shall reside in `Ctn_t` with `volatile` qualifiers on ISR-shared fields and nestable critical sections (`BldcMtrDrv_Hal_Irq_EnterCritical` / `ExitCritical`) guarding multi-field updates and duty-vs-sector synchronization (`Ctn_SetDuty`, `Ctn_OnAdcCompleteIsr`).
- **Verification Method**: Static Inspection (`Ctn.h`, `Ctn.c`).

### `REQ-CTN-NFR-005`: Strict ISO C99 Compliance
- **Specification**: `Core/Ctn` shall compile with zero warnings under `-std=c99 -Wall -Wextra -Werror`, guarding all `NULL` handles and preventing unsigned underflow and integer overflow via 64-bit intermediate arithmetic.
- **Verification Method**: Automated Build.

---

## 3. Traceability Matrix

| Requirement ID | Implementation (`Core/Ctn` / `Cfg`) | MUD Design (`Docs/MUD/Core_Ctn/`) | Verification (`Tests/test_bldcmtrdrv.c`) |
|---|---|---|---|
| `REQ-CTN-FR-001` | `k_Ctn_SectorTable`, `Ctn_ApplySector` | `Ctn_ApplySector.mmd` | `test_6pwm_3pwm_and_halfbridge_deadtime`, `test_open_loop_to_running_and_q15_countdown` |
| `REQ-CTN-FR-002` | `Ctn_AdvanceSectorAndApply` | `Ctn_AdvanceSectorAndApply.mmd` | `test_closed_loop_sil_maxon_eci40`, `test_closed_loop_sil_reverse_and_reversal` |
| `REQ-CTN-FR-003` | `Ctn_Init`, `Ctn_GetMeasurements` | `Ctn_Init.mmd`, `Ctn_GetMeasurements.mmd` | `test_open_loop_to_running_and_q15_countdown` |
| `REQ-CTN-FR-004` | `Ctn_SetPhaseAdvanceDegX10`, `Ctn_OnBemfZcIsr` | `Ctn_SetPhaseAdvanceDegX10.mmd`, `Ctn_OnBemfZcIsr.mmd` | `test_q15_math_and_phase_advance`, `test_open_loop_to_running_and_q15_countdown` |
| `REQ-CTN-FR-005` | `Ctn_OnBemfZcIsr`, `Ctn_OnStartupZcEvent` | `Ctn_OnBemfZcIsr.mmd`, `Ctn_OnStartupZcEvent.mmd` | `test_pwm_16khz_bemf_sampling_mode` |
| `REQ-CTN-FR-006` | `Ctn_OnBemfZcIsr`, `Motor_Cfg.h` | `Ctn_OnBemfZcIsr.mmd` | `test_open_loop_to_running_and_q15_countdown`, `test_pwm_16khz_bemf_sampling_mode` |
| `REQ-CTN-FR-007` | `Ctn_ReadCompCode3Pin`, `Ctn_OnBemfZcIsr` | `Ctn_ReadCompCode3Pin.mmd`, `Ctn_OnBemfZcIsr.mmd` | `test_sw_xor_3pin_mode_identical_behavior`, `test_closed_loop_sil_maxon_eci40`, `test_pwm_16khz_bemf_sampling_mode` |
| `REQ-CTN-FR-008` | `Ctn_ComputeRpmFromTicks`, `Ctn_OnBemfZcIsr` | `Ctn_ComputeRpmFromTicks.mmd` | `test_open_loop_to_running_and_q15_countdown`, `test_closed_loop_sil_maxon_eci40` |
| `REQ-CTN-FR-009` | `Ctn_StartupBegin`, `Ctn_OnStartupZcEvent`, `Ctn_StartupForceStepIfDue`, `Ctn_GetStartupDiag` | `Ctn_StartupBegin.mmd`, `Ctn_OnStartupZcEvent.mmd`, `Ctn_StartupForceStepIfDue.mmd`, `Ctn_GetStartupDiag.mmd` | `test_ra4m1_zc_sync_startup_and_polarity_diag` |
| `REQ-CTN-FR-010` | `Ctn_SetClosedLoop` | `Ctn_SetClosedLoop.mmd` | `test_ra4m1_zc_sync_startup_and_polarity_diag`, `test_sw_xor_3pin_mode_identical_behavior` |
| `REQ-CTN-FR-011` | `Ctn_OnAdcCompleteIsr`, `Ctn_SetCurrentLimit`, `Ctn_UpdateDutyOut`, `Ctn_Ipd*` | `Ctn_OnAdcCompleteIsr.mmd`, `Ctn_SetCurrentLimit.mmd`, `Ctn_IpdStartCapture.mmd` | `test_ipd_success_skips_align`, `test_protections_discrete_telemetry_autosar`, `test_closed_loop_sil_maxon_eci40` |
| `REQ-CTN-FR-012` | `Ctn_OnCommTimerIsr` | `Ctn_OnCommTimerIsr.mmd` | `test_open_loop_to_running_and_q15_countdown`, `test_ra4m1_zc_sync_startup_and_polarity_diag` |
| `REQ-CTN-FR-013` | `Ctn_OnBemfZcIsr`, `Ctn_OnCommTimerIsr` (`CTN_CFG_LEGACY_XOR_LEVEL_MODE`) | `Ctn_OnBemfZcIsr.mmd`, `Ctn_OnCommTimerIsr.mmd` | Conditional legacy build & inspection |
| `REQ-CTN-NFR-001..005` | `Ctn.h`, `Ctn.c` | `Docs/MUD/Core_Ctn/` | Host SIL build & full `test_bldcmtrdrv.c` suite |
