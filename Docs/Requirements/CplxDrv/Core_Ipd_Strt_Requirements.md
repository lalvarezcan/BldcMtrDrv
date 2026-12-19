# Core IPD, Alignment & Open-Loop Startup (`Core/Ipd`, `Core/Strt`) — Software Requirements Specification

| Field | Value |
|---|---|
| **Module** | `Core/Ipd` (State 1: Inductance Sense / IPD & State 2: Forced Alignment) and `Core/Strt` (State 3: Open-Loop Sensorless Startup & ZC Handoff) |
| **Source Files** | `CplxDrv/BldcMtrDrv/Core/Ipd/Ipd.h`, `CplxDrv/BldcMtrDrv/Core/Ipd/Ipd.c`, `CplxDrv/BldcMtrDrv/Core/Strt/Strt.h`, `CplxDrv/BldcMtrDrv/Core/Strt/Strt.c`, `CplxDrv/BldcMtrDrv/Cfg/Start_Cfg.h` |
| **Scope** | 6-vector diagnostic current pulse IPD with magnetic saliency contrast evaluation, forced alignment in fixed or Marsaglia `xorshift32` pseudo-random sector modes, ZC-synchronized open-loop startup (3-pin SW_XOR), blind dwell-ramp open-loop startup (1-pin HW_XOR), legacy XOR-level startup compatibility, and closed-loop handoff criteria. |
| **Design Traceability** | `Docs/MUD/Core_Ipd/` (`Ipd_*.mmd`, `Align_*.mmd`), `Docs/MUD/Core_Strt/` (`Strt_*.mmd`) |
| **Verification Traceability** | `Tests/test_bldcmtrdrv.c` |

---

## 1. Functional Requirements — Inductance Sense & Forced Alignment (`Core/Ipd`)

### `REQ-IPD-FR-001`: IPD Initialization and Vector-0 Pulse Launch (`Ipd_Init`)
- **Title**: 6-Vector Inductance Sense Initialization
- **Specification**: `Ipd_Init(p_ctx, p_ctn)` shall return `HAL_ERR_PARAM` if `p_ctx` or `p_ctn` is `NULL`. Otherwise it shall bind `p_ctx->p_ctn = p_ctn`, set `sub_state = IPD_SUB_PULSE`, `vector_idx = 0U`, `detected_sector = 0U`, zero `peaks_mA[0..5]`, arm peak current capture (`Ctn_IpdStartCapture(p_ctn)`), energize sector `0` at `IPD_CFG_PULSE_DUTY` (`150` permille = `15.0%`) via `Ctn_ForceSector`, record `phase_start_us = BldcMtrDrv_Hal_Tmr_GetUs()`, and return `HAL_OK`.
- **Verification Method**: Unit Test (`test_ipd_success_skips_align`).

### `REQ-IPD-FR-002`: Non-Blocking 6-Vector Pulse and Decay-Settle Sequencing (`Ipd_Step`)
- **Title**: Pulse (`150 us`) and Settle (`300 us`) Sub-State Machine
- **Specification**: `Ipd_Step(p_ctx, p_sector_out)` shall return `IPD_RESULT_FAIL` if `p_ctx` or `p_ctx->p_ctn` is `NULL`. Using unsigned wrap-safe microsecond deltas (`now_us - phase_start_us`):
  - In `IPD_SUB_PULSE`: return `IPD_RESULT_BUSY` while elapsed `< IPD_CFG_PULSE_US` (`150 us`). Once elapsed `>= 150 us`, immediately turn off all gates (`BldcMtrDrv_Hal_Pwm_AllOff()`), latch `peaks_mA[vector_idx] = Ctn_IpdStopAndGetPeak_mA(p_ctn)`, transition to `IPD_SUB_SETTLE`, stamp `phase_start_us = now_us`, and return `IPD_RESULT_BUSY`.
  - In `IPD_SUB_SETTLE`: return `IPD_RESULT_BUSY` while elapsed `< IPD_CFG_SETTLE_US` (`300 us`) to allow stator current decay to zero. Once elapsed `>= 300 us`, increment `vector_idx`; if `vector_idx < 6U`, re-arm `Ctn_IpdStartCapture`, apply `Ctn_ForceSector(p_ctn, vector_idx, IPD_CFG_PULSE_DUTY)`, transition to `IPD_SUB_PULSE`, stamp `phase_start_us = now_us`, and return `IPD_RESULT_BUSY`.
- **Verification Method**: Unit Test (`test_ipd_success_skips_align`, `test_ipd_fail_fallback_to_align_fixed_and_random`).

### `REQ-IPD-FR-003`: Magnetic Saliency Peak and Contrast Evaluation
- **Title**: Highest-vs-Second-Highest Peak Contrast Criterion
- **Specification**: After all 6 vectors (`0..5`) are measured, `Ipd_Step` shall identify the highest peak current `max_i` (at `best_idx`) and the second-highest peak current `second_i` across `peaks_mA[0..5]`.
  - If `max_i >= IPD_CFG_MIN_PEAK_MA` (`500 mA`) AND `(max_i - second_i) >= IPD_CFG_MIN_CONTRAST_MA` (`200 mA`): store `detected_sector = best_idx`, write `*p_sector_out = best_idx` (if non-NULL), and return `IPD_RESULT_OK`.
  - Otherwise (e.g., low-saliency or slotless motor such as Maxon EC-i 40), return `IPD_RESULT_FAIL` so `Core/Mtr` falls back to State 2 (`MTR_STATE_ALIGN`).
- **Verification Method**: Unit Test (`test_ipd_success_skips_align`, `test_ipd_fail_fallback_to_align_fixed_and_random`).

### `REQ-IPD-FR-004`: Forced Alignment Mode Selection — Fixed vs. Marsaglia `xorshift32` Random (`Align_Init`)
- **Title**: Fixed-Sector and Pseudo-Random-Sector Alignment Initialization
- **Specification**: `Align_Init(p_ctx, p_ctn, align_mode, fixed_sector)` shall return `HAL_ERR_PARAM` if `p_ctx` or `p_ctn` is `NULL`. Otherwise it shall bind `p_ctx->p_ctn = p_ctn` and select `target_sector` (`0..5`):
  - If `align_mode == ALIGN_CFG_MODE_RANDOM` (`1U`): mix timer entropy `entropy = BldcMtrDrv_Hal_Tmr_GetTicks() ^ BldcMtrDrv_Hal_Tmr_GetUs() ^ 0x9E3779B9UL` into `p_ctx->prng_state`, advance via Marsaglia `xorshift32` triple `(<< 13, >> 17, << 5)` (substituting `0xA5A55A5AU` if state is `0` to avoid the zero fixed point), and set `target_sector = (uint8_t)(rand_val % 6U)`.
  - Otherwise (`ALIGN_CFG_MODE_FIXED = 0U`): set `target_sector = (uint8_t)(fixed_sector % 6U)`.
  It shall then energize `Ctn_ForceSector(p_ctn, target_sector, ALIGN_CFG_DUTY)` (`100` permille = `10.0%`), record `start_us = BldcMtrDrv_Hal_Tmr_GetUs()`, and return `HAL_OK`.
- **Verification Method**: Unit Test (`test_ipd_fail_fallback_to_align_fixed_and_random`).

### `REQ-IPD-FR-005`: Non-Blocking Forced Alignment Hold Timer (`Align_Step`)
- **Title**: Alignment Hold Completion Check
- **Specification**: `Align_Step(p_ctx, p_sector_out)` shall return `0U` if `p_ctx == NULL` or while `(BldcMtrDrv_Hal_Tmr_GetUs() - p_ctx->start_us) < (ALIGN_CFG_DURATION_MS * 1000UL)` (`150 ms` = `150,000 us`). Once the hold duration has elapsed, it shall write `*p_sector_out = p_ctx->target_sector` (if non-NULL) and return `1U`.
- **Verification Method**: Unit Test (`test_ipd_fail_fallback_to_align_fixed_and_random`).

---

## 2. Functional Requirements — Open-Loop Startup (`Core/Strt`)

### `REQ-STRT-FR-001`: Open-Loop Startup Initialization and Mode Selection (`Strt_Init`)
- **Title**: Startup Parameter Seeding and ZC-Sync vs. Blind-Ramp Selection
- **Specification**: `Strt_Init(p_ctx, p_ctn, initial_sector, dir)` shall return `HAL_ERR_PARAM` if `p_ctx == NULL`, `p_ctn == NULL`, or `dir == CTN_DIR_UNKNOWN`. Otherwise it shall:
  1. Store `p_ctn`, `direction = dir`, `sector = ramp_sector = initial_sector % 6U`, `duty = START_CFG_DUTY_START` (`100` permille = `10.0%`), `dwell_us = START_CFG_DWELL_INIT_US` (`5000 us`), and `last_step_us = BldcMtrDrv_Hal_Tmr_GetUs()`.
  2. Set `zc_sync = 1U` iff `START_CFG_ZC_SYNC_OPEN_LOOP != 0U` (`1U` default) AND `BldcMtrDrv_Hal_Gpio_GetBemfMode() == HAL_BEMF_MODE_SW_XOR_3PIN`; otherwise `0U`.
  3. Call `Ctn_ResetZcTracker(p_ctn, START_CFG_DWELL_INIT_US)` to clear ZC counters and seed the period estimator.
  4. In legacy mode (`CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U`) or when `zc_sync != 0U`: invoke `Ctn_StartupBegin(p_ctn, p_ctx->sector, p_ctx->duty)` and record `last_comm_count = Ctn_GetCommCount(p_ctn)`.
  5. In blind ramp mode (`zc_sync == 0U`): enable ZC monitoring via `Ctn_SetZcMonitoring(p_ctn, 1U)`.
- **Verification Method**: Unit Test (`test_open_loop_to_running_and_q15_countdown`, `test_ra4m1_zc_sync_startup_and_polarity_diag`).

### `REQ-STRT-FR-002`: Duty and Dwell Ramp Functions
- **Title**: Bounded Duty Acceleration and Dwell Deceleration
- **Specification**:
  - `Strt_RampDuty(duty, steps)` shall compute `duty + (START_CFG_DUTY_STEP * steps)` (`+5` permille = `+0.5%` per step), clamped at `START_CFG_DUTY_MAX` (`250` permille = `25.0%`).
  - `Strt_RampDwell(dwell_us)` shall decrement `dwell_us` by `START_CFG_DWELL_STEP_US` (`100 us`), floored at `START_CFG_DWELL_MIN_US` (`600 us`) without unsigned underflow.
- **Verification Method**: Unit Test (`test_open_loop_to_running_and_q15_countdown`, `test_ra4m1_zc_sync_startup_and_polarity_diag`).

### `REQ-STRT-FR-003`: ZC-Synchronized Open-Loop Stepping (`Strt_StepZcSync`)
- **Title**: 3-Pin SW_XOR ZC-Driven Startup with Adaptive Forced-Step Fallback
- **Specification**: In `zc_sync != 0U` mode (`CTN_CFG_LEGACY_XOR_LEVEL_MODE == 0U`), `Strt_Step` shall:
  1. Snapshot `Ctn_GetMeasurements(p_ctn, &meas)` and return `1U` (ready for `MTR_STATE_RUNNING` handoff) if `meas.valid_zc_count >= START_CFG_ZC_HANDOFF_COUNT` (`6`), `meas.speed_rpm >= START_CFG_HANDOFF_MIN_RPM` (`200 RPM`), and `meas.sector_period_ticks > 0U`.
  2. Observe `comm_count = Ctn_GetCommCount(p_ctn)`; whenever `comm_count != last_comm_count`, compute wrapping `steps = (uint16_t)(comm_count - last_comm_count)`, ramp `duty = Strt_RampDuty(duty, steps)`, and update `Ctn_SetDuty(p_ctn, duty)`.
  3. Compute fallback timeout `timeout_us = dwell_us`. When `meas.valid_zc_count >= 2U` and `tick_hz >= 1000000U`, tighten `timeout_us = min(dwell_us, 2 * (meas.sector_period_ticks / (tick_hz / 1000000U)))` so a missed ZC cannot stall a spinning rotor.
  4. Call `Ctn_StartupForceStepIfDue(p_ctn, timeout_us * (tick_hz / 1000000U))`; if a forced step occurred, decrease `dwell_us = Strt_RampDwell(dwell_us)`.
- **Verification Method**: Unit Test (`test_ra4m1_zc_sync_startup_and_polarity_diag`, `test_closed_loop_sil_maxon_eci40`).

### `REQ-STRT-FR-004`: Blind Open-Loop Dwell Ramp (`Strt_StepBlindRamp`)
- **Title**: 1-Pin HW_XOR Symmetric Blind Ramp with ZC Handoff
- **Specification**: In `zc_sync == 0U` mode (`CTN_CFG_LEGACY_XOR_LEVEL_MODE == 0U`), `Strt_Step` shall:
  1. Snapshot `Ctn_GetMeasurements(p_ctn, &meas)` and return `1U` if `meas.valid_zc_count >= START_CFG_ZC_HANDOFF_COUNT` (`6`), `meas.speed_rpm >= START_CFG_HANDOFF_MIN_RPM` (`200 RPM`), and `meas.sector_period_ticks > 0U`.
  2. Wait until `(BldcMtrDrv_Hal_Tmr_GetUs() - last_step_us) >= dwell_us`; when due, update `last_step_us`, advance `ramp_sector` modulo 6 (`+1` forward, `+5` reverse), apply `Ctn_ForceSector(p_ctn, ramp_sector, duty)`, increment `duty = Strt_RampDuty(duty, 1U)`, and decrement `dwell_us = Strt_RampDwell(dwell_us)`.
- **Verification Method**: Unit Test (`test_open_loop_to_running_and_q15_countdown`).

### `REQ-STRT-FR-005`: Legacy XOR-Level Startup Handoff Mode
- **Title**: `CTN_CFG_LEGACY_XOR_LEVEL_MODE` Handoff Path
- **Specification**: When `CTN_CFG_LEGACY_XOR_LEVEL_MODE != 0U`, `Strt_Step` shall check only `meas.valid_zc_count >= START_CFG_ZC_HANDOFF_COUNT` (zero RPM gate, hardware timer drives steps) and ramp `duty` per applied commutation step (`comm_count - last_comm_count`).
- **Verification Method**: Code Inspection (`Strt.c`).

---

## 3. Non-Functional Requirements (`Core/Ipd` & `Core/Strt`)

### `REQ-IPD-STRT-NFR-001`: Zero MCU/SBC Hardware Dependencies
- **Specification**: `Ipd.h`, `Ipd.c`, `Strt.h`, `Strt.c`, and `Start_Cfg.h` shall have zero MCU/SBC register dependencies, communicating exclusively through `Core/Ctn` and `BldcMtrDrv_Hal_{pwm,tmr,gpio}.h`.
- **Verification Method**: Static Analysis / Host SIL Build.

### `REQ-IPD-STRT-NFR-002`: Zero Floating-Point Arithmetic
- **Specification**: All IPD pulse/settle timing, contrast evaluation, PRNG arithmetic, duty/dwell ramping, and handoff checks shall use pure integer arithmetic with zero `float`/`double` usage.
- **Verification Method**: Compiler Flags / Static Inspection.

### `REQ-IPD-STRT-NFR-003`: Non-Blocking Cyclic Execution
- **Specification**: `Ipd_Step`, `Align_Step`, and `Strt_Step` shall execute in O(1) bounded time with zero busy-wait loops so they can be invoked safely from the cyclic OS task (`R_BldcMtrDrv_FastStep` / `Mtr_Step`).
- **Verification Method**: Code Review and Host SIL Execution.

### `REQ-IPD-STRT-NFR-004`: Handle-Based Reentrancy and Wrap-Safe Timing
- **Specification**: All state shall reside in caller-allocated `Ipd_t`, `Align_t`, and `Strt_t` handles (zero file-scope globals), and all microsecond/tick elapsed comparisons shall use unsigned subtraction (`now - start`) for 32-bit wrap safety.
- **Verification Method**: Static Inspection (`Ipd.c`, `Strt.c`).

### `REQ-IPD-STRT-NFR-005`: Strict ISO C99 Compliance
- **Specification**: Both modules shall compile cleanly under `-std=c99 -Wall -Wextra -Werror` with explicit `NULL` pointer guards on every public entry point.
- **Verification Method**: Automated Build.

---

## 4. Traceability Matrix

| Requirement ID | Implementation (`Core/Ipd`, `Core/Strt`, `Cfg`) | MUD Design (`Docs/MUD/`) | Verification (`Tests/test_bldcmtrdrv.c`) |
|---|---|---|---|
| `REQ-IPD-FR-001` | `Ipd_Init`, `Start_Cfg.h` | `Core_Ipd/Ipd_Init.mmd` | `test_ipd_success_skips_align` |
| `REQ-IPD-FR-002` | `Ipd_Step` | `Core_Ipd/Ipd_Step.mmd` | `test_ipd_success_skips_align`, `test_ipd_fail_fallback_to_align_fixed_and_random` |
| `REQ-IPD-FR-003` | `Ipd_Step` (saliency contrast) | `Core_Ipd/Ipd_Step.mmd` | `test_ipd_success_skips_align`, `test_ipd_fail_fallback_to_align_fixed_and_random` |
| `REQ-IPD-FR-004` | `Align_Init`, `Align_NextRandom` | `Core_Ipd/Align_Init.mmd`, `Core_Ipd/Align_NextRandom.mmd` | `test_ipd_fail_fallback_to_align_fixed_and_random` |
| `REQ-IPD-FR-005` | `Align_Step` | `Core_Ipd/Align_Step.mmd` | `test_ipd_fail_fallback_to_align_fixed_and_random` |
| `REQ-STRT-FR-001` | `Strt_Init`, `Start_Cfg.h` | `Core_Strt/Strt_Init.mmd` | `test_open_loop_to_running_and_q15_countdown`, `test_ra4m1_zc_sync_startup_and_polarity_diag` |
| `REQ-STRT-FR-002` | `Strt_RampDuty`, `Strt_RampDwell` | `Core_Strt/Strt_RampDuty.mmd`, `Core_Strt/Strt_RampDwell.mmd` | `test_open_loop_to_running_and_q15_countdown`, `test_ra4m1_zc_sync_startup_and_polarity_diag` |
| `REQ-STRT-FR-003` | `Strt_StepZcSync` | `Core_Strt/Strt_StepZcSync.mmd` | `test_ra4m1_zc_sync_startup_and_polarity_diag`, `test_closed_loop_sil_maxon_eci40` |
| `REQ-STRT-FR-004` | `Strt_StepBlindRamp` | `Core_Strt/Strt_StepBlindRamp.mmd` | `test_open_loop_to_running_and_q15_countdown` |
| `REQ-STRT-FR-005` | `Strt_Step` (`CTN_CFG_LEGACY_XOR_LEVEL_MODE`) | `Core_Strt/Strt_Step.mmd` | Code Inspection & Conditional Build |
| `REQ-IPD-STRT-NFR-001..005` | `Ipd.h/.c`, `Strt.h/.c`, `Start_Cfg.h` | `Core_Ipd/`, `Core_Strt/` | Host SIL build & full `test_bldcmtrdrv.c` suite |
