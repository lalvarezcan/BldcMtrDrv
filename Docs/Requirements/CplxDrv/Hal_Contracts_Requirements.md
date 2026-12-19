# Complex Driver HAL & Gate-Driver Contracts (`CplxDrv/BldcMtrDrv/Hal`) — Software Requirements Specification

| Field | Value |
|---|---|
| **Module** | `CplxDrv/BldcMtrDrv/Hal` (Hardware Abstraction Layer Contracts & Pluggable Gate-Driver Interface) |
| **Source Files** | `BldcMtrDrv_Hal_types.h`, `BldcMtrDrv_Hal_adc.h`, `BldcMtrDrv_Hal_gpio.h`, `BldcMtrDrv_Hal_irq.h`, `BldcMtrDrv_Hal_pwm.h`, `BldcMtrDrv_Hal_spi.h`, `BldcMtrDrv_Hal_tmr.h`, `BldcMtrDrv_Hal_uart.h`, `BldcMtrDrv_Hal_wdog.h`, `gatedrv_if.h` |
| **Scope** | Complete binary and behavioral interface contracts between portable `Core/*` / `GateDrv/*` modules and MCU-specific `Bsw/*` + `Bsp/*` ports, covering common types, event-driven ADC, GPIO/BEMF XOR edge capture with `RejectZcEdge`, nestable IRQ critical sections, 6-PWM/3-PWM half-bridge PWM, blocking and non-blocking async SPI, high-resolution timer and one-shot commutation countdown, non-blocking UART ring buffer, MCU watchdog, and pluggable `GateDrv_If_t` vtable. |
| **Design Traceability** | `Docs/MUD/CplxDrv_BldcMtrDrv/`, `Docs/MUD/Bsw_Ra4m1/`, `Docs/MUD/Bsw_Stm32g431/`, `Docs/MUD/Bsw_HostSim/`, `Docs/MUD/GateDrv_TLE956x/`, `Docs/MUD/GateDrv_Discrete/` |
| **Verification Traceability** | `Tests/test_bldcmtrdrv.c` |

---

## 1. Functional Requirements

### `REQ-HAL-FR-001`: Common Portable Types, Logical IDs, and Sensor Calibration (`BldcMtrDrv_Hal_types.h`)
- **Title**: Hardware-Agnostic Enums, Duty Scale, and `Sense_Cal_t`
- **Specification**: `BldcMtrDrv_Hal_types.h` shall define:
  - Normalized PWM duty maximum `HAL_PWM_DUTY_MAX = 1000U` (`100.0%`, `0.1%` resolution).
  - Status enum `Hal_Status_t`: `HAL_OK (0)`, `HAL_ERR_PARAM (1)`, `HAL_ERR_BUSY (2)`, `HAL_ERR_TIMEOUT (3)`, `HAL_ERR_HW (4)`, `HAL_ERR_UNSUPPORTED (5)`.
  - PWM types: `Hal_PwmPhase_t` (`PHASE_A=0`, `PHASE_B=1`, `PHASE_C=2`, `PHASE_COUNT=3`), `Hal_PwmMode_t` (`HAL_PWM_MODE_6PWM=0`, `HAL_PWM_MODE_3PWM=1`), and `Hal_HalfBridgeMode_t` (`HAL_HB_FLOAT=0`, `HAL_HB_PWM=1`, `HAL_HB_LOW=2`, `HAL_HB_HIGH=3`).
  - BEMF & GPIO types: `Hal_Gpio_Edge_t` (`FALLING=0`, `RISING=1`, `BOTH=2`), `Hal_BemfMode_t` (`HAL_BEMF_MODE_HW_XOR=0`, `HAL_BEMF_MODE_SW_XOR_3PIN=1`), `Hal_BemfSampleMode_t` (`HAL_BEMF_SAMPLE_EXT_IRQ=0`, `HAL_BEMF_SAMPLE_PWM_16KHZ=1`), and opaque logical pin enum `Hal_PinId_t` (`BEMF_XOR`, `BEMF_COMP_A/B/C`, `SPI_CS`, `GATEDRV_FAULT`, `GATEDRV_EN`, `HAL_PIN_COUNT=7`).
  - Logical peripheral IDs: `Hal_AdcCh_t` (`CURRENT`, `VBUS`), `Hal_SpiDev_t` (`GATEDRV`), `Hal_UartPort_t` (`TELEMETRY`).
  - Generic linear integer calibration struct `Sense_Cal_t` (`vadc_ref_mV`, `adc_counts_max`, `current_vref_mV`, `current_vos_mV`, `current_scale_num`, `current_scale_den`, `vbus_div_num`, `vbus_div_den`).
- **Verification Method**: Static Inspection (`BldcMtrDrv_Hal_types.h`), Host SIL Build.

### `REQ-HAL-FR-002`: Event-Driven ADC Interface Contract (`BldcMtrDrv_Hal_adc.h`)
- **Title**: Zero-Busy-Wait Hardware-Triggered ADC EOC Callback
- **Specification**: Every BSW port implementing `BldcMtrDrv_Hal_adc.h` shall provide:
  - `BldcMtrDrv_Hal_Adc_Init(void)`: initialize ADC peripheral and hardware PWM-to-ADC scan trigger, returning `HAL_OK` or `HAL_ERR_HW`.
  - `BldcMtrDrv_Hal_Adc_RegisterEocCb(Hal_Adc_EocCb_t cb, void *p_user_ctx)`: register (or unregister when `cb == NULL`) the EOC ISR callback `void (*)(uint16_t raw_current, uint16_t raw_vbus, void *p_user_ctx)` so BSW ports never hardcode Core symbols.
  - `BldcMtrDrv_Hal_Adc_TriggerScan(void)`: trigger a software ADC scan for diagnostics or targets without hardware PWM-to-ADC triggering.
- **Verification Method**: Unit Test (`test_sense_and_tle9563_spi`, `test_closed_loop_sil_maxon_eci40`).

### `REQ-HAL-FR-003`: GPIO, Fault IRQ, BEMF Topology/Sampling Modes, and `RejectZcEdge` (`BldcMtrDrv_Hal_gpio.h`)
- **Title**: Logical GPIO, External Fault IRQ, and BEMF Zero-Crossing Capture Contract
- **Specification**: Every BSW port implementing `BldcMtrDrv_Hal_gpio.h` shall provide:
  - `BldcMtrDrv_Hal_Gpio_Init(void)`, ISR-safe `BldcMtrDrv_Hal_Gpio_Read(pin)` returning `0U`/`1U`, and `BldcMtrDrv_Hal_Gpio_Write(pin, level)`.
  - External fault IRQ registration and post-init arming: `BldcMtrDrv_Hal_Gpio_RegisterFaultCb(pin, cb, p_user_ctx)` and `BldcMtrDrv_Hal_Gpio_EnableFaultIrq(pin)`.
  - Runtime BEMF topology selection (`BldcMtrDrv_Hal_Gpio_SetBemfMode` / `GetBemfMode`): in `HAL_BEMF_MODE_SW_XOR_3PIN`, HAL shall compute software XOR (`COMP_A ^ COMP_B ^ COMP_C`) and deliver alternating rising/falling edges to the identical `Hal_Gpio_ZcCb_t` registered on `HAL_PIN_BEMF_XOR`.
  - Runtime BEMF sampling trigger selection (`BldcMtrDrv_Hal_Gpio_SetBemfSampleMode` / `GetBemfSampleMode`): `HAL_BEMF_SAMPLE_EXT_IRQ` (asynchronous edge IRQ) vs. `HAL_BEMF_SAMPLE_PWM_16KHZ` (synchronous read inside the 16 kHz PWM ISR with external pin IRQs masked).
  - ZC callback lifecycle: `BldcMtrDrv_Hal_Gpio_RegisterZcCb(pin, cb, p_user_ctx)`, `EnableZcIrq(pin)`, `DisableZcIrq(pin)`.
  - `BldcMtrDrv_Hal_Gpio_RejectZcEdge(void)`: callable from inside `Hal_Gpio_ZcCb_t` when a sampled edge is rejected by post-commutation blanking or glitch filtering; in `HAL_BEMF_SAMPLE_PWM_16KHZ` mode, HAL shall roll back its last-sampled XOR/comparator state so a persistent ZC is re-evaluated on the next 16 kHz PWM period rather than swallowed.
- **Verification Method**: Unit Test (`test_sw_xor_3pin_mode_identical_behavior`, `test_pwm_16khz_bemf_sampling_mode`, `test_ra4m1_zc_sync_startup_and_polarity_diag`).

### `REQ-HAL-FR-004`: Nestable Critical Section Interface (`BldcMtrDrv_Hal_irq.h`)
- **Title**: Compiler- and Architecture-Agnostic IRQ Masking
- **Specification**: `BldcMtrDrv_Hal_irq.h` shall define opaque `typedef uint32_t Hal_IrqState_t` and nestable `BldcMtrDrv_Hal_Irq_EnterCritical(void)` / `BldcMtrDrv_Hal_Irq_ExitCritical(Hal_IrqState_t state)` that save, mask, and restore maskable interrupts without prematurely re-enabling interrupts inside nested critical sections or ISRs.
- **Verification Method**: Inspection and Host SIL / Target Tests.

### `REQ-HAL-FR-005`: 3-Phase Half-Bridge PWM Interface (`BldcMtrDrv_Hal_pwm.h`)
- **Title**: 6-PWM / 3-PWM Complementary Switching, Dead-Time, and Emergency Shutoff
- **Specification**: Every BSW port implementing `BldcMtrDrv_Hal_pwm.h` shall provide:
  - `BldcMtrDrv_Hal_Pwm_Init(void)`: initialize 3-phase PWM and hardware ADC trigger with all six gate outputs initially OFF.
  - Mode control: `BldcMtrDrv_Hal_Pwm_SetMode(mode)` / `GetMode(void)` supporting `HAL_PWM_MODE_6PWM` (default trapezoidal) and `HAL_PWM_MODE_3PWM` (returning `HAL_ERR_UNSUPPORTED` if a port does not support a mode).
  - Dead-time control: `BldcMtrDrv_Hal_Pwm_SetDeadTimeNs(dead_time_ns)` / `GetDeadTimeNs(void)`.
  - Half-bridge leg control: `BldcMtrDrv_Hal_Pwm_SetHalfBridge(phase, hb_mode, duty_permille)` supporting `HAL_HB_FLOAT` (tri-state), `HAL_HB_PWM` (complementary HS = `duty_permille`, LS = `1000 - duty_permille` with dead-time), `HAL_HB_LOW` (HS OFF, LS ON), and `HAL_HB_HIGH` (HS ON, LS OFF), plus direct helpers `SetDuty`, `Enable`, `Disable`.
  - ISR-safe emergency shutoff: `BldcMtrDrv_Hal_Pwm_AllOff(void)` forcing all six MOSFET gates OFF immediately.
- **Verification Method**: Unit Test (`test_6pwm_3pwm_and_halfbridge_deadtime`, `test_protections_discrete_telemetry_autosar`).

### `REQ-HAL-FR-006`: Blocking and Non-Blocking Async Byte-Oriented SPI Interface (`BldcMtrDrv_Hal_spi.h`)
- **Title**: Endian-Independent Full-Duplex SPI with Async Transfer & CSN Guard Contract
- **Specification**: Every BSW port implementing `BldcMtrDrv_Hal_spi.h` shall provide:
  - `BldcMtrDrv_Hal_Spi_Init(dev)`: initialize SPI peripheral for `dev`.
  - `BldcMtrDrv_Hal_Spi_Transfer(dev, p_tx, p_rx, len)`: blocking full-duplex byte-array transfer with automatic CS assert/deassert framing (`p_rx` may be `NULL`), returning `HAL_OK` or `HAL_ERR_PARAM`/`BUSY`/`TIMEOUT`/`HW`.
  - `BldcMtrDrv_Hal_Spi_TransferAsync(dev, p_tx, p_rx, len, cb, p_user_ctx)`: non-blocking full-duplex byte-array transfer returning immediately once launched; shall return `HAL_ERR_BUSY` if a prior transfer is still in flight or minimum inter-frame CSN high time has not elapsed; invokes optional `Hal_Spi_DoneCb_t cb(status, p_user_ctx)` on completion. Caller buffers `p_tx`/`p_rx` must remain valid until `cb` fires.
  - `BldcMtrDrv_Hal_Spi_IsBusy(dev)`: return `1U` while a transfer or CSN guard time is active, `0U` when idle.
- **Verification Method**: Unit Test (`test_sense_and_tle9563_spi`, `test_tle956x_cleanroom_features_and_lin`).

### `REQ-HAL-FR-007`: High-Resolution Timebase and One-Shot Commutation Countdown Timer (`BldcMtrDrv_Hal_tmr.h`)
- **Title**: Free-Running `us`/Tick Counters, One-Shot Countdown, and Sub-Microsecond Delay
- **Specification**: Every BSW port implementing `BldcMtrDrv_Hal_tmr.h` shall provide:
  - `BldcMtrDrv_Hal_Tmr_Init(void)`: initialize timebase and one-shot countdown timer.
  - ISR-safe free-running counters: `BldcMtrDrv_Hal_Tmr_GetUs(void)` (32-bit us, wraps modulo `2^32`), `BldcMtrDrv_Hal_Tmr_GetTicks(void)` (32-bit high-resolution CPU/timer ticks), and `BldcMtrDrv_Hal_Tmr_GetTickFreqHz(void)`.
  - One-shot commutation countdown: `BldcMtrDrv_Hal_Tmr_RegisterCommCb(cb, p_user_ctx)`, `BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(ticks)` (if `ticks == 0`, invoke callback immediately or at minimum hardware latency), and ISR-safe `BldcMtrDrv_Hal_Tmr_StopCommCountdown(void)`.
  - Bounded settling delay: `BldcMtrDrv_Hal_Tmr_DelayNs(uint32_t ns)` (used for CSA bias settling and SPI CSN high guard time).
- **Verification Method**: Unit Test (`test_open_loop_to_running_and_q15_countdown`, `test_closed_loop_sil_maxon_eci40`).

### `REQ-HAL-FR-008`: Non-Blocking TX Ring-Buffer UART Interface (`BldcMtrDrv_Hal_uart.h`)
- **Title**: Non-Blocking Telemetry UART Contract
- **Specification**: Every BSW port implementing `BldcMtrDrv_Hal_uart.h` shall provide `BldcMtrDrv_Hal_Uart_Init(port)`, `BldcMtrDrv_Hal_Uart_Write(port, p_data, len)` (enqueuing `0..len` bytes into an internal TX ring buffer and kicking TX IRQ/DMA without blocking), and `BldcMtrDrv_Hal_Uart_TxFreeSpace(port)`.
- **Verification Method**: Unit Test (`test_protections_discrete_telemetry_autosar`).

### `REQ-HAL-FR-009`: MCU Internal Watchdog Interface (`BldcMtrDrv_Hal_wdog.h`)
- **Title**: MCU Watchdog Initialization and Refresh Contract
- **Specification**: Every BSW port implementing `BldcMtrDrv_Hal_wdog.h` shall provide `BldcMtrDrv_Hal_Wdog_Init(void)` and `BldcMtrDrv_Hal_Wdog_Refresh(void)`.
- **Verification Method**: Inspection and Host SIL / Target Build.

### `REQ-HAL-FR-010`: Pluggable Gate-Driver / SBC Polymorphic Interface (`gatedrv_if.h`)
- **Title**: Silicon-Agnostic Gate-Driver Operations Table (`GateDrv_Ops_t` & `GateDrv_If_t`)
- **Specification**: `gatedrv_if.h` shall define `GateDrv_CsaDir_t` (`GATEDRV_CSA_UNIDIRECTIONAL=0`, `GATEDRV_CSA_BIDIRECTIONAL=1`), the `GateDrv_Ops_t` vtable with 8 operations (`init`, `set_stage_enable`, `cyclic_task`, `service_watchdog`, `read_faults`, `clear_faults`, `set_pwm_mode`, `set_csa_config`), and the bound instance handle `GateDrv_If_t { const GateDrv_Ops_t *p_ops; void *p_ctx; }`.
  - Any optional operation not supported by a concrete driver (e.g., discrete bridge watchdog or CSA gain config) may be `NULL`; callers (`Core/Mtr`) shall guard against `NULL` pointers cleanly.
  - `set_csa_config(p_ctx, gain_vv, dir, p_cal_out)` shall update hardware gain/direction and atomically populate the matching `Sense_Cal_t` output so software scaling and silicon configuration never drift.
- **Verification Method**: Unit Test (`test_sense_and_tle9563_spi`, `test_protections_discrete_telemetry_autosar`, `test_tle956x_cleanroom_features_and_lin`).

---

## 2. Non-Functional Requirements

### `REQ-HAL-NFR-001`: Zero MCU/SBC/OS Dependencies in HAL Headers
- **Specification**: Every header under `CplxDrv/BldcMtrDrv/Hal/` shall include only `<stdint.h>` or `BldcMtrDrv_Hal_types.h`, with zero MCU vendor headers, zero RTOS headers, and zero SBC register headers.
- **Verification Method**: Static Analysis / Standalone Header Compilation Check.

### `REQ-HAL-NFR-002`: Zero Floating-Point Types Across All Contracts
- **Specification**: No HAL or `GateDrv_If_t` function signature, struct field, or macro shall use `float` or `double`.
- **Verification Method**: Static Inspection.

### `REQ-HAL-NFR-003`: Dependency Inversion via Opaque User Context Pointers
- **Specification**: All ISR and async callbacks (`Hal_Adc_EocCb_t`, `Hal_Gpio_FaultCb_t`, `Hal_Gpio_ZcCb_t`, `Hal_Tmr_CommCb_t`, `Hal_Spi_DoneCb_t`) and `GateDrv_Ops_t` methods shall accept an opaque `void *p_user_ctx` / `void *p_ctx`, enabling handle-based multi-instance reentrancy and preventing BSW layers from hardcoding Core symbols.
- **Verification Method**: Code Inspection.

### `REQ-HAL-NFR-004`: ISR Safety and Bounded Latency Guarantees
- **Specification**: Functions designated ISR-safe (`Pwm_AllOff`, `Tmr_GetUs`, `Tmr_GetTicks`, `Tmr_StopCommCountdown`, `Gpio_Read`, `Gpio_RejectZcEdge`, `Irq_EnterCritical`/`ExitCritical`) shall be lock-free or nestable-IRQ-safe with deterministic O(1) execution in every BSW port.
- **Verification Method**: BSW Port Code Review and Target Profiling.

### `REQ-HAL-NFR-005`: Strict ISO C99 Header Self-Containment
- **Specification**: Every HAL header shall be self-contained with include guards and compile cleanly under `-std=c99 -Wall -Wextra -Werror`.
- **Verification Method**: Automated Build.

---

## 3. Traceability Matrix

| Requirement ID | Interface Header (`CplxDrv/BldcMtrDrv/Hal/`) | BSW / Driver Consumers (`Docs/MUD/`) | Verification (`Tests/test_bldcmtrdrv.c`) |
|---|---|---|---|
| `REQ-HAL-FR-001` | `BldcMtrDrv_Hal_types.h` | All `Core_*`, `Bsw_*`, `GateDrv_*` | All unit tests |
| `REQ-HAL-FR-002` | `BldcMtrDrv_Hal_adc.h` | `Core_Mtr`, `Core_Ctn`, `Bsw_*` | `test_sense_and_tle9563_spi`, `test_closed_loop_sil_maxon_eci40` |
| `REQ-HAL-FR-003` | `BldcMtrDrv_Hal_gpio.h` | `Core_Mtr`, `Core_Ctn`, `Core_Strt`, `Bsw_*` | `test_sw_xor_3pin_mode_identical_behavior`, `test_pwm_16khz_bemf_sampling_mode`, `test_ra4m1_zc_sync_startup_and_polarity_diag` |
| `REQ-HAL-FR-004` | `BldcMtrDrv_Hal_irq.h` | `Core_Mtr`, `Core_Ctn`, `Core_Sense`, `Bsw_*` | Full `test_bldcmtrdrv.c` suite |
| `REQ-HAL-FR-005` | `BldcMtrDrv_Hal_pwm.h` | `Core_Mtr`, `Core_Ctn`, `Core_Ipd`, `Bsw_*` | `test_6pwm_3pwm_and_halfbridge_deadtime`, `test_protections_discrete_telemetry_autosar` |
| `REQ-HAL-FR-006` | `BldcMtrDrv_Hal_spi.h` | `GateDrv_TLE956x`, `Bsw_*` | `test_sense_and_tle9563_spi`, `test_tle956x_cleanroom_features_and_lin` |
| `REQ-HAL-FR-007` | `BldcMtrDrv_Hal_tmr.h` | `Core_Mtr`, `Core_Ctn`, `Core_Ipd`, `Core_Strt`, `Bsw_*` | `test_open_loop_to_running_and_q15_countdown`, `test_closed_loop_sil_maxon_eci40` |
| `REQ-HAL-FR-008` | `BldcMtrDrv_Hal_uart.h` | `Core_Telemetry`, `Bsw_*` | `test_protections_discrete_telemetry_autosar` |
| `REQ-HAL-FR-009` | `BldcMtrDrv_Hal_wdog.h` | `CplxDrv_BldcMtrDrv`, `Bsw_*` | Host SIL & target builds |
| `REQ-HAL-FR-010` | `gatedrv_if.h` | `Core_Mtr`, `GateDrv_TLE956x`, `GateDrv_Discrete` | `test_sense_and_tle9563_spi`, `test_protections_discrete_telemetry_autosar`, `test_tle956x_cleanroom_features_and_lin` |
| `REQ-HAL-NFR-001..005` | All `Hal/*.h` | `Docs/MUD/CplxDrv_BldcMtrDrv/` | Host SIL build & full `test_bldcmtrdrv.c` suite |
