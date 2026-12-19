# Core Sensing, Q15 Fixed-Point Math & Telemetry (`Core/Sense`, `Core/Math`, `Core/Telemetry`) — Software Requirements Specification

| Field | Value |
|---|---|
| **Modules** | `Core/Sense` (Linear Analog Scaling), `Core/Math/Q15` (Fixed-Point Arithmetic), `Core/Telemetry` (Non-Blocking Binary Protocol & Decimal ASCII Encoder) |
| **Source Files** | `CplxDrv/BldcMtrDrv/Core/Sense/Sense.h`, `Sense.c`, `CplxDrv/BldcMtrDrv/Core/Math/Q15.h`, `CplxDrv/BldcMtrDrv/Core/Telemetry/Telemetry.h`, `Telemetry.c`, `CplxDrv/BldcMtrDrv/Cfg/Telemetry_Cfg.h` |
| **Scope** | Integer linear conversion of raw ADC counts to signed phase current (mA) and DC bus voltage (mV) with atomic calibration updates; header-only Q15 fixed-point ratio, multiply, unsigned scaling, first-order IIR filter, and phase-advance fraction primitives; handle-based binary telemetry framing (`STX`/`LEN`/`ID`/`DATA`/`CRC8-XOR`/`ETX`) and `printf`-free signed decimal formatting. |
| **Design Traceability** | `Docs/MUD/Core_Sense/`, `Docs/MUD/Core_Math_Q15/`, `Docs/MUD/Core_Telemetry/` |
| **Verification Traceability** | `Tests/test_bldcmtrdrv.c` |

---

## 1. Functional Requirements — Analog Sensing (`Core/Sense`)

### `REQ-SNS-FR-001`: Calibration Validation and Initialization (`Sense_Init`)
- **Title**: Upfront Zero-Divisor Rejection and Calibration Binding
- **Specification**: `Sense_Init(p_ctx, p_cal)` shall return `HAL_ERR_PARAM` if `p_ctx == NULL`, `p_cal == NULL`, `p_cal->adc_counts_max == 0U`, `p_cal->current_scale_den == 0`, or `p_cal->vbus_div_den == 0U`. Otherwise it shall copy `*p_cal` into `p_ctx->cal` and return `HAL_OK`.
- **Verification Method**: Unit Test (`test_sense_and_tle9563_spi`).

### `REQ-SNS-FR-002`: Atomic Runtime Calibration Update (`Sense_UpdateCal`)
- **Title**: Torn-Read-Free Calibration Swap
- **Specification**: `Sense_UpdateCal(p_ctx, p_cal)` shall apply the same `NULL` and zero-divisor validation as `Sense_Init`, and then copy `*p_cal` into `p_ctx->cal` inside a `BldcMtrDrv_Hal_Irq_EnterCritical()` / `ExitCritical()` critical section so the 16 kHz ADC EOC ISR never observes a partially updated calibration structure (e.g., during runtime CSA gain/direction reconfiguration).
- **Verification Method**: Unit Test (`test_sense_and_tle9563_spi`).

### `REQ-SNS-FR-003`: Raw ADC to Signed Phase Current Conversion (`Sense_RawToCurrent_mA`)
- **Title**: 64-Bit Overflow-Free Linear Current Scaling
- **Specification**: `Sense_RawToCurrent_mA(p_ctx, raw)` shall return `0` if `p_ctx == NULL`, `adc_counts_max == 0U`, or `current_scale_den == 0`. Otherwise it shall compute signed current in milliamps using 64-bit signed intermediate arithmetic (`int64_t`):
  1. `v_out_mV = ((int64_t)raw * vadc_ref_mV) / adc_counts_max`
  2. `v_diff_mV = v_out_mV - current_vref_mV - current_vos_mV`
  3. `current_mA = (v_diff_mV * current_scale_num) / current_scale_den`
  and return `(int32_t)current_mA`.
- **Verification Method**: Unit Test (`test_sense_and_tle9563_spi`).

### `REQ-SNS-FR-004`: Raw ADC to DC Bus Voltage Conversion (`Sense_RawToVbus_mV`)
- **Title**: Single-Division 64-Bit Bus Voltage Scaling
- **Specification**: `Sense_RawToVbus_mV(p_ctx, raw)` shall return `0U` if `p_ctx == NULL`, `adc_counts_max == 0U`, `vbus_div_den == 0U`, or `vadc_ref_mV <= 0`. Otherwise it shall combine the resistor divider ratio before performing a single 64-bit unsigned division to maximize integer precision:
  `vbus_mV = (uint32_t)(((uint64_t)raw * vadc_ref_mV * vbus_div_num) / ((uint64_t)adc_counts_max * vbus_div_den))`.
- **Verification Method**: Unit Test (`test_sense_and_tle9563_spi`).

---

## 2. Functional Requirements — Q15 Fixed-Point Math (`Core/Math/Q15.h`)

### `REQ-Q15-FR-001`: Q15 Type and Fundamental Constants
- **Title**: Q15 Representation (`scale = 2^15 = 32768`)
- **Specification**: `Q15.h` shall define `typedef int16_t q15_t` covering `[-1.0, +0.999969]` (`[-32768, +32767]`) and exact constants: `Q15_SHIFT = 15U`, `Q15_SCALE = 32768L`, `Q15_ONE = 32767`, `Q15_HALF = 16384`, and `Q15_ROUND = 16384LL` (0.5 LSB rounding bias `2^14`).
- **Verification Method**: Unit Test (`test_q15_math_and_phase_advance`).

### `REQ-Q15-FR-002`: Ratio-to-Q15 Conversion (`Q15_FromRatio`)
- **Title**: Symmetric Half-Away-From-Zero Ratio Conversion
- **Specification**: `Q15_FromRatio(num, den)` shall return `0` when `den == 0`. Otherwise it shall compute `scaled = (int64_t)num * 32768` and return `(int32_t)((scaled + den/2) / den)` for `scaled >= 0` or `(int32_t)((scaled - den/2) / den)` for `scaled < 0`.
- **Verification Method**: Unit Test (`test_q15_math_and_phase_advance`).

### `REQ-Q15-FR-003`: Signed Q15 Multiplication (`Q15_Mul`) and Unsigned Tick Scaling (`Q15_MulU32`)
- **Title**: 64-Bit Intermediate Rounded Fixed-Point Multiplication
- **Specification**:
  - `Q15_Mul(a_q15, b_q15)` shall compute `prod = (int64_t)a_q15 * b_q15` and return `(int32_t)((prod + 16384) >> 15)` for `prod >= 0` or `(int32_t)((prod - 16384) >> 15)` for `prod < 0`.
  - `Q15_MulU32(val, frac_q15)` shall clamp output to `0U` when `frac_q15 <= 0`; otherwise promote to `uint64_t` and return `(uint32_t)(((uint64_t)val * (uint64_t)(uint32_t)frac_q15 + 16384ULL) >> 15U)` to prevent overflow on high-frequency CPU tick counts.
- **Verification Method**: Unit Test (`test_q15_math_and_phase_advance`).

### `REQ-Q15-FR-004`: First-Order Q15 IIR Low-Pass Filter (`Q15_IirFilterU32`)
- **Title**: Unsigned 32-Bit Exponential Smoothing Filter
- **Specification**: `Q15_IirFilterU32(old_val, new_val, alpha_q15)` shall return `new_val` if `alpha_q15 <= 0`, `old_val` if `alpha_q15 >= Q15_SCALE` (`32768`), and otherwise `Q15_MulU32(old_val, alpha_q15) + Q15_MulU32(new_val, Q15_SCALE - alpha_q15)`.
- **Verification Method**: Unit Test (`test_q15_math_and_phase_advance`).

### `REQ-Q15-FR-005`: Electrical Phase-Advance to Commutation Delay Fraction (`Q15_CommDelayFracFromAdvDegX10`)
- **Title**: `(30.0 deg - phaseAdvance) / 60.0 deg` in Q15
- **Specification**: `Q15_CommDelayFracFromAdvDegX10(phase_adv_deg_x10)` shall return `0` for `phase_adv_deg_x10 >= 300U` (`>= 30.0 deg`), and otherwise compute `(((uint64_t)(300U - phase_adv_deg_x10) * 32768ULL + 300ULL) / 600ULL)`:
  - `0` (`0.0 deg`) -> `16384` (`0.5000` of a 60 deg sector)
  - `150` (`15.0 deg`) -> `8192` (`0.2500` of a 60 deg sector)
  - `300` (`30.0 deg`) -> `0` (`0.0000` -> immediate commutation on ZC)
- **Verification Method**: Unit Test (`test_q15_math_and_phase_advance`).

---

## 3. Functional Requirements — Binary Telemetry (`Core/Telemetry`)

### `REQ-TLM-FR-001`: Telemetry Initialization (`Telemetry_Init`)
- **Title**: Logical UART Binding and Initialization
- **Specification**: `Telemetry_Init(p_ctx, port)` shall return `HAL_ERR_PARAM` if `p_ctx == NULL`; otherwise store `p_ctx->port = port` and return `BldcMtrDrv_Hal_Uart_Init(port)`.
- **Verification Method**: Unit Test (`test_protections_discrete_telemetry_autosar`).

### `REQ-TLM-FR-002`: Binary Wire Framing and Longitudinal `CRC8-XOR`
- **Title**: Deterministic Binary Frame Assembly (`[STX][LEN][ID][DATA...][CRC8-XOR][ETX]`)
- **Specification**: Every binary telemetry frame assembled by `Telemetry_SendFrame` shall conform to `Telemetry_Cfg.h`:
  - Byte `0`: `TELEM_CFG_FRAME_START` (`0x02U`, STX)
  - Byte `1`: `dlen` (payload byte count, `0 .. TELEM_CFG_MAX_PAYLOAD [16U]`)
  - Byte `2`: `id` (`TELEM_FRAME_ID_*`)
  - Bytes `3 .. 2 + dlen`: big-endian payload bytes
  - Byte `3 + dlen`: `CRC8-XOR` = bitwise XOR over bytes `1 .. 2 + dlen` (`LEN ^ ID ^ DATA[0] ^ ... ^ DATA[dlen-1]`)
  - Byte `4 + dlen`: `TELEM_CFG_FRAME_END` (`0x03U`, ETX)
  The complete `5 + dlen` byte frame shall be enqueued non-blocking via `BldcMtrDrv_Hal_Uart_Write(p_ctx->port, frame, 5 + dlen)`. Frames with `p_ctx == NULL`, `dlen > 16U`, or `(dlen > 0 && p_payload == NULL)` shall be silently dropped.
- **Verification Method**: Unit Test (`test_protections_discrete_telemetry_autosar`).

### `REQ-TLM-FR-003`: Seven Standard Telemetry Frame Encoders and Burst Helper
- **Title**: Big-Endian Typed Encoders and `Telemetry_SendAll`
- **Specification**: `Core/Telemetry` shall provide big-endian encoders for all 7 protocol IDs defined in `Telemetry_Cfg.h`:
  - `Telemetry_SendSpeed`: ID `0x01U`, `uint16_t` RPM (2 bytes)
  - `Telemetry_SendCurrent`: ID `0x02U`, `int32_t` mA cast to `uint32_t` before shifting (4 bytes)
  - `Telemetry_SendVbus`: ID `0x03U`, `uint32_t` mV (4 bytes)
  - `Telemetry_SendState`: ID `0x04U`, `uint8_t` `Mtr_State_t` (1 byte)
  - `Telemetry_SendDuty`: ID `0x05U`, `uint16_t` permille `0..1000` (2 bytes)
  - `Telemetry_SendFault`: ID `0x06U`, `uint16_t` `MTR_FAULT_*` bitmask (2 bytes)
  - `Telemetry_SendSector`: ID `0x07U`, `uint8_t` sector `0..5` (1 byte)
  `Telemetry_SendAll` shall enqueue all 7 frames in exact order (`Speed`, `Current`, `Vbus`, `State`, `Duty`, `Fault`, `Sector`).
- **Verification Method**: Unit Test (`test_protections_discrete_telemetry_autosar`).

### `REQ-TLM-FR-004`: `printf`-Free Signed 32-Bit Decimal ASCII Formatting (`Telemetry_SendIntDecimal`)
- **Title**: Overflow-Safe Signed Integer-to-ASCII Encoder
- **Specification**: `Telemetry_SendIntDecimal(p_ctx, value)` shall format any `int32_t` value (including `0` and `INT32_MIN = -2147483648` via `uval = (uint32_t)(-(value + 1)) + 1U` to avoid signed negation UB) into a 12-byte stack buffer without `printf`/`snprintf`, reverse digits in place, and enqueue via `BldcMtrDrv_Hal_Uart_Write(p_ctx->port, buf, idx)`.
- **Verification Method**: Unit Test (`test_protections_discrete_telemetry_autosar`), Code Inspection (`Telemetry.c`).

---

## 4. Non-Functional Requirements (`Core/Sense`, `Core/Math`, `Core/Telemetry`)

### `REQ-CORE-UTIL-NFR-001`: Zero MCU/SBC Hardware Dependencies
- **Specification**: `Sense.*`, `Q15.h`, `Telemetry.*`, and `Telemetry_Cfg.h` shall have zero MCU/SBC register dependencies. `Q15.h` shall depend solely on `<stdint.h>`.
- **Verification Method**: Static Analysis / Host SIL Build.

### `REQ-CORE-UTIL-NFR-002`: Zero Floating-Point Arithmetic and Zero `stdio` (`printf`)
- **Specification**: None of these modules shall use `float`, `double`, `<math.h>`, or `<stdio.h>` (`printf`/`sprintf`).
- **Verification Method**: Compiler Flags / Symbol Table Audit.

### `REQ-CORE-UTIL-NFR-003`: ISR Safety and Non-Blocking Determinism
- **Specification**: `Sense_RawToCurrent_mA`, `Sense_RawToVbus_mV`, and all `Q15_*` inline functions shall be pure, reentrant, O(1), and safe to invoke from 16 kHz ADC and BEMF ZC ISRs. `Telemetry_*` functions shall enqueue strictly into the non-blocking HAL UART TX ring buffer with zero busy-wait.
- **Verification Method**: Code Inspection and Host SIL Timing.

### `REQ-CORE-UTIL-NFR-004`: Handle-Based Reentrancy
- **Specification**: `Sense_t` and `Telemetry_t` shall encapsulate all instance state with zero file-scope mutable globals, supporting multiple independent motor/UART instances.
- **Verification Method**: Static Inspection.

### `REQ-CORE-UTIL-NFR-005`: Strict ISO C99 Compliance
- **Specification**: All headers and translation units shall compile cleanly under `-std=c99 -Wall -Wextra -Werror` with zero signed-shift UB, zero integer overflow UB, and explicit `NULL` pointer guards.
- **Verification Method**: Automated Build.

---

## 5. Traceability Matrix

| Requirement ID | Implementation | MUD Design (`Docs/MUD/`) | Verification (`Tests/test_bldcmtrdrv.c`) |
|---|---|---|---|
| `REQ-SNS-FR-001` | `Sense_Init` | `Core_Sense/Sense_Init.mmd` | `test_sense_and_tle9563_spi` |
| `REQ-SNS-FR-002` | `Sense_UpdateCal` | `Core_Sense/Sense_UpdateCal.mmd` | `test_sense_and_tle9563_spi` |
| `REQ-SNS-FR-003` | `Sense_RawToCurrent_mA` | `Core_Sense/Sense_RawToCurrent_mA.mmd` | `test_sense_and_tle9563_spi` |
| `REQ-SNS-FR-004` | `Sense_RawToVbus_mV` | `Core_Sense/Sense_RawToVbus_mV.mmd` | `test_sense_and_tle9563_spi` |
| `REQ-Q15-FR-001..005` | `Q15.h` (`Q15_FromRatio`, `Q15_Mul`, `Q15_MulU32`, `Q15_IirFilterU32`, `Q15_CommDelayFracFromAdvDegX10`) | `Core_Math_Q15/` | `test_q15_math_and_phase_advance` |
| `REQ-TLM-FR-001` | `Telemetry_Init` | `Core_Telemetry/Telemetry_Init.mmd` | `test_protections_discrete_telemetry_autosar` |
| `REQ-TLM-FR-002` | `Telemetry_SendFrame`, `Telemetry_Crc8Xor`, `Telemetry_Cfg.h` | `Core_Telemetry/Telemetry_SendFrame.mmd`, `Core_Telemetry/Telemetry_Crc8Xor.mmd` | `test_protections_discrete_telemetry_autosar` |
| `REQ-TLM-FR-003` | `Telemetry_SendSpeed/Current/Vbus/State/Duty/Fault/Sector/All` | `Core_Telemetry/Telemetry_Send*.mmd` | `test_protections_discrete_telemetry_autosar` |
| `REQ-TLM-FR-004` | `Telemetry_SendIntDecimal` | `Core_Telemetry/Telemetry_SendIntDecimal.mmd` | `test_protections_discrete_telemetry_autosar` |
| `REQ-CORE-UTIL-NFR-001..005` | `Sense.*`, `Q15.h`, `Telemetry.*`, `Telemetry_Cfg.h` | `Core_Sense/`, `Core_Math_Q15/`, `Core_Telemetry/` | Host SIL build & full `test_bldcmtrdrv.c` suite |
