# Gate Drivers (`GateDrv`) — Functional and Non-Functional Requirements Specification

## Document Information

| Field | Value |
|---|---|
| **Module** | Pluggable 3-Phase Gate-Driver Abstraction (`GateDrv_If_t`), Discrete MOSFET Adapter (`Discrete_GateDrv`), and TLE956x SBC Adapter (`TLE956x_Adapter` / `TLE956x`) |
| **Source Files** | `CplxDrv/BldcMtrDrv/Hal/gatedrv_if.h`, `CplxDrv/BldcMtrDrv/GateDrv/discrete/Discrete_GateDrv.h`, `CplxDrv/BldcMtrDrv/GateDrv/discrete/Discrete_GateDrv.c`, `CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x_Adapter.h`, `CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x.h` |
| **Target Hardware / Platform** | Hardware-agnostic ISO C99 Complex Driver layer; targets non-SPI discrete 6-MOSFET bridges with external op-amp CSA, Infineon TLE9563-3QX (CAN/SWK), and Infineon TLE9564-QX (LIN 2.2) across `host_sim`, `ra4m1_fsp`, and `stm32g431rb` |
| **Related Specifications** | [TLE9563_Driver_Requirements.md](../../TLE9563_Driver_Requirements.md) (detailed `REQ-FUNC-001..026` and `REQ-NF-001..015` for the clean-room TLE956x stack) |

---

## 1. Scope and Purpose

This specification defines the Functional (`REQ-GDRV-FR-xxx`) and Non-Functional (`REQ-GDRV-NFR-xxx`) requirements for the pluggable Gate-Driver layer in `CplxDrv/BldcMtrDrv/GateDrv/`. The layer decouples `Core/Mtr` and `Core/Sense` from concrete power-stage silicon through the `GateDrv_If_t` virtual method table (`gatedrv_if.h`), enabling drop-in replacement between:

1. **Discrete MOSFET Gate-Driver Adapter (`Discrete_GateDrv`)** — non-SPI GPIO-controlled 3-phase bridge with resistor-fixed external op-amp Current Sense Amplifier (CSA). Fully specified in Section 2.1 and 2.2 below.
2. **Infineon TLE956x SBC Gate-Driver Adapter (`TLE956x_Adapter` + `TLE956x`)** — clean-room, non-blocking asynchronous SPI SBC driver supporting TLE9563-3QX (5 V / 3.3 V CAN + SWK) and TLE9564-QX (5 V / 3.3 V LIN 2.2). Summarized and cross-referenced to [TLE9563_Driver_Requirements.md](../../TLE9563_Driver_Requirements.md) in Section 2.3.

---

## 2. Functional Requirements (`REQ-GDRV-FR`)

### 2.1 Common Pluggable Interface (`GateDrv_If_t` — `gatedrv_if.h`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-GDRV-FR-001** | P0 | **Uniform 8-Operation Vtable Contract (`GateDrv_Ops_t`)**: Every gate-driver adapter shall bind an immutable `const GateDrv_Ops_t` operations table and an opaque caller-allocated instance pointer `void *p_ctx` into a `GateDrv_If_t` handle. The vtable shall provide all 8 operations: `init`, `set_stage_enable`, `cyclic_task`, `service_watchdog`, `read_faults`, `clear_faults`, `set_pwm_mode`, and `set_csa_config`. | Compile-time type checking + `Tests/test_bldcmtrdrv.c` verifying both `Discrete_GateDrv` and `TLE956x_Adapter` execute through `Mtr_Init()` without modifying `Core/Mtr` or `Core/Sense`. |
| **REQ-GDRV-FR-002** | P0 | **Synchronized CSA Calibration Handoff (`set_csa_config`)**: Every adapter's `set_csa_config(p_ctx, gain_vv, dir, p_cal_out)` shall support `GateDrv_CsaDir_t` (`GATEDRV_CSA_UNIDIRECTIONAL = 0`, `GATEDRV_CSA_BIDIRECTIONAL = 1`) and populate `Sense_Cal_t` (`current_vref_mV`, `current_vos_mV`, `current_scale_num`, `current_scale_den`) atomically with hardware configuration so software current scaling matches analog front-end gain and bias. | Unit test verifying `Sense_RawToCurrent_mA()` accuracy across configured gains and directions. |

### 2.2 Discrete Gate-Driver Adapter (`Discrete_GateDrv.h` / `Discrete_GateDrv.c`)

| ID | Priority | Title & Requirement | Verification Method |
|---|---|---|---|
| **REQ-GDRV-FR-003** | P0 | **Instance Creation and Null-Pointer Safety (`Discrete_GateDrv_Create`)**: `Discrete_GateDrv_Create(p_ctx, p_cfg)` shall validate that both `p_ctx` and `p_cfg` are non-NULL; if either is NULL, it shall return a zeroed `GateDrv_If_t` (`{ NULL, NULL }`). On valid inputs, it shall deep-copy `*p_cfg` into `p_ctx->cfg`, initialize `p_ctx->stage_enabled = 0U`, and bind `p_ops = &k_Discrete_Ops` and `p_ctx = p_ctx`. | Unit test passing NULL `p_ctx`, NULL `p_cfg`, and valid pointers in `bldcmtrdrv_tests`. |
| **REQ-GDRV-FR-004** | P0 | **Safe Startup Initialization (`Discrete_Op_Init`)**: `init(p_raw_ctx)` shall return `HAL_ERR_PARAM` if `p_raw_ctx == NULL`. Otherwise, it shall drive `HAL_PIN_GATEDRV_EN` LOW (`0U`) via `BldcMtrDrv_Hal_Gpio_Write()`, set `p_ctx->stage_enabled = 0U`, and return `HAL_OK` so the 3-phase power stage remains disabled during boot. | `host_sim` unit test verifying `HostSim_GetPinOutput(HAL_PIN_GATEDRV_EN) == 0U` and `stage_enabled == 0U` after `init()`. |
| **REQ-GDRV-FR-005** | P0 | **Power-Stage Enable/Disable Control (`Discrete_Op_SetStageEnable`)**: `set_stage_enable(p_raw_ctx, enable)` shall return `HAL_ERR_PARAM` if `p_raw_ctx == NULL`. Otherwise, it shall normalize `enable` to `1U` (if `enable != 0U`) or `0U`, write that level to `HAL_PIN_GATEDRV_EN` via `BldcMtrDrv_Hal_Gpio_Write()`, mirror the normalized value in `p_ctx->stage_enabled`, and return `HAL_OK`. | `host_sim` unit test toggling `enable = 0`, `1`, and `0xFF` and asserting `HAL_PIN_GATEDRV_EN` output and `stage_enabled`. |
| **REQ-GDRV-FR-006** | P1 | **No-Op Cyclic Polling and Watchdog Hooks (`Discrete_Op_CyclicTask`, `Discrete_Op_ServiceWatchdog`)**: Because a discrete MOSFET bridge requires no SPI polling and has no external SBC watchdog, both `cyclic_task()` and `service_watchdog()` shall immediately return `HAL_OK` without performing bus I/O. | Unit test invoking both hooks and asserting `HAL_OK` with zero SPI transactions. |
| **REQ-GDRV-FR-007** | P0 | **Polarity-Normalized Hardware Fault Sampling (`Discrete_Op_ReadFaults`)**: `read_faults(p_raw_ctx, p_fault_raw)` shall return `HAL_ERR_PARAM` if `p_raw_ctx == NULL` or `p_fault_raw == NULL`. Otherwise, it shall read `HAL_PIN_GATEDRV_FAULT` via `BldcMtrDrv_Hal_Gpio_Read()` and normalize it to `*p_fault_raw = 1U` (fault active) or `0U` (no fault) according to `cfg.fault_active_low`: when `fault_active_low != 0U`, pin level `0U` reports fault `1U`; when `fault_active_low == 0U`, pin level `!= 0U` reports fault `1U`. | `host_sim` unit test exercising both `fault_active_low = 1` and `fault_active_low = 0` with pin levels `0` and `1`. |
| **REQ-GDRV-FR-008** | P0 | **Hardware Fault Clear Verification (`Discrete_Op_ClearFaults`)**: `clear_faults(p_raw_ctx)` shall re-sample the discrete fault pin via `Discrete_Op_ReadFaults()`. It shall propagate `HAL_ERR_PARAM` on NULL context, return `HAL_OK` if the normalized fault state is `0U` (fault cleared), and return `HAL_ERR_HW` if the hardware fault pin remains asserted (`!= 0U`). | `host_sim` unit test verifying `HAL_ERR_HW` while fault pin is asserted and `HAL_OK` once deasserted. |
| **REQ-GDRV-FR-009** | P1 | **Resistor-Fixed External Op-Amp CSA Calibration (`Discrete_Op_SetCsaConfig`)**: `set_csa_config(p_raw_ctx, gain_vv, dir, p_cal_out)` shall validate `p_raw_ctx != NULL`, `p_cal_out != NULL`, and `cfg.shunt_mOhm > 0` (returning `HAL_ERR_PARAM` otherwise). If `gain_vv != 0U` and `gain_vv != cfg.fixed_gain_vv`, it shall return `HAL_ERR_UNSUPPORTED` because hardware op-amp gain is resistor-fixed. On success, it shall populate `p_cal_out->current_vref_mV` (`cfg.csa_vref_bi_mV` for `GATEDRV_CSA_BIDIRECTIONAL`, else `cfg.csa_vref_uni_mV`), `current_vos_mV = cfg.vos_mV`, `current_scale_num = 1000`, and `current_scale_den = (int32_t)cfg.fixed_gain_vv * cfg.shunt_mOhm`, matching $I_{\text{mA}} = (V_{\text{cso,mV}} - V_{\text{ref,mV}} - V_{\text{os,mV}}) \cdot 1000 / (G \cdot R_{\text{m}\Omega})$. | Unit test verifying `gain_vv = 0`, `gain_vv = fixed_gain_vv`, unsupported gain rejection (`HAL_ERR_UNSUPPORTED`), `shunt_mOhm <= 0` rejection (`HAL_ERR_PARAM`), and uni/bidirectional bias fields. |
| **REQ-GDRV-FR-010** | P1 | **Dual 3-PWM / 6-PWM Mode Acceptance (`Discrete_Op_SetPwmMode`)**: `set_pwm_mode(p_raw_ctx, mode)` shall accept both `HAL_PWM_MODE_6PWM` and `HAL_PWM_MODE_3PWM` without requiring SPI configuration and return `HAL_OK`. | Unit test invoking `set_pwm_mode()` with both `Hal_PwmMode_t` values. |

### 2.3 TLE956x SBC Adapter & Clean-Room Driver Summary (`TLE956x_Adapter.h` / `TLE956x.h`)

Full functional and non-functional requirements for the clean-room Infineon TLE9563-3QX (CAN/SWK) and TLE9564-QX (LIN 2.2) driver stack are specified in **[Docs/TLE9563_Driver_Requirements.md](../../TLE9563_Driver_Requirements.md)** (`REQ-FUNC-001` through `REQ-FUNC-026` and `REQ-NF-001` through `REQ-NF-015`). The key adapter-level integration requirements binding `TLE956x` to `GateDrv_If_t` are summarized below:

| ID | Priority | Title & Requirement | Cross-Reference / Verification |
|---|---|---|---|
| **REQ-GDRV-FR-011** | P0 | **TLE956x Adapter Binding & Direct Driver Access (`TLE956x_Adapter_Create`, `TLE956x_Adapter_GetDriver`)**: `TLE956x_Adapter_Create(p_ctx, p_cfg)` shall bind static board parameters (`vcc1_mV`, `shunt_mOhm`, `vos_mV`, `init_gain_vv` in `{10, 20, 40, 60}`, `init_csa_dir`, `use_6pwm`, and optional custom profile fields `variant`, `gate_chg_step`, `gate_dchg_step`, `gate_fw_step`, `vds_hs_th`, `vds_ls_th`, `vds_filt`, `csa_cap`, `csa_oc_th`, `wd_mode`, `wd_period`, `use_custom_profile`) into `TLE956x_Adapter_t` and return a `GateDrv_If_t` handle. `TLE956x_Adapter_GetDriver()` shall return `&p_ctx->drv` (or `NULL` if `p_ctx == NULL`) for direct CAN/LIN, decoded diagnostics, or shadow RAM inspection. | Cross-ref: `REQ-FUNC-006`, `REQ-FUNC-007`, `REQ-FUNC-025` in [TLE9563_Driver_Requirements.md](../../TLE9563_Driver_Requirements.md). Verified in `bldcmtrdrv_tests`. |
| **REQ-GDRV-FR-012** | P0 | **TLE956x CSA Calibration Model (`TLE956x_Adapter_ComputeCal`)**: `TLE956x_Adapter_ComputeCal(p_cfg, gain_vv, dir, p_cal_inout)` shall validate non-NULL pointers, supported gain (`10`, `20`, `40`, or `60 V/V`), and `shunt_mOhm > 0`, and populate `Sense_Cal_t` using the TLE956x internal VCC1 bias model (`VCC1 / 5` for unidirectional, `VCC1 / 2` for bidirectional). | Cross-ref: `REQ-FUNC-016`, `REQ-FUNC-017` in [TLE9563_Driver_Requirements.md](../../TLE9563_Driver_Requirements.md). |
| **REQ-GDRV-FR-013** | P0 | **Asynchronous Non-Blocking SPI Transport, Priority FIFO & AUTOSAR CRC8-H2F**: The underlying `TLE956x_Drv_t` shall execute 32-bit LSB-first SPI transfers asynchronously via `BldcMtrDrv_Hal_Spi_TransferAsync()`, manage a static priority-capable FIFO (`TLE956X_CMD_QUEUE_SIZE`, supporting normal and urgent front-of-queue writes), compute AUTOSAR CRC8-H2F (`0x2F`, reflected LUT) via `TLE956x_CalcCrc8()`, and expose `g_tle956x_dbg` for live JTAG/SWD bitfield shadow inspection (`TLE956x_Shadow_t`). | Cross-ref: `REQ-FUNC-001`..`REQ-FUNC-005`, `REQ-FUNC-008` in [TLE9563_Driver_Requirements.md](../../TLE9563_Driver_Requirements.md). |
| **REQ-GDRV-FR-014** | P1 | **SIF-Driven Polling, Watchdog Parity, and `SUP_STAT` Maturation Debouncer**: `TLE956x_CyclicTask()` shall prioritize fault status reads indicated by `SIF` (byte 0) and round-robin enabled `TLE956X_POLL_*` registers (`TLE956X_POLL_DEFAULT_BLDC` by default) when `SIF == 0`. `TLE956x_ApplyWdParity()` shall maintain bit 15 even parity on `WD_CTRL (0x03)`. The adapter shall debounce `SUP_STAT` faults in `ServiceWatchdog` (10 ms cadence) using compile-time configurable thresholds: `TLE956X_SUP_FAULT_MATURE_TH = 5U` (50 ms), `TLE956X_SUP_FAULT_DEMATURE_TH = 10U` (100 ms), and `TLE956X_SUP_FAULT_PROBE_PERIOD = 10U` (100 ms). | Cross-ref: `REQ-FUNC-018`, `REQ-FUNC-023`, `REQ-FUNC-024`, `REQ-FUNC-025` in [TLE9563_Driver_Requirements.md](../../TLE9563_Driver_Requirements.md). |
| **REQ-GDRV-FR-015** | P1 | **Unified TLE9563 (CAN/SWK) & TLE9564 (LIN 2.2) Support**: The driver shall decode `FAM_PROD_STAT (0x70)` via `TLE956x_DecodeVariant()` and identify LIN variants via `TLE956x_IsLinVariant()`, supporting full BDRV, CP, VDS, BRAKE, HS1..3, PWM1..4, Timer1..2, WK4/5, CAN/SWK (TLE9563), and LIN 2.2 (TLE9564) register controls. | Cross-ref: `REQ-FUNC-006`, `REQ-FUNC-009`..`REQ-FUNC-015`, `REQ-FUNC-019`..`REQ-FUNC-022` in [TLE9563_Driver_Requirements.md](../../TLE9563_Driver_Requirements.md). |

---

## 3. Non-Functional Requirements (`REQ-GDRV-NFR`)

| ID | Priority | Title & Requirement | Quantitative Target / Verification |
|---|---|---|---|
| **REQ-GDRV-NFR-001** | P0 | **Zero Vendor Header Leakage**: Neither `GateDrv/discrete/` nor `GateDrv/tle9563/` shall include any MCU vendor SDK header (`hal_data.h`, `stm32g4xx.h`, etc.). All hardware access shall pass exclusively through `CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_*.h`. | CMake `target_include_directories` for `gatedrv_discrete` and `gatedrv_tle9563` expose only `Hal/` and the adapter's own directory. |
| **REQ-GDRV-NFR-002** | P0 | **Strict ISO C99 Compilation**: Both `gatedrv_discrete` and `gatedrv_tle9563` static libraries shall compile cleanly under ISO C99 (`CMAKE_C_STANDARD 99`, `CMAKE_C_EXTENSIONS OFF`) with `-Wall -Wextra -Werror -Wpedantic`. | Verified across `host_sim`, `ra4m1_fsp`, and `stm32g431rb` CMake builds with zero warnings. |
| **REQ-GDRV-NFR-003** | P0 | **Zero Dynamic Memory Allocation & Compact Static Footprint**: Gate-driver adapters shall perform zero heap allocations (`malloc`/`free`). `Discrete_GateDrv_t` shall consume `<= 32 bytes` of static RAM; `TLE956x_Drv_t` shall consume `<= 512 bytes` per instance (`REQ-NF-013`). | Static `sizeof()` inspection and map-file analysis. |
| **REQ-GDRV-NFR-004** | P0 | **Zero Runtime Blocking & Deterministic Execution**: `Discrete_GateDrv` operations shall execute in O(1) constant time (`< 2 us` on 48 MHz Cortex-M4) with zero loops. `TLE956x` runtime operations shall perform `0 us` SPI busy-wait and complete `TLE956x_CyclicTask()` within `<= 15 us` on RA4M1 (48 MHz) and `<= 5 us` on STM32G431 (170 MHz) (`REQ-NF-001`, `REQ-NF-002`). | Code inspection and `host_sim` async mock tests. |
| **REQ-GDRV-NFR-005** | P1 | **Multi-Instance Reentrancy**: Neither `Discrete_GateDrv` nor `TLE956x_Adapter` shall store mutable per-instance operational state in file-scope globals (except the read-only `k_Discrete_Ops` vtable and the diagnostic debug pointer `g_tle956x_dbg`), allowing caller-allocated multi-instance use. | Code review of `Discrete_GateDrv.c`, `TLE956x_Adapter.c`, and `TLE956x.c`. |
| **REQ-GDRV-NFR-006** | P1 | **English-Only Documentation & MISRA C:2012 Hygiene**: All code, comments, identifiers, and requirement artifacts shall be written exclusively in English using fixed-width `<stdint.h>` types, explicit null-pointer guards, and zero recursion. | Static review per `AGENTS.md`. |

---

## 4. Traceability Matrix

| Requirement Range | Design Documentation (`Docs/MUD/`) | Build Targets (`CMakeLists.txt`) | Verification Targets |
|---|---|---|---|
| `REQ-GDRV-FR-001..002` | `Docs/MUD/GateDrv_Discrete/`, `Docs/MUD/GateDrv_TLE956x/`, `Docs/MUD/Core_Mtr/` | `bldcmtrdrv_core`, `gatedrv_discrete`, `gatedrv_tle9563` | `bldcmtrdrv_tests` (`ctest`) |
| `REQ-GDRV-FR-003..010` | `Docs/MUD/GateDrv_Discrete/` | `gatedrv_discrete` (`-DBLDCMTRDRV_GATEDRV=discrete`) | `bldcmtrdrv_tests` (`Tests/test_bldcmtrdrv.c`) |
| `REQ-GDRV-FR-011..015` | `Docs/MUD/GateDrv_TLE956x/`, [TLE9563_Driver_Requirements.md](../../TLE9563_Driver_Requirements.md) | `gatedrv_tle9563` (`-DBLDCMTRDRV_GATEDRV=tle9563`) | `bldcmtrdrv_tests`, `bldcmtrdrv_ra4m1.elf`, `bldcmtrdrv_stm32g431.elf` |
| `REQ-GDRV-NFR-001..006` | `Docs/MUD/GateDrv_Discrete/`, `Docs/MUD/GateDrv_TLE956x/` | `gatedrv_discrete`, `gatedrv_tle9563` (`STRICT_C_FLAGS`) | CMake build matrix (`host_sim`, `ra4m1_fsp`, `stm32g431rb`) + `ctest` |
