# BldcMtrDrv — Master Requirements Index & Traceability Hub

## 1. Overview

This hub indexes all software functional and non-functional requirement specifications for the **BldcMtrDrv** sensorless 6-step BLDC motor drive stack, organized strictly by architectural layer from the AUTOSAR Application Layer down to MCU Basic Software (BSW) and Verification/Tooling.

### Companion Architecture & Design Documents

| Document | Path | Purpose |
|---|---|---|
| **System Features Overview** | [`../Features/BldcMtrDrv_Features_Overview.md`](../Features/BldcMtrDrv_Features_Overview.md) | End-to-end catalog of all features across all 9 architectural layers + summary verification matrix |
| **Architecture Changelog** | [`../Arch/architecture_changelog.md`](../Arch/architecture_changelog.md) | Revision history, verified footprints, and architectural deltas across `static_architecture`, `dynamic_architecture`, and `portability_map` |
| **Module Unit Design (MUD)** | [`../MUD/README.md`](../MUD/README.md) | Auto-generated Mermaid `.mmd` and `.png` control-flow diagrams for all 21 modules (553 functions) |

---

## 2. Requirements Specification Index

### 2.1 Application, RTE & OS Layers (`App_Rte_Os/`)

| Layer | Specification | Requirement Prefixes | Covered Source Modules |
|---|---|---|---|
| **Application SW-C** | [`App_SpeedController_Requirements.md`](App_Rte_Os/App_SpeedController_Requirements.md) | `REQ-APP-FR-*`, `REQ-APP-NFR-*` | `App/SpeedController.{c,h}`, `App/SpeedController_Cfg.h` |
| **AUTOSAR RTE** | [`Rte_Requirements.md`](App_Rte_Os/Rte_Requirements.md) | `REQ-RTE-FR-*`, `REQ-RTE-NFR-*` | `Rte/Rte.{c,h}`, `Rte_Type.h`, `Rte_SpeedController.h`, `Rte_BldcMtrDrv.h` |
| **Periodic OS** | [`Os_Requirements.md`](App_Rte_Os/Os_Requirements.md) | `REQ-OS-FR-*`, `REQ-OS-NFR-*` | `Os/Os.{c,h}`, `Os/Os_Port.h` |

### 2.2 Complex Device Driver & HAL Contracts (`CplxDrv/`)

| Layer / Module | Specification | Requirement Prefixes | Covered Source Modules |
|---|---|---|---|
| **Driver Interaction Layer (CDD)** | [`BldcMtrDrv_Cdd_Requirements.md`](CplxDrv/BldcMtrDrv_Cdd_Requirements.md) | `REQ-CDD-FR-*`, `REQ-CDD-NFR-*` | `CplxDrv/BldcMtrDrv/BldcMtrDrv.c`, `Cfg/*.h` |
| **Motor Control FSM** | [`Core_Mtr_Requirements.md`](CplxDrv/Core_Mtr_Requirements.md) | `REQ-MTR-FR-*`, `REQ-MTR-NFR-*` | `CplxDrv/BldcMtrDrv/Core/Mtr/Mtr.{c,h}` |
| **Commutation & BEMF Engine** | [`Core_Ctn_Requirements.md`](CplxDrv/Core_Ctn_Requirements.md) | `REQ-CTN-FR-*`, `REQ-CTN-NFR-*` | `CplxDrv/BldcMtrDrv/Core/Ctn/Ctn.{c,h}` |
| **IPD & Open-Loop Startup** | [`Core_Ipd_Strt_Requirements.md`](CplxDrv/Core_Ipd_Strt_Requirements.md) | `REQ-IPD-FR-*`, `REQ-STRT-FR-*`, `REQ-IPD-NFR-*`, `REQ-STRT-NFR-*` | `Core/Ipd/Ipd.{c,h}`, `Core/Strt/Strt.{c,h}`, `Cfg/Start_Cfg.h` |
| **Sense, Q15 Math & Telemetry** | [`Core_Sense_Math_Telemetry_Requirements.md`](CplxDrv/Core_Sense_Math_Telemetry_Requirements.md) | `REQ-SNS-FR-*`, `REQ-Q15-FR-*`, `REQ-TLM-FR-*`, `*-NFR-*` | `Core/Sense/Sense.{c,h}`, `Core/Math/Q15.h`, `Core/Telemetry/Telemetry.{c,h}` |
| **HAL & GateDrv Contracts** | [`Hal_Contracts_Requirements.md`](CplxDrv/Hal_Contracts_Requirements.md) | `REQ-HAL-FR-*`, `REQ-HAL-NFR-*` | `CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_*.h`, `gatedrv_if.h` |

### 2.3 Gate Drivers & Board Support Packages (`GateDrv_Bsp/`)

| Layer / Module | Specification | Requirement Prefixes | Covered Source Modules |
|---|---|---|---|
| **Pluggable Gate Drivers** | [`GateDrv_Requirements.md`](GateDrv_Bsp/GateDrv_Requirements.md) | `REQ-GDRV-FR-*`, `REQ-GDRV-NFR-*` | `GateDrv/tle9563/TLE956x_Adapter.{c,h}`, `GateDrv/discrete/Discrete_GateDrv.{c,h}` |
| **TLE956x SBC Driver (Detailed)** | [`../TLE9563_Driver_Requirements.md`](../TLE9563_Driver_Requirements.md) | `REQ-FUNC-001..026`, `REQ-NF-001..015` | `GateDrv/tle9563/TLE956x*.{c,h}` (TLE9563-3QX CAN/SWK & TLE9564-QX LIN) |
| **Board Support Packages** | [`Bsp_Requirements.md`](GateDrv_Bsp/Bsp_Requirements.md) | `REQ-BSP-FR-*`, `REQ-BSP-NFR-*` | `Bsp/Bsp_Board.h`, `Bsp/{host_sim,ra4m1_tle9563,stm32g431rb}/*` |

### 2.4 MCU & Host Basic Software Ports (`Bsw/`)

| Target Port | Specification | Requirement Prefixes | Covered Source Modules |
|---|---|---|---|
| **Renesas RA4M1 (UNO R4 Minima)** | [`Bsw_Ra4m1_Requirements.md`](Bsw/Bsw_Ra4m1_Requirements.md) | `REQ-RA4M1-FR-*`, `REQ-RA4M1-NFR-*` | `Bsw/ra4m1_fsp/{Ra4m1_BldcMtrDrv_Hal.c,Ra4m1_Main.c,Ra4m1_Startup.c,ra_gen/*,linker/*}` |
| **STMicroelectronics NUCLEO-G431RB** | [`Bsw_Stm32g431_Requirements.md`](Bsw/Bsw_Stm32g431_Requirements.md) | `REQ-STM32-FR-*`, `REQ-STM32-NFR-*` | `Bsw/stm32g431rb/{Stm32g431_BldcMtrDrv_Hal.c,Stm32g431_Main.c,Stm32g431_Startup.c,cmsis/*,ll/*,linker/*}` |
| **Host SIL HAL & Plant Model** | [`Bsw_HostSim_Requirements.md`](Bsw/Bsw_HostSim_Requirements.md) | `REQ-SIM-FR-*`, `REQ-SIM-NFR-*` | `Bsw/host_sim/{HostSim_BldcMtrDrv_Hal.c,MotorPlant_Sim.c}` |

### 2.5 Verification, SIL Studio & Engineering Tooling (`Verification_Tools/`)

| Scope | Specification | Requirement Prefixes | Covered Source Modules |
|---|---|---|---|
| **Tests, SIL Studio, Tools & Build** | [`Tests_And_Tools_Requirements.md`](Verification_Tools/Tests_And_Tools_Requirements.md) | `REQ-TST-FR-*`, `REQ-TST-NFR-*`, `REQ-TOOL-FR-*`, `REQ-TOOL-NFR-*` | `Tests/test_bldcmtrdrv.c`, `Tools/{SimServer,Export,ArchRender,MudGen,Build}/*`, `CMakeLists.txt` |

---

## 3. End-to-End Traceability Architecture

```mermaid
flowchart TD
    FEAT["Features Overview<br/>Docs/Features/BldcMtrDrv_Features_Overview.md"]
    HUB["Master Requirements Hub<br/>Docs/Requirements/README.md"]

    APP["App / RTE / OS Specs<br/>App_Rte_Os/"]
    CDD["Complex Driver & HAL Specs<br/>CplxDrv/"]
    GDRV["GateDrv, TLE956x & BSP Specs<br/>GateDrv_Bsp/ + TLE9563_Driver_Requirements.md"]
    BSW["MCU & HostSim BSW Specs<br/>Bsw/"]
    VER["Verification & Tools Specs<br/>Verification_Tools/"]

    MUD["Module Unit Design Flowcharts<br/>Docs/MUD/ (21 modules / 553 functions)"]
    SIL["16-Suite SIL Harness & Studio<br/>Tests/test_bldcmtrdrv.c + Tools/SimServer/"]
    HW["Target Firmware Builds<br/>RA4M1 HW Verified | STM32G431 Build Verified"]

    FEAT --> HUB
    HUB --> APP
    HUB --> CDD
    HUB --> GDRV
    HUB --> BSW
    HUB --> VER

    APP --> MUD
    CDD --> MUD
    GDRV --> MUD
    BSW --> MUD

    VER --> SIL
    BSW --> HW
    CDD --> SIL
```

---

## 4. Verification Baseline Summary

| Target / Environment | Verification Evidence | Status |
|---|---|---|
| **Host SIL (`host_sim`)** | `build/bldcmtrdrv_tests.exe` via CTest (`Tests/test_bldcmtrdrv.c`) | **16/16 suites PASS**, 0 compiler warnings (`-Wall -Wextra -Werror -Wpedantic`) |
| **Renesas RA4M1 (`ra4m1_fsp`)** | `build_ra4m1/bldcmtrdrv_ra4m1.elf` + live closed-loop spin on Arduino UNO R4 Minima + Infineon TLE9563-3QX shield | **HW Verified** (`27,776 B` Flash / `1,456 B` RAM, 0 warnings) |
| **STMicroelectronics NUCLEO-G431RB (`stm32g431rb`)** | `build_stm32g431/bldcmtrdrv_stm32g431.{elf,bin,hex,srec}` (CMSIS + STM32G4 LL) | **Cross-Compile Verified** (0 warnings) |
| **Documentation & MUD** | `Docs/Arch/*.{mmd,html,png}` + `Docs/MUD/` (`21` modules, `553` functions) | **Up to Date** (Rev 2026-12-18) |
