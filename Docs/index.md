# BldcMtrDrv Engineering Wiki

Welcome to the **BldcMtrDrv** technical documentation portal — a multi-MCU, multi-SBC **3-phase sensorless BLDC motor controller** written in strict ISO C99 with pure Q15/Q30 fixed-point arithmetic, an AUTOSAR Classic layered architecture (`App/` → `Rte/` → `Os/` → `CplxDrv/` → `Bsw/`), and a real-time Host SIL workbench.

---

## Documentation Sections

<div class="grid cards" markdown>

-   **Features Overview**

    ---

    Complete 9-layer catalog of all system capabilities, hardware support, and verification coverage.

    [:octicons-arrow-right-24: Explore Features](Features/BldcMtrDrv_Features_Overview.md)

-   **Software Architecture**

    ---

    Static layered view, real-time dynamic sequence, portability/migration map, and architecture changelog.

    [:octicons-arrow-right-24: View Architecture](Arch/README.md)

-   **Requirements Specifications**

    ---

    Functional (FR) and Non-Functional (NFR) requirements for every module, traced to SIL tests and hardware targets.

    [:octicons-arrow-right-24: Browse Requirements](Requirements/README.md)

-   **MUD Function Flowcharts**

    ---

    Module Unit Design (MUD) Mermaid & PNG control-flow diagrams for all **553 functions** across **21 modules**.

    [:octicons-arrow-right-24: Open MUD Index](MUD/README.md)

-   **Build & Flash Guides**

    ---

    Standalone bare-metal cross-compilation, Renesas E2 Lite SWD flashing, and hardware bring-up instructions.

    [:octicons-arrow-right-24: RA4M1 Build & Flash](Build/RA4M1_Build_and_Flash_Guide.md)

-   **TLE956x SBC Driver Requirements**

    ---

    Clean-room unified non-blocking SPI driver specification for Infineon TLE9563-3QX (CAN/SWK) and TLE9564-QX (LIN 2.2).

    [:octicons-arrow-right-24: TLE956x Spec](TLE9563_Driver_Requirements.md)

</div>

---

## Quick Project Facts

| Property | Value |
|---|---|
| **Language & Standard** | Strict ISO C99 (`-Wall -Wextra -Werror -Wpedantic`), zero `float`/`double` in firmware |
| **Control Architecture** | AUTOSAR Classic (`App/SpeedController` Q15 PI @ 5 ms, `Rte/`, `Os/`, `CplxDrv/BldcMtrDrv/`, `Bsw/`) |
| **Supported MCUs** | Renesas RA4M1 (UNO R4 Minima, 48 MHz), STMicroelectronics STM32G431RB (NUCLEO-G431RB, 170 MHz), Host PC SIL |
| **Supported Gate Drivers** | Clean-room `TLE956x` (TLE9563-3QX & TLE9564-QX, async priority-FIFO SPI) and `Discrete_GateDrv` |
| **Verified Footprint (RA4M1)** | `27,776 B` Flash (`10.6%` of 256 KB) · `1,456 B` RAM (`4.4%` of 32 KB) |
| **Automated Verification** | 16/16 Host SIL test suites passing + verified closed-loop motor spin on RA4M1 hardware |
