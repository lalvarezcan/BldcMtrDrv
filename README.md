# BldcMtrDrv — Sensorless 6-Step BLDC Motor Driver & Real-Time SIL Studio

**BldcMtrDrv** is a modular, hardware- and SBC-agnostic ISO C99 **sensorless 6-step trapezoidal BLDC motor driver** featuring fixed-point Q15 commutation timing, Inductance-Sense (IPD) startup, dual BEMF zero-crossing sensing topologies (`HW_XOR` 1-pin / `SW_XOR` 3-pin) and sampling modes (`EXT_IRQ` / synchronous `16 kHz PWM ISR`), pluggable gate-driver adapters (**Infineon TLE9563-3QX** & discrete MOSFET bridge), standalone bare-metal **Renesas RA4M1** firmware, a **Renesas RH850/F1K** port, and a **60 FPS GPU-accelerated Software-in-the-Loop (SIL) Studio**.

---

## Key Features

- **100% Portable ISO C99 Core (`Core/`, `Interfaces/`, `Cfg/`)**: Zero MCU registers, zero vendor SDK headers, and zero floating-point math in real-time control paths (`-Wall -Wextra -Werror -Wpedantic`).
- **Fixed-Point Q15 Commutation & Phase Advance (`Core/Ctn/`, `Core/Math/Q15.h`)**:
  - CPU-tick high-resolution period measurement with Q15 IIR filtering.
  - Configurable `0.0°e – 30.0°e` comparator lag / phase-advance compensation.
  - Supports **1-pin physical XOR** (`HAL_BEMF_MODE_HW_XOR`) and **3-pin software XOR** (`HAL_BEMF_MODE_SW_XOR_3PIN`) with direction-aware 6-state comparator sequence validation.
  - Supports **asynchronous external pin IRQ** (`HAL_BEMF_SAMPLE_EXT_IRQ`) and **synchronous 16 kHz PWM ISR sampling** (`HAL_BEMF_SAMPLE_PWM_16KHZ`) with blanking-window edge rollback (`Hal_Gpio_RejectZcEdge()`) and half-period (`31.25 µs`) sampling-latency phase compensation.
- **Deterministic 7-State Motor FSM (`Core/Mtr/`)**:
  - `STANDSTILL` → `INDUCTANCE_SENSE (IPD)` → optional fallback `ALIGN` → `OPEN_LOOP` → `RUNNING` → `STALL` (auto-recovery when duty `< 2.0%`) / `FAULT` (latched HW/electrical protection).
  - Sub-cycle ADC EOC overcurrent trip, DC-bus OV/UV monitoring, gate-driver fault IRQ (`INTN`), and stall watchdog.
- **Pluggable Gate-Driver / SBC Abstraction (`Interfaces/gatedrv_if.h`, `Drivers/GateDrv/`)**:
  - **Infineon TLE9563-3QX** (SPI Mode 1, LSB-first, CRC8-H2F, watchdog servicing, CSA gain/direction config, bridge diagnostics).
  - **Discrete 6-MOSFET Bridge** reference adapter (no SPI SBC required).
- **AUTOSAR SW-C Adapter (`App/BldcMtrDrv_Autosar.c`)**: Exposes `R_BldcMtrDrv_Init()`, `R_BldcMtrDrv_Cyclic_1ms()`, and `R_BldcMtrDrv_Cyclic()` wired exclusively to `Bsp/`, `Core/`, and `Interfaces/`.
- **Real-Time 60 FPS SIL Studio (`Tools/SimServer/`)**:
  - Native C99 physics engine modeling a 6-MOSFET inverter (`NVMFWS2D9N04XM`) + **Maxon EC-i 40** (7 pole pairs, 18 V, 70 W) at `5 µs` resolution.
  - Concurrent 3-thread architecture (native C physics thread, Web Worker RL/PWM ODE synthesis, WebGL2 anti-aliased multi-channel oscilloscope) with a native Windows desktop launcher (`bldcmtrdrv_studio.exe`).

---

## Architecture

BldcMtrDrv enforces strict unidirectional dependency boundaries so that changing the MCU, board pinout, or gate driver never modifies `Core/`.

![Static Architecture](Docs/Arch/static_architecture.png)

### Detailed Architecture Diagrams

Interactive HTML viewers, Mermaid sources, and high-resolution PNGs are maintained in [`Docs/Arch/`](Docs/Arch/):

| Diagram | Interactive HTML | PNG | Mermaid Source |
|---|---|---|---|
| **Static Layered Architecture** | [static_architecture.html](Docs/Arch/static_architecture.html) | [static_architecture.png](Docs/Arch/static_architecture.png) | [static_architecture.mmd](Docs/Arch/static_architecture.mmd) |
| **Dynamic Runtime & ISR Sequence** | [dynamic_architecture.html](Docs/Arch/dynamic_architecture.html) | [dynamic_architecture.png](Docs/Arch/dynamic_architecture.png) | [dynamic_architecture.mmd](Docs/Arch/dynamic_architecture.mmd) |
| **Portability & Porting Tiers** | [portability_map.html](Docs/Arch/portability_map.html) | [portability_map.png](Docs/Arch/portability_map.png) | [portability_map.mmd](Docs/Arch/portability_map.mmd) |

See [`Docs/Arch/architecture_changelog.md`](Docs/Arch/architecture_changelog.md) for revision history and architectural deltas.

### Repository Layout

```text
BldcMtrDrv/
├── App/
│   └── BldcMtrDrv_Autosar.c       # AUTOSAR SW-C runnables (R_BldcMtrDrv_Init / Cyclic_1ms / Cyclic)
├── Bsp/                           # Board Support Packages (pinout, shunt, ADC/VBUS scaling, SBC wiring)
│   ├── Bsp_Board.h                # Common BSP contract
│   ├── host_sim/                  # Host SIL BSP
│   ├── ra4m1_tle9563/             # Arduino UNO R4 Minima + Infineon BLDC Shield TLE9563-3QX
│   └── rh850_f1k/                 # Renesas RH850/F1K + TLE9563-3QX
├── Cfg/                           # Hardware-agnostic motor, startup & telemetry configuration headers
│   ├── Motor_Cfg.h                # Pole pairs, VBUS UV/OV, OC, blanking, stall thresholds
│   ├── Start_Cfg.h                # IPD pulse timing, Align fallback, Open-Loop ramp & handoff
│   └── Telemetry_Cfg.h            # Non-blocking UART telemetry frame IDs
├── Core/                          # 100% portable ISO C99 control algorithms (zero MCU/SBC headers)
│   ├── Ctn/                       # 6-step commutation, BEMF ZC tracker & Q15 countdown engine
│   ├── Ipd/                       # Inductance-sense rotor position detection + Align fallback
│   ├── Math/                      # Q15 fixed-point math & IIR filter helpers
│   ├── Mtr/                       # 7-state motor FSM & electrical/stall protection manager
│   ├── Sense/                     # Integer-only ADC raw -> current (mA) & VBUS (mV) scaling
│   ├── Strt/                      # Open-loop acceleration ramp & closed-loop ZC handoff
│   └── Telemetry/                 # Non-blocking framed UART telemetry serializer
├── Drivers/GateDrv/               # Pluggable gate-driver / SBC adapters implementing GateDrv_If_t
│   ├── tle9563/                   # Infineon TLE9563-3QX low-level driver + adapter
│   └── discrete/                  # Discrete 6-MOSFET half-bridge reference adapter
├── Interfaces/                    # Pure HAL & GateDrv contracts (hal_pwm, hal_gpio, hal_adc, hal_tmr, ...)
├── Ports/                         # Target MCU / SIL implementations of Interfaces/hal_*.h
│   ├── host_sim/                  # Host SIL HAL + physical 6-MOSFET & Maxon EC-i 40 plant model
│   ├── ra4m1_fsp/                 # Standalone bare-metal RA4M1 port (FSP, ra_gen, linker script, Ra4m1_Main.c)
│   └── rh850_f1k/                 # Renesas RH850/F1K HAL port (TAUD0, ADCA0, OSTM, CSIH, RLIN30)
├── Tests/
│   └── test_bldcmtrdrv.c          # 12 unit & closed-loop SIL test suites
├── Tools/
│   ├── Build/                     # Cross-compile toolchain & scripts (build_ra4m1.ps1, flash_e2lite.ps1)
│   └── SimServer/                 # Real-time C99 SIL server, Win32 Studio launcher & WebGL2 frontend
├── Docs/                          # Architecture diagrams, RA4M1 guide & reference datasheets/manuals
├── BldcMtrDrv_Studio.cmd          # One-click Windows launcher for BldcMtrDrv SIL Studio
└── CMakeLists.txt                 # Multi-target CMake build system
```

### Motor Control State Machine

| State | Enum | Description |
|---|---|---|
| **0** | `MTR_STATE_STANDSTILL` | Power stage Hi-Z; starts when commanded duty `>= 2.0%`. |
| **1** | `MTR_STATE_INDUCTANCE_SENSE` | Injects short diagnostic current pulses (IPD) to detect initial rotor sector via saturation saliency. |
| **2** | `MTR_STATE_ALIGN` | Automatic fallback if IPD contrast is inconclusive; pulls rotor to a known sector. |
| **3** | `MTR_STATE_OPEN_LOOP` | Forced 6-step acceleration ramp until clean consecutive BEMF zero-crossings lock speed. |
| **4** | `MTR_STATE_RUNNING` | Closed-loop sensorless commutation via Q15 `(30°e − phaseAdvance)` CPU-tick countdown. |
| **5** | `MTR_STATE_STALL` | Triggered on ZC loss or startup timeout; automatically resets to `STANDSTILL` when duty `< 2.0%`. |
| **6** | `MTR_STATE_FAULT` | Latched severe fault (OC, VBUS OV/UV, `INTN` gate-driver fault); requires duty `< 2.0%` + `Mtr_ClearFault()`. |

---

## CMake Build Options

| Option | Values | Default | Description |
|---|---|---|---|
| `BLDCMTRDRV_PORT` | `host_sim`, `ra4m1_fsp`, `rh850_f1k` | `host_sim` | Target MCU / simulator HAL & BSP port |
| `BLDCMTRDRV_GATEDRV` | `tle9563`, `discrete` | `tle9563` | Gate-driver / SBC implementation |
| `BLDCMTRDRV_BEMF_MODE` | `hw_xor`, `sw_xor` | `hw_xor` | 1-pin external XOR gate vs 3-pin software XOR (`COMP_A/B/C`) |
| `BLDCMTRDRV_BEMF_SAMPLE` | `ext_irq`, `pwm_16khz` | `ext_irq` | Asynchronous GPIO edge IRQ vs synchronous 16 kHz PWM ISR polling |

---

## Building & Running — Host SIL & Desktop Studio

### Prerequisites (Host)
- **C99 Compiler** (MinGW-w64 GCC on Windows, or GCC/Clang on Linux/macOS)
- **CMake** (3.16+) and **Ninja** (or Make)

### Build & Run Unit / Closed-Loop SIL Tests

```powershell
# Configure and build host SIL targets (specify gcc explicitly on Windows if other compilers are in PATH)
cmake -S . -B build -G Ninja -DCMAKE_C_COMPILER=gcc -DBLDCMTRDRV_PORT=host_sim
cmake --build build

# Run all 12 unit & closed-loop SIL test suites
.\build\bldcmtrdrv_tests.exe
# or via CTest:
ctest --test-dir build --output-on-failure
```

### Launch BldcMtrDrv SIL Studio (60 FPS Real-Time Simulator)

- **Windows Standalone Desktop App** (chromeless hardware-accelerated window):
  ```powershell
  .\BldcMtrDrv_Studio.cmd
  # or directly:
  .\build\bldcmtrdrv_studio.exe --web-dir Tools\SimServer\web
  ```
- **Browser Mode** (Windows / Linux / macOS):
  ```powershell
  .\build\bldcmtrdrv_sim_server.exe --port 8080 --web-dir Tools\SimServer\web
  # Then open http://127.0.0.1:8080/
  ```

---

## Building & Flashing — Renesas RA4M1 (Arduino UNO R4 Minima Standalone)

The `ra4m1_fsp` port targets the **Arduino UNO R4 Minima** (`R7FA4M1AB3CFM`, Arm Cortex-M4F @ 48 MHz) mated with the **Infineon BLDC Shield TLE9563-3QX**, linked as a **standalone bare-metal image at flash `0x00000000`** (no Arduino DFU bootloader) with SWD pins (`P108` / `P300`) preserved for **Renesas E2 Lite**.

For the complete pinout table, flash memory map, and troubleshooting notes, see [`Docs/Build/RA4M1_Build_and_Flash_Guide.md`](Docs/Build/RA4M1_Build_and_Flash_Guide.md).

### Prerequisites (RA4M1)
1. **Arm GNU Toolchain** (`arm-none-eabi-gcc` 10.3+ / 13.2 Rel1 recommended)
2. **CMake** (3.16+) and **Ninja**
3. **Renesas Flash Programmer (RFP) V3.x** (`rfp-cli.exe` / GUI) or **Renesas e² studio** for SWD flashing & live debugging

### Cross-Compile RA4M1 Firmware

Using the PowerShell build script (recommended):
```powershell
# Clean Release build (produces .elf, .srec, .hex, .bin, .map in build_ra4m1/)
.\Tools\Build\build_ra4m1.ps1 -Clean

# Debug build with full DWARF symbols for E2 Lite / e2 studio
.\Tools\Build\build_ra4m1.ps1 -BuildType Debug -Clean

# Build RA4M1 firmware AND run all host SIL tests
.\Tools\Build\build_ra4m1.ps1 -Clean -RunHostTests
```

Or using CMake directly:
```powershell
cmake -S . -B build_ra4m1 -G Ninja `
    -DCMAKE_TOOLCHAIN_FILE=Tools/Build/arm-none-eabi-ra4m1.cmake `
    -DCMAKE_BUILD_TYPE=Release `
    -DBLDCMTRDRV_PORT=ra4m1_fsp `
    -DBLDCMTRDRV_GATEDRV=tle9563 `
    -DBLDCMTRDRV_BEMF_MODE=sw_xor `
    -DBLDCMTRDRV_BEMF_SAMPLE=pwm_16khz

cmake --build build_ra4m1
```

**Typical Footprint (`Release`):** ~31.7 KB Flash (`12.1%` of 256 KB), ~10.3 KB static `.data/.bss` in 32 KB SRAM.

### Hardware Signal Summary (UNO R4 Minima ↔ Infineon BLDC Shield TLE9563-3QX)

| Function | Arduino Pins | RA4M1 Peripheral |
|---|---|---|
| 6-PWM (`PWM1..6`, 16 kHz, 250 ns DT) | `D3, D0, D9, D1, D10, D4` | `GPT1 / GPT4 / GPT7 / GPT3 / GPT2` |
| 3-Phase BEMF Comparators (`BEMF_U/V/W`) | `D5, D6, D7` | `P102, P106, P107` (active-low LM339 inverted in HAL, sampled @ 16 kHz) |
| SPI1 to TLE9563 (`CSN, SDI, SDO, CLK`) | `D8, D11, D12, D13` | `P304` (SW CS), `SPI1` Mode 1, LSB-first, 4 MHz |
| Fault IRQ (`INTN`) | `D2` | `P105` (`ICU IRQ0`, falling edge) |
| Current Sense (`CSO`) & `VBUS` | `A5`, onboard `VIN` | `ADC0 AN022` (5 mΩ shunt, 20 V/V), `ADC0 AN016` (`VIN / 8.33`) |
| Telemetry UART (115200 8N1) | SWD Header `TX/RX` | `SCI1` (`P501 TXD1` / `P502 RXD1`) |
| SWD Debug (`SWDIO` / `SWCLK`) | 10-pin SWD `J4` | `P108` / `P300` (preserved untouched for E2 Lite) |

### Wiring Renesas E2 Lite to Arduino UNO R4 Minima (`J4` 10-Pin SWD)

| E2 Lite (14-Pin) | Signal | UNO R4 Minima (`J4` 10-Pin SWD) | RA4M1 Pin |
|---|---|---|---|
| Pin 8 (`VCC` / `TVDD`) | `VTREF` (5.0 V) | Pin 1 (`VCC`) | `VCC` |
| Pin 7 (`TMS` / `SWDIO`) | `SWDIO` | Pin 2 (`SWDIO`) | `P108` |
| Pin 9 (`TCK` / `SWCLK`) | `SWCLK` | Pin 4 (`SWCLK`) | `P300` |
| Pin 13 (`RESET`) | `RESET#` | Pin 10 (`RESET`) | `RES#` |
| Pin 2, 12, 14 (`GND`) | `GND` | Pin 3, 5, 9 (`GND`) | `VSS` |

> **Hardware Safety Notes:**
> - Keep jumper **`P1`** (TLE9563 `RSTN` → MCU reset) **open** while flashing or halting on breakpoints with E2 Lite so the unserviced SBC watchdog does not reset the MCU.
> - Power the UNO R4 Minima via USB-C or the shield `VIN` rail (`P5`). Only pass `-SupplyPower` to `flash_e2lite.ps1` when the motor power stage (`VBAT`) is disconnected.

### Flash via Renesas E2 Lite

**Option A — Automated CLI (`rfp-cli`):**
```powershell
.\Tools\Build\flash_e2lite.ps1
# Custom image or rfp-cli path:
.\Tools\Build\flash_e2lite.ps1 -ImagePath build_ra4m1\bldcmtrdrv_ra4m1.hex -RfpCli "C:\Program Files (x86)\Renesas Electronics\Programming Tools\Renesas Flash Programmer V3.18\rfp-cli.exe"
```

**Option B — Renesas Flash Programmer (RFP) GUI:**
1. Create a new project with **Microcontroller:** `RA`, **Tool:** `E2 emulator Lite`, **Interface:** `SWD` (`4 MHz`).
2. Select `build_ra4m1\bldcmtrdrv_ra4m1.srec` (or `.hex`), check **Erase / Program / Verify**, and click **Start**.

**Option C — Live Debugging in Renesas e² studio:**
Create a **Renesas GDB Hardware Debugging** configuration pointing to `build_ra4m1\bldcmtrdrv_ra4m1.elf` (`Debug` build), hardware `E2 Lite (ARM)`, device `R7FA4M1AB`, interface `SWD`.

**Restoring the Factory Arduino Bootloader:**
Flashing at `0x00000000` replaces the Arduino DFU bootloader. Restore it anytime with `.\Tools\Build\flash_e2lite.ps1 -ImagePath <path\to\dfu_minima.hex>` from `ArduinoCore-renesas`.

---

## Renesas RH850/F1K Port (`Ports/rh850_f1k/`)

The `rh850_f1k` port maps `Interfaces/hal_*.h` onto RH850/F1K automotive peripherals (`TAUD0` 16 kHz PWM + master ISR, `ADCA0` EOC, `OSTM1` commutation countdown, `CSIH` SPI, `RLIN30` non-blocking UART, `PPR2` BEMF comparators). Configure with `-DBLDCMTRDRV_PORT=rh850_f1k` using your Renesas CC-RH / GHS / GCC RH850 CMake toolchain file.

---

## License & Documentation

All source code, comments, architecture diagrams, and guides are maintained in English. Reference datasheets and hardware manuals for the TLE9563-3QX, RA4M1, RH850/F1K, and sensorless BLDC application notes are stored in [`Docs/`](Docs/).
