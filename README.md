# BldcMtrDrv — Sensorless 6-Step BLDC Motor Driver & Real-Time SIL Studio

**BldcMtrDrv** is a modular, hardware- and SBC-agnostic ISO C99 **sensorless 6-step trapezoidal BLDC motor driver** featuring fixed-point Q15 commutation timing, Inductance-Sense (IPD) startup, dual BEMF zero-crossing sensing topologies (`HW_XOR` 1-pin / `SW_XOR` 3-pin) and sampling modes (`EXT_IRQ` / synchronous `16 kHz PWM ISR`), pluggable gate-driver adapters (**Infineon TLE9563-3QX** & discrete MOSFET bridge), standalone bare-metal **Renesas RA4M1** and **STMicroelectronics NUCLEO-G431RB** firmware, and a **60 FPS GPU-accelerated Software-in-the-Loop (SIL) Studio**.

---

## Key Features

- **AUTOSAR Application Speed Controller (`App/SpeedController.c`) & RTE (`Rte/`)**:
  - Pure ISO C99 fixed-point Q15 mechanical speed PI controller (`0..8000 RPM` → `0..1000` duty, `0.1%` resolution) with Q30 sub-LSB integrator accumulator, conditional-integration anti-windup, and bumpless startup (`5 ms` periodic runnable).
  - Compile-time isolated from `CplxDrv/` and `Bsw/` (`App/` includes ONLY `App/` and `Rte/`); communicates exclusively through AUTOSAR Sender-Receiver / Client-Server ports (`Rte_SpeedController.h`, `Rte_BldcMtrDrv.h`).
- **100% Portable Complex Driver (`CplxDrv/BldcMtrDrv/`)**: Self-contained ISO C99 package (`BldcMtrDrv.c`, `Core/`, `Hal/`, `Cfg/`) with flat `#include`s, zero MCU registers, zero vendor SDK headers, and zero floating-point math in real-time control paths (`-Wall -Wextra -Werror -Wpedantic`).
- **Portable Periodic OS Scheduler (`Os/Os.h`, `Os/Os.c`)**:
  - Cooperative `1 ms`, `2 ms`, `5 ms`, and `10 ms` periodic tasks backed by each MCU's dedicated 1 ms OS timer via `Os_Port_StartTick1ms()` (**RA4M1 SysTick**, **NUCLEO-G431RB SysTick**, **Host Sim virtual 1 ms tick**).
  - **1 ms task** drives the BLDC motor state machine (`R_BldcMtrDrv_Cyclic_1ms`), **10 ms task** runs the `TLE9563` / GateDrv cyclic task and SBC watchdog (`R_BldcMtrDrv_Cyclic_10ms`), while `2 ms` / `5 ms` provide extensible hook slots.
- **Fixed-Point Q15 Commutation & Phase Advance (`Core/Ctn/`, `Core/Math/Q15.h`)**:
  - CPU-tick high-resolution period measurement with Q15 IIR filtering.
  - Configurable `0.0°e – 30.0°e` comparator lag / phase-advance compensation.
  - Supports **1-pin physical XOR** (`HAL_BEMF_MODE_HW_XOR`) and **3-pin software XOR** (`HAL_BEMF_MODE_SW_XOR_3PIN`) with direction-aware 6-state comparator sequence validation.
  - Supports **asynchronous external pin IRQ** (`HAL_BEMF_SAMPLE_EXT_IRQ`) and **synchronous 16 kHz PWM ISR sampling** (`HAL_BEMF_SAMPLE_PWM_16KHZ`) with blanking-window edge rollback (`BldcMtrDrv_Hal_Gpio_RejectZcEdge()`) and half-period (`31.25 µs`) sampling-latency phase compensation.
- **Deterministic 7-State Motor FSM (`Core/Mtr/`)**:
  - `STANDSTILL` → `INDUCTANCE_SENSE (IPD)` → optional fallback `ALIGN` → `OPEN_LOOP` → `RUNNING` → `STALL` (auto-recovery when duty `< 2.0%`) / `FAULT` (latched HW/electrical protection).
  - Sub-cycle ADC EOC overcurrent trip, DC-bus OV/UV monitoring, gate-driver fault IRQ (`INTN`), and stall watchdog.
- **Pluggable Gate-Driver / SBC Abstraction (`Hal/gatedrv_if.h`, `CplxDrv/BldcMtrDrv/GateDrv/`)**:
  - **Infineon TLE9563-3QX** (SPI Mode 1, LSB-first, CRC8-H2F, watchdog servicing, CSA gain/direction config, bridge diagnostics).
  - **Discrete 6-MOSFET Bridge** reference adapter (no SPI SBC required).
- **Driver Interaction Layer (`CplxDrv/BldcMtrDrv/BldcMtrDrv.c`)**: Below-RTE adapter exposing `R_BldcMtrDrv_Init()`, `R_BldcMtrDrv_FastStep()`, `R_BldcMtrDrv_Cyclic_1ms()`, and `R_BldcMtrDrv_Cyclic_10ms()` wired exclusively to `CplxDrv/BldcMtrDrv/Bsp/`, `Core/`, and `Hal/`.
- **Minimal Target & SBC Exporter (`Tools/Export/`)**: One-command interactive/CLI packager that copies only the exact folders needed for `ra4m1`, `stm32g431`, or `host_sim` with either `tle9563` (exported under `CplxDrv/BldcMtrDrv/Sbc/`) or `discrete` (under `CplxDrv/BldcMtrDrv/GateDrv/`).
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
├── App/                           # AUTOSAR Application Layer (isolated: includes ONLY App/ & Rte/)
│   ├── SpeedController.c/.h       # Q15 mechanical speed PI controller (0..8000 RPM -> 0..1000 duty, anti-windup)
│   └── SpeedController_Cfg.h      # Max RPM, Q15 PI gains (Kp, Ki*Ts), startup duty bounds
├── Rte/                           # AUTOSAR Runtime Environment (SR/CS ports, Exclusive Areas, task dispatch)
│   ├── Rte_Type.h                 # Standard AUTOSAR types & SR data structures
│   ├── Rte.h / Rte.c              # Rte_Start/Stop, Rte_Task_1/2/5/10ms, live-watch g_rte_target_rpm
│   ├── Rte_SpeedController.h      # SW-C contract for App/SpeedController.c
│   └── Rte_BldcMtrDrv.h           # CDD contract for CplxDrv/BldcMtrDrv/BldcMtrDrv.c
├── CplxDrv/BldcMtrDrv/            # Self-contained Complex Driver package
│   ├── BldcMtrDrv.c               # Driver Interaction Layer (Below RTE): Init / FastStep / Cyclic_1ms / Cyclic_10ms
│   ├── Cfg/                       # Hardware-agnostic Motor_Cfg.h, Start_Cfg.h, Telemetry_Cfg.h
│   ├── Core/                      # 100% portable ISO C99 control: Mtr (7-state FSM), Ctn (Q15), Ipd, Strt, Sense, Math, Telemetry
│   ├── Hal/                       # Pure HAL & GateDrv contracts (BldcMtrDrv_Hal_*.h, gatedrv_if.h)
│   ├── GateDrv/                   # Pluggable gate-driver / SBC adapters implementing GateDrv_If_t
│   │   ├── tle9563/               # Infineon TLE9563-3QX driver + adapter (exported as CplxDrv/BldcMtrDrv/Sbc/tle9563/)
│   │   └── discrete/              # Discrete 6-MOSFET half-bridge reference adapter (zero SPI)
│   └── Bsp/                       # Board Support Packages (pinout, shunt, ADC/VBUS scaling, SBC wiring)
│       ├── Bsp_Board.h            # Common BSP contract
│       ├── host_sim/              # Host SIL BSP (TLE9563 or Discrete)
│       ├── ra4m1_tle9563/         # Arduino UNO R4 Minima (RA4M1) + TLE9563-3QX or Discrete
│       └── stm32g431rb/           # STMicroelectronics NUCLEO-G431RB + TLE9563-3QX or Discrete
├── Os/                            # Portable cooperative OS scheduler (1 ms, 2 ms, 5 ms, 10 ms tasks)
│   ├── Os.h                       # Task IDs, hook registration, stats & overrun counters
│   ├── Os_Port.h                  # MCU 1 ms OS tick timer contract (Os_Port_StartTick1ms / StopTick1ms)
│   └── Os.c                       # 1 ms BLDC FSM, 10 ms TLE9563/GateDrv cyclic task (via Os_Port_StartTick1ms)
├── Bsw/                           # Target MCU / SIL Basic Software implementations of Hal/BldcMtrDrv_Hal_*.h
│   ├── host_sim/                  # Host SIL HAL + physical 6-MOSFET & Maxon EC-i 40 plant model
│   ├── ra4m1_fsp/                 # Standalone bare-metal RA4M1 BSW (FSP, SysTick 1 ms, ra_gen, linker, Ra4m1_Main.c)
│   └── stm32g431rb/               # Standalone bare-metal NUCLEO-G431RB BSW (TIM1, ADC1, TIM2, SysTick, SPI1, USART2, linker, Stm32g431_Main.c)
├── Tests/
│   └── test_bldcmtrdrv.c          # 15 unit, OS scheduler, AUTOSAR Q15 PI & closed-loop SIL test suites
├── Tools/
│   ├── ArchRender/                # Offline Mermaid renderer + pure-Python obstacle-avoiding curve router
│   ├── Build/                     # Cross-compile toolchains & scripts (build_ra4m1.ps1, build_stm32g431.ps1, flash_e2lite.ps1)
│   ├── Export/                    # Minimal target & SBC project exporter (ra4m1 | stm32g431 | host_sim × tle9563 | discrete)
│   └── SimServer/                 # Real-time C99 SIL server, Win32 Studio launcher & WebGL2 frontend
├── Docs/                          # Architecture diagrams, RA4M1 guide & reference datasheets/manuals
├── BldcMtrDrv_Studio.cmd          # One-click Windows launcher for BldcMtrDrv SIL Studio
└── CMakeLists.txt                 # Multi-target, single-SBC-capable CMake build system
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
| `BLDCMTRDRV_PORT` | `host_sim`, `ra4m1_fsp`, `stm32g431rb` | `host_sim` | Target MCU / simulator HAL & BSP port |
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

# Run all 15 unit, OS scheduler, AUTOSAR Q15 PI & closed-loop SIL test suites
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

**Typical Footprint (`Release` / `Debug`):** ~33.5 KB Flash (`12.8%` of 256 KB), ~1.3 KB static `.data/.bss` in 32 KB SRAM (TLE9563 + App/SpeedController + Rte).

### Hardware Signal Summary (UNO R4 Minima ↔ Infineon BLDC Shield TLE9563-3QX)

| Function | Arduino Pins | RA4M1 Peripheral |
|---|---|---|
| 6-PWM (`PWM1..6`, 16 kHz, 250 ns DT) | `D3, D0, D9, D1, D10, D4` | `GPT1 / GPT4 / GPT7 / GPT3 / GPT2` |
| 3-Phase BEMF Comparators (`BEMF_U/V/W`) | `D5, D6, D7` | `P102, P106, P107` (non-inverted LM339, sampled @ 16 kHz) |
| SPI1 to TLE9563 (`CSN, SDI, SDO, CLK`) | `D8, D11, D12, D13` | `P304` (SW CS), `SPI1` Mode 1, LSB-first, 4 MHz |
| Fault IRQ (`INTN`) | `D2` | `P105` (`ICU IRQ0`, falling edge) |
| Current Sense (`CSO`) & `VBUS` | `A5`, onboard `VIN` | `ADC0 AN022` (5 mΩ shunt, 40 V/V), nominal 18.0 V (`BSP_HAS_VBUS_ADC=0`; TLE9563 supervises VS) |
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

## STMicroelectronics NUCLEO-G431RB BSW (`Bsw/stm32g431rb/`)

The `stm32g431rb` port provides standalone bare-metal firmware for the **NUCLEO-G431RB** (`STM32G431RBT6`, Arm Cortex-M4F @ `170 MHz`, `128 KB` Flash @ `0x08000000`, `32 KB` SRAM). It maps `Hal/BldcMtrDrv_Hal_*.h` onto STM32G431 peripherals (`TIM1` 16 kHz center-aligned 6-PWM with hardware dead-time + update ISR, `ADC1` EOC on `PC0`, `TIM2` 32-bit 170 MHz free-running ticks + `CCR1` commutation countdown, `SysTick` 1 ms OS tick, `EXTI4/5/7/10` BEMF comparators & `INTN` fault, `SPI1` Mode 1 LSB-first, `USART2` ST-LINK VCP telemetry, `IWDG` watchdog).

```powershell
# Build standalone NUCLEO-G431RB firmware (.elf, .bin, .hex, .srec)
.\Tools\Build\build_stm32g431.ps1 -Clean
```

---

## Minimal Target & SBC Export (`Tools/Export/`)

Export a clean, standalone copy containing **only** the folders required for a chosen target (`ra4m1`, `stm32g431`, `host_sim`) and SBC (`tle9563`, `discrete`):

```powershell
# Interactive selection menu
Tools\Export\export_target.cmd

# Direct CLI example (RA4M1 + TLE9563)
Tools\Export\export_target.cmd --target ra4m1 --sbc tle9563 --out D:\Export\Bldc_RA4M1_TLE9563 --clean
```

---

## License & Documentation

All source code, comments, architecture diagrams, and guides are maintained in English. Reference datasheets and hardware manuals for the TLE9563-3QX, RA4M1, and sensorless BLDC application notes are stored in [`Docs/`](Docs/).
