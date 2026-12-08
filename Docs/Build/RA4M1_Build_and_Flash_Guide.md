# RA4M1 Build & Flashing Guide — Arduino UNO R4 Minima (Standalone via Renesas E2 Lite)

This guide describes how to cross-compile **BldcMtrDrv** for the **Arduino UNO R4 Minima** (`R7FA4M1AB3CFM`, Arm Cortex-M4F @ 48 MHz) mated with the **Infineon BLDC Shield TLE9563-3QX**, and how to flash and debug the standalone binary directly at flash address `0x00000000` using a **Renesas E2 Lite** debugger — **without** the Arduino DFU bootloader.

---

## 1. Architecture & FSP Integration Overview

The RA4M1 target port strictly preserves the layered architecture of `BldcMtrDrv`:

- **`Core/` & `Interfaces/`**: 100% portable ISO C99, zero MCU or SBC dependencies, untouched.
- **`Drivers/GateDrv/tle9563/`**: Infineon TLE9563-3QX driver + `GateDrv_If_t` adapter, untouched.
- **`Bsp/ra4m1_tle9563/`**: Board-specific pinout, 5 mΩ shunt, 5.0 V AVCC0 ADC reference, VIN divider (`8.33x`), inverted LM339 BEMF comparator polarity, and 3-pin synchronous 16 kHz BEMF mode selection.
- **`Ports/ra4m1_fsp/`**:
  - `fsp/`: Renesas FSP headers and precompiled `libfsp.a` derived from [`ArduinoCore-renesas/variants/MINIMA`](https://github.com/arduino/ArduinoCore-renesas/tree/main/variants/MINIMA).
  - `ra_gen/`: Custom FSP peripheral configurations (`hal_data.c/h`, `pin_data.c`, `vector_data.c/h`, `bsp_clock_cfg.h`, `common_data.h`).
  - `linker/ra4m1_standalone.ld`: Standalone linker script starting at `0x00000000` with RA4M1 Option-Setting Memory (`OFS0`/`OFS1`) protected at `0x00000400`.
  - `Ra4m1_Hal.c`: Implementation of `Interfaces/hal_*.h` (synchronized 6-PWM across GPT1/2/3/4/7, GPT0 32-bit 48 MHz tick + commutation compare timer, GPT5 2 µs ADC blanking one-shot, ADC0 AN022/AN016, SPI1 Mode 1 LSB-first, ICU IRQ0 INTN, SCI1 telemetry UART, WDT0).
  - `Ra4m1_Main.c`: Standalone entry point (`hal_entry` / `main`), `R_BSP_WarmStart`, and 1 kHz SysTick scheduler invoking `R_BldcMtrDrv_Init()`, `R_BldcMtrDrv_Cyclic_1ms()`, and `R_BldcMtrDrv_Cyclic()`.

---

## 2. Hardware Pin & Peripheral Mapping

Matches the Arduino UNO R4 Minima header connected to the Infineon BLDC Shield TLE9563-3QX:

| Arduino Header Pin | Shield Signal | RA4M1 Pin | RA4M1 Peripheral / Function | Notes |
|---|---|---|---|---|
| **D3** | `PWM1` (HS1, Phase U) | `P104` | `GPT1 GTIOC1B` | 16 kHz center-aligned PWM (master trough ISR) |
| **D0** | `PWM2` (LS1, Phase U) | `P301` | `GPT4 GTIOC4B` | Complementary LS1 with 250 ns dead-time |
| **D9** | `PWM3` (HS2, Phase V) | `P303` | `GPT7 GTIOC7B` | Synchronized via `R_GPT0->GTSTR` |
| **D1** | `PWM4` (LS2, Phase V) | `P302` | `GPT4 GTIOC4A` | Complementary LS2 with 250 ns dead-time |
| **D10** | `PWM5` (HS3, Phase W) | `P112` | `GPT3 GTIOC3B` | Synchronized via `R_GPT0->GTSTR` |
| **D4** | `PWM6` (LS3, Phase W) | `P103` | `GPT2 GTIOC2A` | Complementary LS3 with 250 ns dead-time |
| **D5** | `BEMF_U_IO` | `P102` | GPIO Input | Active-low LM339QT (inverted in HAL), sampled @ 16 kHz |
| **D6** | `BEMF_V_IO` | `P106` | GPIO Input | Active-low LM339QT (inverted in HAL), sampled @ 16 kHz |
| **D7** | `BEMF_W_IO` | `P107` | GPIO Input | Active-low LM339QT (inverted in HAL), sampled @ 16 kHz |
| **D2** | `INTN` | `P105` | `ICU IRQ0` | Falling-edge fault IRQ, internal pull-up enabled |
| **D8** | `CSN` | `P304` | GPIO Output | Software SPI chip-select (active-low, idle HIGH) |
| **D11** | `SDI` (via 33 Ω `R41`) | `P109` | `SPI1 MOSIB` | Mode 1 (`CPOL=0, CPHA=1`), LSB-first, 4 MHz |
| **D12** | `SDO` (via 33 Ω `R42`) | `P110` | `SPI1 MISOB` | Mode 1 (`CPOL=0, CPHA=1`), LSB-first, 4 MHz |
| **D13** | `CLK` (via 33 Ω `R43`) | `P111` | `SPI1 RSPCKB` | Mode 1 (`CPOL=0, CPHA=1`), LSB-first, 4 MHz |
| **A5** | `CSO` | `P100` | `ADC0 AN022` | 12-bit, `AVCC0 = 5.0 V`, 5 mΩ shunt (`R33`), 20 V/V CSA |
| **VIN** (onboard) | `SBC_VSINT` (`P5` jumper) | `P500` | `ADC0 AN016` | UNO R4 Minima onboard VIN divider (`8.33x`) |
| **SWD Header TX/RX** | Telemetry UART | `P501` / `P502` | `SCI1 TXD1 / RXD1` | 115200 8N1 non-blocking TX ring buffer (`D0`/`D1` used by PWM) |
| **SWD Header** | Debug Interface | `P108` / `P300` | `SWDIO / SWCLK` | Preserved untouched in `pin_data.c` for E2 Lite |

---

## 3. Standalone Flash Memory Map (No Bootloader)

Because the image is flashed directly via SWD without the Arduino DFU bootloader (`0x00000000..0x00003FFF`), the linker script [`Ports/ra4m1_fsp/linker/ra4m1_standalone.ld`](../../Ports/ra4m1_fsp/linker/ra4m1_standalone.ld) maps the RA4M1 memory as follows:

| Address Range | Section | Purpose |
|---|---|---|
| `0x00000000 – 0x0000003F` | `.fixed_vectors` | Cortex-M4 vector table (Initial SP, `Reset_Handler`, `SysTick_Handler`, faults) |
| `0x00000040 – 0x000000BF` | `.application_vectors` | RA4M1 ICU `IELSR0..31` peripheral ISRs (GPT1, GPT5, GPT0, ADC0, ICU0, SPI1, SCI1) |
| `0x00000400 – 0x0000043F` | `.rom_registers` | RA4M1 Option-Setting Memory (`OFS0 = 0xFFFFFFFF`, `OFS1 = 0xFFFFFFFF`: WDT/IWDT stopped, LVD0 disabled) |
| `0x00000500 – 0x0003FFFF` | `.text`, `.rodata` | Application code and read-only data (~32 KB / 256 KB used) |
| `0x01010018 – 0x01010037` | `.id_code` | OSIS ID Code (erased `0xFF..FF` = SWD unlocked for E2 Lite) |
| `0x20000000 – 0x20007FFF` | `.data`, `.bss`, stack | 32 KB SRAM |

---

## 4. Prerequisites

Install and ensure the following tools are in your `PATH`:

1. **Arm GNU Toolchain** (`arm-none-eabi-gcc` 10.3+ / 13.2 Rel1 recommended)
2. **CMake** (3.16+) and **Ninja**
3. **Renesas Flash Programmer (RFP) V3.x** (provides `rfp-cli.exe` and GUI for E2 Lite) — or **Renesas e² studio** for interactive SWD debugging.

---

## 5. Building the Firmware

### Option A: PowerShell Build Script (Recommended)

```powershell
# Clean Release build for Arduino UNO R4 Minima (RA4M1 standalone)
.\Tools\Build\build_ra4m1.ps1 -Clean

# Debug build (with full DWARF symbols for E2 Lite / e2 studio)
.\Tools\Build\build_ra4m1.ps1 -BuildType Debug -Clean

# Build RA4M1 firmware AND run host SIL unit/integration tests
.\Tools\Build\build_ra4m1.ps1 -Clean -RunHostTests
```

### Option B: Windows Command Prompt Wrapper

```cmd
Tools\Build\build_ra4m1.cmd -Clean
```

### Option C: Direct CMake Commands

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

### Generated Artifacts (`build_ra4m1/`)

- `bldcmtrdrv_ra4m1.elf` — ELF binary with debug symbols (for e² studio / GDB / `objdump`)
- `bldcmtrdrv_ra4m1.srec` — Motorola S-Record image (recommended for Renesas Flash Programmer)
- `bldcmtrdrv_ra4m1.hex` — Intel HEX image (also accepted by Renesas Flash Programmer)
- `bldcmtrdrv_ra4m1.bin` — Raw binary image starting at `0x00000000`
- `bldcmtrdrv_ra4m1.map` — Linker memory map

---

## 6. Wiring the Renesas E2 Lite to Arduino UNO R4 Minima

The Arduino UNO R4 Minima exposes a standard **10-pin 1.27 mm Arm Cortex-M SWD header** (`J4`, next to the RA4M1 MCU). Connect the **Renesas E2 Lite** (14-pin 2.54 mm ribbon cable) to the UNO R4 Minima 10-pin SWD header using a 14-to-10-pin adapter or jumper wires:

| E2 Lite (14-pin Header) | Signal | Arduino UNO R4 Minima (10-pin SWD `J4`) | RA4M1 Pin |
|---|---|---|---|
| Pin 8 (`VCC` / `TVDD`) | `VTREF` (5.0 V logic ref) | Pin 1 (`VCC`) | `VCC` (5 V) |
| Pin 7 (`TMS` / `SWDIO`) | `SWDIO` | Pin 2 (`SWDIO`) | `P108` |
| Pin 9 (`TCK` / `SWCLK`) | `SWCLK` | Pin 4 (`SWCLK`) | `P300` |
| Pin 13 (`RESET`) | `RESET#` | Pin 10 (`RESET`) | `RES#` |
| Pin 2, 12, 14 (`GND`) | `GND` | Pin 3, 5, 9 (`GND`) | `VSS` |

> [!IMPORTANT]
> - **Powering the board:** Supply power to the Arduino UNO R4 Minima via USB-C or via the TLE956x shield `VIN` jumper (`P5`), **or** enable E2 Lite target power (`-SupplyPower`) only when the motor power stage (`VBAT`) is disconnected. Never back-power the E2 Lite from an energized motor supply without verifying common ground first.
> - **Reset jumper (`P1` on TLE956x shield):** Keep `P1` **open** while flashing or debugging with E2 Lite so the TLE9563 `RSTN` pin does not hold the RA4M1 in reset while the SBC watchdog is unserviced during breakpoints.

---

## 7. Flashing with Renesas E2 Lite (No Bootloader)

### Option A: Automated CLI Script (`rfp-cli`)

```powershell
.\Tools\Build\flash_e2lite.ps1
```

Or specify a custom image or `rfp-cli.exe` location:

```powershell
.\Tools\Build\flash_e2lite.ps1 -ImagePath build_ra4m1\bldcmtrdrv_ra4m1.hex -RfpCli "C:\Program Files (x86)\Renesas Electronics\Programming Tools\Renesas Flash Programmer V3.18\rfp-cli.exe"
```

### Option B: Renesas Flash Programmer (RFP) GUI

1. Open **Renesas Flash Programmer V3.x** and click **File → New Project**.
2. Configure the project:
   - **Microcontroller:** `RA` (auto-detects `R7FA4M1AB3CFM` over SWD)
   - **Tool:** `E2 emulator Lite`
   - **Interface:** `SWD` (Speed: `4 MHz`, Power: `None` if powered by USB/VIN)
3. Under the **Operation** tab, select `build_ra4m1\bldcmtrdrv_ra4m1.srec` (or `.hex`).
4. Check **Erase**, **Program**, and **Verify**.
5. Click **Start**. Once complete, the RA4M1 resets and boots directly from `0x00000000`.

### Option C: Live Debugging in Renesas e² studio

1. Open **e² studio** → **Run → Debug Configurations → Renesas GDB Hardware Debugging**.
2. Set **C/C++ Application** to `build_ra4m1\bldcmtrdrv_ra4m1.elf` (built with `-BuildType Debug`).
3. Under the **Debugger** tab:
   - **Debug hardware:** `E2 Lite (ARM)`
   - **Target Device:** `R7FA4M1AB`
   - **Connection Type:** `SWD`
4. Click **Debug** to flash and halt at `main()` / `hal_entry()`.

---

## 8. Restoring the Original Arduino Bootloader (Optional)

Flashing at `0x00000000` overwrites the factory Arduino UNO R4 Minima DFU bootloader. To restore Arduino IDE USB uploading at any time, flash `bootloaders/UNO_R4/dfu_minima.hex` from the [`ArduinoCore-renesas`](https://github.com/arduino/ArduinoCore-renesas/tree/main/bootloaders/UNO_R4) repository using `Tools\Build\flash_e2lite.ps1 -ImagePath <path\to\dfu_minima.hex>`.
