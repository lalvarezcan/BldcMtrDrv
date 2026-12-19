# RA4M1 Build & Flashing Guide — Arduino UNO R4 Minima (Standalone via Renesas E2 Lite)

This guide describes how to cross-compile **BldcMtrDrv** for the **Arduino UNO R4 Minima** (`R7FA4M1AB3CFM`, Arm Cortex-M4F @ 48 MHz) mated with the **Infineon BLDC Shield TLE9563-3QX**, and how to flash and debug the standalone binary directly at flash address `0x00000000` using a **Renesas E2 Lite** debugger — **without** the Arduino DFU bootloader.

---

## 1. Architecture & FSP Integration Overview

The RA4M1 target port strictly preserves the layered architecture of `BldcMtrDrv`:

- **`CplxDrv/BldcMtrDrv/Core/` & `CplxDrv/BldcMtrDrv/Hal/`**: 100% portable ISO C99, zero MCU or SBC dependencies. Supports both the default 3-pin SW_XOR / IPD / Align flow and the compile-time `CTN_CFG_LEGACY_XOR_LEVEL_MODE` fast-handoff mode used on the RA4M1 + TLE9563 hardware.
- **`CplxDrv/BldcMtrDrv/BldcMtrDrv.c`**: Driver Interaction Layer (DIL) below AUTOSAR RTE exposing `R_BldcMtrDrv_Init()`, `R_BldcMtrDrv_FastStep()`, `R_BldcMtrDrv_Cyclic_1ms()`, and `R_BldcMtrDrv_Cyclic_10ms()`, plus e² studio live-watch globals.
- **`CplxDrv/BldcMtrDrv/GateDrv/tle9563/`**: Clean-room unified ISO C99 `TLE956x` driver (`TLE956x.c/.h`, `TLE956x_Regs.h`, `TLE956x_Adapter.c/.h`) supporting TLE9563-3QX (CAN/SWK) and TLE9564-QX (LIN 2.2), with synchronous boot init, non-blocking runtime priority FIFO SPI, reflected-LUT CRC8 / static CRC (`TLE956X_CRC_EN=0`, `0xA5`/`0x5A`), SIF-driven fault polling, `SUP_STAT` debouncer (50/100/100 ms), and live-debug shadow pointer (`g_tle956x_dbg`).
- **`CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563/`**: Board-specific pinout (`Bsp_Ra4m1Pins.h`, `Bsp_Ra4m1Tle9563.c`), 5 mΩ shunt, 40 V/V CSA gain, 5.0 V AVCC0 ADC reference, non-inverted BEMF comparator polarity (`BSP_BEMF_COMP_INVERTED = 0U`), nominal 18.0 V VBUS (`BSP_HAS_VBUS_ADC = 0U`), and 3-pin synchronous 16 kHz BEMF sampling.
- **`Os/`**: Portable cooperative periodic scheduler (`Os.h`, `Os.c`, `Os_Port.h`) driving the 50 µs fast step (`R_BldcMtrDrv_FastStep`), 1 ms BLDC motor FSM (`R_BldcMtrDrv_Cyclic_1ms`), 2 ms / 5 ms hook slots, and 10 ms TLE9563 / GateDrv cyclic task (`R_BldcMtrDrv_Cyclic_10ms`).
- **`Bsw/ra4m1_fsp/`**:
  - `fsp/`: Renesas FSP headers and precompiled `libfsp.a` derived from [`ArduinoCore-renesas/variants/MINIMA`](https://github.com/arduino/ArduinoCore-renesas/tree/main/variants/MINIMA).
  - `ra_gen/`: Custom FSP peripheral configurations (`hal_data.c/h`, `pin_data.c`, `vector_data.c/h`, `bsp_clock_cfg.h`, `common_data.h`).
  - `linker/ra4m1_standalone.ld`: Standalone linker script starting at `0x00000000` with RA4M1 Option-Setting Memory (`OFS0`/`OFS1`) protected at `0x00000400`.
  - `Ra4m1_Startup.c`: Local Cortex-M4F fixed vector table at `0x00000000` and `Reset_Handler` replacing precompiled `startup.o` in `libfsp.a` for clean source-level debugging in e² studio / GDB.
  - `Ra4m1_BldcMtrDrv_Hal.c`: Implementation of `Hal/BldcMtrDrv_Hal_*.h` and `Os/Os_Port.h` (synchronized 6-PWM across GPT1/2/3/4/7 with `GTCCRE` single-buffer transfers, GPT0 32-bit 48 MHz tick + 64-bit monotonic `BldcMtrDrv_Hal_Tmr_GetUs()` + commutation compare timer, 1 kHz SysTick via `Os_Port_StartTick1ms()`, ADC0 AN022 triggered at PWM crest, SPI1 Mode 1 LSB-first, ICU IRQ0 INTN, SCI1 telemetry UART, WDT0).
  - `Ra4m1_Main.c`: Standalone entry point (`hal_entry` / `main`), `R_BSP_WarmStart`, TLE9563 direct register readback diagnostics, `Os_Init()` / `Os_Start()` / `Os_Run()` super-loop with a 1 ms TX LED heartbeat hook, plus bare-metal `newlib-nano` syscall stubs (`_close`, `_lseek`, `_read`, `_write`).

---

## 2. Hardware Pin & Peripheral Mapping

Matches the Arduino UNO R4 Minima header connected to the Infineon BLDC Shield TLE9563-3QX:

| Arduino Header Pin | Shield Signal | RA4M1 Pin | RA4M1 Peripheral / Function | Notes |
|---|---|---|---|---|
| **D3** | `PWM1` (HS1, Phase U) | `P104` | `GPT1 GTIOC1B` | 16 kHz center-aligned PWM (master crest ISR @ `GTCNT = 1500`) |
| **D4** | `PWM2` (LS1, Phase U) | `P103` | `GPT2 GTIOC2A` | Complementary LS1 with 250 ns dead-time |
| **D9** | `PWM3` (HS2, Phase V) | `P303` | `GPT7 GTIOC7B` | Synchronized via `R_GPT0->GTSTR` |
| **D1** | `PWM4` (LS2, Phase V) | `P302` | `GPT4 GTIOC4A` | Complementary LS2 with 250 ns dead-time |
| **D10** | `PWM5` (HS3, Phase W) | `P112` | `GPT3 GTIOC3B` | Synchronized via `R_GPT0->GTSTR` |
| **D0** | `PWM6` (LS3, Phase W) | `P301` | `GPT4 GTIOC4B` | Complementary LS3 with 250 ns dead-time |
| **D5** | `BEMF_U_IO` | `P102` | GPIO Input | Non-inverted (`BSP_BEMF_COMP_INVERTED = 0U`), 3-read debounced XOR @ 16 kHz |
| **D6** | `BEMF_V_IO` | `P106` | GPIO Input | Non-inverted (`BSP_BEMF_COMP_INVERTED = 0U`), 3-read debounced XOR @ 16 kHz |
| **D7** | `BEMF_W_IO` | `P107` | GPIO Input | Non-inverted (`BSP_BEMF_COMP_INVERTED = 0U`), 3-read debounced XOR @ 16 kHz |
| **D2** | `INTN` | `P105` | `ICU IRQ0` | Falling-edge fault IRQ, internal pull-up enabled |
| **D8** | `CSN` | `P304` | GPIO Output | Software SPI chip-select (active-low, idle HIGH) |
| **D11** | `SDI` (via 33 Ω `R41`) | `P109` | `SPI1 MOSIB` | Mode 1 (`CPOL=0, CPHA=1`), LSB-first, 4 MHz |
| **D12** | `SDO` (via 33 Ω `R42`) | `P110` | `SPI1 MISOB` | Mode 1 (`CPOL=0, CPHA=1`), LSB-first, 4 MHz |
| **D13** | `CLK` (via 33 Ω `R43`) | `P111` | `SPI1 RSPCKB` | Mode 1 (`CPOL=0, CPHA=1`), LSB-first, 4 MHz |
| **A5** | `CSO` | `P100` | `ADC0 AN022` | 12-bit, `AVCC0 = 5.0 V`, 5 mΩ shunt (`R33`), 40 V/V CSA (`CSA_gain_40vv`) |
| **VIN** (onboard) | `VBUS` (nominal 18 V) | `P500` | `ADC0 AN016` | Synthesized nominal 18.0 V when shield does not route motor VBUS to analog pin |
| **SWD Header TX/RX** | Telemetry UART | `P501` / `P502` | `SCI1 TXD1 / RXD1` | 115200 8N1 non-blocking TX ring buffer (`D0`/`D1` used by PWM) |
| **SWD Header** | Debug Interface | `P108` / `P300` | `SWDIO / SWCLK` | Preserved untouched in `pin_data.c` for E2 Lite |

---

## 3. TLE9563-3QX & Sensorless Startup / Closed-Loop Configuration

The RA4M1 target configuration in [`CMakeLists.txt`](https://github.com/lalvarezcan/BldcMtrDrv/blob/main/CMakeLists.txt) and [`CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x_Adapter.c`](https://github.com/lalvarezcan/BldcMtrDrv/blob/main/CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x_Adapter.c) has been verified on hardware against the reference `bldc-legacy` setup:

### TLE9563-3QX Gate Driver Initialization
- **SPI Protocol**: Mode 1 (`CPOL=0, CPHA=1`), LSB-first, 4 MHz, static CRC pattern `0xA5`/`0x5A` (`TLE956X_CRC_EN=0`); synchronous frames during boot init, non-blocking async SPI FIFO during runtime.
- **Charge Pump & CSA**: Charge pump enabled (`CPEN = 1`); CSA enabled, unidirectional (`TLE956X_CSA_DIR_UNI`), 40 V/V gain (`TLE956X_CSA_GAIN_40VV`), 2 nF LP filter (`TLE956X_CSA_CAP_2NF`), overcurrent threshold `TLE956X_CSA_OC_TH4`.
- **Bridge Driver**: 6-PWM complementary input mode (`CSA.PWM_NB = 1` at Bit 10), 150 mA active charge/discharge and freewheeling gate drive current on HB1–HB3, VDS filter `6 µs` (`LS_VDS.TFVDS = 3` at Bits 13:12), VDS overvoltage threshold `400 mV` (`TLE956X_VDS_TH_400MV`).
- **Stage Enable / Disable**: Active `HBMODE = 0x0BBB` (`HS_ON + AFW + PWM_EN` on HB1–HB3); safe disable sets `HBMODE = 0x0222` (`PASSIVE_OFF + AFW`).

### Sensorless Startup & Closed-Loop Parameters (`CTN_CFG_LEGACY_XOR_LEVEL_MODE = 1U`)
| Parameter | Value | Description |
|---|---|---|
| `START_CFG_SKIP_IPD` / `START_CFG_SKIP_ALIGN` | `1` / `1U` | Direct transition `STANDSTILL (0) → OPEN_LOOP (3)` |
| `START_CFG_DWELL_INIT_US` | `5333 µs` | Fixed open-loop commutation timer (`3333 × 1.6 µs`) |
| `START_CFG_DUTY_START` / `START_CFG_DUTY_MAX` | `150` / `300` (15%–30%) | Open-loop startup duty ramp |
| Open-loop ZC Blanking / Delay | `1066 µs` (20%) / `800 µs` | Valid ZC reloads timer to `800 µs` (`500 × 1.6 µs`) |
| `START_CFG_ZC_HANDOFF_COUNT` / `HANDOFF_MIN_RPM` | `4` / `0` | Immediate handoff to `RUNNING (4)` on 4th consecutive valid ZC |
| `MOTOR_CFG_PHASE_ADV_DEFAULT_DEG_X10` | `300` (`30.0°`) | Immediate commutation on ZC (`delay = 0`), compensating the board's 30° hardware RC BEMF filter lag |
| Running Blanking / Timeout | `max(60 µs, min(300 µs, T/4))` / `6400 µs` | Demag blanking + `6.4 ms` recovery timeout |
| Period Filter Re-Init Threshold | `30%` | Instant period re-sync during rapid acceleration transients |
| `MOTOR_CFG_STALL_MISS_COUNT` | `50` (`>50 ms`) | Matches `bldc-legacy` missed-ZC stall tolerance |

---

## 4. Standalone Flash Memory Map (No Bootloader)

Because the image is flashed directly via SWD without the Arduino DFU bootloader (`0x00000000..0x00003FFF`), the linker script [`Bsw/ra4m1_fsp/linker/ra4m1_standalone.ld`](https://github.com/lalvarezcan/BldcMtrDrv/blob/main/Bsw/ra4m1_fsp/linker/ra4m1_standalone.ld) maps the RA4M1 memory as follows:

| Address Range | Section | Purpose |
|---|---|---|
| `0x00000000 – 0x0000003F` | `.fixed_vectors` | Cortex-M4 vector table (Initial SP, `Reset_Handler`, `SysTick_Handler`, faults) |
| `0x00000040 – 0x000000BF` | `.application_vectors` | RA4M1 ICU `IELSR0..31` peripheral ISRs (GPT1, GPT5, GPT0, ADC0, ICU0, SPI1, SCI1) |
| `0x00000400 – 0x0000043F` | `.rom_registers` | RA4M1 Option-Setting Memory (`OFS0 = 0xFFFFFFFF`, `OFS1 = 0xFFFFFFFF`: WDT/IWDT stopped, LVD0 disabled) |
| `0x00000500 – 0x0003FFFF` | `.text`, `.rodata` | Application code and read-only data (~27.8 KB / 256 KB used) |
| `0x01010018 – 0x01010037` | `.id_code` | OSIS ID Code (erased `0xFF..FF` = SWD unlocked for E2 Lite) |
| `0x20000000 – 0x20007FFF` | `.data`, `.bss`, stack | 32 KB SRAM |

---

## 5. Prerequisites

Install and ensure the following tools are in your `PATH`:

1. **Arm GNU Toolchain** (`arm-none-eabi-gcc` 10.3+ / 13.2 Rel1 recommended)
2. **CMake** (3.16+) and **Ninja**
3. **Renesas Flash Programmer (RFP) V3.x** (provides `rfp-cli.exe` and GUI for E2 Lite) — or **Renesas e² studio** for interactive SWD debugging.

---

## 6. Building the Firmware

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

## 7. Wiring Renesas Emulators (E2 Lite, E2 Emulator, and E1 Emulator)

The Arduino UNO R4 Minima exposes a standard **10-pin 1.27 mm Arm Cortex-M SWD header** (`J4`, next to the RA4M1 MCU).

### 7.1 Renesas E2 Lite (14-pin) & E2 Emulator (20-pin) — SWD Mode (Recommended)

Both **E2 Lite** and **E2 Emulator** natively support **SWD** flashing and live **e² studio** debugging on RA4M1:

| E2 Lite (14-pin 2.54 mm) | E2 Emulator (20-pin 1.27 mm) | Signal | Arduino UNO R4 Minima (`J4` 10-pin SWD) | RA4M1 Pin |
|---|---|---|---|---|
| Pin 8 (`VCC` / `TVDD`) | Pin 1 (`VTREF`) | `VTREF` (5.0 V logic ref) | Pin 1 (`VCC`) | `VCC` (5 V) |
| Pin 7 (`TMS` / `SWDIO`) | Pin 2 (`SWDIO`) | `SWDIO` | Pin 2 (`SWDIO`) | `P108` |
| Pin 9 (`TCK` / `SWCLK`) | Pin 4 (`SWCLK`) | `SWCLK` | Pin 4 (`SWCLK`) | `P300` |
| Pin 13 (`RESET`) | Pin 10 (`RESET#`) | `RESET#` | Pin 10 (`RESET`) | `RES#` |
| Pin 2, 12, 14 (`GND`) | Pin 3, 5, 9 (`GND`) | `GND` | Pin 3, 5, 9 (`GND`) | `VSS` |

> [!TIP]
> The **E2 Emulator** ships with a 20-pin (1.27 mm) target cable whose pins 1–10 match the standard 10-pin Cortex Debug SWD header (`J4`) pin-for-pin when using a 20-to-10-pin Arm SWD adapter.

### 7.2 Renesas E1 Emulator (14-pin) — Serial Boot Mode (2-Wire UART)

The legacy **Renesas E1 Emulator** (Windows-only) does **not** support Arm Cortex-M SWD debugging on the RA family. However, it can still flash the RA4M1 standalone image using **Renesas Flash Programmer (RFP) V3.x** over the RA4M1 factory **SCI9 Serial Boot Mode (2-wire UART)**:

| E1 Emulator (14-pin 2.54 mm) | Signal | Arduino UNO R4 Minima | RA4M1 Pin |
|---|---|---|---|
| Pin 8 (`UVCC`) | `VTREF` (5.0 V ref) | `5V` / `J4` Pin 1 (`VCC`) | `VCC` (5 V) |
| Pin 5 (`TXD`) | Host TX → MCU `RXD9` | `P110` (`D12` — disconnect shield while flashing) | `P110` (`RXD9`) |
| Pin 11 (`RXD`) | Host RX ← MCU `TXD9` | `P109` (`D11` — disconnect shield while flashing) | `P109` (`TXD9`) |
| Pin 7 (`MD` / `UB`) | Boot Mode Select | `MD` (`P201` — pulled LOW during reset to enter Boot Mode) | `P201` (`MD`) |
| Pin 13 (`RESET`) | `RESET#` | `J4` Pin 10 (`RESET`) | `RES#` |
| Pin 2, 12, 14 (`GND`) | `GND` | `GND` | `VSS` |

> [!IMPORTANT]
> - **Powering the board:** Supply power to the Arduino UNO R4 Minima via USB-C or via the TLE956x shield `VIN` jumper (`P5`), **or** enable emulator target power (`-SupplyPower`) only when the motor power stage (`VBAT`) is disconnected. Never back-power the emulator from an energized motor supply without verifying common ground first.
> - **Reset jumper (`P1` on TLE956x shield):** Keep `P1` **open** while flashing or debugging so the TLE9563 `RSTN` pin does not hold the RA4M1 in reset while the SBC watchdog is unserviced during breakpoints.
> - **E1 UART conflict:** Because `P109`/`P110` (`SCI9` boot pins) are shared with `SPI1` (`D11`/`D12`) on the TLE9563 shield, unplug the shield while flashing via E1 UART Boot Mode, or prefer **E2 Lite** / **E2 Emulator** over SWD (`J4`) so the shield can remain connected.

---

## 8. Flashing with E2 Lite, E2 Emulator, or E1 Emulator (No Bootloader)

### Option A: Automated CLI Script (`rfp-cli`)

```powershell
# Renesas E2 Lite over SWD (default)
.\Tools\Build\flash_e2lite.ps1

# Renesas E2 Emulator over SWD
.\Tools\Build\flash_e2lite.ps1 -Tool e2 -Interface swd

# Renesas E1 Emulator over SCI9 2-wire UART Boot Mode (Windows-only)
.\Tools\Build\flash_e2lite.ps1 -Tool e1 -Interface uart
```

Or specify a custom image or `rfp-cli.exe` location:

```powershell
.\Tools\Build\flash_e2lite.ps1 -Tool e2 -ImagePath build_ra4m1\bldcmtrdrv_ra4m1.hex -RfpCli "C:\Program Files (x86)\Renesas Electronics\Programming Tools\Renesas Flash Programmer V3.18\rfp-cli.exe"
```

### Option B: Renesas Flash Programmer (RFP) GUI

1. Open **Renesas Flash Programmer V3.x** and click **File → New Project**.
2. Configure the project according to your emulator:
   - **Microcontroller:** `RA` (auto-detects `R7FA4M1AB3CFM`)
   - **Tool:**
     - `E2 emulator Lite` (for **E2 Lite**, Interface: `SWD`, Speed: `4 MHz`)
     - `E2 emulator` (for **E2 Emulator**, Interface: `SWD`, Speed: `4 MHz`)
     - `E1` (for **E1 Emulator**, Interface: `2 wire UART`, Boot Mode on `SCI9`)
   - **Power:** `None` if powered by USB/VIN.
3. Under the **Operation** tab, select `build_ra4m1\bldcmtrdrv_ra4m1.srec` (or `.hex`).
4. Check **Erase**, **Program**, and **Verify**.
5. Click **Start**. Once complete, the RA4M1 resets and boots directly from `0x00000000`.

### Option C: Live Debugging in Renesas e² studio (E2 Lite & E2 Emulator)

1. Open **e² studio** → **Run → Debug Configurations → Renesas GDB Hardware Debugging**.
2. Set **C/C++ Application** to `build_ra4m1\bldcmtrdrv_ra4m1.elf` (built with `-BuildType Debug`).
3. Under the **Debugger** tab:
   - **Debug hardware:** `E2 Lite (ARM)` **or** `E2 (ARM)` *(E1 does not support Arm SWD debugging)*
   - **Target Device:** `R7FA4M1AB`
   - **Connection Type:** `SWD`
4. Click **Debug** to flash and halt at `main()` / `hal_entry()`.
5. Add the following global control and monitoring symbols (defined in [`CplxDrv/BldcMtrDrv/BldcMtrDrv.c`](https://github.com/lalvarezcan/BldcMtrDrv/blob/main/CplxDrv/BldcMtrDrv/BldcMtrDrv.c)) to the e² studio **Expressions** view to command and observe the motor live:
   - `g_cmd_duty_permille` (`0..1000`, 0.1% resolution; e.g., `250` = 25%, `500` = 50%, `0` = stop / clear stall)
   - `g_cmd_direction` (`0` = FWD, `1` = REV)
   - `g_mon_state` (`0` = STANDSTILL, `3` = OPEN_LOOP, `4` = RUNNING, `5` = STALL, `6` = FAULT)
   - `g_mon_speed_rpm`, `g_mon_current_mA`, `g_mon_peak_curr_mA`, `g_mon_fault_flags`, `g_mon_heartbeat_1ms`

---

## 9. Restoring the Original Arduino Bootloader (Optional)

Flashing at `0x00000000` overwrites the factory Arduino UNO R4 Minima DFU bootloader. To restore Arduino IDE USB uploading at any time, flash `bootloaders/UNO_R4/dfu_minima.hex` from the [`ArduinoCore-renesas`](https://github.com/arduino/ArduinoCore-renesas/tree/main/bootloaders/UNO_R4) repository using `Tools\Build\flash_e2lite.ps1 -ImagePath <path\to\dfu_minima.hex>`.
