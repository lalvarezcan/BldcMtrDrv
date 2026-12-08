# Architecture Changelog — BldcMtrDrv

Records architecture-relevant deltas detected in the source tree and reflected in
`static_architecture`, `dynamic_architecture` and `portability_map` (`.mmd`, `.html`, `.png`).

---

## Rev 2026-12-08 — Standalone Bare-Metal RA4M1 Hardware Target (UNO R4 Minima + TLE9563 Shield)

Baseline: architecture set dated 2026-12-07. Zero changes to `Core/`, `Interfaces/`, `Cfg/`, or `Drivers/GateDrv/` (proving full hardware decoupling).

### 1. Standalone RA4M1 Port & Boot (`Ports/ra4m1_fsp/`)

- **`Ra4m1_Main.c`**: bare-metal entry point booting directly from flash `0x00000000` (no Arduino bootloader; SWD `P108/P300` preserved for Renesas E2 Lite). Configures 1 ms Cortex-M4 SysTick scheduling `R_BldcMtrDrv_Cyclic_1ms()` and 10 ms `R_BldcMtrDrv_Cyclic()`.
- **`ra_gen/` + `fsp/` + `linker/ra4m1_standalone.ld`**: generated FSP config (`hal_data`, `pin_data`, `vector_data`, `bsp_clock_cfg`), vendored FSP/CMSIS headers + `libfsp.a`, and standalone linker script.
- **`Ra4m1_Hal.c`**: remapped to real Arduino UNO R4 Minima + Infineon BLDC Shield TLE9563-3QX peripherals:
  - Synchronized 16 kHz center-aligned 6-PWM on `GPT1/2/3/4/7` (`D3/D0`, `D9/D1`, `D10/D4`, 250 ns dead-time).
  - `GPT1` 16 kHz underflow ISR → `GPT5` 2 µs blanking → `ADC0` (`AN022` CSO + `AN016` VIN/8.33) and synchronous 3-pin BEMF sampling (`D5/D6/D7 = P102/P106/P107`, active-low LM339 inverted in HAL).
  - `GPT0` (32-bit, 48 MHz): free-running CPU-tick counter + `GTCCRA` one-shot commutation countdown timer.
  - `ICU IRQ0` (`D2/P105`) for `INTN`, `SPI1` (Mode 1, LSB-first, 4 MHz, SW `CSN` on `D8`), `SCI1` (115200 8N1 non-blocking TX ring on `P501/P502`), and `WDT0`.

### 2. RA4M1 BSP (`Bsp/ra4m1_tle9563/`)

- Updated `Bsp_Ra4m1Pins.h` and `Bsp_Ra4m1Tle9563.c` for UNO R4 Minima 5.0 V `AVCC0`, `5 mΩ` shunt (`R33`), `VIN/8.33` divider, and `BSP_BEMF_COMP_INVERTED = 1`.

### 3. Build System (`CMakeLists.txt`)

- `BLDCMTRDRV_PORT=ra4m1_fsp` now links `bldcmtrdrv_ra4m1.elf` against `libfsp.a` + `ra4m1_standalone.ld` and generates `.bin`, `.hex`, `.srec`, `.map`, and Flash/RAM footprint report (`build_ra4m1/`).

### Diagram updates

| File | Change |
|------|--------|
| `static_architecture.*` | Updated `Bsp/ra4m1_tle9563/` (UNO R4 Minima 5 V / 5 mΩ / LM339) and `Ports/ra4m1_fsp/` (standalone flash 0x0, `GPT1/2/3/4/7`, `GPT0`, `GPT5→ADC0`, `SPI1`, `SCI1`, `.elf/.bin/.hex/.srec`). |
| `portability_map.*` | Updated RED tier `Ports/<mcu>/` inventory with `Ra4m1_Main.c`, `ra_gen/`, `fsp/libfsp.a`, and `linker/ra4m1_standalone.ld`. |

---

## Rev 2026-12-07 — Synchronous 16 kHz BEMF Sampling Hardening

Baseline: architecture set dated 2026-12-05. Verified with
`build/bldcmtrdrv_tests.exe`: **12/12 SIL suites PASS**.

### 1. Interfaces (`Interfaces/hal_gpio.h`) — new contract

| API | Purpose |
|-----|---------|
| `void Hal_Gpio_RejectZcEdge(void)` | Called by Core from inside the ZC callback when an edge fell inside the post-commutation blanking window or produced an invalid 3-pin code. In `HAL_BEMF_SAMPLE_PWM_16KHZ` mode the HAL rolls back its last sampled token so the next 16 kHz PWM period re-evaluates the pin state instead of permanently swallowing a persistent ZC. No-op in `EXT_IRQ` mode. |

**Porting impact:** every `Ports/<mcu>/` must implement this function
(see the RED tier in `portability_map`).

### 2. MCU HAL Ports (`Ports/ra4m1_fsp`, `Ports/rh850_f1k`, `Ports/host_sim`)

- 16 kHz master PWM ISR now detects changes in a **sample token**
  (3-bit `COMP_A/B/C` code in `SW_XOR_3PIN`, XOR level in `HW_XOR`) rather
  than just the XOR level. Mid-period switching glitches that recover before the
  sample point are never reported.
- On every reported change the port stores `rollback = prev_token`;
  `Hal_Gpio_RejectZcEdge()` restores it.
- `HostSim_Hal.c` emulates the 16 kHz ISR every 3000 ticks (62.5 µs) and fires
  the PWM-triggered ADC EOC in the same loop.

### 3. Core (`Core/Ctn/Ctn.c`) — closed-loop ZC ISR

1. **Reject feedback:** blanked edges and invalid 3-pin codes (0 or 7) call
   `Hal_Gpio_RejectZcEdge()` before returning.
2. **Latency compensation:** in `PWM_16KHZ` mode the commutation countdown is
   reduced by ½ PWM period (31.25 µs mean sampling latency, floored at 0), so
   the commutation phase stays zero-mean.
3. **Quantized-poll guard (SW_XOR_3PIN):** if the countdown timer already advanced
   the sector to `ZcSector ± 1` before the quantized ZC poll, the ISR stops the
   countdown and returns, so the sector is never rolled backwards (0→5→0).
4. **Direction / skip handling:** wrong-direction 3-pin steps reset the open-loop
   handoff counter; a single skipped ZC in closed-loop resynchronizes and feeds
   half of the 120° interval into the period IIR.

### 4. Host SIL Workbench (`Tools/SimServer/`)

- Scope trigger locks to the **continuous rotor electrical angle** (circularly
  smoothed sector-0 reference) with sub-knot interpolation, which removes 62.5 µs
  ZC quantization jitter and double-triggers.
- Runtime `bemfSample` control (`EXT IRQ` / `16kHz` segmented toggle in the UI),
  carried in the `/api/frame` binary header (`f[55]`).

### 5. Tests (`Tests/test_bldcmtrdrv.c`)

`test_pwm_16khz_bemf_sampling_mode` extended to four parts:
A) glitch immunity and synchronous capture (3-pin and 1-pin),
B) 85 % duty high-RPM run with strictly monotonic sectors and FW speed within ±15 %,
C) sustained 15 % duty for 8 s with no false STALL,
D) cold start from STANDSTILL at 15 % duty.

### Diagram updates

| File | Change |
|------|--------|
| `static_architecture.*` | `hal_gpio.h` (RejectZcEdge), `Core/Ctn` (latency comp, poll guard), all three ports (token detect + rollback), SimServer (rotor-angle trigger, sampling toggle), labelled `Ctn → hal_gpio` edge. |
| `dynamic_architecture.*` | Phase 3: EXT_IRQ vs PWM_16KHZ trigger branch, RejectZcEdge on blank/invalid, quantized-poll guard, −½ PWM countdown compensation. |
| `portability_map.*` | RED tier: new port obligation for `Hal_Gpio_RejectZcEdge()`. |

Renders regenerated with Mermaid 10.9.1 (HTML viewer embeds the SVG; PNG at 2× scale).
