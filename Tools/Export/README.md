# Target & SBC Project Exporter (`Tools/Export/`)

Exports a minimal, self-contained copy of `BldcMtrDrv` containing **only** the folders and files required for the chosen target MCU/Host and Gate Driver / SBC.

## Supported Options

- **Targets (`--target`)**:
  - `ra4m1` — Renesas RA4M1 Cortex-M4 standalone firmware. Exported **without MCU prefixes**: `Bsw/{BldcMtrDrv_Hal.c,Main.c,Startup.c,fsp/,ra_gen/,linker/standalone.ld}`, `CplxDrv/BldcMtrDrv/Bsp/{Bsp_Board.h,Bsp_Board.c,Bsp_Pins.h}`, and `Tools/Build/{arm-none-eabi.cmake,build.cmd,build.ps1,flash_e2lite.ps1}`.
  - `stm32g431` — STMicroelectronics NUCLEO-G431RB (STM32G431RBT6 Cortex-M4F) standalone firmware. Exported **without MCU prefixes**: `Bsw/{BldcMtrDrv_Hal.c,Main.c,Startup.c,cmsis/,ll/,linker/standalone.ld}`, `CplxDrv/BldcMtrDrv/Bsp/{Bsp_Board.h,Bsp_Board.c,Bsp_Pins.h}`, and `Tools/Build/{arm-none-eabi.cmake,build.cmd,build.ps1}`.
  - `host_sim` — Host PC SIL simulator + BldcMtrDrv Studio (`Bsw/host_sim`, `CplxDrv/BldcMtrDrv/Bsp/host_sim`, `Tools/SimServer`, `BldcMtrDrv_Studio.cmd`).
- **SBC / Gate Driver (`--sbc`)**:
  - `tle9563` — Infineon TLE9563-3QX SPI SBC (copied from `CplxDrv/BldcMtrDrv/GateDrv/tle9563` and renamed to **`CplxDrv/BldcMtrDrv/Sbc/tle9563`** in the exported package)
  - `discrete` — Discrete 6-MOSFET Gate Driver (`CplxDrv/BldcMtrDrv/GateDrv/discrete`)

Every export automatically includes the self-contained Complex Driver core (`CplxDrv/BldcMtrDrv/{BldcMtrDrv.c,Cfg,Core,Hal}` + `Bsp/Bsp_Board.h`), the portable periodic OS scheduler (`Os/`), a pre-configured `CMakeLists.txt`, and an `EXPORT_MANIFEST.txt`.

## Usage

### Interactive Menu (Windows)
Double-click `Tools\Export\export_target.cmd` or run:

```powershell
Tools\Export\export_target.cmd
```

### Non-Interactive CLI

```powershell
# RA4M1 + TLE9563
Tools\Export\export_target.cmd --target ra4m1 --sbc tle9563 --out D:\Out\Bldc_RA4M1_TLE9563 --clean

# RA4M1 + Discrete Gate Driver
Tools\Export\export_target.cmd --target ra4m1 --sbc discrete --out D:\Out\Bldc_RA4M1_Discrete --clean

# NUCLEO-G431RB + TLE9563
Tools\Export\export_target.cmd --target stm32g431 --sbc tle9563 --out D:\Out\Bldc_NUCLEO_G431RB_TLE9563 --clean

# Host-Sim Studio + Discrete Gate Driver
Tools\Export\export_target.cmd --target host_sim --sbc discrete --out D:\Out\Bldc_HostSim_Discrete --clean
```
