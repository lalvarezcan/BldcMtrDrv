# Module Unit Design (MUD) — Function Flowcharts

Auto-generated Mermaid flowcharts (`.mmd` and `.png`) for every function across all software modules in **BldcMtrDrv**.

- **Total Modules**: 21
- **Total Function Flowcharts**: 553 (`.mmd` + `.png` pairs)
- **Generator**: `Tools/MudGen/generate_mud.py`

## Module Index

| Module Folder | Source Files | Functions |
|---|---|---:|
| [`App_SpeedController/`](App_SpeedController/index.md) | `App/SpeedController.c` | 11 |
| [`Rte/`](Rte/index.md) | `Rte/Rte.c` | 34 |
| [`Os/`](Os/index.md) | `Os/Os.c` | 14 |
| [`CplxDrv_BldcMtrDrv/`](CplxDrv_BldcMtrDrv/index.md) | `CplxDrv/BldcMtrDrv/BldcMtrDrv.c` | 5 |
| [`Core_Ctn/`](Core_Ctn/index.md) | `CplxDrv/BldcMtrDrv/Core/Ctn/Ctn.c` | 28 |
| [`Core_Mtr/`](Core_Mtr/index.md) | `CplxDrv/BldcMtrDrv/Core/Mtr/Mtr.c` | 28 |
| [`Core_Ipd/`](Core_Ipd/index.md) | `CplxDrv/BldcMtrDrv/Core/Ipd/Ipd.c` | 5 |
| [`Core_Strt/`](Core_Strt/index.md) | `CplxDrv/BldcMtrDrv/Core/Strt/Strt.c` | 6 |
| [`Core_Sense/`](Core_Sense/index.md) | `CplxDrv/BldcMtrDrv/Core/Sense/Sense.c` | 4 |
| [`Core_Math_Q15/`](Core_Math_Q15/index.md) | `CplxDrv/BldcMtrDrv/Core/Math/Q15.h` | 5 |
| [`Core_Telemetry/`](Core_Telemetry/index.md) | `CplxDrv/BldcMtrDrv/Core/Telemetry/Telemetry.c` | 12 |
| [`GateDrv_TLE956x/`](GateDrv_TLE956x/index.md) | `CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x.c`, `CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x_Adapter.c` | 73 |
| [`GateDrv_Discrete/`](GateDrv_Discrete/index.md) | `CplxDrv/BldcMtrDrv/GateDrv/discrete/Discrete_GateDrv.c` | 9 |
| [`Bsp_HostSim/`](Bsp_HostSim/index.md) | `CplxDrv/BldcMtrDrv/Bsp/host_sim/Bsp_HostSim.c` | 1 |
| [`Bsp_Ra4m1Tle9563/`](Bsp_Ra4m1Tle9563/index.md) | `CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563/Bsp_Ra4m1Tle9563.c` | 2 |
| [`Bsp_NucleoG431/`](Bsp_NucleoG431/index.md) | `CplxDrv/BldcMtrDrv/Bsp/stm32g431rb/Bsp_NucleoG431Tle9563.c` | 1 |
| [`Bsw_Ra4m1/`](Bsw_Ra4m1/index.md) | `Bsw/ra4m1_fsp/Ra4m1_BldcMtrDrv_Hal.c`, `Bsw/ra4m1_fsp/Ra4m1_Main.c`, `Bsw/ra4m1_fsp/Ra4m1_Startup.c` | 76 |
| [`Bsw_Stm32g431/`](Bsw_Stm32g431/index.md) | `Bsw/stm32g431rb/Stm32g431_BldcMtrDrv_Hal.c`, `Bsw/stm32g431rb/Stm32g431_Main.c`, `Bsw/stm32g431rb/Stm32g431_Startup.c` | 76 |
| [`Bsw_HostSim/`](Bsw_HostSim/index.md) | `Bsw/host_sim/HostSim_BldcMtrDrv_Hal.c`, `Bsw/host_sim/MotorPlant_Sim.c` | 96 |
| [`Tests/`](Tests/index.md) | `Tests/test_bldcmtrdrv.c` | 24 |
| [`Tools_SimServer/`](Tools_SimServer/index.md) | `Tools/SimServer/SimServer_Main.c`, `Tools/SimServer/DesktopLauncher_Win32.c` | 43 |
