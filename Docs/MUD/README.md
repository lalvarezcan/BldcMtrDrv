# Module Unit Design (MUD) — Function Flowcharts

Auto-generated Mermaid flowcharts (`.mmd` and `.png`) for every function across all software modules in **BldcMtrDrv**.

- **Total Modules**: 21
- **Total Function Flowcharts**: 553 (`.mmd` + `.png` pairs)
- **Generator**: `Tools/MudGen/generate_mud.py`

## Module Index

| Module Folder | Source Files | Functions |
|---|---|---:|
| [`App_SpeedController/`](./App_SpeedController/) | `App/SpeedController.c` | 11 |
| [`Rte/`](./Rte/) | `Rte/Rte.c` | 34 |
| [`Os/`](./Os/) | `Os/Os.c` | 14 |
| [`CplxDrv_BldcMtrDrv/`](./CplxDrv_BldcMtrDrv/) | `CplxDrv/BldcMtrDrv/BldcMtrDrv.c` | 5 |
| [`Core_Ctn/`](./Core_Ctn/) | `CplxDrv/BldcMtrDrv/Core/Ctn/Ctn.c` | 28 |
| [`Core_Mtr/`](./Core_Mtr/) | `CplxDrv/BldcMtrDrv/Core/Mtr/Mtr.c` | 28 |
| [`Core_Ipd/`](./Core_Ipd/) | `CplxDrv/BldcMtrDrv/Core/Ipd/Ipd.c` | 5 |
| [`Core_Strt/`](./Core_Strt/) | `CplxDrv/BldcMtrDrv/Core/Strt/Strt.c` | 6 |
| [`Core_Sense/`](./Core_Sense/) | `CplxDrv/BldcMtrDrv/Core/Sense/Sense.c` | 4 |
| [`Core_Math_Q15/`](./Core_Math_Q15/) | `CplxDrv/BldcMtrDrv/Core/Math/Q15.h` | 5 |
| [`Core_Telemetry/`](./Core_Telemetry/) | `CplxDrv/BldcMtrDrv/Core/Telemetry/Telemetry.c` | 12 |
| [`GateDrv_TLE956x/`](./GateDrv_TLE956x/) | `CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x.c`, `CplxDrv/BldcMtrDrv/GateDrv/tle9563/TLE956x_Adapter.c` | 73 |
| [`GateDrv_Discrete/`](./GateDrv_Discrete/) | `CplxDrv/BldcMtrDrv/GateDrv/discrete/Discrete_GateDrv.c` | 9 |
| [`Bsp_HostSim/`](./Bsp_HostSim/) | `CplxDrv/BldcMtrDrv/Bsp/host_sim/Bsp_HostSim.c` | 1 |
| [`Bsp_Ra4m1Tle9563/`](./Bsp_Ra4m1Tle9563/) | `CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563/Bsp_Ra4m1Tle9563.c` | 2 |
| [`Bsp_NucleoG431/`](./Bsp_NucleoG431/) | `CplxDrv/BldcMtrDrv/Bsp/stm32g431rb/Bsp_NucleoG431Tle9563.c` | 1 |
| [`Bsw_Ra4m1/`](./Bsw_Ra4m1/) | `Bsw/ra4m1_fsp/Ra4m1_BldcMtrDrv_Hal.c`, `Bsw/ra4m1_fsp/Ra4m1_Main.c`, `Bsw/ra4m1_fsp/Ra4m1_Startup.c` | 76 |
| [`Bsw_Stm32g431/`](./Bsw_Stm32g431/) | `Bsw/stm32g431rb/Stm32g431_BldcMtrDrv_Hal.c`, `Bsw/stm32g431rb/Stm32g431_Main.c`, `Bsw/stm32g431rb/Stm32g431_Startup.c` | 76 |
| [`Bsw_HostSim/`](./Bsw_HostSim/) | `Bsw/host_sim/HostSim_BldcMtrDrv_Hal.c`, `Bsw/host_sim/MotorPlant_Sim.c` | 96 |
| [`Tests/`](./Tests/) | `Tests/test_bldcmtrdrv.c` | 24 |
| [`Tools_SimServer/`](./Tools_SimServer/) | `Tools/SimServer/SimServer_Main.c`, `Tools/SimServer/DesktopLauncher_Win32.c` | 43 |
