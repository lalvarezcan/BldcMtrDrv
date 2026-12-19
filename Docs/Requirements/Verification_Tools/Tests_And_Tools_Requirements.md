# Verification Harness, SIL Studio & Engineering Tools — Requirements Specification

## 1. Scope and Purpose

This specification defines the functional (`REQ-TST-FR-*`, `REQ-TOOL-FR-*`) and non-functional (`REQ-TST-NFR-*`, `REQ-TOOL-NFR-*`) requirements for the automated verification harness, real-time SIL simulator, engineering automation tools, and multi-target build system of **BldcMtrDrv**:

- **Automated Unit, Integration & Closed-Loop SIL Test Suite**: `Tests/test_bldcmtrdrv.c` (16 suites via CTest).
- **BldcMtrDrv SIL Studio**: `Tools/SimServer/SimServer_Main.c`, `Tools/SimServer/DesktopLauncher_Win32.c`, `Tools/SimServer/web/`, and `BldcMtrDrv_Studio.cmd`.
- **Minimal Target & SBC Project Exporter**: `Tools/Export/export_target.py` and `export_target.cmd`.
- **Offline Architecture Renderer & Curve Router**: `Tools/ArchRender/{render_arch.py,route_svg.py,edge_router.js,mermaid.min.js}`.
- **Module Unit Design (MUD) Generator**: `Tools/MudGen/generate_mud.py`.
- **Multi-Target Build & Flash System**: `CMakeLists.txt` and `Tools/Build/{arm-none-eabi-*.cmake,build_ra4m1.ps1,build_stm32g431.ps1,flash_e2lite.ps1}`.

---

## 2. Automated Test Suite Requirements (`Tests/test_bldcmtrdrv.c`)

### 2.1 Functional Requirements (`REQ-TST-FR`)

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-TST-FR-001** | P0 | **Single-Command Deterministic Test Runner**: `Tests/test_bldcmtrdrv.c` shall compile as a standalone host C99 executable (`bldcmtrdrv_tests`) registered with CTest (`BldcMtrDrvUnitAndIntegrationTests`), execute all 16 suites sequentially, exit with status `0` on full pass, and immediately fail with file/line diagnostics and exit status `1` on any violated `ASSERT_TRUE()` check. | `ctest --test-dir build --output-on-failure` |
| **REQ-TST-FR-002** | P0 | **Suite #1 (`test_q15_math_and_phase_advance`)**: Shall verify `Q15_CommDelayFracFromAdvDegX10()` and `Q15_MulU32()` tick scaling at `0°`, `10°`, `15°`, and `30°` phase advance (within `±2 LSB` rounding for non-dyadic fractions) and `Q15_IirFilterU32()` steady-state preservation and `1/8` step response. | Automated SIL execution |
| **REQ-TST-FR-003** | P0 | **Suite #2 (`test_sense_and_tle9563_spi`)**: Shall verify batched clean-room TLE956x initialization stays within `15..30` SPI frames, `Mtr_SetCsaConfig()` atomically updates `Sense_Cal_t` (`Vref=2500 mV`, `G=40`) in exactly 1 SPI write to register `0x11`, and SPI CRC8-H2F corruption returns `HAL_ERR_HW` and latches `MTR_STATE_FAULT`. | Automated SIL execution |
| **REQ-TST-FR-004** | P0 | **Suite #3 (`test_ipd_success_skips_align`)**: Shall verify that a clear IPD saturation peak on vector 3 transitions directly from `MTR_STATE_INDUCTANCE_SENSE` (State 1) to `MTR_STATE_OPEN_LOOP` (State 3) at sector `3`, bypassing `MTR_STATE_ALIGN` (State 2). | Automated SIL execution |
| **REQ-TST-FR-005** | P0 | **Suite #4 (`test_ipd_fail_fallback_to_align_fixed_and_random`)**: Shall verify that inconclusive (flat-current) IPD results fall back to `MTR_STATE_ALIGN` (State 2) in both `ALIGN_CFG_MODE_FIXED` (targeting sector `2` for `ALIGN_CFG_DURATION_MS`) and `ALIGN_CFG_MODE_RANDOM` (selecting valid sectors `0..5` with non-degenerate PRNG spread across 12 trials). | Automated SIL execution |
| **REQ-TST-FR-006** | P0 | **Suite #5 (`test_open_loop_to_running_and_q15_countdown`)**: Shall verify open-loop to `MTR_STATE_RUNNING` handoff with duplicate-polarity glitch rejection, exact Q15 `(30°e − phaseAdvance)` CPU-tick countdown scheduling at `0°`, `15°`, and `30°` (immediate commutation), exact `+1 mod 6` sector advancement on countdown expiry, and `0.1%` live duty propagation (`745`). | Automated SIL execution |
| **REQ-TST-FR-007** | P0 | **Suite #6 (`test_stall_and_duty_lt_20_recovery`)**: Shall verify that missing BEMF zero-crossings in `RUNNING` trip `MTR_STATE_STALL` with `MTR_FAULT_STALL`, that duty `== 20` (`2.0%`) remains in `STALL`, and that duty `== 19` (`1.9%`, strictly `< 20`) automatically recovers to `STANDSTILL` and clears `MTR_FAULT_STALL`. | Automated SIL execution |
| **REQ-TST-FR-008** | P0 | **Suite #7 (`test_protections_discrete_telemetry_autosar`)**: Shall verify drop-in `Discrete_GateDrv` substitution with `0` SPI frames, fast ISR overcurrent tripping `MTR_STATE_FAULT` (`MTR_FAULT_OVERCURRENT`), guarded `Mtr_ClearFault()` requiring duty `< 20`, 51-byte non-blocking UART telemetry framing, and `R_BldcMtrDrv_Init`/`Cyclic_1ms`/`Cyclic` end-to-end watchdog refresh and telemetry output. | Automated SIL execution |
| **REQ-TST-FR-009** | P0 | **Suite #8 (`test_sw_xor_3pin_mode_identical_behavior`)**: Shall verify `HAL_BEMF_MODE_SW_XOR_3PIN` without an external XOR IC computes `A ^ B ^ C` accurately and achieves identical open-loop handoff, Q15 countdown scheduling (`10°` advance), and `+1 mod 6` sector commutation. | Automated SIL execution |
| **REQ-TST-FR-010** | P0 | **Suite #9 (`test_6pwm_3pwm_and_halfbridge_deadtime`)**: Shall verify standstill 6-PWM/3-PWM mode switching, complementary break-before-make dead-time effective duty reduction on all 6 MOSFETs, and shoot-through `INTN` fault tripping (`MTR_FAULT_GATEDRV_HW`) when dead-time drops below `NVMFWS2D9N04XM` turn-off + fall time (`10 ns < 23.6 ns`). | Automated SIL execution |
| **REQ-TST-FR-011** | P0 | **Suite #10 (`test_closed_loop_sil_maxon_eci40`)**: Shall verify autonomous closed-loop SIL startup (`0 → 1 → 3 → 4`) on the physical Maxon EC-i 40 plant with `15°` comparator lag, smooth VBUS regulation across `13.5 V`, `18.0 V`, and `24.0 V` without OV/UV fault, mechanical overload (`0.35 N·m`) stall detection, and duty `< 20` recovery. | Automated SIL execution |
| **REQ-TST-FR-012** | P0 | **Suite #11 (`test_closed_loop_sil_reverse_and_reversal`)**: Shall verify reverse startup across 6 initial rotor angles (`0°..300°`), live `REV → FWD` and `FWD → REV` reversals under no-load and `0.04 N·m` load at `24 V / 15%` duty, and strictly monotonic `-1 mod 6` sector transitions with zero sawtooth glitches. | Automated SIL execution |
| **REQ-TST-FR-013** | P0 | **Suite #12 (`test_pwm_16khz_bemf_sampling_mode`)**: Shall verify synchronous `HAL_BEMF_SAMPLE_PWM_16KHZ` rejects mid-period switching glitches in both `SW_XOR_3PIN` and `HW_XOR`, tracks `85%` high-RPM with monotonic `+1 mod 6` steps and speed estimation within `±15%`, and sustains `15%` low-duty runs (8 s) and cold starts (10 s) without false stall. | Automated SIL execution |
| **REQ-TST-FR-014** | P0 | **Suite #13 (`test_ra4m1_zc_sync_startup_and_polarity_diag`)**: Shall verify the RA4M1 terminal-voltage comparator startup path under (a) normal polarity (reaches `RUNNING` with peak current `< OC` threshold and `zc_steps > 0`) and (b) inverted polarity (times out cleanly with `MTR_FAULT_START_TIMEOUT` and diagnoses `CTN_POLARITY_INVERTED`). | Automated SIL execution |
| **REQ-TST-FR-015** | P0 | **Suite #14 (`test_os_periodic_scheduler`)**: Shall verify `Os/` dispatches `1/2/5/10 ms` periodic tasks and registered hooks with exact execution counts (`20/10/4/2` over `20 ms`), zero overruns, and active TLE9563 SPI servicing from the `10 ms` task. | Automated SIL execution |
| **REQ-TST-FR-016** | P0 | **Suite #15 (`test_speed_controller_q15_pi_and_rte`)**: Shall verify pure Q15 PI clamping at `8000 RPM`, zero sub-LSB deadzone at `1 RPM` error, conditional-integration anti-windup with immediate reversal response, and full AUTOSAR closed-loop regulation (`3000 → 5000 → 2000 → 0 RPM`, within `±150 RPM` band, clean coast-stop to `STANDSTILL`). | Automated SIL execution |
| **REQ-TST-FR-017** | P0 | **Suite #16 (`test_tle956x_cleanroom_features_and_lin`)**: Shall verify `FAM_PROD_STAT` decoding for all 4 TLE9563/TLE9564 variants, watchdog even-parity calculation, deferred non-blocking async SPI with urgent FIFO preemption and overflow protection, TLE9564-QX LIN 2.2 config & CAN/SWK/WK5 rejection, TLE9563-3QX CAN/SWK config & LIN rejection, SIF-driven fault polling (`<= 2` cycles), `g_tle956x_dbg` bitfield unions, and Soft-Reset shadow restoration. | Automated SIL execution |

### 2.2 Non-Functional Requirements (`REQ-TST-NFR`)

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-TST-NFR-001** | P0 | **Zero-Warning Strict ISO C99 Compilation**: `bldcmtrdrv_tests` shall compile cleanly with `-std=c99 -Wall -Wextra -Werror -Wpedantic` on host GCC/Clang. | CMake build log inspection |
| **REQ-TST-NFR-002** | P1 | **Dual Gate-Driver Link Coverage**: `bldcmtrdrv_tests` shall link both `gatedrv_tle9563` and `gatedrv_discrete` simultaneously so every test run verifies both SBC and discrete gate-driver paths in one binary. | `CMakeLists.txt` inspection + test execution |
| **REQ-TST-NFR-003** | P1 | **Fast CI Execution**: All 16 test suites combined shall execute deterministically on a standard host CPU in `< 10 s` with zero network or hardware dependencies. | Timed `bldcmtrdrv_tests` execution |

---

## 3. SIL Studio & Engineering Tools Requirements (`Tools/`)

### 3.1 Functional Requirements (`REQ-TOOL-FR`)

#### 3.1.1 Real-Time SIL Studio Server & Win32 Launcher (`Tools/SimServer/`)

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-TOOL-FR-001** | P0 | **Native C99 HTTP/1.1 Keep-Alive SIL Server**: `SimServer_Main.c` shall bind loopback `127.0.0.1:<port>` (default `8080`, configurable via `--port` and `--web-dir`), multiplex up to `16` concurrent keep-alive clients using `select()` with `TCP_NODELAY`, and bridge the real C99 `BldcMtrDrv` firmware + `MotorPlant_Sim` directly to the browser frontend. | Live SIL Studio launch & HTTP API check |
| **REQ-TOOL-FR-002** | P0 | **Concurrent Real-Time Physics & Rolling Electromechanical Ring Buffer**: The server shall run a dedicated mutex-protected physics thread advancing the `MotorPlant_Sim` at `5 µs` resolution (`250 µs` control tick) and storing `32768` full-resolution knots (`~163.84 ms` rolling history) with demagnetization pulse preservation during decimation. | Code review + Studio oscilloscope zoom inspection |
| **REQ-TOOL-FR-003** | P0 | **Complete SIL Control & Streaming API**: The server shall expose `POST /api/frame` (concurrent binary `Float64Array` `application/octet-stream` snapshot), `POST /api/step` (deterministic single-step `0..25000 µs` JSON), `POST /api/reset`, `POST /api/clear-fault`, `GET /api/state`, and `GET /<asset>` static serving, clamping all numeric inputs (`duty`, `vbus`, `load`, `compLag`, `phaseAdv`, `timeScale`, `cycles`, `windowMs`) to safe physical bounds. | API integration test / Studio UI controls |
| **REQ-TOOL-FR-004** | P1 | **Chromeless Win32 Desktop Launcher with Job-Object Lifecycle**: `DesktopLauncher_Win32.c` (`bldcmtrdrv_studio.exe`) shall probe for an available loopback port (default `8080`, falling back to OS ephemeral port `0`), spawn `bldcmtrdrv_sim_server.exe` invisibly inside a Win32 Job Object (`JOB_OBJECT_LIMIT_KILL_ON_JOB_CLOSE`), wait for TCP readiness, and open a chromeless Edge/Chromium app window (`--browser` fallback supported) so closing the window cleanly terminates the server. | Manual Windows desktop launch/close test |

#### 3.1.2 Minimal Target & SBC Exporter (`Tools/Export/`)

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-TOOL-FR-005** | P0 | **Minimal Target × SBC Packaging**: `export_target.py` (`export_target.cmd`) shall support interactive and CLI (`--target`, `--sbc`, `--out`, `--clean`) export for `ra4m1`, `stm32g431`, and `host_sim` combined with `tle9563` or `discrete`, copying only the required target/SBC files plus `CplxDrv/BldcMtrDrv/{BldcMtrDrv.c,Cfg,Core,Hal}`, `Os/`, pre-configured `CMakeLists.txt`, and `EXPORT_MANIFEST.txt`. | Export & build verification per target |
| **REQ-TOOL-FR-006** | P1 | **Target Normalization & SBC Folder Convention**: For `ra4m1` and `stm32g431` exports, the exporter shall strip MCU filename prefixes (`Bsw/{BldcMtrDrv_Hal.c,Main.c,Startup.c,linker/standalone.ld}`, `Bsp/{Bsp_Board.c,Bsp_Pins.h}`, `Tools/Build/{arm-none-eabi.cmake,build.ps1}`) and relocate `tle9563` to `CplxDrv/BldcMtrDrv/Sbc/tle9563/`. | Exported directory tree & CMake build check |

#### 3.1.3 Architecture Renderer & MUD Flowchart Generator (`Tools/ArchRender/`, `Tools/MudGen/`)

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-TOOL-FR-007** | P1 | **Offline Architecture Diagram Rendering & Obstacle-Avoiding Curve Routing**: `Tools/ArchRender/` (`render_arch.py`, `route_svg.py`, `edge_router.js`) shall render `Docs/Arch/{static_architecture,dynamic_architecture,portability_map}.mmd` into interactive `.html` and high-DPI `.png` artifacts completely offline using bundled `mermaid.min.js`, with pure-Python obstacle-avoiding A* / cubic Bezier routing (`< 1 s`, zero box collisions). | CLI execution of `render_arch.cmd` & `route_svg.cmd` |
| **REQ-TOOL-FR-008** | P1 | **Automated C-to-Mermaid MUD Generation**: `Tools/MudGen/generate_mud.py` shall parse all C modules in the repository (`21` modules, handling `if/else`, `switch/case`, loops, `return`, AUTOSAR `FUNC()` macros, and comments/strings), generate one `.mmd` flowchart per function under `Docs/MUD/<Module>/`, batch-render `.png` images offline via headless Edge/Chromium CDP, and emit `Docs/MUD/README.md`. | CLI execution of `generate_mud.py` & artifact audit |

#### 3.1.4 Multi-Target Build & Flash System (`CMakeLists.txt`, `Tools/Build/`)

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-TOOL-FR-009** | P0 | **Single-Graph Multi-Target CMake Configuration**: `CMakeLists.txt` shall support `BLDCMTRDRV_PORT` (`host_sim`, `ra4m1_fsp`, `stm32g431rb`), `BLDCMTRDRV_GATEDRV` (`tle9563`, `discrete`), `BLDCMTRDRV_BEMF_MODE` (`hw_xor`, `sw_xor`), and `BLDCMTRDRV_BEMF_SAMPLE` (`ext_irq`, `pwm_16khz`), auto-detecting `GateDrv/tle9563` or `Sbc/tle9563` for exported single-SBC builds. | CMake configure/build across all 3 ports |
| **REQ-TOOL-FR-010** | P0 | **Compile-Time Architectural Isolation of `App/`**: `CMakeLists.txt` shall build `App/SpeedController.c` in a separate `bldcmtrdrv_app` static target whose include paths contain strictly `App/` and `Rte/`, causing compilation to fail if `App/` includes any `CplxDrv/` or `Bsw/` header. | `CMakeLists.txt` inspection + build test |
| **REQ-TOOL-FR-011** | P0 | **Standalone Embedded Image Generation & Footprint Reporting**: For `ra4m1_fsp` (`0x00000000`) and `stm32g431rb` (`0x08000000`), post-build rules shall emit `.elf`, `.bin`, `.hex`, `.srec`, and `.map` files and print Berkeley Flash/RAM size reports, wrapped by `build_ra4m1.ps1`, `build_stm32g431.ps1`, and `flash_e2lite.ps1` (`rfp-cli`). | `build_ra4m1.ps1` & `build_stm32g431.ps1` execution |

### 3.2 Non-Functional Requirements (`REQ-TOOL-NFR`)

| ID | Priority | Requirement | Verification Method |
|---|---|---|---|
| **REQ-TOOL-NFR-001** | P0 | **100% Offline Operation**: All build scripts, SIL Studio web assets, `ArchRender`, and `MudGen` shall operate with zero external internet or CDN fetches. | Offline execution & asset inspection |
| **REQ-TOOL-NFR-002** | P1 | **Cross-Platform Host Support**: `SimServer_Main.c` and `CMakeLists.txt` (`host_sim` port) shall compile and run on both Windows (Winsock2 / Win32 threads) and POSIX (Linux/macOS BSD sockets / pthreads). | `#ifdef _WIN32` / POSIX code review & build |
| **REQ-TOOL-NFR-003** | P1 | **Loopback-Only Binding & Graceful Shutdown**: `SimServer_Main.c` shall bind exclusively to `INADDR_LOOPBACK` (`127.0.0.1`) so it is never exposed on external network interfaces, and shall shut down threads, mutexes, and sockets cleanly on `SIGINT`/`SIGTERM`. | Code inspection (`INADDR_LOOPBACK`, `OnSignal`) |
| **REQ-TOOL-NFR-004** | P1 | **Strict Compiler Hygiene on Core & Driver Targets**: `bldcmtrdrv_core`, `bldcmtrdrv_app`, `gatedrv_tle9563`, `gatedrv_discrete`, and `host_sim` `bldcmtrdrv_port` shall enforce ISO C99 (`CMAKE_C_EXTENSIONS OFF`) with `-Wall -Wextra -Werror -Wpedantic` and zero warnings on embedded builds. | Build logs across all 3 targets |

---

## 4. Test-to-Layer Traceability Matrix

| Suite # | Test Function (`Tests/test_bldcmtrdrv.c`) | Primary Layer(s) Verified | Requirement IDs |
|---:|---|---|---|
| 1 | `test_q15_math_and_phase_advance` | `Core/Math/Q15` | `REQ-TST-FR-002` |
| 2 | `test_sense_and_tle9563_spi` | `Core/Sense`, `GateDrv/tle9563`, `Core/Mtr` | `REQ-TST-FR-003` |
| 3 | `test_ipd_success_skips_align` | `Core/Ipd`, `Core/Mtr` | `REQ-TST-FR-004` |
| 4 | `test_ipd_fail_fallback_to_align_fixed_and_random` | `Core/Ipd`, `Core/Strt`, `Core/Mtr` | `REQ-TST-FR-005` |
| 5 | `test_open_loop_to_running_and_q15_countdown` | `Core/Strt`, `Core/Ctn`, `Core/Mtr` | `REQ-TST-FR-006` |
| 6 | `test_stall_and_duty_lt_20_recovery` | `Core/Mtr`, `Core/Ctn` | `REQ-TST-FR-007` |
| 7 | `test_protections_discrete_telemetry_autosar` | `GateDrv/discrete`, `Core/Telemetry`, `CplxDrv/BldcMtrDrv` | `REQ-TST-FR-008` |
| 8 | `test_sw_xor_3pin_mode_identical_behavior` | `Hal/gpio`, `Core/Ctn`, `Core/Mtr` | `REQ-TST-FR-009` |
| 9 | `test_6pwm_3pwm_and_halfbridge_deadtime` | `Hal/pwm`, `Bsw/host_sim` (Inverter), `Core/Mtr` | `REQ-TST-FR-010` |
| 10 | `test_closed_loop_sil_maxon_eci40` | Full CDD + `Bsw/host_sim` (Maxon EC-i 40) | `REQ-TST-FR-011` |
| 11 | `test_closed_loop_sil_reverse_and_reversal` | Full CDD + `Bsw/host_sim` (Bidirectional) | `REQ-TST-FR-012` |
| 12 | `test_pwm_16khz_bemf_sampling_mode` | `Hal/gpio`, `Hal/pwm`, `Core/Ctn`, `Bsw/host_sim` | `REQ-TST-FR-013` |
| 13 | `test_ra4m1_zc_sync_startup_and_polarity_diag` | `Core/Strt`, `Core/Ctn` (Polarity Diag), `Bsw/host_sim` | `REQ-TST-FR-014` |
| 14 | `test_os_periodic_scheduler` | `Os/`, `Os_Port`, `CplxDrv/BldcMtrDrv`, `GateDrv/tle9563` | `REQ-TST-FR-015` |
| 15 | `test_speed_controller_q15_pi_and_rte` | `App/SpeedController`, `Rte/`, `Os/`, Full SIL Stack | `REQ-TST-FR-016` |
| 16 | `test_tle956x_cleanroom_features_and_lin` | `GateDrv/tle9563` (TLE9563 & TLE9564), `Hal/spi` (Async) | `REQ-TST-FR-017` |
