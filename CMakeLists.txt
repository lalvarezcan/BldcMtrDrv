cmake_minimum_required(VERSION 3.16)
project(BldcMtrDrv LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(BLDCMTRDRV_PORT "host_sim" CACHE STRING "Target MCU port: host_sim | ra4m1_fsp | stm32g431rb")
set_property(CACHE BLDCMTRDRV_PORT PROPERTY STRINGS host_sim ra4m1_fsp stm32g431rb)

set(BLDCMTRDRV_GATEDRV "tle9563" CACHE STRING "Default Gate Driver / SBC: tle9563 | discrete")
set_property(CACHE BLDCMTRDRV_GATEDRV PROPERTY STRINGS tle9563 discrete)

set(BLDCMTRDRV_BEMF_MODE "hw_xor" CACHE STRING "BEMF ZC topology: hw_xor (1-pin) | sw_xor (3 comparator pins)")
set_property(CACHE BLDCMTRDRV_BEMF_MODE PROPERTY STRINGS hw_xor sw_xor)

set(BLDCMTRDRV_BEMF_SAMPLE "ext_irq" CACHE STRING "BEMF ZC sampling source: ext_irq (pin IRQ) | pwm_16khz (16 kHz PWM ISR)")
set_property(CACHE BLDCMTRDRV_BEMF_SAMPLE PROPERTY STRINGS ext_irq pwm_16khz)

set(BLDCMTRDRV_BEMF_SRC "comparator" CACHE STRING "Default virtual XOR BEMF source: comparator | observer")
set_property(CACHE BLDCMTRDRV_BEMF_SRC PROPERTY STRINGS comparator observer)

set(BLDCMTRDRV_PWM_FREQ_HZ "16000" CACHE STRING "Master PWM carrier frequency in Hz: 16000 | 20000 | 24000")
set_property(CACHE BLDCMTRDRV_PWM_FREQ_HZ PROPERTY STRINGS 16000 20000 24000)
if(NOT (BLDCMTRDRV_PWM_FREQ_HZ STREQUAL "16000" OR BLDCMTRDRV_PWM_FREQ_HZ STREQUAL "20000" OR BLDCMTRDRV_PWM_FREQ_HZ STREQUAL "24000"))
    message(FATAL_ERROR "Unsupported BLDCMTRDRV_PWM_FREQ_HZ='${BLDCMTRDRV_PWM_FREQ_HZ}'. Supported values: 16000, 20000, 24000.")
endif()

set(STRICT_C_FLAGS -Wall -Wextra -Werror -Wpedantic)

# ----------------------------------------------------------------------------
# 1. Hardware- and SBC-agnostic Core library (100% portable ISO C99)
# ----------------------------------------------------------------------------
set(CPLXDRV_DIR "${CMAKE_CURRENT_SOURCE_DIR}/CplxDrv/BldcMtrDrv")

add_library(bldcmtrdrv_core STATIC
    CplxDrv/BldcMtrDrv/Core/Sense/Sense.c
    CplxDrv/BldcMtrDrv/Core/BemfObs/BemfObs.c
    CplxDrv/BldcMtrDrv/Cfg/BemfObs_Cfg.c
    CplxDrv/BldcMtrDrv/Core/Ctn/Ctn.c
    CplxDrv/BldcMtrDrv/Core/Ipd/Ipd.c
    CplxDrv/BldcMtrDrv/Core/Strt/Strt.c
    CplxDrv/BldcMtrDrv/Core/Mtr/Mtr.c
    CplxDrv/BldcMtrDrv/Core/Telemetry/Telemetry.c
)
target_include_directories(bldcmtrdrv_core PUBLIC
    ${CPLXDRV_DIR}/Hal
    ${CPLXDRV_DIR}/Cfg
    ${CPLXDRV_DIR}/Core/Math
    ${CPLXDRV_DIR}/Core/Sense
    ${CPLXDRV_DIR}/Core/BemfObs
    ${CPLXDRV_DIR}/Core/Ctn
    ${CPLXDRV_DIR}/Core/Ipd
    ${CPLXDRV_DIR}/Core/Strt
    ${CPLXDRV_DIR}/Core/Mtr
    ${CPLXDRV_DIR}/Core/Telemetry
)
if(BLDCMTRDRV_BEMF_SRC STREQUAL "observer")
    target_compile_definitions(bldcmtrdrv_core PUBLIC MOTOR_CFG_BEMF_SRC_DEFAULT=1U)
endif()
target_compile_definitions(bldcmtrdrv_core PUBLIC MOTOR_CFG_PWM_FREQ_HZ=${BLDCMTRDRV_PWM_FREQ_HZ}U)
target_compile_options(bldcmtrdrv_core PRIVATE ${STRICT_C_FLAGS})

# ----------------------------------------------------------------------------
# 1b. AUTOSAR Application Layer (App/) — 100% isolated from CplxDrv/ and Bsw/
#     Includes ONLY App/ and Rte/ (compile-time boundary enforcement).
# ----------------------------------------------------------------------------
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/App/SpeedController.c" AND EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Rte/Rte.c")
    add_library(bldcmtrdrv_app STATIC
        App/SpeedController.c
    )
    target_include_directories(bldcmtrdrv_app PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/App
        ${CMAKE_CURRENT_SOURCE_DIR}/Rte
    )
    target_compile_options(bldcmtrdrv_app PRIVATE ${STRICT_C_FLAGS})

    set(BLDCMTRDRV_HAS_APP_RTE TRUE)
else()
    set(BLDCMTRDRV_HAS_APP_RTE FALSE)
endif()

# ----------------------------------------------------------------------------
# 2. Pluggable Gate-Driver / SBC libraries (auto-detected for minimal exports)
#    Supports CplxDrv/BldcMtrDrv/GateDrv/tle9563 (repo) and
#    CplxDrv/BldcMtrDrv/Sbc/tle9563 (exported TLE9563 package)
# ----------------------------------------------------------------------------
if(EXISTS "${CPLXDRV_DIR}/Sbc/tle9563/TLE956x_Adapter.c")
    set(TLE9563_DIR "${CPLXDRV_DIR}/Sbc/tle9563")
elseif(EXISTS "${CPLXDRV_DIR}/GateDrv/tle9563/TLE956x_Adapter.c")
    set(TLE9563_DIR "${CPLXDRV_DIR}/GateDrv/tle9563")
endif()

if(DEFINED TLE9563_DIR)
    # Clean-room unified TLE956x (TLE9563 CAN/SWK & TLE9564 LIN) driver + adapter
    add_library(gatedrv_tle9563 STATIC
        ${TLE9563_DIR}/TLE956x.c
        ${TLE9563_DIR}/TLE956x_Adapter.c
    )
    target_include_directories(gatedrv_tle9563 PUBLIC
        ${TLE9563_DIR}
        ${CPLXDRV_DIR}/Hal
    )
    target_compile_options(gatedrv_tle9563 PRIVATE ${STRICT_C_FLAGS})
endif()

if(EXISTS "${CPLXDRV_DIR}/GateDrv/discrete/Discrete_GateDrv.c")
    # Discrete MOSFET bridge reference adapter (strict warnings)
    add_library(gatedrv_discrete STATIC
        CplxDrv/BldcMtrDrv/GateDrv/discrete/Discrete_GateDrv.c
    )
    target_include_directories(gatedrv_discrete PUBLIC
        ${CPLXDRV_DIR}/GateDrv/discrete
        ${CPLXDRV_DIR}/Hal
    )
    target_compile_options(gatedrv_discrete PRIVATE ${STRICT_C_FLAGS})
endif()

if(BLDCMTRDRV_GATEDRV STREQUAL "discrete")
    set(SELECTED_GATEDRV_TARGET gatedrv_discrete)
else()
    set(SELECTED_GATEDRV_TARGET gatedrv_tle9563)
endif()
if(NOT TARGET ${SELECTED_GATEDRV_TARGET})
    message(FATAL_ERROR "Selected BLDCMTRDRV_GATEDRV='${BLDCMTRDRV_GATEDRV}' sources are not present in CplxDrv/BldcMtrDrv/GateDrv/ or Sbc/")
endif()

# ----------------------------------------------------------------------------
# 3. Target MCU BSW Port & BSP selection (build-time, zero #ifdef MCU_* in Core)
# ----------------------------------------------------------------------------
if(BLDCMTRDRV_PORT STREQUAL "host_sim")
    add_library(bldcmtrdrv_port STATIC
        Bsw/host_sim/HostSim_BldcMtrDrv_Hal.c
        Bsw/host_sim/MotorPlant_Sim.c
        CplxDrv/BldcMtrDrv/Bsp/host_sim/Bsp_HostSim.c
        CplxDrv/BldcMtrDrv/BldcMtrDrv.c
        Os/Os.c
        $<$<BOOL:${BLDCMTRDRV_HAS_APP_RTE}>:Rte/Rte.c>
    )
    target_include_directories(bldcmtrdrv_port PUBLIC
        ${CPLXDRV_DIR}/Bsp
        ${CMAKE_CURRENT_SOURCE_DIR}/Os
        ${CMAKE_CURRENT_SOURCE_DIR}/Bsw/host_sim
    )
    if(BLDCMTRDRV_HAS_APP_RTE)
        target_compile_definitions(bldcmtrdrv_port PUBLIC BLDCMTRDRV_AUTOSAR_RTE=1)
        target_link_libraries(bldcmtrdrv_port PUBLIC bldcmtrdrv_app)
    endif()
    if(BLDCMTRDRV_GATEDRV STREQUAL "discrete")
        target_compile_definitions(bldcmtrdrv_port PUBLIC BLDCMTRDRV_USE_DISCRETE_GATEDRV)
    endif()
    if(BLDCMTRDRV_BEMF_MODE STREQUAL "sw_xor")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_SW_XOR_3PIN)
    endif()
    if(BLDCMTRDRV_BEMF_SAMPLE STREQUAL "pwm_16khz")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_PWM_16KHZ_BEMF_SAMPLE)
    endif()
    target_link_libraries(bldcmtrdrv_port PUBLIC bldcmtrdrv_core ${SELECTED_GATEDRV_TARGET})
    target_compile_options(bldcmtrdrv_port PRIVATE ${STRICT_C_FLAGS})

    # Host unit & integration test executable (verifies BOTH TLE9563 & Discrete)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Tests/test_bldcmtrdrv.c" AND TARGET gatedrv_tle9563 AND TARGET gatedrv_discrete)
        add_executable(bldcmtrdrv_tests Tests/test_bldcmtrdrv.c)
        target_link_libraries(bldcmtrdrv_tests PRIVATE bldcmtrdrv_port gatedrv_tle9563 gatedrv_discrete)
        target_compile_options(bldcmtrdrv_tests PRIVATE ${STRICT_C_FLAGS})
        enable_testing()
        add_test(NAME BldcMtrDrvUnitAndIntegrationTests COMMAND bldcmtrdrv_tests)
    endif()

    # Real-time 60 FPS SIL Web Simulator Server (bridges C99 plant + firmware to browser UI)
    if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/Tools/SimServer/SimServer_Main.c")
        add_executable(bldcmtrdrv_sim_server Tools/SimServer/SimServer_Main.c)
        target_link_libraries(bldcmtrdrv_sim_server PRIVATE bldcmtrdrv_port)
        target_compile_options(bldcmtrdrv_sim_server PRIVATE -O2 -Wall -Wextra)
        if(WIN32)
            target_link_libraries(bldcmtrdrv_sim_server PRIVATE ws2_32)

            # Standalone Windows desktop application launcher (chromeless app window, no console)
            add_executable(bldcmtrdrv_studio WIN32
                Tools/SimServer/DesktopLauncher_Win32.c
                Tools/SimServer/DesktopLauncher.rc
            )
            target_compile_options(bldcmtrdrv_studio PRIVATE -O2 -Wall -Wextra)
            target_link_libraries(bldcmtrdrv_studio PRIVATE ws2_32 shell32 advapi32)
        else()
            target_link_libraries(bldcmtrdrv_sim_server PRIVATE m)
        endif()
    endif()

elseif(BLDCMTRDRV_PORT STREQUAL "ra4m1_fsp")
    set(RA4M1_FSP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Bsw/ra4m1_fsp/fsp")
    set(RA4M1_GEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Bsw/ra4m1_fsp/ra_gen")
    set(RA4M1_LD_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/Bsw/ra4m1_fsp/linker/ra4m1_standalone.ld")

    add_library(bldcmtrdrv_port STATIC
        Bsw/ra4m1_fsp/Ra4m1_BldcMtrDrv_Hal.c
        Bsw/ra4m1_fsp/ra_gen/hal_data.c
        Bsw/ra4m1_fsp/ra_gen/pin_data.c
        CplxDrv/BldcMtrDrv/Bsp/ra4m1_tle9563/Bsp_Ra4m1Tle9563.c
        CplxDrv/BldcMtrDrv/BldcMtrDrv.c
        Os/Os.c
        $<$<BOOL:${BLDCMTRDRV_HAS_APP_RTE}>:Rte/Rte.c>
    )
    if(BLDCMTRDRV_HAS_APP_RTE)
        target_compile_definitions(bldcmtrdrv_port PUBLIC BLDCMTRDRV_AUTOSAR_RTE=1)
        target_link_libraries(bldcmtrdrv_port PUBLIC bldcmtrdrv_app)
        # Offline-optimized 2-DOF Q15 PI gains (Tools/Tuning/optimize_speed_pi.py):
        # Kp=0.500 (16384), Ki=16.0/s (2621), setpoint weight b=0.334 (10957), smart Ke preload
        # (target/4), and gentle decel ramp -> >2x faster convergence with <1.15% overshoot.
        target_compile_definitions(bldcmtrdrv_app PRIVATE
            SPEEDCTRL_RAMP_DN_HI_RPM_PER_STEP=5U
            SPEEDCTRL_RAMP_DN_LO_RPM_PER_STEP=3U
            SPEEDCTRL_KP_Q15_DEFAULT=16384
            SPEEDCTRL_KI_TS_Q15_DEFAULT=2621
            SPEEDCTRL_B_Q15_DEFAULT=10957
            SPEEDCTRL_START_DUTY_MIN=160U
            SPEEDCTRL_PRELOAD_DIVISOR=4U
        )
    endif()
    target_compile_definitions(bldcmtrdrv_port PUBLIC
        _RA_CORE=CM4
        _RENESAS_RA_
        BSP_PWM_FREQ_HZ=${BLDCMTRDRV_PWM_FREQ_HZ}U
    )
    target_include_directories(bldcmtrdrv_port PUBLIC
        ${CPLXDRV_DIR}/Bsp
        ${CPLXDRV_DIR}/Bsp/ra4m1_tle9563
        ${CMAKE_CURRENT_SOURCE_DIR}/Os
        ${RA4M1_GEN_DIR}
        ${RA4M1_FSP_DIR}/includes/ra_cfg/fsp_cfg/bsp
        ${RA4M1_FSP_DIR}/includes/ra_cfg/fsp_cfg
        ${RA4M1_FSP_DIR}/includes/ra/fsp/inc
        ${RA4M1_FSP_DIR}/includes/ra/fsp/inc/api
        ${RA4M1_FSP_DIR}/includes/ra/fsp/inc/instances
        ${RA4M1_FSP_DIR}/includes/ra/arm/CMSIS_5/CMSIS/Core/Include
        ${RA4M1_FSP_DIR}/includes/ra/fsp/src/bsp/cmsis/Device/RENESAS/Include
    )
    if(BLDCMTRDRV_BEMF_MODE STREQUAL "hw_xor")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_HW_XOR_1PIN)
    else()
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_SW_XOR_3PIN)
    endif()
    if(BLDCMTRDRV_BEMF_SAMPLE STREQUAL "ext_irq")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_EXT_IRQ_BEMF_SAMPLE)
    else()
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_PWM_16KHZ_BEMF_SAMPLE)
    endif()
    if(BLDCMTRDRV_GATEDRV STREQUAL "discrete")
        target_compile_definitions(bldcmtrdrv_port PUBLIC BLDCMTRDRV_USE_DISCRETE_GATEDRV)
    endif()
    if(TARGET gatedrv_tle9563)
        target_compile_definitions(gatedrv_tle9563 PUBLIC
            TLE956X_CRC_EN=0
        )
    endif()
    target_compile_definitions(bldcmtrdrv_port PRIVATE
        CTN_CFG_LEGACY_XOR_LEVEL_MODE=1U
    )
    target_compile_definitions(bldcmtrdrv_core PRIVATE
        START_CFG_SKIP_IPD=1
        START_CFG_SKIP_ALIGN=1U
        CTN_CFG_LEGACY_XOR_LEVEL_MODE=1U
        START_CFG_ZC_SYNC_OPEN_LOOP=0U
        ALIGN_CFG_DUTY=150U
        ALIGN_CFG_DURATION_MS=250U
        ALIGN_CFG_CURRENT_LIMIT_MA=2500
        START_CFG_DUTY_START=150U
        START_CFG_DUTY_MAX=300U
        START_CFG_DUTY_STEP=5U
        START_CFG_CURRENT_LIMIT_MA=3500
        START_CFG_DWELL_INIT_US=5333U
        START_CFG_DWELL_MIN_US=5333U
        START_CFG_DWELL_STEP_US=0U
        START_CFG_ZC_HANDOFF_COUNT=4U
        START_CFG_HANDOFF_MIN_RPM=0U
        MOTOR_CFG_PHASE_ADV_DEFAULT_DEG_X10=300U
        MOTOR_CFG_STALL_MISS_COUNT=50U
        MOTOR_CFG_START_TIMEOUT_MS=2000U
        MOTOR_CFG_OC_THRESH_MA=10000
        MOTOR_CFG_RUN_CURRENT_LIMIT_MA=8000
        MOTOR_CFG_LOW_RPM_CURRENT_LIMIT_MA=1500
        BEMFOBS_CFG_R_PH_MOHM=1100
        BEMFOBS_CFG_L_PH_UH=550
        BEMFOBS_CFG_FOBS_HZ=720
        BEMFOBS_CFG_BLANK_PERIODS=1U
        BEMFOBS_CFG_SPEED_SHIFT=2U
        BEMFOBS_CFG_ADVANCE_DEG=5U
        BEMFOBS_CFG_ZCCOMP_Q15=26214
    )
    target_link_libraries(bldcmtrdrv_port PUBLIC bldcmtrdrv_core ${SELECTED_GATEDRV_TARGET})
    target_compile_options(bldcmtrdrv_port PRIVATE -Wall -Wextra)

    # Keep full -O2 speed on the 20/24 kHz ISR hot path even in Debug builds so the
    # 48 MHz RA4M1 never starves Os_Run() (2000 cycles/period @ 24 kHz) while
    # preserving -g3 symbols and -Og on all application/FSM/driver files.
    set_source_files_properties(
        CplxDrv/BldcMtrDrv/Core/BemfObs/BemfObs.c
        CplxDrv/BldcMtrDrv/Core/Ctn/Ctn.c
        Bsw/ra4m1_fsp/Ra4m1_BldcMtrDrv_Hal.c
        PROPERTIES COMPILE_OPTIONS "$<$<CONFIG:Debug>:-O2>"
    )

    # Standalone RA4M1 executable linked at flash 0x00000000 (no Arduino bootloader)
    add_executable(bldcmtrdrv_ra4m1.elf
        Bsw/ra4m1_fsp/Ra4m1_Startup.c
        Bsw/ra4m1_fsp/Ra4m1_Main.c
        Bsw/ra4m1_fsp/ra_gen/vector_data.c
    )
    target_link_libraries(bldcmtrdrv_ra4m1.elf PRIVATE
        bldcmtrdrv_port
        "${RA4M1_FSP_DIR}/libs/libfsp.a"
    )
    target_link_options(bldcmtrdrv_ra4m1.elf PRIVATE
        "-T${RA4M1_LD_SCRIPT}"
        "-Wl,-u,g_vector_table"
        "-Wl,-u,g_interrupt_event_link_select"
        "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/bldcmtrdrv_ra4m1.map"
        "-Wl,--print-memory-usage"
    )
    set_target_properties(bldcmtrdrv_ra4m1.elf PROPERTIES
        LINK_DEPENDS "${RA4M1_LD_SCRIPT}"
    )

    if(CMAKE_OBJCOPY)
        add_custom_command(TARGET bldcmtrdrv_ra4m1.elf POST_BUILD
            COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:bldcmtrdrv_ra4m1.elf> "${CMAKE_CURRENT_BINARY_DIR}/bldcmtrdrv_ra4m1.bin"
            COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:bldcmtrdrv_ra4m1.elf> "${CMAKE_CURRENT_BINARY_DIR}/bldcmtrdrv_ra4m1.hex"
            COMMAND ${CMAKE_OBJCOPY} -O srec   $<TARGET_FILE:bldcmtrdrv_ra4m1.elf> "${CMAKE_CURRENT_BINARY_DIR}/bldcmtrdrv_ra4m1.srec"
            COMMENT "Generating standalone RA4M1 binary images (.bin, .hex, .srec)"
        )
    endif()
    if(CMAKE_SIZE)
        add_custom_command(TARGET bldcmtrdrv_ra4m1.elf POST_BUILD
            COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:bldcmtrdrv_ra4m1.elf>
            COMMENT "Reporting RA4M1 Flash/RAM footprint"
        )
    endif()

elseif(BLDCMTRDRV_PORT STREQUAL "stm32g431rb")
    set(STM32G4_LD_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/Bsw/stm32g431rb/linker/stm32g431rb_standalone.ld")

    add_library(bldcmtrdrv_port STATIC
        Bsw/stm32g431rb/Stm32g431_BldcMtrDrv_Hal.c
        CplxDrv/BldcMtrDrv/Bsp/stm32g431rb/Bsp_NucleoG431Tle9563.c
        CplxDrv/BldcMtrDrv/BldcMtrDrv.c
        Os/Os.c
        $<$<BOOL:${BLDCMTRDRV_HAS_APP_RTE}>:Rte/Rte.c>
    )
    if(BLDCMTRDRV_HAS_APP_RTE)
        target_compile_definitions(bldcmtrdrv_port PUBLIC BLDCMTRDRV_AUTOSAR_RTE=1)
        target_link_libraries(bldcmtrdrv_port PUBLIC bldcmtrdrv_app)
        # Offline-optimized 2-DOF Q15 PI gains (Tools/Tuning/optimize_speed_pi.py):
        # Kp=0.500 (16384), Ki=16.0/s (2621), setpoint weight b=0.334 (10957), smart Ke preload
        # (target/4), and gentle decel ramp -> >2x faster convergence with <1.15% overshoot.
        target_compile_definitions(bldcmtrdrv_app PRIVATE
            SPEEDCTRL_RAMP_DN_HI_RPM_PER_STEP=5U
            SPEEDCTRL_RAMP_DN_LO_RPM_PER_STEP=3U
            SPEEDCTRL_KP_Q15_DEFAULT=16384
            SPEEDCTRL_KI_TS_Q15_DEFAULT=2621
            SPEEDCTRL_B_Q15_DEFAULT=10957
            SPEEDCTRL_START_DUTY_MIN=160U
            SPEEDCTRL_PRELOAD_DIVISOR=4U
        )
    endif()
    target_compile_definitions(bldcmtrdrv_port PUBLIC
        STM32G431xx
        USE_FULL_LL_DRIVER
        BSP_PWM_FREQ_HZ=${BLDCMTRDRV_PWM_FREQ_HZ}U
    )
    target_include_directories(bldcmtrdrv_port PUBLIC
        ${CPLXDRV_DIR}/Bsp
        ${CPLXDRV_DIR}/Bsp/stm32g431rb
        ${CMAKE_CURRENT_SOURCE_DIR}/Os
        ${CMAKE_CURRENT_SOURCE_DIR}/Bsw/stm32g431rb
        ${CMAKE_CURRENT_SOURCE_DIR}/Bsw/stm32g431rb/cmsis/core
        ${CMAKE_CURRENT_SOURCE_DIR}/Bsw/stm32g431rb/cmsis/device
        ${CMAKE_CURRENT_SOURCE_DIR}/Bsw/stm32g431rb/ll
    )
    if(BLDCMTRDRV_BEMF_MODE STREQUAL "sw_xor")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_SW_XOR_3PIN)
    endif()
    if(BLDCMTRDRV_BEMF_SAMPLE STREQUAL "pwm_16khz")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_PWM_16KHZ_BEMF_SAMPLE)
    endif()
    if(BLDCMTRDRV_GATEDRV STREQUAL "discrete")
        target_compile_definitions(bldcmtrdrv_port PUBLIC BLDCMTRDRV_USE_DISCRETE_GATEDRV)
    endif()
    if(TARGET gatedrv_tle9563)
        target_compile_definitions(gatedrv_tle9563 PUBLIC
            TLE956X_CRC_EN=0
        )
    endif()
    target_compile_definitions(bldcmtrdrv_port PRIVATE
        CTN_CFG_LEGACY_XOR_LEVEL_MODE=1U
    )
    target_compile_definitions(bldcmtrdrv_core PRIVATE
        START_CFG_SKIP_IPD=1
        START_CFG_SKIP_ALIGN=1U
        CTN_CFG_LEGACY_XOR_LEVEL_MODE=1U
        START_CFG_ZC_SYNC_OPEN_LOOP=0U
        ALIGN_CFG_DUTY=150U
        ALIGN_CFG_DURATION_MS=250U
        ALIGN_CFG_CURRENT_LIMIT_MA=2500
        START_CFG_DUTY_START=150U
        START_CFG_DUTY_MAX=300U
        START_CFG_DUTY_STEP=5U
        START_CFG_CURRENT_LIMIT_MA=3500
        START_CFG_DWELL_INIT_US=5333U
        START_CFG_DWELL_MIN_US=5333U
        START_CFG_DWELL_STEP_US=0U
        START_CFG_ZC_HANDOFF_COUNT=4U
        START_CFG_HANDOFF_MIN_RPM=0U
        MOTOR_CFG_PHASE_ADV_DEFAULT_DEG_X10=300U
        MOTOR_CFG_STALL_MISS_COUNT=50U
        MOTOR_CFG_START_TIMEOUT_MS=2000U
        MOTOR_CFG_OC_THRESH_MA=7000
        MOTOR_CFG_RUN_CURRENT_LIMIT_MA=6000
        BEMFOBS_CFG_ZCCOMP_Q15=26214
    )
    target_link_libraries(bldcmtrdrv_port PUBLIC bldcmtrdrv_core ${SELECTED_GATEDRV_TARGET})
    target_compile_options(bldcmtrdrv_port PRIVATE -Wall -Wextra)

    # Standalone NUCLEO-G431RB executable linked at flash 0x08000000
    add_executable(bldcmtrdrv_stm32g431.elf
        Bsw/stm32g431rb/Stm32g431_Startup.c
        Bsw/stm32g431rb/Stm32g431_Main.c
    )
    target_link_libraries(bldcmtrdrv_stm32g431.elf PRIVATE
        bldcmtrdrv_port
    )
    target_link_options(bldcmtrdrv_stm32g431.elf PRIVATE
        "-T${STM32G4_LD_SCRIPT}"
        "-Wl,-u,g_pfnVectors"
        "-Wl,-Map=${CMAKE_CURRENT_BINARY_DIR}/bldcmtrdrv_stm32g431.map"
        "-Wl,--print-memory-usage"
    )
    set_target_properties(bldcmtrdrv_stm32g431.elf PROPERTIES
        LINK_DEPENDS "${STM32G4_LD_SCRIPT}"
    )

    if(CMAKE_OBJCOPY)
        add_custom_command(TARGET bldcmtrdrv_stm32g431.elf POST_BUILD
            COMMAND ${CMAKE_OBJCOPY} -O binary $<TARGET_FILE:bldcmtrdrv_stm32g431.elf> "${CMAKE_CURRENT_BINARY_DIR}/bldcmtrdrv_stm32g431.bin"
            COMMAND ${CMAKE_OBJCOPY} -O ihex   $<TARGET_FILE:bldcmtrdrv_stm32g431.elf> "${CMAKE_CURRENT_BINARY_DIR}/bldcmtrdrv_stm32g431.hex"
            COMMAND ${CMAKE_OBJCOPY} -O srec   $<TARGET_FILE:bldcmtrdrv_stm32g431.elf> "${CMAKE_CURRENT_BINARY_DIR}/bldcmtrdrv_stm32g431.srec"
            COMMENT "Generating standalone NUCLEO-G431RB binary images (.bin, .hex, .srec)"
        )
    endif()
    if(CMAKE_SIZE)
        add_custom_command(TARGET bldcmtrdrv_stm32g431.elf POST_BUILD
            COMMAND ${CMAKE_SIZE} --format=berkeley $<TARGET_FILE:bldcmtrdrv_stm32g431.elf>
            COMMENT "Reporting NUCLEO-G431RB Flash/RAM footprint"
        )
    endif()

else()
    message(FATAL_ERROR "Unsupported BLDCMTRDRV_PORT: ${BLDCMTRDRV_PORT}")
endif()
