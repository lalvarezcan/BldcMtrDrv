cmake_minimum_required(VERSION 3.16)
project(BldcMtrDrv LANGUAGES C)

set(CMAKE_C_STANDARD 99)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

set(BLDCMTRDRV_PORT "host_sim" CACHE STRING "Target MCU port: host_sim | ra4m1_fsp | rh850_f1k")
set_property(CACHE BLDCMTRDRV_PORT PROPERTY STRINGS host_sim ra4m1_fsp rh850_f1k)

set(BLDCMTRDRV_GATEDRV "tle9563" CACHE STRING "Default Gate Driver / SBC: tle9563 | discrete")
set_property(CACHE BLDCMTRDRV_GATEDRV PROPERTY STRINGS tle9563 discrete)

set(BLDCMTRDRV_BEMF_MODE "hw_xor" CACHE STRING "BEMF ZC topology: hw_xor (1-pin) | sw_xor (3 comparator pins)")
set_property(CACHE BLDCMTRDRV_BEMF_MODE PROPERTY STRINGS hw_xor sw_xor)

set(BLDCMTRDRV_BEMF_SAMPLE "ext_irq" CACHE STRING "BEMF ZC sampling source: ext_irq (pin IRQ) | pwm_16khz (16 kHz PWM ISR)")
set_property(CACHE BLDCMTRDRV_BEMF_SAMPLE PROPERTY STRINGS ext_irq pwm_16khz)

set(STRICT_C_FLAGS -Wall -Wextra -Werror -Wpedantic)

# ----------------------------------------------------------------------------
# 1. Hardware- and SBC-agnostic Core library (100% portable ISO C99)
# ----------------------------------------------------------------------------
add_library(bldcmtrdrv_core STATIC
    Core/Sense/Sense.c
    Core/Ctn/Ctn.c
    Core/Ipd/Ipd.c
    Core/Strt/Strt.c
    Core/Mtr/Mtr.c
    Core/Telemetry/Telemetry.c
)
target_include_directories(bldcmtrdrv_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(bldcmtrdrv_core PRIVATE ${STRICT_C_FLAGS})

# ----------------------------------------------------------------------------
# 2. Pluggable Gate-Driver / SBC libraries
# ----------------------------------------------------------------------------
# Vendor Infineon TLE9563 low-level driver (relaxed flags for MISRA vendor code)
add_library(tle9563_vendor STATIC
    Drivers/GateDrv/tle9563/TLE9563.c
    Drivers/GateDrv/tle9563/TLE9563_RegLayer.c
    Drivers/GateDrv/tle9563/TLE9563_ServiceLayer.c
    Drivers/GateDrv/tle9563/TLE9563_FuncLayer.c
)
target_include_directories(tle9563_vendor PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/Drivers/GateDrv/tle9563
)
target_compile_options(tle9563_vendor PRIVATE -Wno-unused-parameter -Wno-unused-variable -Wno-comment)

# TLE9563 GateDrv_If_t adapter (strict warnings)
add_library(gatedrv_tle9563 STATIC
    Drivers/GateDrv/tle9563/TLE9563_Adapter.c
)
target_link_libraries(gatedrv_tle9563 PUBLIC tle9563_vendor)
target_compile_options(gatedrv_tle9563 PRIVATE ${STRICT_C_FLAGS})

# Discrete MOSFET bridge reference adapter (strict warnings)
add_library(gatedrv_discrete STATIC
    Drivers/GateDrv/discrete/Discrete_GateDrv.c
)
target_include_directories(gatedrv_discrete PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_compile_options(gatedrv_discrete PRIVATE ${STRICT_C_FLAGS})

# ----------------------------------------------------------------------------
# 3. Target MCU Port & BSP selection (build-time, zero #ifdef MCU_* in Core)
# ----------------------------------------------------------------------------
if(BLDCMTRDRV_PORT STREQUAL "host_sim")
    add_library(bldcmtrdrv_port STATIC
        Ports/host_sim/HostSim_Hal.c
        Ports/host_sim/MotorPlant_Sim.c
        Bsp/host_sim/Bsp_HostSim.c
        App/BldcMtrDrv_Autosar.c
    )
    if(BLDCMTRDRV_GATEDRV STREQUAL "discrete")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_DISCRETE_GATEDRV)
    endif()
    if(BLDCMTRDRV_BEMF_MODE STREQUAL "sw_xor")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_SW_XOR_3PIN)
    endif()
    if(BLDCMTRDRV_BEMF_SAMPLE STREQUAL "pwm_16khz")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_PWM_16KHZ_BEMF_SAMPLE)
    endif()
    target_link_libraries(bldcmtrdrv_port PUBLIC bldcmtrdrv_core gatedrv_tle9563 gatedrv_discrete)
    target_compile_options(bldcmtrdrv_port PRIVATE ${STRICT_C_FLAGS})

    # Host unit & integration test executable (verifies BOTH TLE9563 & Discrete)
    add_executable(bldcmtrdrv_tests Tests/test_bldcmtrdrv.c)
    target_link_libraries(bldcmtrdrv_tests PRIVATE bldcmtrdrv_port)
    target_compile_options(bldcmtrdrv_tests PRIVATE ${STRICT_C_FLAGS})

    # Real-time 60 FPS SIL Web Simulator Server (bridges C99 plant + firmware to browser UI)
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

    enable_testing()
    add_test(NAME BldcMtrDrvUnitAndIntegrationTests COMMAND bldcmtrdrv_tests)

elseif(BLDCMTRDRV_PORT STREQUAL "ra4m1_fsp")
    set(RA4M1_FSP_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Ports/ra4m1_fsp/fsp")
    set(RA4M1_GEN_DIR "${CMAKE_CURRENT_SOURCE_DIR}/Ports/ra4m1_fsp/ra_gen")
    set(RA4M1_LD_SCRIPT "${CMAKE_CURRENT_SOURCE_DIR}/Ports/ra4m1_fsp/linker/ra4m1_standalone.ld")

    add_library(bldcmtrdrv_port STATIC
        Ports/ra4m1_fsp/Ra4m1_Hal.c
        Ports/ra4m1_fsp/ra_gen/hal_data.c
        Ports/ra4m1_fsp/ra_gen/pin_data.c
        Bsp/ra4m1_tle9563/Bsp_Ra4m1Tle9563.c
        App/BldcMtrDrv_Autosar.c
    )
    target_compile_definitions(bldcmtrdrv_port PUBLIC
        _RA_CORE=CM4
        _RENESAS_RA_
    )
    target_include_directories(bldcmtrdrv_port PUBLIC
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
    target_compile_definitions(tle9563_vendor PUBLIC
        TLE9563_CRC_EN=0
    )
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
    )
    target_link_libraries(bldcmtrdrv_port PUBLIC bldcmtrdrv_core gatedrv_tle9563)
    target_compile_options(bldcmtrdrv_port PRIVATE -Wall -Wextra)

    # Standalone RA4M1 executable linked at flash 0x00000000 (no Arduino bootloader)
    add_executable(bldcmtrdrv_ra4m1.elf
        Ports/ra4m1_fsp/Ra4m1_Main.c
        Ports/ra4m1_fsp/ra_gen/vector_data.c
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

elseif(BLDCMTRDRV_PORT STREQUAL "rh850_f1k")
    add_library(bldcmtrdrv_port STATIC
        Ports/rh850_f1k/Rh850_Hal.c
        Bsp/rh850_f1k/Bsp_Rh850Tle9563.c
        App/BldcMtrDrv_Autosar.c
    )
    if(BLDCMTRDRV_BEMF_MODE STREQUAL "sw_xor")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_SW_XOR_3PIN)
    endif()
    if(BLDCMTRDRV_BEMF_SAMPLE STREQUAL "pwm_16khz")
        target_compile_definitions(bldcmtrdrv_port PRIVATE BLDCMTRDRV_USE_PWM_16KHZ_BEMF_SAMPLE)
    endif()
    target_compile_definitions(tle9563_vendor PUBLIC
        TLE9563_CRC_EN=0
    )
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
    )
    target_link_libraries(bldcmtrdrv_port PUBLIC bldcmtrdrv_core gatedrv_tle9563)

else()
    message(FATAL_ERROR "Unsupported BLDCMTRDRV_PORT: ${BLDCMTRDRV_PORT}")
endif()
