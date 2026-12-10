# ============================================================================
# CMake Cross-Compilation Toolchain for Renesas RA4M1 (Arm Cortex-M4F)
# Target: Arduino UNO R4 Minima (R7FA4M1AB3CFM, standalone without bootloader)
# ============================================================================

set(CMAKE_SYSTEM_NAME Generic)
set(CMAKE_SYSTEM_PROCESSOR arm)

set(CMAKE_TRY_COMPILE_TARGET_TYPE STATIC_LIBRARY)

find_program(ARM_GCC arm-none-eabi-gcc REQUIRED)
find_program(ARM_OBJCOPY arm-none-eabi-objcopy REQUIRED)
find_program(ARM_OBJDUMP arm-none-eabi-objdump REQUIRED)
find_program(ARM_SIZE arm-none-eabi-size REQUIRED)

set(CMAKE_C_COMPILER "${ARM_GCC}")
set(CMAKE_ASM_COMPILER "${ARM_GCC}")
set(CMAKE_OBJCOPY "${ARM_OBJCOPY}" CACHE FILEPATH "arm-none-eabi-objcopy")
set(CMAKE_OBJDUMP "${ARM_OBJDUMP}" CACHE FILEPATH "arm-none-eabi-objdump")
set(CMAKE_SIZE    "${ARM_SIZE}"    CACHE FILEPATH "arm-none-eabi-size")

# Match ArduinoCore-renesas variants/MINIMA libfsp.a ABI (Cortex-M4, hard FPU)
set(RA4M1_ARCH_FLAGS "-mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -fsigned-char -ffunction-sections -fdata-sections")

set(CMAKE_C_FLAGS_INIT "${RA4M1_ARCH_FLAGS}")
set(CMAKE_C_FLAGS_DEBUG_INIT "-Og -g3")
set(CMAKE_ASM_FLAGS_INIT "${RA4M1_ARCH_FLAGS}")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${RA4M1_ARCH_FLAGS} --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
