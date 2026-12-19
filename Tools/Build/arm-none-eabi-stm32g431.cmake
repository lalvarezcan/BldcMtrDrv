# ============================================================================
# CMake Cross-Compilation Toolchain for STMicroelectronics STM32G431RB
# Target: NUCLEO-G431RB (STM32G431RBT6, Arm Cortex-M4F @ 170 MHz, standalone)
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

set(STM32G4_ARCH_FLAGS "-mcpu=cortex-m4 -mthumb -mfloat-abi=hard -mfpu=fpv4-sp-d16 -fsigned-char -ffunction-sections -fdata-sections")

set(CMAKE_C_FLAGS_INIT "${STM32G4_ARCH_FLAGS}")
set(CMAKE_C_FLAGS_DEBUG_INIT "-Og -g3")
set(CMAKE_ASM_FLAGS_INIT "${STM32G4_ARCH_FLAGS}")
set(CMAKE_EXE_LINKER_FLAGS_INIT "${STM32G4_ARCH_FLAGS} --specs=nano.specs --specs=nosys.specs -Wl,--gc-sections")

set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
