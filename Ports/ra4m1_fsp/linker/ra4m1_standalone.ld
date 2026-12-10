/*
 * Standalone Linker Script for Renesas RA4M1 (R7FA4M1AB3CFM)
 * Target Board: Arduino UNO R4 Minima (NO bootloader, direct flash at 0x00000000)
 * Flashing/Debugging: Renesas E2 Lite (SWD)
 */

RAM_START                  = 0x20000000;
RAM_LENGTH                 = 0x00008000;  /* 32 KB SRAM */
FLASH_START                = 0x00000000;
FLASH_LENGTH               = 0x00040000;  /* 256 KB Program Flash */
DATA_FLASH_START           = 0x40100000;
DATA_FLASH_LENGTH          = 0x00002000;  /* 8 KB Data Flash */
ID_CODE_START              = 0x01010018;
ID_CODE_LENGTH             = 0x00000020;  /* OSIS ID Code (unlocked for E2 Lite) */
FSP_LIB_STACK_SECTION_SIZE = 0x00000400;  /* Size of g_main_stack in libfsp.a startup.o */
BSP_CFG_STACK_MAIN_BYTES   = 0x00003000;  /* 12 KB Main Stack window for R_MPU_SPMON */

MEMORY
{
    FLASH (rx)      : ORIGIN = FLASH_START, LENGTH = FLASH_LENGTH
    RAM (rwx)       : ORIGIN = RAM_START, LENGTH = RAM_LENGTH
    DATA_FLASH (rx) : ORIGIN = DATA_FLASH_START, LENGTH = DATA_FLASH_LENGTH
    ID_CODE (rx)    : ORIGIN = ID_CODE_START, LENGTH = ID_CODE_LENGTH
}

GROUP(libgcc.a libc.a libm.a libnosys.a)

ENTRY(Reset_Handler)

SECTIONS
{
    .text :
    {
        __tz_FLASH_S = ABSOLUTE(FLASH_START);
        __ROM_Start = .;

        /* Cortex-M4 fixed vector table at 0x00000000 (16 entries = 64 bytes) */
        KEEP(*(.fixed_vectors*))
        /* RA4M1 ICU peripheral vector table at 0x00000040 (32 entries = 128 bytes) */
        KEEP(*(.application_vectors*))
        __Vectors_End = .;

        /* RA4M1 Option-Setting Memory (OFS0, OFS1, SECMPU) MUST reside at 0x00000400 */
        . = __ROM_Start + 0x400;
        KEEP(*(.rom_registers*))

        /* Application code & read-only data start cleanly at 0x00000500 */
        . = __ROM_Start + 0x500;
        *(.text*)

        KEEP(*(.version))
        KEEP(*(.init))
        KEEP(*(.fini))

        *crtbegin.o(.ctors)
        *crtbegin?.o(.ctors)
        *(EXCLUDE_FILE(*crtend?.o *crtend.o) .ctors)
        *(SORT(.ctors.*))
        *(.ctors)

        *crtbegin.o(.dtors)
        *crtbegin?.o(.dtors)
        *(EXCLUDE_FILE(*crtend?.o *crtend.o) .dtors)
        *(SORT(.dtors.*))
        *(.dtors)

        *(.rodata*)

        KEEP(*(.eh_frame*))

        __ROM_End = .;
    } > FLASH = 0xFF

    __Vectors_Size = __Vectors_End - __Vectors;

    .ARM.extab :
    {
        *(.ARM.extab* .gnu.linkonce.armextab.*)
    } > FLASH

    __exidx_start = .;
    .ARM.exidx :
    {
        *(.ARM.exidx* .gnu.linkonce.armexidx.*)
    } > FLASH
    __exidx_end = .;

    __etext = .;

    __tz_RAM_S = ORIGIN(RAM);

    .fsp_dtc_vector_table (NOLOAD) :
    {
        . = ORIGIN(RAM);
        *(.fsp_dtc_vector_table)
    } > RAM

    .data :
    {
        __data_start__ = .;
        . = ALIGN(4);

        __Code_In_RAM_Start = .;
        KEEP(*(.code_in_ram*))
        __Code_In_RAM_End = .;

        *(vtable)
        *(.data.*)
        *(.data)

        . = ALIGN(4);
        PROVIDE_HIDDEN (__preinit_array_start = .);
        KEEP(*(.preinit_array))
        PROVIDE_HIDDEN (__preinit_array_end = .);

        . = ALIGN(4);
        PROVIDE_HIDDEN (__init_array_start = .);
        KEEP(*(SORT(.init_array.*)))
        KEEP(*(.init_array))
        PROVIDE_HIDDEN (__init_array_end = .);

        . = ALIGN(4);
        PROVIDE_HIDDEN (__fini_array_start = .);
        KEEP(*(SORT(.fini_array.*)))
        KEEP(*(.fini_array))
        PROVIDE_HIDDEN (__fini_array_end = .);

        KEEP(*(.jcr*))

        . = ALIGN(4);
        __data_end__ = .;
    } > RAM AT > FLASH

    .noinit (NOLOAD) :
    {
        . = ALIGN(4);
        __noinit_start = .;
        KEEP(*(.noinit*))
        . = ALIGN(8);
        __noinit_end = .;
    } > RAM

    .bss :
    {
        . = ALIGN(4);
        __bss_start__ = .;
        *(.bss*)
        *(COMMON)
        . = ALIGN(4);
        __bss_end__ = .;
    } > RAM

    .heap (NOLOAD) :
    {
        . = ALIGN(8);
        __HeapBase = .;
        end = .;
        KEEP(*(.heap))
    } > RAM

    __StackTop   = ORIGIN(RAM) + LENGTH(RAM);
    __StackLimit = __StackTop - BSP_CFG_STACK_MAIN_BYTES;
    __HeapLimit  = __StackLimit;

    /* Place libfsp.a startup.o's 0x400-byte .stack right at the top of SRAM so
     * Initial SP (.fixed_vectors[0]) equals 0x20008000 while R_MPU_SPMON allows
     * the full 12 KB [__StackLimit (0x20005000) .. __StackTop (0x20008000)]. */
    .stack_dummy ABSOLUTE(__StackTop - FSP_LIB_STACK_SECTION_SIZE) (NOLOAD) :
    {
        . = ALIGN(8);
        KEEP(*(.stack))
        KEEP(*(.stack*))
        __StackTopAll = .;
    } > RAM

    PROVIDE(__stack = __StackTop);

    .data_flash :
    {
        . = ORIGIN(DATA_FLASH);
        __tz_DATA_FLASH_S = .;
        __Data_Flash_Start = .;
        KEEP(*(.data_flash*))
        __Data_Flash_End = .;
        __tz_DATA_FLASH_N = ALIGN(1024);
    } > DATA_FLASH

    __tz_ID_CODE_S = ORIGIN(ID_CODE);

    .id_code :
    {
        __ID_Code_Start = .;
        KEEP(*(.id_code*))
        __ID_Code_End = .;
    } > ID_CODE

    __tz_ID_CODE_N = __ID_Code_End;
}
