/**
 * @file    Bsw/ra4m1_fsp/Ra4m1_Startup.c
 * @brief   Local Cortex-M4F startup and fixed vector table for Renesas RA4M1.
 *
 * Replaces the precompiled startup.o inside libfsp.a so that debuggers
 * (Renesas e2 studio / GDB) always resolve Reset_Handler and fault vectors
 * to a real local source file instead of an external build host path.
 */

#include <stdint.h>

extern uint32_t __StackTop;
extern void     SystemInit(void);
extern int      main(void);

void Reset_Handler(void);
void Default_Handler(void);

/* NMI_Handler is provided by libfsp.a (bsp_group_irq.o); keep weak fallback. */
void NMI_Handler(void)         __attribute__((weak, alias("Default_Handler")));
void HardFault_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void MemManage_Handler(void)   __attribute__((weak, alias("Default_Handler")));
void BusFault_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void UsageFault_Handler(void)  __attribute__((weak, alias("Default_Handler")));
void SecureFault_Handler(void) __attribute__((weak, alias("Default_Handler")));
void SVC_Handler(void)         __attribute__((weak, alias("Default_Handler")));
void DebugMon_Handler(void)    __attribute__((weak, alias("Default_Handler")));
void PendSV_Handler(void)      __attribute__((weak, alias("Default_Handler")));
void SysTick_Handler(void)     __attribute__((weak, alias("Default_Handler")));

typedef void (*Ra4m1_VecFn_t)(void);

/**
 * @brief  Cortex-M4F fixed exception vector table placed at flash 0x00000000.
 */
__attribute__((section(".fixed_vectors"), used))
const Ra4m1_VecFn_t __Vectors[16] =
{
    (Ra4m1_VecFn_t)(&__StackTop), /* 0: Initial Main Stack Pointer (0x20008000) */
    Reset_Handler,                /* 1: Reset Handler                           */
    NMI_Handler,                  /* 2: NMI Handler                             */
    HardFault_Handler,            /* 3: Hard Fault Handler                      */
    MemManage_Handler,            /* 4: MPU Fault Handler                       */
    BusFault_Handler,             /* 5: Bus Fault Handler                       */
    UsageFault_Handler,           /* 6: Usage Fault Handler                     */
    SecureFault_Handler,          /* 7: Secure Fault Handler                    */
    (Ra4m1_VecFn_t)0U,            /* 8: Reserved                                */
    (Ra4m1_VecFn_t)0U,            /* 9: Reserved                                */
    (Ra4m1_VecFn_t)0U,            /* 10: Reserved                               */
    SVC_Handler,                  /* 11: SVCall Handler                         */
    DebugMon_Handler,             /* 12: Debug Monitor Handler                  */
    (Ra4m1_VecFn_t)0U,            /* 13: Reserved                               */
    PendSV_Handler,               /* 14: PendSV Handler                         */
    SysTick_Handler               /* 15: SysTick Handler (Ra4m1_Main.c)         */
};

/**
 * @brief  Default trap handler for unhandled Cortex-M4F exceptions.
 *
 * Issues a software breakpoint so an attached debugger halts immediately
 * with the faulting exception frame intact on the stack, then loops forever.
 */
void Default_Handler(void)
{
    /* Trigger debugger halt on unhandled exception or fault. */
    __asm volatile ("bkpt #0");
    for (;;)
    {
        /* Halt in place for debugger inspection. */
    }
}

/**
 * @brief  Hardware reset entry point placed at vector table slot 1.
 *
 * Executes FSP SystemInit() to configure the 48 MHz HOCO clock tree, copy
 * initialized .data, zero .bss, and program ICU IELSR interrupt routing,
 * then transfers control to main().
 */
void Reset_Handler(void)
{
    /* Initialize RA4M1 clocks, SRAM (.data/.bss), FPU, and ICU event links. */
    SystemInit();
    /* Enter application entry point (hal_entry via main). */
    (void)main();
    for (;;)
    {
        /* main() is not expected to return. */
    }
}
