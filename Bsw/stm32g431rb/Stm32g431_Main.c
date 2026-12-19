/**
 * @file    Bsw/stm32g431rb/Stm32g431_Main.c
 * @brief   Standalone bare-metal entry point for STMicroelectronics NUCLEO-G431RB
 *          (STM32G431RBT6, 170 MHz Cortex-M4F) booting from flash 0x08000000.
 */

#include "stm32g4xx.h"
#include "Bsp_NucleoG431Pins.h"
#include "Os.h"
#ifdef BLDCMTRDRV_AUTOSAR_RTE
#include "Rte.h"
#endif

#ifndef BLDCMTRDRV_AUTOSAR_RTE
extern void R_BldcMtrDrv_Init(void);
#endif

int main(void)
{
#ifdef BLDCMTRDRV_AUTOSAR_RTE
    /* Initialize AUTOSAR RTE, Complex Driver (BldcMtrDrv), and App/SpeedController. */
    (void)Rte_Start();
#else
    /* Initialize BSP, gate driver, sensorless motor FSM, and telemetry. */
    R_BldcMtrDrv_Init();
#endif

    /* Initialize and start portable Os/ scheduler (1 ms SysTick -> 1/2/5/10 ms tasks). */
    Os_Init();
    (void)Os_Start();

    /* Enter OS cooperative super-loop (50 us FastStep + 1/2/5/10 ms tasks). */
    Os_Run();

    return 0;
}

/* --------------------------------------------------------------------------
 * Minimal bare-metal newlib-nano syscall stubs
 * -------------------------------------------------------------------------- */
int _close(int file);
int _lseek(int file, int ptr, int dir);
int _read(int file, char *ptr, int len);
int _write(int file, char *ptr, int len);

int _close(int file)
{
    (void)file;
    return -1;
}

int _lseek(int file, int ptr, int dir)
{
    (void)file;
    (void)ptr;
    (void)dir;
    return 0;
}

int _read(int file, char *ptr, int len)
{
    (void)file;
    (void)ptr;
    (void)len;
    return 0;
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    (void)ptr;
    return len;
}
