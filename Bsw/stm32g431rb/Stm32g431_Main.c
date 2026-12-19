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

/**
 * @brief  Bare-metal application entry point for NUCLEO-G431RB.
 *
 * Initializes either the AUTOSAR RTE or standalone BldcMtrDrv complex driver,
 * starts the portable 1 ms SysTick OS scheduler, and enters the never-returning
 * cooperative super-loop.
 *
 * @return 0 (not expected to return under normal execution).
 */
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

/**
 * @brief  Bare-metal newlib-nano _close() syscall stub.
 *
 * @param[in]  file  File descriptor (unused).
 * @return     Always -1 (closing descriptors is unsupported).
 */
int _close(int file)
{
    (void)file;
    return -1;
}

/**
 * @brief  Bare-metal newlib-nano _lseek() syscall stub.
 *
 * @param[in]  file  File descriptor (unused).
 * @param[in]  ptr   Byte offset (unused).
 * @param[in]  dir   Seek origin (unused).
 * @return     Always 0.
 */
int _lseek(int file, int ptr, int dir)
{
    (void)file;
    (void)ptr;
    (void)dir;
    return 0;
}

/**
 * @brief  Bare-metal newlib-nano _read() syscall stub.
 *
 * @param[in]  file  File descriptor (unused).
 * @param[out] ptr   Destination buffer (unused).
 * @param[in]  len   Maximum byte count (unused).
 * @return     Always 0 (EOF).
 */
int _read(int file, char *ptr, int len)
{
    (void)file;
    (void)ptr;
    (void)len;
    return 0;
}

/**
 * @brief  Bare-metal newlib-nano _write() syscall stub.
 *
 * @param[in]  file  File descriptor (unused).
 * @param[in]  ptr   Source buffer (unused).
 * @param[in]  len   Number of bytes to discard.
 * @return     Echoes @p len to report nominal write completion.
 */
int _write(int file, char *ptr, int len)
{
    (void)file;
    (void)ptr;
    return len;
}
