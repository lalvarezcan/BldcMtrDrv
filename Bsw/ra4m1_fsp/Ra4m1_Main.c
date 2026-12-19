/**
 * @file    Bsw/ra4m1_fsp/Ra4m1_Main.c
 * @brief   Standalone bare-metal entry point for Arduino UNO R4 Minima (RA4M1)
 *          booting directly from flash address 0x00000000 (no bootloader).
 *
 * Boot sequence:
 *  1. Reset_Handler (libfsp.a startup.o) -> SystemInit() (48 MHz HOCO, .data/.bss, ICU IELSR)
 *  2. R_BSP_WarmStart(BSP_WARM_START_POST_C) -> initializes IOPORT pin muxing (preserving SWD)
 *  3. main() -> hal_entry() -> configures 1 ms SysTick, calls R_BldcMtrDrv_Init(),
 *     and schedules R_BldcMtrDrv_Cyclic_1ms() + R_BldcMtrDrv_Cyclic().
 */

#include "hal_data.h"
#include "Bsp_Ra4m1Pins.h"
#include "Os.h"
#ifdef BLDCMTRDRV_AUTOSAR_RTE
#include "Rte.h"
#endif
#ifndef BLDCMTRDRV_USE_DISCRETE_GATEDRV
#include "TLE956x.h"
extern TLE956x_Drv_t *Bsp_Ra4m1_GetTle956xDrv(void);
#endif

#ifndef BLDCMTRDRV_AUTOSAR_RTE
/* Complex Driver init runnable defined in CplxDrv/BldcMtrDrv/BldcMtrDrv.c */
extern void R_BldcMtrDrv_Init(void);
#endif
extern volatile uint8_t g_mon_state;

/* Live-capture diagnostics recorded while state is ALIGN (2) or OPEN_LOOP (3). */
volatile uint16_t g_dbg_run_hbmode      = 0U;
volatile uint16_t g_dbg_run_csa         = 0U;
volatile uint16_t g_dbg_run_gen_stat_or = 0U;
volatile uint32_t g_dbg_run_gpt1_ccrb   = 0U;
volatile uint32_t g_dbg_run_gpt1_ud     = 0U;
/* Direct SPI readbacks from the TLE9563 silicon (NOT RAM shadows). */
volatile uint16_t g_dbg_hw_genctrl      = 0U;
volatile uint16_t g_dbg_hw_csa          = 0U;
volatile uint16_t g_dbg_hw_hbmode       = 0U;
volatile uint16_t g_dbg_hw_msctrl       = 0U;

#ifndef BLDCMTRDRV_USE_DISCRETE_GATEDRV
/**
 * @brief  Perform a direct synchronous SPI read of a TLE956x hardware register.
 *
 * Used during bring-up after initialization to capture true silicon register
 * contents into debug globals rather than relying on RAM shadows.
 *
 * @param[in]  addr  7-bit TLE956x SPI register address to read.
 * @return     16-bit register value read from the gate driver, or 0 if the
 *             driver instance is unavailable or the transfer fails.
 */
static uint16_t Ra4m1_ReadTleRegDirect(uint8_t addr)
{
    uint16_t       val   = 0U;
    TLE956x_Drv_t *p_drv = Bsp_Ra4m1_GetTle956xDrv();
    if (p_drv != NULL)
    {
        /* Blocking 200 ms timeout SPI readback directly from TLE956x silicon. */
        (void)TLE956x_ReadRegSync(p_drv, addr, &val, 200000U);
    }
    return val;
}
#endif

void R_BSP_WarmStart(bsp_warm_start_event_t event);

/**
 * @brief  1 ms OS task hook for live diagnostic latching and heartbeat LED.
 *
 * Snapshots TLE956x shadow registers and GPT1 Phase-A compare/duty registers
 * while the motor FSM is in ALIGN (2) or OPEN_LOOP (3), and toggles the
 * Arduino UNO R4 Minima TX LED (P012) at 2 Hz as a visual liveness indicator.
 */
static void Ra4m1_Task1msHook(void)
{
    uint32_t tick = Os_GetTickMs();

    /* Latch live bridge & GPT registers during ALIGN (2) / OPEN_LOOP (3) */
    if ((g_mon_state == 2U) || (g_mon_state == 3U))
    {
#ifndef BLDCMTRDRV_USE_DISCRETE_GATEDRV
        {
            TLE956x_Drv_t *p_drv = Bsp_Ra4m1_GetTle956xDrv();
            if (p_drv != NULL)
            {
                g_dbg_run_hbmode       = p_drv->shadow.hbmode.reg;
                g_dbg_run_csa          = p_drv->shadow.csa.reg;
                /* Accumulate any fault/status bits asserted in GEN_STAT. */
                g_dbg_run_gen_stat_or |= p_drv->shadow.gen_stat.reg;
            }
        }
#endif
        if (g_mon_state == 2U)
        {
            /* Snapshot GPT1 GTIOC1B compare value and duty-forcing register. */
            g_dbg_run_gpt1_ccrb = R_GPT1->GTCCR[1];
            g_dbg_run_gpt1_ud   = R_GPT1->GTUDDTYC;
        }
    }

    /* Blink UNO R4 Minima TX LED (P012) at 2 Hz as visual 1 ms heartbeat */
    if ((tick % 250U) == 0U)
    {
        bsp_io_level_t lvl = (((tick / 250U) & 1U) != 0U)
                           ? BSP_IO_LEVEL_LOW
                           : BSP_IO_LEVEL_HIGH;
        (void)R_IOPORT_PinWrite(&g_ioport_ctrl, BSP_IO_PORT_00_PIN_12, lvl);
    }
}

/**
 * @brief  Renesas FSP warm-start callback invoked by SystemInit().
 *
 * Configures all board IOPORT pin multiplexers once the C runtime (.data/.bss)
 * is ready while preserving SWDIO (P108) and SWCLK (P300) for E2 Lite debug.
 *
 * @param[in]  event  FSP warm-start phase identifier (PRE_C or POST_C).
 */
void R_BSP_WarmStart(bsp_warm_start_event_t event)
{
    if (BSP_WARM_START_POST_C == event)
    {
        /* Configure all schematic pins (PWM1..6, BEMF, SPI1, ADC0, INTN, SCI1).
         * P108 (SWDIO) and P300 (SWCLK) are untouched for Renesas E2 Lite. */
        (void)R_IOPORT_Open(&g_ioport_ctrl, &g_bsp_pin_cfg);
    }
}

/**
 * @brief  Renesas FSP application entry point.
 *
 * Initializes either the AUTOSAR RTE or standalone BldcMtrDrv complex driver,
 * performs diagnostic SPI readbacks from TLE956x silicon, registers the 1 ms
 * board hook, starts the portable 1 ms SysTick OS scheduler, and enters the
 * never-returning cooperative super-loop.
 */
void hal_entry(void)
{
#ifdef BLDCMTRDRV_AUTOSAR_RTE
    /* Initialize AUTOSAR RTE, Complex Driver (BldcMtrDrv), and App/SpeedController. */
    (void)Rte_Start();
#else
    /* Initialize BSP, gate driver, sensorless motor FSM, and telemetry. */
    R_BldcMtrDrv_Init();
#endif

#ifndef BLDCMTRDRV_USE_DISCRETE_GATEDRV
    /* Direct SPI readback from TLE956x silicon to verify actual register contents. */
    g_dbg_hw_genctrl = Ra4m1_ReadTleRegDirect(TLE956X_REG_GENCTRL);
    g_dbg_hw_csa     = Ra4m1_ReadTleRegDirect(TLE956X_REG_CSA);
    g_dbg_hw_hbmode  = Ra4m1_ReadTleRegDirect(TLE956X_REG_HBMODE);
    g_dbg_hw_msctrl  = Ra4m1_ReadTleRegDirect(TLE956X_REG_M_S_CTRL);
#endif

    /* Initialize and start portable Os/ scheduler (1 ms SysTick -> 1/2/5/10 ms tasks). */
    Os_Init();
    Os_RegisterTaskHook(OS_TASK_1MS, Ra4m1_Task1msHook);
    (void)Os_Start();

    /* Enter OS cooperative super-loop (50 us FastStep + 1/2/5/10 ms tasks). */
    Os_Run();
}

/**
 * @brief  Standard C entry point delegating to FSP hal_entry().
 *
 * @return 0 (not expected to return under normal execution).
 */
int main(void)
{
    hal_entry();
    return 0;
}

/* --------------------------------------------------------------------------
 * Minimal bare-metal newlib-nano syscall stubs (silences libnosys warnings)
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
