/**
 * @file    Ports/ra4m1_fsp/Ra4m1_Main.c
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
#include "../../Bsp/ra4m1_tle9563/Bsp_Ra4m1Pins.h"
#include "../../Interfaces/hal_tmr.h"
#include "../../Drivers/GateDrv/tle9563/TLE9563_FuncLayer.h"

/* AUTOSAR SW-C runnables defined in App/BldcMtrDrv_Autosar.c */
extern void R_BldcMtrDrv_Init(void);
extern void R_BldcMtrDrv_FastStep(void);
extern void R_BldcMtrDrv_Cyclic_1ms(void);
extern void R_BldcMtrDrv_Cyclic(void);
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

static uint16_t Ra4m1_ReadTleRegDirect(uint8_t addr)
{
    TLE9563_getReg(addr);
    TLE9563_getSpiData();
    TLE9563_clearRXStatus();
    return (uint16_t)(((uint16_t)s_deviceDriver.u8_SpiRx[2] << 8U) |
                       (uint16_t)s_deviceDriver.u8_SpiRx[1]);
}

static volatile uint32_t g_systick_1ms_ticks = 0U;

void SysTick_Handler(void);
void R_BSP_WarmStart(bsp_warm_start_event_t event);

void SysTick_Handler(void)
{
    g_systick_1ms_ticks++;
}

void R_BSP_WarmStart(bsp_warm_start_event_t event)
{
    if (BSP_WARM_START_POST_C == event)
    {
        /* Configure all schematic pins (PWM1..6, BEMF, SPI1, ADC0, INTN, SCI1).
         * P108 (SWDIO) and P300 (SWCLK) are untouched for Renesas E2 Lite. */
        (void)R_IOPORT_Open(&g_ioport_ctrl, &g_bsp_pin_cfg);
    }
}

void hal_entry(void)
{
    uint32_t last_tick    = 0U;
    uint32_t last_fast_us = 0U;
    uint32_t now_us;
    uint32_t wdog_div     = 0U;

    /* Initialize BSP, TLE9563-3QX gate driver, sensorless motor FSM, and telemetry. */
    R_BldcMtrDrv_Init();

    /* Direct SPI readback from TLE9563 silicon to verify actual register contents. */
    g_dbg_hw_genctrl = Ra4m1_ReadTleRegDirect(TLE9563_GENCTRL_ADDR);
    g_dbg_hw_csa     = Ra4m1_ReadTleRegDirect(TLE9563_CSA_ADDR);
    g_dbg_hw_hbmode  = Ra4m1_ReadTleRegDirect(TLE9563_HBMODE_ADDR);
    g_dbg_hw_msctrl  = Ra4m1_ReadTleRegDirect(TLE9563_MSCTRL_ADDR);
    s_deviceDriver.u8_deviceDriverStatus = TLE9563_DEVICEDRIVER_STATUS_INIT;

    /* Start 1 kHz (1 ms) Cortex-M4 SysTick scheduler on 48 MHz ICLK. */
    (void)SysTick_Config(BSP_TMR_TICK_FREQ_HZ / 1000U);
    last_fast_us = Hal_Tmr_GetUs();

    for (;;)
    {
        /* 50 us fast motor state-machine step (accurate 150 us IPD & open-loop dwell) */
        now_us = Hal_Tmr_GetUs();
        if ((uint32_t)(now_us - last_fast_us) >= 50U)
        {
            last_fast_us = now_us;
            R_BldcMtrDrv_FastStep();
        }

        if (g_systick_1ms_ticks != last_tick)
        {
            last_tick = g_systick_1ms_ticks;

            /* 1 ms deterministic motor control, gate driver service, telemetry, MCU WDT */
            R_BldcMtrDrv_Cyclic_1ms();

            /* Latch live bridge & GPT registers during ALIGN (2) / OPEN_LOOP (3) */
            if ((g_mon_state == 2U) || (g_mon_state == 3U))
            {
                g_dbg_run_hbmode       = TLE9563->HBMODE.reg;
                g_dbg_run_csa          = TLE9563->CSA.reg;
                g_dbg_run_gen_stat_or |= TLE9563->GEN_STAT.reg;
                if (g_mon_state == 2U)
                {
                    g_dbg_run_gpt1_ccrb = R_GPT1->GTCCR[1];
                    g_dbg_run_gpt1_ud   = R_GPT1->GTUDDTYC;
                }
            }

            /* Service external TLE9563 SBC watchdog every 10 ms */
            wdog_div++;
            if (wdog_div >= 10U)
            {
                wdog_div = 0U;
                R_BldcMtrDrv_Cyclic();
            }

            /* Blink UNO R4 Minima TX LED (P012) at 2 Hz as visual 1 ms heartbeat */
            if ((last_tick % 250U) == 0U)
            {
                bsp_io_level_t lvl = (((last_tick / 250U) & 1U) != 0U)
                                   ? BSP_IO_LEVEL_LOW
                                   : BSP_IO_LEVEL_HIGH;
                (void)R_IOPORT_PinWrite(&g_ioport_ctrl, BSP_IO_PORT_00_PIN_12, lvl);
            }
        }
    }
}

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
