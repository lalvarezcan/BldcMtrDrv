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

/* AUTOSAR SW-C runnables defined in App/BldcMtrDrv_Autosar.c */
extern void R_BldcMtrDrv_Init(void);
extern void R_BldcMtrDrv_Cyclic_1ms(void);
extern void R_BldcMtrDrv_Cyclic(void);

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
    uint32_t last_tick = 0U;
    uint32_t wdog_div  = 0U;

    /* Initialize BSP, TLE9563-3QX gate driver, sensorless motor FSM, and telemetry. */
    R_BldcMtrDrv_Init();

    /* Start 1 kHz (1 ms) Cortex-M4 SysTick scheduler on 48 MHz ICLK. */
    (void)SysTick_Config(BSP_TMR_TICK_FREQ_HZ / 1000U);

    for (;;)
    {
        if (g_systick_1ms_ticks != last_tick)
        {
            last_tick = g_systick_1ms_ticks;

            /* 1 ms deterministic motor control, gate driver service, telemetry, MCU WDT */
            R_BldcMtrDrv_Cyclic_1ms();

            /* Service external TLE9563 SBC watchdog every 10 ms */
            wdog_div++;
            if (wdog_div >= 10U)
            {
                wdog_div = 0U;
                R_BldcMtrDrv_Cyclic();
            }
        }
    }
}

int main(void)
{
    hal_entry();
    return 0;
}
