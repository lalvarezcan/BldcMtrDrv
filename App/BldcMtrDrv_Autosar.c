/**
 * @file    App/BldcMtrDrv_Autosar.c
 * @brief   Thin AUTOSAR SW-C adapter (BldcMtrDrv) wired exclusively to the
 *          hardware- and SBC-agnostic Bsp/, Core/, and Interfaces/ layers.
 *          Zero direct MCU register writes and zero direct TLE9563 includes.
 */

#include "../Bsp/Bsp_Board.h"
#include "../Core/Mtr/Mtr.h"
#include "../Core/Telemetry/Telemetry.h"
#include "../Interfaces/hal_wdog.h"

#ifdef BLDCMTRDRV_AUTOSAR_RTE
#include "Rte_BldcMtrDrv.h"
#else
#define FUNC(rettype, memclass) rettype
#endif

/* Single motor & telemetry instances owned by the SW-C adapter. */
static Mtr_t       g_motor;
static Telemetry_t g_telemetry;

/**
 * @brief  AUTOSAR Init Runnable: initializes BSP, GateDrv, Motor FSM, and Telemetry.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Init(void)
{
    GateDrv_If_t gatedrv;
    Sense_Cal_t  initial_cal;

    if (Bsp_Init(&gatedrv, &initial_cal) != HAL_OK)
    {
        return;
    }

    (void)Telemetry_Init(&g_telemetry, HAL_UART_PORT_TELEMETRY);
    (void)Mtr_Init(&g_motor, &gatedrv, &initial_cal);
}

/**
 * @brief  AUTOSAR 1 ms Cyclic Runnable: steps motor FSM, services gate driver,
 *         enqueues non-blocking telemetry, and refreshes MCU watchdog.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Cyclic_1ms(void)
{
    Ctn_Measurements_t meas;

    Mtr_Step(&g_motor);
    (void)Mtr_ServiceGateDriver(&g_motor);

    Mtr_GetMeasurements(&g_motor, &meas);
    Telemetry_SendAll(&g_telemetry,
                      meas.speed_rpm,
                      meas.current_mA,
                      meas.vbus_mV,
                      (uint8_t)Mtr_GetState(&g_motor),
                      Mtr_GetCommandDuty(&g_motor),
                      Mtr_GetFaultFlags(&g_motor),
                      meas.sector);

    Hal_Wdog_Refresh();
}

/**
 * @brief  AUTOSAR Background Cyclic Runnable: services external SBC watchdog.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Cyclic(void)
{
    (void)Mtr_ServiceWatchdog(&g_motor);
}
