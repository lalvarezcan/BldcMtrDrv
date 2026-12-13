/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_wdog.h
 * @brief   Hardware-agnostic MCU watchdog timer interface.
 */

#ifndef INTERFACES_HAL_WDOG_H
#define INTERFACES_HAL_WDOG_H

#include "BldcMtrDrv_Hal_types.h"

/**
 * @brief  Initialize the MCU internal watchdog peripheral.
 */
Hal_Status_t BldcMtrDrv_Hal_Wdog_Init(void);

/**
 * @brief  Service (kick) the MCU internal watchdog timer.
 */
void BldcMtrDrv_Hal_Wdog_Refresh(void);

#endif /* INTERFACES_HAL_WDOG_H */
