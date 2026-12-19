/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_wdog.h
 * @brief   Hardware-agnostic MCU watchdog timer interface.
 */

#ifndef INTERFACES_HAL_WDOG_H
#define INTERFACES_HAL_WDOG_H

#include "BldcMtrDrv_Hal_types.h"

/**
 * @brief  Initialize the MCU internal watchdog peripheral.
 * @return HAL_OK on success, or HAL_ERR_HW on watchdog configuration failure.
 */
Hal_Status_t BldcMtrDrv_Hal_Wdog_Init(void);

/**
 * @brief  Service (refresh/kick) the MCU internal watchdog timer before timeout.
 */
void BldcMtrDrv_Hal_Wdog_Refresh(void);

#endif /* INTERFACES_HAL_WDOG_H */
