/**
 * @file    Interfaces/hal_wdog.h
 * @brief   Hardware-agnostic MCU watchdog timer interface.
 */

#ifndef INTERFACES_HAL_WDOG_H
#define INTERFACES_HAL_WDOG_H

#include "hal_types.h"

/**
 * @brief  Initialize the MCU internal watchdog peripheral.
 */
Hal_Status_t Hal_Wdog_Init(void);

/**
 * @brief  Service (kick) the MCU internal watchdog timer.
 */
void Hal_Wdog_Refresh(void);

#endif /* INTERFACES_HAL_WDOG_H */
