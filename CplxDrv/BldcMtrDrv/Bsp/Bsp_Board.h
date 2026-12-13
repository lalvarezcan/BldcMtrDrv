/**
 * @file    CplxDrv/BldcMtrDrv/Bsp/Bsp_Board.h
 * @brief   Common Board Support Package (BSP) contract.
 *          Initializes board peripherals and wires the selected GateDrv_If_t
 *          and initial analog Sense_Cal_t calibration for the application.
 */

#ifndef BSP_BOARD_H
#define BSP_BOARD_H

#include "BldcMtrDrv_Hal_types.h"
#include "gatedrv_if.h"

/**
 * @brief  Initialize board-level HAL peripherals (GPIO, TMR, PWM, ADC, WDOG)
 *         and populate the selected GateDrv_If_t handle and initial Sense_Cal_t.
 */
Hal_Status_t Bsp_Init(GateDrv_If_t *p_gatedrv_out, Sense_Cal_t *p_cal_out);

#endif /* BSP_BOARD_H */
