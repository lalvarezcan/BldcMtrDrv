/**
 * @file    Rte/Rte_SpeedController.h
 * @brief   AUTOSAR SW-C RTE contract header for App/SpeedController.c.
 *          Exposes ONLY Sender-Receiver ports and runnable signatures so
 *          App/SpeedController has zero direct dependencies on CplxDrv/ or Bsw/.
 */

#ifndef RTE_RTE_SPEEDCONTROLLER_H
#define RTE_RTE_SPEEDCONTROLLER_H

#include "Rte_Type.h"

/* --------------------------------------------------------------------------
 * Required Ports (RP_SpeedTarget, RP_MotorFeedback) — Sender-Receiver Read
 * -------------------------------------------------------------------------- */

/**
 * @brief  Read commanded target mechanical speed [RPM] from RP_SpeedTarget.
 * @param[out] p_data  Destination pointer for target speed in RPM.
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_SpeedTarget_TargetRpm(uint16_t *p_data);

/**
 * @brief  Read commanded motor rotation direction from RP_SpeedTarget.
 * @param[out] p_data  Destination pointer for direction (RTE_MOTOR_DIR_FORWARD / REVERSE).
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_SpeedTarget_Direction(Rte_MotorDir_t *p_data);

/**
 * @brief  Read measured mechanical motor speed [RPM] from RP_MotorFeedback.
 * @param[out] p_data  Destination pointer for measured speed in RPM.
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorFeedback_SpeedRpm(uint16_t *p_data);

/**
 * @brief  Read active motor FSM state from RP_MotorFeedback.
 * @param[out] p_data  Destination pointer for active motor state [0 .. 6].
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorFeedback_State(Rte_MotorState_t *p_data);

/**
 * @brief  Read active generic motor fault bitmask from RP_MotorFeedback.
 * @param[out] p_data  Destination pointer for active fault flags.
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorFeedback_FaultFlags(uint16_t *p_data);

/* --------------------------------------------------------------------------
 * Provided Ports (PP_MotorCmd, PP_SpeedCtrlDiag) — Sender-Receiver Write
 * -------------------------------------------------------------------------- */

/**
 * @brief  Write commanded PWM duty in permille [0 .. 1000] to PP_MotorCmd.
 * @param[in] data  Duty cycle command in 0.1% increments.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Write_PP_MotorCmd_DutyPermille(uint16_t data);

/**
 * @brief  Write commanded motor rotation direction to PP_MotorCmd.
 * @param[in] data  Requested rotation direction (RTE_MOTOR_DIR_FORWARD / REVERSE).
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Write_PP_MotorCmd_Direction(Rte_MotorDir_t data);

/**
 * @brief  Write latest signed mechanical speed error [RPM] to PP_SpeedCtrlDiag.
 * @param[in] data  Speed error (target - measured) in RPM.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_ErrorRpm(int16_t data);

/**
 * @brief  Write latest PI controller output duty [0 .. 1000] to PP_SpeedCtrlDiag.
 * @param[in] data  Computed duty output in permille.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_OutputDuty(uint16_t data);

/**
 * @brief  Write PI anti-windup saturation flag to PP_SpeedCtrlDiag.
 * @param[in] data  1U if output saturation is active, 0U otherwise.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_Saturated(uint8_t data);

/* --------------------------------------------------------------------------
 * SW-C Runnable Prototypes (implemented in App/SpeedController.c)
 * -------------------------------------------------------------------------- */

/**
 * @brief  AUTOSAR Init Runnable for App/SpeedController.
 * @return None.
 */
FUNC(void, SpeedController_CODE) R_SpeedController_Init(void);

/**
 * @brief  AUTOSAR 5 ms Cyclic Runnable for App/SpeedController.
 * @return None.
 */
FUNC(void, SpeedController_CODE) R_SpeedController_Cyclic_5ms(void);

#endif /* RTE_RTE_SPEEDCONTROLLER_H */
