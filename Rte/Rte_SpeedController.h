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
Std_ReturnType Rte_Read_RP_SpeedTarget_TargetRpm(uint16_t *p_data);
Std_ReturnType Rte_Read_RP_SpeedTarget_Direction(Rte_MotorDir_t *p_data);

Std_ReturnType Rte_Read_RP_MotorFeedback_SpeedRpm(uint16_t *p_data);
Std_ReturnType Rte_Read_RP_MotorFeedback_State(Rte_MotorState_t *p_data);
Std_ReturnType Rte_Read_RP_MotorFeedback_FaultFlags(uint16_t *p_data);

/* --------------------------------------------------------------------------
 * Provided Ports (PP_MotorCmd, PP_SpeedCtrlDiag) — Sender-Receiver Write
 * -------------------------------------------------------------------------- */
Std_ReturnType Rte_Write_PP_MotorCmd_DutyPermille(uint16_t data);
Std_ReturnType Rte_Write_PP_MotorCmd_Direction(Rte_MotorDir_t data);

Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_ErrorRpm(int16_t data);
Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_OutputDuty(uint16_t data);
Std_ReturnType Rte_Write_PP_SpeedCtrlDiag_Saturated(uint8_t data);

/* --------------------------------------------------------------------------
 * SW-C Runnable Prototypes (implemented in App/SpeedController.c)
 * -------------------------------------------------------------------------- */
FUNC(void, SpeedController_CODE) R_SpeedController_Init(void);
FUNC(void, SpeedController_CODE) R_SpeedController_Cyclic_5ms(void);

#endif /* RTE_RTE_SPEEDCONTROLLER_H */
