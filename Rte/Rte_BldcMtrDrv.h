/**
 * @file    Rte/Rte_BldcMtrDrv.h
 * @brief   AUTOSAR CDD (Complex Device Driver) RTE contract header for
 *          CplxDrv/BldcMtrDrv/BldcMtrDrv.c.
 */

#ifndef RTE_RTE_BLDCMTRDRV_H
#define RTE_RTE_BLDCMTRDRV_H

#include "Rte_Type.h"

/* --------------------------------------------------------------------------
 * Required Ports (RP_MotorCmd) — Sender-Receiver Read
 * -------------------------------------------------------------------------- */
Std_ReturnType Rte_Read_RP_MotorCmd_DutyPermille(uint16_t *p_data);
Std_ReturnType Rte_Read_RP_MotorCmd_Direction(Rte_MotorDir_t *p_data);
Std_ReturnType Rte_Read_RP_MotorCmd_ClearFault(uint8_t *p_data);

/* --------------------------------------------------------------------------
 * Provided Ports (PP_MotorFeedback) — Sender-Receiver Write
 * -------------------------------------------------------------------------- */
Std_ReturnType Rte_Write_PP_MotorFeedback_SpeedRpm(uint16_t data);
Std_ReturnType Rte_Write_PP_MotorFeedback_CurrentMa(int32_t data);
Std_ReturnType Rte_Write_PP_MotorFeedback_VbusMv(uint32_t data);
Std_ReturnType Rte_Write_PP_MotorFeedback_State(Rte_MotorState_t data);
Std_ReturnType Rte_Write_PP_MotorFeedback_FaultFlags(uint16_t data);

/* --------------------------------------------------------------------------
 * BSW Client-Server Service Ports (CS_BswWdog)
 * -------------------------------------------------------------------------- */
Std_ReturnType Rte_Call_CS_BswWdog_Refresh(void);

/* --------------------------------------------------------------------------
 * CDD Runnable Prototypes (implemented in CplxDrv/BldcMtrDrv/BldcMtrDrv.c)
 * -------------------------------------------------------------------------- */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Init(void);
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_FastStep(void);
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Cyclic_1ms(void);
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Cyclic_10ms(void);

#endif /* RTE_RTE_BLDCMTRDRV_H */
