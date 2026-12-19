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

/**
 * @brief  Read commanded PWM duty [0 .. 1000] from RP_MotorCmd.
 * @param[out] p_data  Destination pointer for duty command in permille.
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorCmd_DutyPermille(uint16_t *p_data);

/**
 * @brief  Read commanded rotation direction from RP_MotorCmd.
 * @param[out] p_data  Destination pointer for direction (RTE_MOTOR_DIR_FORWARD / REVERSE).
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorCmd_Direction(Rte_MotorDir_t *p_data);

/**
 * @brief  Read and atomically consume a one-shot fault-clear request from RP_MotorCmd.
 * @param[out] p_data  Destination pointer set to 1U if a clear request was pending, else 0U.
 * @return RTE_E_OK on success, or RTE_E_INVALID if p_data is NULL.
 */
Std_ReturnType Rte_Read_RP_MotorCmd_ClearFault(uint8_t *p_data);

/* --------------------------------------------------------------------------
 * Provided Ports (PP_MotorFeedback) — Sender-Receiver Write
 * -------------------------------------------------------------------------- */

/**
 * @brief  Write measured mechanical motor speed [RPM] to PP_MotorFeedback.
 * @param[in] data  Measured speed in RPM.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Write_PP_MotorFeedback_SpeedRpm(uint16_t data);

/**
 * @brief  Write measured shunt / phase current [mA] to PP_MotorFeedback.
 * @param[in] data  Signed current measurement in milliamperes.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Write_PP_MotorFeedback_CurrentMa(int32_t data);

/**
 * @brief  Write measured DC bus voltage [mV] to PP_MotorFeedback.
 * @param[in] data  DC bus voltage in millivolts.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Write_PP_MotorFeedback_VbusMv(uint32_t data);

/**
 * @brief  Write active motor FSM state [0 .. 6] to PP_MotorFeedback.
 * @param[in] data  Active motor state enumeration value.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Write_PP_MotorFeedback_State(Rte_MotorState_t data);

/**
 * @brief  Write active generic motor fault bitmask to PP_MotorFeedback.
 * @param[in] data  Active fault flags bitmask.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Write_PP_MotorFeedback_FaultFlags(uint16_t data);

/* --------------------------------------------------------------------------
 * BSW Client-Server Service Ports (CS_BswWdog)
 * -------------------------------------------------------------------------- */

/**
 * @brief  Refresh the MCU hardware watchdog via the BSW HAL service.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Call_CS_BswWdog_Refresh(void);

/* --------------------------------------------------------------------------
 * CDD Runnable Prototypes (implemented in CplxDrv/BldcMtrDrv/BldcMtrDrv.c)
 * -------------------------------------------------------------------------- */

/**
 * @brief  AUTOSAR Init Runnable for CplxDrv/BldcMtrDrv.
 * @return None.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Init(void);

/**
 * @brief  Sub-millisecond fast step runnable (50 us) for CplxDrv/BldcMtrDrv.
 * @return None.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_FastStep(void);

/**
 * @brief  AUTOSAR 1 ms Cyclic Runnable for CplxDrv/BldcMtrDrv.
 * @return None.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Cyclic_1ms(void);

/**
 * @brief  AUTOSAR 10 ms Cyclic Runnable for CplxDrv/BldcMtrDrv.
 * @return None.
 */
FUNC(void, BldcMtrDrv_CODE) R_BldcMtrDrv_Cyclic_10ms(void);

#endif /* RTE_RTE_BLDCMTRDRV_H */
