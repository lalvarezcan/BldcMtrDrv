/**
 * @file    Rte/Rte.h
 * @brief   AUTOSAR Runtime Environment (RTE) lifecycle, OS-task runnable
 *          dispatchers, and top-level interface accessors.
 *
 * Layering:
 *   App/ (SpeedController)  <--->  Rte/  <--->  CplxDrv/BldcMtrDrv/ & Bsw/
 *                                    ^
 *                                    |
 *                                   Os/ (periodic task triggers)
 */

#ifndef RTE_RTE_H
#define RTE_RTE_H

#include "Rte_Type.h"

/* --------------------------------------------------------------------------
 * RTE Lifecycle API (called from Bsw/ startup or test harness)
 * -------------------------------------------------------------------------- */

/**
 * @brief  Reset all RTE Sender-Receiver buffers to safe defaults without starting SW-Cs.
 * @return None.
 */
void Rte_InitBuffers(void);

/**
 * @brief  Initialize RTE buffers and invoke all SW-C and CDD Init runnables.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Start(void);

/**
 * @brief  Stop RTE cleanly and reset command signals to safe zero state.
 * @return RTE_E_OK on success.
 */
Std_ReturnType Rte_Stop(void);

/**
 * @brief  Check whether the RTE has been started.
 * @return 1U if Rte_Start() has completed, 0U otherwise.
 */
uint8_t Rte_IsStarted(void);

/* --------------------------------------------------------------------------
 * OS-to-RTE Task Bodies (invoked by Os/ periodic scheduler)
 * -------------------------------------------------------------------------- */

/**
 * @brief  Sub-millisecond fast step hook (50 us): dispatches R_BldcMtrDrv_FastStep.
 * @return None.
 */
void Rte_FastStep(void);

/**
 * @brief  1 ms OS task body: dispatches R_BldcMtrDrv_Cyclic_1ms.
 * @return None.
 */
void Rte_Task_1ms(void);

/**
 * @brief  2 ms OS task body: reserved slot for future SW-C runnables.
 * @return None.
 */
void Rte_Task_2ms(void);

/**
 * @brief  5 ms OS task body: dispatches R_SpeedController_Cyclic_5ms.
 * @return None.
 */
void Rte_Task_5ms(void);

/**
 * @brief  10 ms OS task body: dispatches R_BldcMtrDrv_Cyclic_10ms.
 * @return None.
 */
void Rte_Task_10ms(void);

/* --------------------------------------------------------------------------
 * Top-Level System / Debugger / Test Stimulus Helpers
 * -------------------------------------------------------------------------- */

/**
 * @brief  Set target mechanical speed [0..8000 RPM] (0 = stop) and rotation direction.
 * @param[in] target_rpm  Commanded target mechanical speed in RPM.
 * @param[in] direction   Requested rotation direction (RTE_MOTOR_DIR_FORWARD / REVERSE).
 * @return None.
 */
void Rte_SetSpeedTarget(uint16_t target_rpm, Rte_MotorDir_t direction);

/**
 * @brief  Request fault clear through the RTE motor command port.
 * @param[in] clear_fault  Non-zero to latch a one-shot fault-clear request, 0U to clear.
 * @return None.
 */
void Rte_RequestClearFault(uint8_t clear_fault);

/**
 * @brief  Take an atomic snapshot of the current speed target and direction.
 * @param[out] p_out  Destination buffer to receive the speed target snapshot (ignored if NULL).
 * @return None.
 */
void Rte_GetSpeedTarget(Rte_SpeedTarget_t *p_out);

/**
 * @brief  Take an atomic snapshot of the current motor command buffer.
 * @param[out] p_out  Destination buffer to receive the motor command snapshot (ignored if NULL).
 * @return None.
 */
void Rte_GetMotorCmd(Rte_MotorCmd_t *p_out);

/**
 * @brief  Take an atomic snapshot of the current motor feedback buffer.
 * @param[out] p_out  Destination buffer to receive the motor feedback snapshot (ignored if NULL).
 * @return None.
 */
void Rte_GetMotorFeedback(Rte_MotorFeedback_t *p_out);

/**
 * @brief  Take an atomic snapshot of the current speed controller PI diagnostics.
 * @param[out] p_out  Destination buffer to receive the diagnostic snapshot (ignored if NULL).
 * @return None.
 */
void Rte_GetSpeedCtrlDiag(Rte_SpeedCtrlDiag_t *p_out);

#endif /* RTE_RTE_H */
