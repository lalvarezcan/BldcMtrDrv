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

/** Reset all RTE Sender-Receiver buffers to safe defaults without starting SW-Cs. */
void Rte_InitBuffers(void);

/** Initialize RTE buffers and invoke all SW-C / CDD Init runnables. */
Std_ReturnType Rte_Start(void);

/** Stop RTE cleanly and reset command signals to safe zero state. */
Std_ReturnType Rte_Stop(void);

/** Return 1 if Rte_Start() has completed, 0 otherwise. */
uint8_t Rte_IsStarted(void);

/* --------------------------------------------------------------------------
 * OS-to-RTE Task Bodies (invoked by Os/ periodic scheduler)
 * -------------------------------------------------------------------------- */

/** Sub-millisecond fast step hook (50 us): dispatches R_BldcMtrDrv_FastStep. */
void Rte_FastStep(void);

/** 1 ms OS task body: dispatches R_BldcMtrDrv_Cyclic_1ms. */
void Rte_Task_1ms(void);

/** 2 ms OS task body: reserved slot for future SW-C runnables. */
void Rte_Task_2ms(void);

/** 5 ms OS task body: dispatches R_SpeedController_Cyclic_5ms. */
void Rte_Task_5ms(void);

/** 10 ms OS task body: dispatches R_BldcMtrDrv_Cyclic_10ms. */
void Rte_Task_10ms(void);

/* --------------------------------------------------------------------------
 * Top-Level System / Debugger / Test Stimulus Helpers
 * -------------------------------------------------------------------------- */

/** Set target mechanical speed [0..8000 RPM] (0 = stop) and direction. */
void Rte_SetSpeedTarget(uint16_t target_rpm, Rte_MotorDir_t direction);

/** Request fault clear through the RTE motor command port. */
void Rte_RequestClearFault(uint8_t clear_fault);

/** Snapshot current speed target, motor command, feedback, and PI diagnostics. */
void Rte_GetSpeedTarget(Rte_SpeedTarget_t *p_out);
void Rte_GetMotorCmd(Rte_MotorCmd_t *p_out);
void Rte_GetMotorFeedback(Rte_MotorFeedback_t *p_out);
void Rte_GetSpeedCtrlDiag(Rte_SpeedCtrlDiag_t *p_out);

#endif /* RTE_RTE_H */
