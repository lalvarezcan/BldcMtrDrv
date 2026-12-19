/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_irq.h
 * @brief   Compiler- and MCU-agnostic nestable critical section interface.
 *          Implemented per architecture/compiler in Ports/<mcu>/.
 */

#ifndef INTERFACES_HAL_IRQ_H
#define INTERFACES_HAL_IRQ_H

#include <stdint.h>

/** Opaque saved interrupt mask state (PRIMASK on Arm Cortex-M, etc.). */
typedef uint32_t Hal_IrqState_t;

/**
 * @brief  Save current interrupt state and disable maskable interrupts (nestable).
 * @return Opaque saved interrupt mask state to pass to BldcMtrDrv_Hal_Irq_ExitCritical().
 */
Hal_IrqState_t BldcMtrDrv_Hal_Irq_EnterCritical(void);

/**
 * @brief     Restore previously saved interrupt mask state.
 * @param[in] state  Interrupt state previously returned by BldcMtrDrv_Hal_Irq_EnterCritical().
 */
void BldcMtrDrv_Hal_Irq_ExitCritical(Hal_IrqState_t state);

#endif /* INTERFACES_HAL_IRQ_H */
