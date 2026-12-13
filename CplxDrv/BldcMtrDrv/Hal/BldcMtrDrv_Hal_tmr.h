/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_tmr.h
 * @brief   Hardware-agnostic high-resolution CPU-tick timebase, microsecond
 *          counter, and one-shot commutation countdown timer interface.
 */

#ifndef INTERFACES_HAL_TMR_H
#define INTERFACES_HAL_TMR_H

#include "BldcMtrDrv_Hal_types.h"

/** One-shot commutation countdown expiry callback signature (ISR context). */
typedef void (*Hal_Tmr_CommCb_t)(void *p_user_ctx);

/** Initialize free-running tick/us timebase and commutation countdown timer. */
Hal_Status_t BldcMtrDrv_Hal_Tmr_Init(void);

/** Read free-running 32-bit microsecond counter (ISR-safe). */
uint32_t BldcMtrDrv_Hal_Tmr_GetUs(void);

/** Read free-running 32-bit high-resolution CPU/timer tick counter (ISR-safe). */
uint32_t BldcMtrDrv_Hal_Tmr_GetTicks(void);

/** Return the tick counter frequency in Hz (e.g. 48000000 for 48 MHz RA4M1). */
uint32_t BldcMtrDrv_Hal_Tmr_GetTickFreqHz(void);

/** Register callback invoked when the commutation down-counter reaches zero. */
void BldcMtrDrv_Hal_Tmr_RegisterCommCb(Hal_Tmr_CommCb_t cb, void *p_user_ctx);

/**
 * @brief  Load and start the one-shot commutation down-counter in CPU ticks.
 *         Reload value corresponds to (30 deg - phaseAdvance) electrical.
 *         If ticks == 0, the port must invoke the callback immediately or at
 *         minimum hardware latency.
 */
void BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(uint32_t ticks);

/** Cancel any pending commutation countdown safely (ISR-safe). */
void BldcMtrDrv_Hal_Tmr_StopCommCountdown(void);

/** Bounded sub-microsecond settling delay. */
void BldcMtrDrv_Hal_Tmr_DelayNs(uint32_t ns);

#endif /* INTERFACES_HAL_TMR_H */
