/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_tmr.h
 * @brief   Hardware-agnostic high-resolution CPU-tick timebase, microsecond
 *          counter, and one-shot commutation countdown timer interface.
 */

#ifndef INTERFACES_HAL_TMR_H
#define INTERFACES_HAL_TMR_H

#include "BldcMtrDrv_Hal_types.h"

/**
 * @brief         One-shot commutation countdown expiry callback signature (ISR context).
 * @param[in,out] p_user_ctx  Opaque user context pointer supplied at registration.
 */
typedef void (*Hal_Tmr_CommCb_t)(void *p_user_ctx);

/**
 * @brief  Initialize free-running tick/us timebase and one-shot commutation countdown timer.
 * @return HAL_OK on success, or HAL_ERR_HW on timer peripheral failure.
 */
Hal_Status_t BldcMtrDrv_Hal_Tmr_Init(void);

/**
 * @brief  Read the free-running 32-bit microsecond counter (ISR-safe, wraps modulo 2^32).
 * @return Elapsed time in microseconds.
 */
uint32_t BldcMtrDrv_Hal_Tmr_GetUs(void);

/**
 * @brief  Read the free-running 32-bit high-resolution CPU/timer tick counter (ISR-safe).
 * @return Current free-running tick count.
 */
uint32_t BldcMtrDrv_Hal_Tmr_GetTicks(void);

/**
 * @brief  Return the tick counter frequency in Hz (e.g. 48000000 for 48 MHz RA4M1).
 * @return Tick frequency in Hz.
 */
uint32_t BldcMtrDrv_Hal_Tmr_GetTickFreqHz(void);

/**
 * @brief     Register callback invoked when the commutation down-counter reaches zero.
 * @param[in] cb          Commutation expiry ISR callback function pointer.
 * @param[in] p_user_ctx  Opaque user context pointer forwarded to @p cb.
 */
void BldcMtrDrv_Hal_Tmr_RegisterCommCb(Hal_Tmr_CommCb_t cb, void *p_user_ctx);

/**
 * @brief     Load and start the one-shot commutation down-counter in CPU ticks.
 *            Reload value corresponds to (30 deg - phaseAdvance) electrical.
 *            If @p ticks == 0, the port must invoke the callback immediately or at
 *            minimum hardware latency.
 * @param[in] ticks  Countdown delay in high-resolution timer ticks.
 */
void BldcMtrDrv_Hal_Tmr_StartCommCountdownTicks(uint32_t ticks);

/**
 * @brief  Cancel any pending one-shot commutation countdown safely (ISR-safe).
 */
void BldcMtrDrv_Hal_Tmr_StopCommCountdown(void);

/**
 * @brief     Bounded sub-microsecond settling delay (e.g. CSA bias settle or SPI CSN high).
 * @param[in] ns  Delay duration in nanoseconds.
 */
void BldcMtrDrv_Hal_Tmr_DelayNs(uint32_t ns);

#endif /* INTERFACES_HAL_TMR_H */
