/**
 * @file    CplxDrv/BldcMtrDrv/Hal/BldcMtrDrv_Hal_pwm.h
 * @brief   Hardware-agnostic 3-phase half-bridge PWM interface supporting
 *          selectable 6-PWM (default trapezoidal) and 3-PWM (future FOC) modes,
 *          complementary HS/LS switching, and configurable hardware dead-time.
 */

#ifndef INTERFACES_HAL_PWM_H
#define INTERFACES_HAL_PWM_H

#include "BldcMtrDrv_Hal_types.h"

/** Initialize 3-phase PWM channels and hardware trigger to ADC. Outputs start off. */
Hal_Status_t BldcMtrDrv_Hal_Pwm_Init(void);

/** Configure PWM interface mode (HAL_PWM_MODE_6PWM default or HAL_PWM_MODE_3PWM). */
Hal_Status_t BldcMtrDrv_Hal_Pwm_SetMode(Hal_PwmMode_t mode);

/** Return currently configured PWM mode. */
Hal_PwmMode_t BldcMtrDrv_Hal_Pwm_GetMode(void);

/** Configure hardware dead-time inserted between complementary HS and LS edges (ns). */
void BldcMtrDrv_Hal_Pwm_SetDeadTimeNs(uint32_t dead_time_ns);

/** Return active hardware dead-time in nanoseconds. */
uint32_t BldcMtrDrv_Hal_Pwm_GetDeadTimeNs(void);

/**
 * @brief  Command a single half-bridge leg into FLOAT, complementary PWM,
 *         LOW (GND), or HIGH mode.
 *         In HAL_HB_PWM mode, HS switches at duty_permille (0..1000) and LS
 *         switches with the complementary inverted duty cycle with dead-time.
 */
void BldcMtrDrv_Hal_Pwm_SetHalfBridge(Hal_PwmPhase_t phase,
                           Hal_HalfBridgeMode_t hb_mode,
                           uint16_t duty_permille);

/** Convenience helpers for direct duty / enable / disable control. */
void BldcMtrDrv_Hal_Pwm_SetDuty(Hal_PwmPhase_t phase, uint16_t duty_permille);
void BldcMtrDrv_Hal_Pwm_Enable(Hal_PwmPhase_t phase);
void BldcMtrDrv_Hal_Pwm_Disable(Hal_PwmPhase_t phase);

/** Immediately force all six MOSFET gate outputs OFF (ISR-safe). */
void BldcMtrDrv_Hal_Pwm_AllOff(void);

#endif /* INTERFACES_HAL_PWM_H */
